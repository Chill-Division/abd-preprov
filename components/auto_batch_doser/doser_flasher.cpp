#include "doser_flasher.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>

namespace esphome {
namespace auto_batch_doser {

static const uint8_t FRAME_SYNC = 0xA5;
static const uint8_t CMD_HELLO = 0x01;
static const uint8_t CMD_BEGIN = 0x02;
static const uint8_t CMD_DATA = 0x03;
static const uint8_t CMD_END = 0x04;
static const uint8_t CMD_BOOT = 0x05;
static const uint16_t MAX_DATA = 256;
static const size_t BOARD_LEN = 8;

static const uint32_t BOOTLOADER_WAIT_MS = 5000;  // for the firmware to restart into the bootloader
static const uint32_t ASK_AGAIN_MS = 1000;        // in case it missed being asked
static const uint32_t RESCUE_MS = 60000;          // for someone to press the doser's reset button
static const uint32_t RESCUE_CALL_MS = 50;        // the bootloader listens for 250 ms after a reset
static const uint32_t HELLO_TIMEOUT_MS = 500;
static const uint32_t BEGIN_TIMEOUT_MS = 6000;  // includes erasing, under 5 s even for the whole chip
static const uint32_t DATA_TIMEOUT_MS = 700;    // not a whole second, see AFTER_BL_MS
static const uint32_t END_TIMEOUT_MS = 5000;
static const uint32_t BOOT_TIMEOUT_MS = 1500;
// The bootloader says "BL:" once a second while it isn't hearing from us, and it can't hear while it's
// saying it. Sending again once a second too could run into that every time, so a resend goes in the quiet
// straight after. The wait lets the bootloader drop any half a frame it's holding, which it does after 200 ms.
static const uint32_t AFTER_BL_MS = 300;
static const uint8_t MAX_RETRIES = 8;
static const uint8_t MAX_RESTARTS = 3;

// 6.0.0 is the first release that updates over Grove. The 5.2 test builds before it could too.
const char *const FIRST_GROVE_UPDATABLE = "5.2.0";
// Bootloader 1.0 and the first 5.2.0 build didn't name their board. They were only ever built for hw2.1.
static const char *const UNNAMED_BOARD = "hw2.1";
// Bootloaders from this version on take the board in BEGIN
static const char *const BOARD_IN_BEGIN = "1.1";

static const char *const NEEDS_BOOTLOADER =
    "The doser didn't restart into its bootloader. It needs firmware 6.0.0 or newer, flashed once "
    "with an ST-Link, before it can update over Grove";

uint32_t crc32(uint32_t crc, const uint8_t *data, size_t len) {
  crc = ~crc;
  while (len--) {
    crc ^= *data++;
    for (int k = 0; k < 8; k++)
      crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

int compare_versions(const std::string &a, const std::string &b) {
  size_t i = 0, j = 0;
  while (i < a.size() || j < b.size()) {
    long x = 0, y = 0;
    for (; i < a.size() && a[i] != '.'; i++)
      if (a[i] >= '0' && a[i] <= '9')
        x = x * 10 + (a[i] - '0');
    for (; j < b.size() && b[j] != '.'; j++)
      if (b[j] >= '0' && b[j] <= '9')
        y = y * 10 + (b[j] - '0');
    if (x != y)
      return x < y ? -1 : 1;
    i++;
    j++;
  }
  return 0;
}

static bool starts_with(const std::string &s, const char *prefix) { return s.rfind(prefix, 0) == 0; }

// "6.0.0 hw1.0" -> {"6.0.0", "hw1.0"}
static DoserId split_id(const std::string &text) {
  DoserId id;
  const size_t space = text.find(' ');
  id.version = text.substr(0, space);
  if (space != std::string::npos) {
    std::string rest = text.substr(space + 1);
    rest.erase(0, rest.find_first_not_of(' '));
    rest.erase(rest.find_last_not_of(' ') + 1);
    if (starts_with(rest, "hw"))
      id.board = rest;
  }
  return id;
}

DoserId parse_firmware(const std::string &text) {
  DoserId id = split_id(text);
  if (id.board.empty() && compare_versions(id.version, FIRST_GROVE_UPDATABLE) >= 0)
    id.board = UNNAMED_BOARD;
  return id;
}

DoserId parse_bootloader(const std::string &text) {
  DoserId id = split_id(text);
  if (id.board.empty())
    id.board = UNNAMED_BOARD;
  return id;
}

std::string describe_board(const std::string &board) {
  if (board == "hw1.0")
    return "hw1.0 (4-pump)";
  if (board == "hw2.1")
    return "hw2.1 (6-pump)";
  return board.empty() ? "an unknown board" : board;
}

std::string wrong_board_message(const std::string &doser_board, const std::string &firmware_board) {
  return "This doser is " + describe_board(doser_board) + ", but the doser firmware in this ESPHome build is for " +
         describe_board(firmware_board);
}

static void put32(uint8_t *p, uint32_t x) {
  for (int i = 0; i < 4; i++)
    p[i] = static_cast<uint8_t>(x >> (8 * i));
}

void DoserFlasher::start(const uint8_t *image, uint32_t size, uint32_t crc, const std::string &board,
                         bool ask_firmware, bool rescue, uint32_t now) {
  this->image_ = image;
  this->size_ = size;
  this->crc_ = crc;
  this->board_ = board;
  this->other_board_.clear();
  this->board_in_begin_ = true;
  this->rescue_ = rescue;
  this->offset_ = 0;
  this->retries_ = 0;
  this->restarts_ = 0;
  this->status_ = Status::RUNNING;
  if (ask_firmware) {
    this->step_ = Step::WAIT_BOOTLOADER;
    this->deadline_ = now + BOOTLOADER_WAIT_MS;
    this->message_ = "Waiting for the doser to restart into its bootloader";
    this->ask_firmware_(now);
  } else {
    this->step_ = Step::HELLO;
    this->message_ = "Talking to the doser's bootloader";
    this->send_step_(now);
  }
}

float DoserFlasher::progress() const {
  if (this->status_ == Status::DONE)
    return 100.0f;
  switch (this->step_) {
    case Step::DATA:
      return this->size_ ? 99.0f * this->offset_ / this->size_ : 0.0f;
    case Step::END:
    case Step::BOOT:
      return 99.0f;
    default:
      return 0.0f;
  }
}

// The running firmware restarts into the bootloader. The bootloader itself ignores this.
void DoserFlasher::ask_firmware_(uint32_t now) {
  static const char UPDATE[] = "UPDATE\n";
  this->sent_at_ = now;
  this->write_(reinterpret_cast<const uint8_t *>(UPDATE), sizeof(UPDATE) - 1);
}

// The bootloader has to be for the board the firmware was built for. If it isn't,
// send the doser straight back to its firmware rather than leave it waiting.
bool DoserFlasher::accept_bootloader_(const DoserId &bootloader, uint32_t now) {
  if (bootloader.board != this->board_) {
    // Its answer has no checksum, so one garbled letter looks like another board. Ask again,
    // and only believe it when it says the same thing twice.
    if (bootloader.board != this->other_board_) {
      this->other_board_ = bootloader.board;
      this->step_ = Step::HELLO;
      this->send_step_(now);
      return false;
    }
    this->seq_++;
    this->send_frame_(CMD_BOOT, nullptr, 0, BOOT_TIMEOUT_MS, now);
    this->fail_(wrong_board_message(bootloader.board, this->board_));
    return false;
  }
  this->board_in_begin_ = compare_versions(bootloader.version, BOARD_IN_BEGIN) >= 0;
  return true;
}

void DoserFlasher::send_step_(uint32_t now) {
  this->seq_++;
  this->retries_ = 0;
  uint8_t payload[4 + MAX_DATA];
  switch (this->step_) {
    case Step::RESCUE:
    case Step::HELLO:
      this->send_frame_(CMD_HELLO, nullptr, 0, this->step_ == Step::RESCUE ? RESCUE_CALL_MS : HELLO_TIMEOUT_MS,
                        now);
      break;
    case Step::BEGIN: {
      put32(payload, this->size_);
      put32(payload + 4, this->crc_);
      uint16_t len = 8;
      if (this->board_in_begin_) {  // so the bootloader can refuse the wrong board before erasing
        memset(payload + 8, 0, BOARD_LEN);
        memcpy(payload + 8, this->board_.data(), std::min(this->board_.size(), BOARD_LEN));
        len += BOARD_LEN;
      }
      this->message_ = "Erasing the old firmware";
      this->send_frame_(CMD_BEGIN, payload, len, BEGIN_TIMEOUT_MS, now);
      break;
    }
    case Step::DATA: {
      uint32_t left = this->size_ - this->offset_;
      this->chunk_ = left < MAX_DATA ? static_cast<uint16_t>(left) : MAX_DATA;
      put32(payload, this->offset_);
      memcpy(payload + 4, this->image_ + this->offset_, this->chunk_);
      this->send_frame_(CMD_DATA, payload, 4 + this->chunk_, DATA_TIMEOUT_MS, now);
      break;
    }
    case Step::END:
      this->message_ = "Checking the new firmware";
      this->send_frame_(CMD_END, nullptr, 0, END_TIMEOUT_MS, now);
      break;
    case Step::BOOT:
      this->message_ = "Starting the new firmware";
      this->send_frame_(CMD_BOOT, nullptr, 0, BOOT_TIMEOUT_MS, now);
      break;
    case Step::WAIT_BOOTLOADER:
      break;
  }
}

void DoserFlasher::send_frame_(uint8_t cmd, const uint8_t *payload, uint16_t len, uint32_t timeout, uint32_t now) {
  this->frame_.clear();
  this->frame_.push_back(FRAME_SYNC);
  this->frame_.push_back(this->seq_);
  this->frame_.push_back(cmd);
  this->frame_.push_back(static_cast<uint8_t>(len));
  this->frame_.push_back(static_cast<uint8_t>(len >> 8));
  if (len)
    this->frame_.insert(this->frame_.end(), payload, payload + len);
  uint8_t crc[4];
  put32(crc, crc32(0, this->frame_.data() + 1, this->frame_.size() - 1));
  this->frame_.insert(this->frame_.end(), crc, crc + 4);
  this->frame_.push_back('\n');
  this->timeout_ = timeout;
  this->sent_at_ = now;
  this->resend_at_ = now + timeout;
  this->write_(this->frame_.data(), this->frame_.size());
}

void DoserFlasher::resend_(uint32_t now) {
  this->retries_++;
  this->sent_at_ = now;
  this->resend_at_ = now + this->timeout_;
  this->write_(this->frame_.data(), this->frame_.size());
}

void DoserFlasher::restart_or_fail_(const std::string &why, uint32_t now) {
  if (++this->restarts_ > MAX_RESTARTS) {
    this->fail_(why);
    return;
  }
  this->step_ = Step::BEGIN;
  this->offset_ = 0;
  this->send_step_(now);
}

void DoserFlasher::fail_(const std::string &why) {
  this->status_ = Status::FAILED;
  this->message_ = why;
}

void DoserFlasher::on_line(const std::string &line, uint32_t now) {
  if (!this->active())
    return;
  if (starts_with(line, "BL:")) {
    if (this->step_ == Step::WAIT_BOOTLOADER || this->step_ == Step::RESCUE) {
      this->step_ = Step::HELLO;  // its answer says which board it is
      this->message_ = "Talking to the doser's bootloader";
      this->send_step_(now);
    } else if (static_cast<int32_t>(this->resend_at_ - (now + AFTER_BL_MS)) > 0) {
      // Either a frame went missing or the doser has just restarted. If it restarted, its answer to this
      // frame is an error, and the update starts over.
      this->resend_at_ = now + AFTER_BL_MS;
    }
    return;
  }
  if (line == "UPDATE BUSY") {
    this->fail_("The doser is dosing. Try again once every pump has stopped");
    return;
  }
  if (starts_with(line, "FW:")) {
    if (this->step_ == Step::WAIT_BOOTLOADER || this->step_ == Step::RESCUE) {
      // The doser just started its firmware instead of the bootloader
      const DoserId firmware = parse_firmware(line.substr(3));
      if (compare_versions(firmware.version, FIRST_GROVE_UPDATABLE) < 0) {
        this->fail_(NEEDS_BOOTLOADER);
      } else if (firmware.board != this->board_) {
        this->fail_(wrong_board_message(firmware.board, this->board_));
      } else {
        this->step_ = Step::WAIT_BOOTLOADER;
        this->deadline_ = now + BOOTLOADER_WAIT_MS;
        this->ask_firmware_(now);
      }
      return;
    }
    // The new firmware is up, even if the bootloader's answer to BOOT went missing
    if (this->step_ == Step::BOOT) {
      this->status_ = Status::DONE;
      this->message_ = "Updated";
    }
    return;
  }

  bool ok;
  size_t at;
  if (starts_with(line, "OK ")) {
    ok = true;
    at = 3;
  } else if (starts_with(line, "ERR ")) {
    ok = false;
    at = 4;
  } else {
    return;
  }
  if (line.size() < at + 2 || this->step_ == Step::WAIT_BOOTLOADER)
    return;
  char *end = nullptr;
  std::string hex = line.substr(at, 2);
  long seq = strtol(hex.c_str(), &end, 16);
  if (end != hex.c_str() + 2 || seq != this->seq_)
    return;  // an answer to an earlier frame

  if (!ok) {
    std::string reason = line.size() > at + 3 ? line.substr(at + 3) : "unknown";
    if (reason == "BOARD") {  // sending it again won't change the board
      this->fail_("The doser's bootloader refused this firmware, it's built for the other board");
      return;
    }
    this->restart_or_fail_("The doser rejected the firmware (" + reason + ")", now);
    return;
  }
  switch (this->step_) {
    case Step::RESCUE:
    case Step::HELLO: {
      // From bootloader 1.1 on the answer names the board: "OK 1f BL:1.1 hw1.0"
      const size_t bl = line.find(" BL:", at + 2);
      if (!this->accept_bootloader_(parse_bootloader(bl == std::string::npos ? "1.0" : line.substr(bl + 4)), now))
        return;
      this->step_ = Step::BEGIN;
      break;
    }
    case Step::BEGIN:
      this->step_ = Step::DATA;
      this->offset_ = 0;
      this->message_ = "Sending the new firmware";
      break;
    case Step::DATA:
      this->offset_ += this->chunk_;
      if (this->offset_ >= this->size_)
        this->step_ = Step::END;
      break;
    case Step::END:
      this->step_ = Step::BOOT;
      break;
    case Step::BOOT:
      this->status_ = Status::DONE;
      this->message_ = "Updated";
      return;
    case Step::WAIT_BOOTLOADER:
      return;
  }
  this->send_step_(now);
}

void DoserFlasher::loop(uint32_t now) {
  if (!this->active())
    return;
  switch (this->step_) {
    case Step::WAIT_BOOTLOADER:
      if (static_cast<int32_t>(now - this->deadline_) < 0) {
        if (now - this->sent_at_ >= ASK_AGAIN_MS)
          this->ask_firmware_(now);
        return;
      }
      if (!this->rescue_) {
        this->fail_(NEEDS_BOOTLOADER);
        return;
      }
      this->step_ = Step::RESCUE;
      this->deadline_ = now + RESCUE_MS;
      this->message_ = "Press the reset button on the doser";
      this->send_step_(now);
      return;
    case Step::RESCUE:
      if (static_cast<int32_t>(now - this->deadline_) >= 0) {
        this->fail_("Nothing answered. Press the reset button on the doser while it's waiting");
        return;
      }
      if (now - this->sent_at_ >= this->timeout_) {  // keep calling, the bootloader only listens briefly
        this->sent_at_ = now;
        this->write_(this->frame_.data(), this->frame_.size());
      }
      return;
    default:
      break;
  }
  if (static_cast<int32_t>(now - this->resend_at_) < 0)
    return;
  if (this->retries_ >= MAX_RETRIES) {
    if (this->step_ == Step::BOOT) {
      // The firmware is in and checked. The bootloader starts it by itself if BOOT never got through.
      this->status_ = Status::DONE;
      this->message_ = "Updated";
    } else {
      this->fail_("The doser stopped answering");
    }
    return;
  }
  if (this->step_ == Step::BOOT) {
    // If the new firmware is already running it ignores BOOT, but answers this
    static const char VERSION[] = "VERSION\n";
    this->write_(reinterpret_cast<const uint8_t *>(VERSION), sizeof(VERSION) - 1);
  }
  this->resend_(now);
}

}  // namespace auto_batch_doser
}  // namespace esphome
