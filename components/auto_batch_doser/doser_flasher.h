#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace esphome {
namespace auto_batch_doser {

uint32_t crc32(uint32_t crc, const uint8_t *data, size_t len);

/// Compares dotted version numbers: -1, 0 or 1
int compare_versions(const std::string &a, const std::string &b);

/// Doser firmware from this version on runs behind the bootloader, so it can update over Grove
extern const char *const FIRST_GROVE_UPDATABLE;

/// What the doser said about itself: a firmware or bootloader version, and its board
/// ("hw1.0" is the 4-pump board, "hw2.1" the 6-pump one). Both boards run firmware 6.0.0
/// and up, so the board is part of the version line. It's empty for old firmware that
/// doesn't say.
struct DoserId {
  std::string version;
  std::string board;
};
/// The text after "FW:", like "6.0.0 hw1.0"
DoserId parse_firmware(const std::string &text);
/// The text after "BL:", like "1.1 hw1.0"
DoserId parse_bootloader(const std::string &text);
/// "hw1.0 (4-pump)"
std::string describe_board(const std::string &board);
/// Why firmware for one board can't go on the other
std::string wrong_board_message(const std::string &doser_board, const std::string &firmware_board);

/**
 * Sends new firmware to the doser's bootloader over the Grove UART.
 *
 * Frames are 0xA5, seq, cmd, length (16-bit LE), payload, CRC-32 (LE), then a newline
 * the bootloader ignores. The newline makes doser firmware without a bootloader (5.1.x)
 * throw each frame away as one junk line, so it can't garble a pump command sent
 * alongside. The bootloader answers each frame with "OK <seq>" or "ERR <seq> <reason>".
 * One frame is in flight at a time. Damaged or lost frames are sent again, and
 * the bootloader only marks the firmware valid once the whole image checks out,
 * so an interrupted update leaves the doser waiting in its bootloader, not bricked.
 *
 * The bootloader names its board (in "BL:" and in its answer to HELLO), and firmware
 * for the other board is refused before anything is erased. The bootloader checks
 * the board again itself, both from BEGIN and from the tag inside the image.
 *
 * No ESPHome dependencies, so the same code is tested on a PC against the
 * bootloader's own protocol code.
 */
class DoserFlasher {
 public:
  enum class Status : uint8_t { IDLE, RUNNING, DONE, FAILED };

  using WriteFn = std::function<void(const uint8_t *data, size_t len)>;
  void set_writer(WriteFn writer) { this->writer_ = std::move(writer); }

  /// board: the board the image is built for, from its tag ("hw1.0" or "hw2.1").
  /// ask_firmware: the doser firmware is running, so ask it to restart into the bootloader.
  /// rescue: if it doesn't answer, keep calling the bootloader until the doser is reset by hand.
  void start(const uint8_t *image, uint32_t size, uint32_t crc, const std::string &board, bool ask_firmware,
             bool rescue, uint32_t now);
  /// Every line received from the doser, without the newline.
  void on_line(const std::string &line, uint32_t now);
  void loop(uint32_t now);

  Status status() const { return this->status_; }
  bool active() const { return this->status_ == Status::RUNNING; }
  /// 0 to 100
  float progress() const;
  /// What it's waiting for, or why it failed
  const std::string &message() const { return this->message_; }

 protected:
  enum class Step : uint8_t { WAIT_BOOTLOADER, RESCUE, HELLO, BEGIN, DATA, END, BOOT };

  void ask_firmware_(uint32_t now);
  bool accept_bootloader_(const DoserId &bootloader, uint32_t now);
  void send_step_(uint32_t now);
  void send_frame_(uint8_t cmd, const uint8_t *payload, uint16_t len, uint32_t timeout, uint32_t now);
  void resend_(uint32_t now);
  void restart_or_fail_(const std::string &why, uint32_t now);
  void fail_(const std::string &why);
  void write_(const uint8_t *data, size_t len) {
    if (this->writer_)
      this->writer_(data, len);
  }

  WriteFn writer_;
  const uint8_t *image_{nullptr};
  uint32_t size_{0};
  uint32_t crc_{0};
  std::string board_;
  std::string other_board_;    // a board we didn't expect, named once so far
  bool board_in_begin_{true};  // bootloader 1.0 (hw2.1 only) takes a BEGIN without the board
  uint32_t offset_{0};
  uint16_t chunk_{0};
  Status status_{Status::IDLE};
  Step step_{Step::HELLO};
  bool rescue_{false};
  uint8_t seq_{0};
  std::vector<uint8_t> frame_;
  uint32_t sent_at_{0};
  uint32_t timeout_{0};
  uint32_t resend_at_{0};
  uint32_t deadline_{0};
  uint8_t retries_{0};
  uint8_t restarts_{0};
  std::string message_;
};

}  // namespace auto_batch_doser
}  // namespace esphome
