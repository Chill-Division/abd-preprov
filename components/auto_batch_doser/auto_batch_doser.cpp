#include "auto_batch_doser.h"

#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#ifdef USE_CONTROLLER_REGISTRY
#include "esphome/core/controller_registry.h"
#endif

namespace esphome {
namespace auto_batch_doser {

static const char *const TAG = "auto_batch_doser";

static const char *const NEEDS_ST_LINK =
    "This doser needs firmware 6.0.0 flashed once with an ST-Link before it can update over Grove";
static const uint32_t FIRST_QUERY_MS = 5000;
static const uint32_t QUERY_EVERY_MS = 60000;
static const uint32_t RECOVERY_EVERY_MS = 300000;
static const uint32_t LISTENING_AFTER_MS = 300;  // new firmware is listening well before this
static const size_t MAX_LINE = 64;

void AutoBatchDoser::setup() {
  this->flasher_.set_writer([this](const uint8_t *data, size_t len) { this->write_array(data, len); });
  this->next_version_query_ = millis() + FIRST_QUERY_MS;
}

void AutoBatchDoser::dump_config() { ESP_LOGCONFIG(TAG, "Auto Batch Doser"); }

void AutoBatchDoser::loop() {
  uint8_t byte;
  while (this->available() && this->read_byte(&byte)) {
    if (byte == '\n') {
      std::string line;
      line.swap(this->line_);
      this->handle_line_(line);
    } else if (byte == '\r') {
      continue;
    } else if (byte < ' ' || byte > '~' || this->line_.size() >= MAX_LINE) {
      this->line_.clear();  // noise, not a line from the doser
    } else {
      this->line_ += static_cast<char>(byte);
    }
  }

  const uint32_t now = millis();
  this->flasher_.loop(now);
  this->report_update_(now);

  // The doser only announces its version when it powers up, which is usually before we're
  // listening, so keep asking until it answers (5.1.4 and older never do)
  if (!this->updating() && !this->in_bootloader_ && this->version_.empty() &&
      static_cast<int32_t>(now - this->next_version_query_) >= 0) {
    this->request_version();
    this->next_version_query_ = now + QUERY_EVERY_MS;
  }

  if (this->directions_due_ && static_cast<int32_t>(now - this->directions_at_) >= 0)
    this->send_directions_();
}

// The doser starts with every pump set to forward, so one set to reverse would run the wrong way
// after an update, or after anything else that restarts the doser but not us. The only sign of a
// restart is it saying its version, so it's told the directions again every time it does.
void AutoBatchDoser::send_directions_() {
  this->directions_due_ = false;
#ifdef USE_SWITCH
  for (auto *direction : this->directions_)
    direction->control(direction->state);
#endif
}

void AutoBatchDoser::request_version() { this->write_str("VERSION\n"); }

void AutoBatchDoser::handle_line_(const std::string &line) {
  if (line.empty())
    return;
  const uint32_t now = millis();
  if (this->flasher_.active())
    this->flasher_.on_line(line, now);

  if (line.rfind("FW:", 0) == 0) {
    this->in_bootloader_ = false;
    this->set_doser_(parse_firmware(line.substr(3)));
    if (!this->flasher_.active())
      this->send_directions_();
  } else if (line.rfind("Calibration for Motor", 0) == 0) {
#ifdef USE_TEXT_SENSOR
    if (this->calibration_status_sensor_ != nullptr)
      this->calibration_status_sensor_->publish_state(line);
#endif
  } else if (line.rfind("BL:", 0) == 0 && !this->flasher_.active()) {
    const DoserId bootloader = parse_bootloader(line.substr(3));
    if (!this->in_bootloader_)
      ESP_LOGW(TAG, "The doser is waiting in its bootloader (%s), with no working firmware", line.c_str());
    this->in_bootloader_ = true;
    if (bootloader.board != this->board_) {
      this->board_ = bootloader.board;
#ifdef USE_UPDATE
      if (this->update_ != nullptr)
        this->update_->refresh();
#endif
    }
#ifdef USE_UPDATE
    // Most likely an update was cut short. Put the bundled firmware back, at most every 5 minutes,
    // as long as it's for this doser's board.
    if (this->update_ != nullptr && bootloader.board != this->update_->firmware_board()) {
      if (!this->warned_board_)
        ESP_LOGE(TAG, "%s, so it can't put the doser's firmware back",
                 wrong_board_message(bootloader.board, this->update_->firmware_board()).c_str());
      this->warned_board_ = true;
    } else if (this->update_ != nullptr &&
               (!this->recovered_once_ || now - this->last_recovery_ >= RECOVERY_EVERY_MS)) {
      this->recovered_once_ = true;
      this->last_recovery_ = now;
      ESP_LOGW(TAG, "Reinstalling doser firmware %s", this->update_->firmware_version());
      this->start_update(this->update_->firmware_data(), this->update_->firmware_size(),
                         this->update_->firmware_crc(), this->update_->firmware_board(), false);
    }
#endif
  }
}

void AutoBatchDoser::set_doser_(const DoserId &id) {
  if (id.version == this->version_ && id.board == this->board_)
    return;
  const bool new_version = id.version != this->version_;
  this->version_ = id.version;
  this->board_ = id.board;
  ESP_LOGI(TAG, "Doser firmware %s%s%s", id.version.c_str(), id.board.empty() ? "" : " on ",
           id.board.empty() ? "" : describe_board(id.board).c_str());
#ifdef USE_TEXT_SENSOR
  if (new_version && this->firmware_version_sensor_ != nullptr)
    this->firmware_version_sensor_->publish_state(id.version);
#endif
#ifdef USE_UPDATE
  if (this->update_ != nullptr)
    this->update_->doser_changed();
#endif
}

bool AutoBatchDoser::start_update(const uint8_t *image, uint32_t size, uint32_t crc, const std::string &board,
                                  bool force) {
  if (this->flasher_.active() || image == nullptr)
    return false;
  ESP_LOGI(TAG, "Updating the doser firmware over Grove (%u bytes, %s)", static_cast<unsigned>(size),
           describe_board(board).c_str());
  this->flasher_.start(image, size, crc, board, !this->in_bootloader_, force, millis());
  this->reported_status_ = DoserFlasher::Status::RUNNING;
  this->reported_progress_ = -1;
  this->reported_message_.clear();
  this->high_freq_.start();
  return true;
}

void AutoBatchDoser::report_update_(uint32_t now) {
  const DoserFlasher::Status status = this->flasher_.status();
  if (status == DoserFlasher::Status::RUNNING) {
    const int progress = static_cast<int>(this->flasher_.progress());
    const std::string &message = this->flasher_.message();
    if (progress != this->reported_progress_ || message != this->reported_message_) {
      if (message != this->reported_message_)  // some of these ask for something, like pressing reset
        ESP_LOGI(TAG, "%s", message.c_str());
      this->reported_progress_ = progress;
      this->reported_message_ = message;
#ifdef USE_UPDATE
      if (this->update_ != nullptr)
        this->update_->installing(progress, message);
#endif
    }
    return;
  }
  if (status == this->reported_status_)
    return;
  this->reported_status_ = status;
  this->high_freq_.stop();
  const bool ok = status == DoserFlasher::Status::DONE;
  if (ok) {
    ESP_LOGI(TAG, "Doser firmware updated");
    // The doser restarted on the new firmware, so ask what it's running
    this->in_bootloader_ = false;
    this->version_.clear();
    this->next_version_query_ = now + 6000;
    // It won't say its version for 2 s, and a dose could start before then
    this->directions_due_ = true;
    this->directions_at_ = now + LISTENING_AFTER_MS;
  } else {
    ESP_LOGE(TAG, "Doser firmware update failed: %s", this->flasher_.message().c_str());
  }
#ifdef USE_UPDATE
  if (this->update_ != nullptr)
    this->update_->finished(ok, this->flasher_.message());
#endif
}

#ifdef USE_UPDATE
void DoserFirmwareUpdate::setup() {
  this->update_info_.title = std::string("Auto Batch Doser ") + this->board_ + " firmware";
  this->refresh();
}

void DoserFirmwareUpdate::dump_config() {
  ESP_LOGCONFIG(TAG, "Doser firmware update:\n  Bundled firmware: %s for %s (%u bytes)", this->version_,
                describe_board(this->board_).c_str(), static_cast<unsigned>(this->size_));
}

bool DoserFirmwareUpdate::wrong_board_() const {
  const std::string &board = this->parent_->doser_board();
  return !board.empty() && board != this->board_;
}

// Home Assistant decides for itself whether there's an update, by comparing the two versions it's
// sent, and it takes an empty one as out of date. So nothing is sent until the doser has said what
// it runs (5.1.4 only does that once, as it powers up), and firmware this doser can't take over
// Grove is never sent as the latest version. Otherwise it would offer an update that can't work.
void DoserFirmwareUpdate::refresh() {
  if (this->parent_->updating())
    return;
  const std::string &current = this->parent_->doser_version();
  this->update_info_.current_version = current;
  this->update_info_.has_progress = false;
  if (current.empty()) {
    this->state_ = update::UPDATE_STATE_UNKNOWN;
    this->publish_unknown_();
    return;
  }
  const bool wrong_board = this->wrong_board_();
  const bool needs_st_link = compare_versions(current, FIRST_GROVE_UPDATABLE) < 0;
  if (wrong_board || needs_st_link) {
    this->state_ = update::UPDATE_STATE_NO_UPDATE;
    this->update_info_.latest_version = current;
    this->update_info_.summary =
        wrong_board ? wrong_board_message(this->parent_->doser_board(), this->board_) : NEEDS_ST_LINK;
    this->publish_state();
    return;
  }
  this->update_info_.latest_version = this->version_;
  this->state_ = compare_versions(current, this->version_) < 0 ? update::UPDATE_STATE_AVAILABLE
                                                               : update::UPDATE_STATE_NO_UPDATE;
  this->update_info_.summary = this->error_;  // why the last update failed, if it did
  this->publish_state();
}

void DoserFirmwareUpdate::publish_unknown_() {
  if (!this->has_state())
    return;
  this->set_has_state(false);
  this->state_callback_.call();
#ifdef USE_CONTROLLER_REGISTRY
  ControllerRegistry::notify_update(this);
#endif
}

void DoserFirmwareUpdate::perform(bool force) {
  if (this->parent_->updating())
    return;
  if (this->wrong_board_()) {
    ESP_LOGW(TAG, "%s", wrong_board_message(this->parent_->doser_board(), this->board_).c_str());
    return;
  }
  const std::string &current = this->parent_->doser_version();
  // 5.1.x has no bootloader to take it, even when forced
  if (!current.empty() && compare_versions(current, FIRST_GROVE_UPDATABLE) < 0) {
    ESP_LOGW(TAG, "%s", NEEDS_ST_LINK);
    return;
  }
  if (!force && !current.empty() && compare_versions(current, this->version_) >= 0) {
    ESP_LOGI(TAG, "The doser already has firmware %s", current.c_str());
    return;
  }
  if (!this->parent_->start_update(this->data_, this->size_, this->crc_, this->board_, force))
    return;
  this->error_.clear();
  this->update_info_.latest_version = this->version_;
  this->installing(0, "");
}

void DoserFirmwareUpdate::check() { this->parent_->request_version(); }

void DoserFirmwareUpdate::installing(float progress, const std::string &message) {
  this->state_ = update::UPDATE_STATE_INSTALLING;
  this->update_info_.has_progress = true;
  this->update_info_.progress = progress;
  this->update_info_.summary = message;
  this->publish_state();
}

void DoserFirmwareUpdate::finished(bool ok, const std::string &message) {
  this->error_ = ok ? "" : message;
  this->refresh();
}
#endif

}  // namespace auto_batch_doser
}  // namespace esphome
