#pragma once

#include <string>
#include <vector>

#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_UPDATE
#include "esphome/components/update/update_entity.h"
#endif

#include "doser_flasher.h"

namespace esphome {
namespace auto_batch_doser {

class DoserFirmwareUpdate;

/// Talks to the Auto Batch Doser's STM32 over the Grove UART: reads its replies
/// (firmware version, calibration done), asks for its version, and updates its firmware.
/// The pump switches and buttons in the yaml still write their own commands to the UART.
class AutoBatchDoser : public Component, public uart::UARTDevice {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

#ifdef USE_TEXT_SENSOR
  void set_firmware_version_text_sensor(text_sensor::TextSensor *sensor) { this->firmware_version_sensor_ = sensor; }
  void set_calibration_status_text_sensor(text_sensor::TextSensor *sensor) {
    this->calibration_status_sensor_ = sensor;
  }
#endif
#ifdef USE_SWITCH
  /// A pump's direction switch, to send again whenever the doser restarts
  void add_direction(switch_::Switch *direction) { this->directions_.push_back(direction); }
#endif
  void set_update(DoserFirmwareUpdate *update) { this->update_ = update; }

  /// The doser firmware version, empty until it has told us
  const std::string &doser_version() const { return this->version_; }
  /// The doser's board ("hw1.0" or "hw2.1"), empty until it has told us (5.1.x never does)
  const std::string &doser_board() const { return this->board_; }
  void request_version();
  /// board: the board the image is built for.
  /// force: reflash even if it's the same version, and call for the bootloader if the firmware won't answer
  bool start_update(const uint8_t *image, uint32_t size, uint32_t crc, const std::string &board, bool force);
  bool updating() const { return this->flasher_.active(); }

 protected:
  void handle_line_(const std::string &line);
  void set_doser_(const DoserId &id);
  void report_update_(uint32_t now);
  void send_directions_();

  std::string line_;
  std::string version_;
  std::string board_;
  uint32_t next_version_query_{0};
  uint32_t last_recovery_{0};
  uint32_t directions_at_{0};
  bool directions_due_{false};
  bool in_bootloader_{false};
  bool recovered_once_{false};
  bool warned_board_{false};
  DoserFlasher flasher_;
  DoserFlasher::Status reported_status_{DoserFlasher::Status::IDLE};
  int reported_progress_{-1};
  std::string reported_message_;
  HighFrequencyLoopRequester high_freq_;
  DoserFirmwareUpdate *update_{nullptr};
#ifdef USE_SWITCH
  std::vector<switch_::Switch *> directions_;
#endif
#ifdef USE_TEXT_SENSOR
  text_sensor::TextSensor *firmware_version_sensor_{nullptr};
  text_sensor::TextSensor *calibration_status_sensor_{nullptr};
#endif
};

#ifdef USE_UPDATE
/// The doser firmware bundled into this ESPHome build, offered as an update in Home Assistant
class DoserFirmwareUpdate : public update::UpdateEntity, public Component, public Parented<AutoBatchDoser> {
 public:
  void setup() override;
  void dump_config() override;
  void perform(bool force) override;
  void check() override;

  void set_firmware(const uint8_t *data, uint32_t size, uint32_t crc, const char *version, const char *board) {
    this->data_ = data;
    this->size_ = size;
    this->crc_ = crc;
    this->version_ = version;
    this->board_ = board;
  }
  const uint8_t *firmware_data() const { return this->data_; }
  uint32_t firmware_size() const { return this->size_; }
  uint32_t firmware_crc() const { return this->crc_; }
  const char *firmware_version() const { return this->version_; }
  /// The board the bundled firmware is built for
  const char *firmware_board() const { return this->board_; }

  // From the doser hub
  void refresh();
  /// The doser has said it's running something else, so why the last update failed is old news
  void doser_changed() {
    this->error_.clear();
    this->refresh();
  }
  void installing(float progress, const std::string &message);
  void finished(bool ok, const std::string &message);

 protected:
  /// The doser has told us its board, and it isn't the one this firmware is for
  bool wrong_board_() const;
  /// Home Assistant shows "unknown" rather than an update
  void publish_unknown_();

  const uint8_t *data_{nullptr};
  uint32_t size_{0};
  uint32_t crc_{0};
  const char *version_{""};
  const char *board_{""};
  std::string error_;  // why the last update failed
};
#endif

}  // namespace auto_batch_doser
}  // namespace esphome
