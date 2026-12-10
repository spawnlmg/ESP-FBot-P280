#pragma once

#include "esphome/core/component.h"
#include "esphome/components/ble_client/ble_client.h"
#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/number/number.h"
#include "esphome/components/select/select.h"
#include <vector>
#include <cstdint>

namespace esphome {
namespace fbot {

class FbotComponent : public Component, public ble_client::BLEClientNode {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_BLUETOOTH; }

  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;

  void set_polling_interval(uint32_t interval) { this->polling_interval_ = interval; }
  void set_settings_polling_interval(uint32_t interval) { this->settings_polling_interval_ = interval; }
  void set_poll_timeout(uint32_t timeout) { this->poll_timeout_ = timeout; }
  void set_max_poll_failures(uint8_t failures) { this->max_poll_failures_ = failures; }

  // Sensors
  void set_battery_percent_sensor(sensor::Sensor *s) { this->battery_percent_sensor_ = s; }
  void set_battery_s1_percent_sensor(sensor::Sensor *s) { this->battery_s1_percent_sensor_ = s; }
  void set_battery_s2_percent_sensor(sensor::Sensor *s) { this->battery_s2_percent_sensor_ = s; }
  void set_ac_input_watts_sensor(sensor::Sensor *s) { this->ac_input_watts_sensor_ = s; }
  void set_dc_input_watts_sensor(sensor::Sensor *s) { this->dc_input_watts_sensor_ = s; }
  void set_input_watts_sensor(sensor::Sensor *s) { this->input_watts_sensor_ = s; }
  void set_output_watts_sensor(sensor::Sensor *s) { this->output_watts_sensor_ = s; }
  void set_ac_in_voltage_sensor(sensor::Sensor *s) { this->ac_in_voltage_sensor_ = s; }
  void set_total_watts_sensor(sensor::Sensor *s) { this->total_watts_sensor_ = s; }
  void set_remaining_time_sensor(sensor::Sensor *s) { this->remaining_time_sensor_ = s; }
  void set_charge_threshold_sensor(sensor::Sensor *s) { this->charge_threshold_sensor_ = s; }
  void set_discharge_threshold_sensor(sensor::Sensor *s) { this->discharge_threshold_sensor_ = s; }
  void set_charge_level_sensor(sensor::Sensor *s) { this->charge_level_sensor_ = s; }
  void set_ac_out_voltage_sensor(sensor::Sensor *s) { this->ac_out_voltage_sensor_ = s; }
  void set_ac_out_frequency_sensor(sensor::Sensor *s) { this->ac_out_frequency_sensor_ = s; }
  void set_ac_in_frequency_sensor(sensor::Sensor *s) { this->ac_in_frequency_sensor_ = s; }
  void set_time_to_full_sensor(sensor::Sensor *s) { this->time_to_full_sensor_ = s; }
  void set_usb_a1_watts_sensor(sensor::Sensor *s) { this->usb_a1_watts_sensor_ = s; }
  void set_usb_a2_watts_sensor(sensor::Sensor *s) { this->usb_a2_watts_sensor_ = s; }
  void set_usb_c1_watts_sensor(sensor::Sensor *s) { this->usb_c1_watts_sensor_ = s; }
  void set_usb_c2_watts_sensor(sensor::Sensor *s) { this->usb_c2_watts_sensor_ = s; }
  void set_usb_c3_watts_sensor(sensor::Sensor *s) { this->usb_c3_watts_sensor_ = s; }
  void set_usb_c4_watts_sensor(sensor::Sensor *s) { this->usb_c4_watts_sensor_ = s; }

  // Binary sensors
  void set_connected_binary_sensor(binary_sensor::BinarySensor *s) { this->connected_binary_sensor_ = s; }
  void set_battery_s1_connected_binary_sensor(binary_sensor::BinarySensor *s) {
    this->battery_s1_connected_binary_sensor_ = s;
  }
  void set_battery_s2_connected_binary_sensor(binary_sensor::BinarySensor *s) {
    this->battery_s2_connected_binary_sensor_ = s;
  }
  void set_usb_active_binary_sensor(binary_sensor::BinarySensor *s) { this->usb_active_binary_sensor_ = s; }
  void set_dc_active_binary_sensor(binary_sensor::BinarySensor *s) { this->dc_active_binary_sensor_ = s; }
  void set_ac_active_binary_sensor(binary_sensor::BinarySensor *s) { this->ac_active_binary_sensor_ = s; }
  void set_light_active_binary_sensor(binary_sensor::BinarySensor *s) { this->light_active_binary_sensor_ = s; }

  // Controls (Numbers & Selects)
  void set_charge_threshold_number(number::Number *n) { this->charge_threshold_number_ = n; }
  void set_discharge_threshold_number(number::Number *n) { this->discharge_threshold_number_ = n; }
  void set_light_mode_select(select::Select *s) { this->light_mode_select_ = s; }
  void set_ac_charge_limit_select(select::Select *s) { this->ac_charge_limit_select_ = s; }

  // Commands
  void set_usb_output(bool enable);
  void set_dc_output(bool enable);
  void set_ac_output(bool enable);
  void set_light_mode(uint8_t mode);
  void set_ac_silent(bool enable);
  void set_key_sound(bool enable);
  void set_charge_threshold(float percent);
  void set_discharge_threshold(float percent);
  void set_ac_charge_limit(uint8_t level);

  bool get_ac_silent_state() const { return this->ac_silent_state_; }
  bool get_key_sound_state() const { return this->key_sound_state_; }

  void poll_device();
  void poll_settings();

 protected:
  static constexpr uint32_t WRITE_MIN_INTERVAL_MS = 150;
  static constexpr size_t MAX_WRITE_QUEUE_SIZE = 16;

  uint16_t calc_modbus_crc(const uint8_t *data, size_t len);
  void build_command(uint8_t cmd, uint16_t reg, uint16_t val, uint8_t *out_buf);
  void queue_command(const uint8_t *data, size_t len);
  void send_command(uint16_t reg, uint16_t value);
  void parse_notification(const uint8_t *data, uint16_t length);
  void parse_settings_notification(const uint8_t *data, uint16_t length);
  void set_connected_state(bool connected);
  void reset_sensors_to_unknown();

  uint32_t polling_interval_{5000};
  uint32_t settings_polling_interval_{30000};
  uint32_t poll_timeout_{15000};
  uint8_t max_poll_failures_{5};

  uint16_t write_handle_{0};
  uint16_t notify_handle_{0};
  bool ready_{false};
  bool awaiting_response_{false};
  uint8_t consecutive_failures_{0};
  uint32_t last_poll_sent_time_{0};
  uint32_t last_write_time_{0};
  std::vector<std::vector<uint8_t>> write_queue_;

  bool ac_silent_state_{false};
  bool key_sound_state_{false};

  sensor::Sensor *battery_percent_sensor_{nullptr};
  sensor::Sensor *battery_s1_percent_sensor_{nullptr};
  sensor::Sensor *battery_s2_percent_sensor_{nullptr};
  sensor::Sensor *ac_input_watts_sensor_{nullptr};
  sensor::Sensor *dc_input_watts_sensor_{nullptr};
  sensor::Sensor *input_watts_sensor_{nullptr};
  sensor::Sensor *output_watts_sensor_{nullptr};
  sensor::Sensor *ac_in_voltage_sensor_{nullptr};
  sensor::Sensor *total_watts_sensor_{nullptr};
  sensor::Sensor *remaining_time_sensor_{nullptr};
  sensor::Sensor *charge_threshold_sensor_{nullptr};
  sensor::Sensor *discharge_threshold_sensor_{nullptr};
  sensor::Sensor *charge_level_sensor_{nullptr};
  sensor::Sensor *ac_out_voltage_sensor_{nullptr};
  sensor::Sensor *ac_out_frequency_sensor_{nullptr};
  sensor::Sensor *ac_in_frequency_sensor_{nullptr};
  sensor::Sensor *time_to_full_sensor_{nullptr};
  sensor::Sensor *usb_a1_watts_sensor_{nullptr};
  sensor::Sensor *usb_a2_watts_sensor_{nullptr};
  sensor::Sensor *usb_c1_watts_sensor_{nullptr};
  sensor::Sensor *usb_c2_watts_sensor_{nullptr};
  sensor::Sensor *usb_c3_watts_sensor_{nullptr};
  sensor::Sensor *usb_c4_watts_sensor_{nullptr};

  binary_sensor::BinarySensor *connected_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *battery_s1_connected_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *battery_s2_connected_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *usb_active_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *dc_active_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *ac_active_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *light_active_binary_sensor_{nullptr};

  number::Number *charge_threshold_number_{nullptr};
  number::Number *discharge_threshold_number_{nullptr};
  select::Select *light_mode_select_{nullptr};
  select::Select *ac_charge_limit_select_{nullptr};
};

}  // namespace fbot
}  // namespace esphome
