#include "fbot.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"
#include <cstdio>
#include <cstring>

namespace esphome {
namespace fbot {

static const char *const TAG = "fbot";

static const uint16_t FBOT_SERVICE_UUID = 0xFFFF;
static const uint16_t FBOT_WRITE_CHAR_UUID = 0xFF01;
static const uint16_t FBOT_NOTIFY_CHAR_UUID = 0xFF02;

static std::string format_hex_bytes(const uint8_t *data, uint16_t length) {
  std::string out;
  out.reserve(length * 3);
  char buf[4];
  for (uint16_t i = 0; i < length; i++) {
    snprintf(buf, sizeof(buf), i + 1 < length ? "%02X " : "%02X", data[i]);
    out += buf;
  }
  return out;
}

uint16_t FbotComponent::calc_modbus_crc(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int j = 0; j < 8; j++) {
      if (crc & 0x0001) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return (crc >> 8) | (crc << 8);
}

void FbotComponent::build_command(uint8_t cmd, uint16_t reg, uint16_t val, uint8_t *out_buf) {
  out_buf[0] = 0x11;
  out_buf[1] = cmd;
  out_buf[2] = (reg >> 8) & 0xFF;
  out_buf[3] = reg & 0xFF;
  out_buf[4] = (val >> 8) & 0xFF;
  out_buf[5] = val & 0xFF;
  uint16_t crc = calc_modbus_crc(out_buf, 6);
  out_buf[6] = (crc >> 8) & 0xFF;
  out_buf[7] = crc & 0xFF;
}

void FbotComponent::setup() {
  this->set_interval("poll", this->polling_interval_, [this]() { this->poll_device(); });
  this->set_interval("poll_settings", this->settings_polling_interval_, [this]() { this->poll_settings(); });
}

void FbotComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "Fbot Battery:");
  ESP_LOGCONFIG(TAG, "  Polling interval: %ums", this->polling_interval_);
  ESP_LOGCONFIG(TAG, "  Settings polling interval: %ums", this->settings_polling_interval_);
  ESP_LOGCONFIG(TAG, "  Poll timeout: %ums", this->poll_timeout_);
  ESP_LOGCONFIG(TAG, "  Max poll failures: %u", this->max_poll_failures_);
  LOG_SENSOR("  ", "Battery Percent", this->battery_percent_sensor_);
  LOG_SENSOR("  ", "Battery S1 Percent", this->battery_s1_percent_sensor_);
  LOG_SENSOR("  ", "Battery S2 Percent", this->battery_s2_percent_sensor_);
  LOG_SENSOR("  ", "AC Input Power", this->ac_input_watts_sensor_);
  LOG_SENSOR("  ", "DC Input Power", this->dc_input_watts_sensor_);
  LOG_SENSOR("  ", "Input Power", this->input_watts_sensor_);
  LOG_SENSOR("  ", "Output Power", this->output_watts_sensor_);
  LOG_SENSOR("  ", "AC In Voltage", this->ac_in_voltage_sensor_);
  LOG_SENSOR("  ", "Total Power", this->total_watts_sensor_);
  LOG_SENSOR("  ", "Remaining Time", this->remaining_time_sensor_);
  LOG_SENSOR("  ", "Charge Threshold", this->charge_threshold_sensor_);
  LOG_SENSOR("  ", "Discharge Threshold", this->discharge_threshold_sensor_);
  LOG_SENSOR("  ", "Charge Level", this->charge_level_sensor_);
  LOG_SENSOR("  ", "AC Out Voltage", this->ac_out_voltage_sensor_);
  LOG_SENSOR("  ", "AC Out Frequency", this->ac_out_frequency_sensor_);
  LOG_SENSOR("  ", "AC In Frequency", this->ac_in_frequency_sensor_);
  LOG_SENSOR("  ", "Time to Full", this->time_to_full_sensor_);
  LOG_SENSOR("  ", "USB-A1 Power", this->usb_a1_watts_sensor_);
  LOG_SENSOR("  ", "USB-A2 Power", this->usb_a2_watts_sensor_);
  LOG_SENSOR("  ", "USB-C1 Power", this->usb_c1_watts_sensor_);
  LOG_SENSOR("  ", "USB-C2 Power", this->usb_c2_watts_sensor_);
  LOG_SENSOR("  ", "USB-C3 Power", this->usb_c3_watts_sensor_);
  LOG_SENSOR("  ", "USB-C4 Power", this->usb_c4_watts_sensor_);
  LOG_BINARY_SENSOR("  ", "Connected", this->connected_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "Battery S1 Connected", this->battery_s1_connected_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "Battery S2 Connected", this->battery_s2_connected_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "USB Active", this->usb_active_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "DC Active", this->dc_active_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "AC Active", this->ac_active_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "Light Active", this->light_active_binary_sensor_);
}

void FbotComponent::loop() {
  if (!this->ready_ || !this->parent_->connected()) {
    return;
  }

  uint32_t now = millis();

  if (this->awaiting_response_ && (now - this->last_poll_sent_time_ > this->poll_timeout_)) {
    this->awaiting_response_ = false;
    this->consecutive_failures_++;
    ESP_LOGW(TAG, "Poll timeout (no response within %ums), failures: %u/%u",
             this->poll_timeout_, this->consecutive_failures_, this->max_poll_failures_);

    if (this->consecutive_failures_ >= this->max_poll_failures_) {
      ESP_LOGE(TAG, "Max poll failures reached (%u), forcing BLE disconnect", this->max_poll_failures_);
      this->consecutive_failures_ = 0;
      this->set_connected_state(false);
      this->parent_->disconnect();
      return;
    }
  }

  if (!this->write_queue_.empty() && (now - this->last_write_time_ >= WRITE_MIN_INTERVAL_MS)) {
    std::vector<uint8_t> cmd = std::move(this->write_queue_.front());
    this->write_queue_.erase(this->write_queue_.begin());

    auto status = esp_ble_gattc_write_char(
        this->parent_->get_gattc_if(),
        this->parent_->get_conn_id(),
        this->write_handle_,
        cmd.size(),
        cmd.data(),
        ESP_GATT_WRITE_TYPE_NO_RSP,
        ESP_GATT_AUTH_REQ_NONE);

    if (status != ESP_OK) {
      ESP_LOGW(TAG, "Failed to write characteristic, status=%d", status);
    } else {
      this->last_write_time_ = now;
      if (cmd.size() >= 2 && cmd[1] == 0x04) {
        this->last_poll_sent_time_ = now;
        this->awaiting_response_ = true;
      }
    }
  }
}

void FbotComponent::queue_command(const uint8_t *data, size_t len) {
  if (this->write_queue_.size() >= MAX_WRITE_QUEUE_SIZE) {
    ESP_LOGW(TAG, "Write queue full (%zu), dropping oldest command", this->write_queue_.size());
    this->write_queue_.erase(this->write_queue_.begin());
  }
  this->write_queue_.emplace_back(data, data + len);
}

void FbotComponent::set_connected_state(bool connected) {
  if (this->connected_binary_sensor_ != nullptr) {
    this->connected_binary_sensor_->publish_state(connected);
  }
  if (!connected) {
    this->reset_sensors_to_unknown();
  }
}

void FbotComponent::reset_sensors_to_unknown() {
  if (this->battery_percent_sensor_ != nullptr) this->battery_percent_sensor_->publish_state(NAN);
  if (this->battery_s1_percent_sensor_ != nullptr) this->battery_s1_percent_sensor_->publish_state(NAN);
  if (this->battery_s2_percent_sensor_ != nullptr) this->battery_s2_percent_sensor_->publish_state(NAN);
  if (this->ac_input_watts_sensor_ != nullptr) this->ac_input_watts_sensor_->publish_state(NAN);
  if (this->dc_input_watts_sensor_ != nullptr) this->dc_input_watts_sensor_->publish_state(NAN);
  if (this->input_watts_sensor_ != nullptr) this->input_watts_sensor_->publish_state(NAN);
  if (this->output_watts_sensor_ != nullptr) this->output_watts_sensor_->publish_state(NAN);
  if (this->ac_in_voltage_sensor_ != nullptr) this->ac_in_voltage_sensor_->publish_state(NAN);
  if (this->total_watts_sensor_ != nullptr) this->total_watts_sensor_->publish_state(NAN);
  if (this->remaining_time_sensor_ != nullptr) this->remaining_time_sensor_->publish_state(NAN);
  if (this->charge_threshold_sensor_ != nullptr) this->charge_threshold_sensor_->publish_state(NAN);
  if (this->discharge_threshold_sensor_ != nullptr) this->discharge_threshold_sensor_->publish_state(NAN);
  if (this->charge_level_sensor_ != nullptr) this->charge_level_sensor_->publish_state(NAN);
  if (this->ac_out_voltage_sensor_ != nullptr) this->ac_out_voltage_sensor_->publish_state(NAN);
  if (this->ac_out_frequency_sensor_ != nullptr) this->ac_out_frequency_sensor_->publish_state(NAN);
  if (this->ac_in_frequency_sensor_ != nullptr) this->ac_in_frequency_sensor_->publish_state(NAN);
  if (this->time_to_full_sensor_ != nullptr) this->time_to_full_sensor_->publish_state(NAN);
  if (this->usb_a1_watts_sensor_ != nullptr) this->usb_a1_watts_sensor_->publish_state(NAN);
  if (this->usb_a2_watts_sensor_ != nullptr) this->usb_a2_watts_sensor_->publish_state(NAN);
  if (this->usb_c1_watts_sensor_ != nullptr) this->usb_c1_watts_sensor_->publish_state(NAN);
  if (this->usb_c2_watts_sensor_ != nullptr) this->usb_c2_watts_sensor_->publish_state(NAN);
  if (this->usb_c3_watts_sensor_ != nullptr) this->usb_c3_watts_sensor_->publish_state(NAN);
  if (this->usb_c4_watts_sensor_ != nullptr) this->usb_c4_watts_sensor_->publish_state(NAN);
  if (this->battery_s1_connected_binary_sensor_ != nullptr) this->battery_s1_connected_binary_sensor_->publish_state(false);
  if (this->battery_s2_connected_binary_sensor_ != nullptr) this->battery_s2_connected_binary_sensor_->publish_state(false);
  if (this->usb_active_binary_sensor_ != nullptr) this->usb_active_binary_sensor_->publish_state(false);
  if (this->dc_active_binary_sensor_ != nullptr) this->dc_active_binary_sensor_->publish_state(false);
  if (this->ac_active_binary_sensor_ != nullptr) this->ac_active_binary_sensor_->publish_state(false);
  if (this->light_active_binary_sensor_ != nullptr) this->light_active_binary_sensor_->publish_state(false);
}

void FbotComponent::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                        esp_ble_gattc_cb_param_t *param) {
  switch (event) {
    case ESP_GATTC_OPEN_EVT: {
      if (param->open.status == ESP_GATT_OK) {
        ESP_LOGI(TAG, "Connected to Fbot device");
        this->consecutive_failures_ = 0;
        this->awaiting_response_ = false;
        this->write_queue_.clear();
      } else {
        ESP_LOGW(TAG, "Failed to connect, status=%d", param->open.status);
        this->set_connected_state(false);
      }
      break;
    }

    case ESP_GATTC_DISCONNECT_EVT: {
      ESP_LOGW(TAG, "Disconnected from Fbot device (reason=%d)", param->disconnect.reason);
      this->ready_ = false;
      this->awaiting_response_ = false;
      this->write_queue_.clear();
      this->set_connected_state(false);
      break;
    }

    case ESP_GATTC_SEARCH_CMPL_EVT: {
      auto *write_chr = this->parent_->get_characteristic(FBOT_SERVICE_UUID, FBOT_WRITE_CHAR_UUID);
      if (write_chr == nullptr) {
        ESP_LOGE(TAG, "Write characteristic 0xFF01 not found!");
        break;
      }
      this->write_handle_ = write_chr->handle;

      auto *notify_chr = this->parent_->get_characteristic(FBOT_SERVICE_UUID, FBOT_NOTIFY_CHAR_UUID);
      if (notify_chr == nullptr) {
        ESP_LOGE(TAG, "Notify characteristic 0xFF02 not found!");
        break;
      }
      this->notify_handle_ = notify_chr->handle;

      auto status = esp_ble_gattc_register_for_notify(
          this->parent_->get_gattc_if(),
          this->parent_->get_remote_bda(),
          notify_chr->handle);
      if (status != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register for notify, status=%d", status);
      } else {
        ESP_LOGI(TAG, "Registered for notifications on 0xFF02");
        this->ready_ = true;
        this->consecutive_failures_ = 0;
        this->set_connected_state(true);
        this->poll_device();
        this->poll_settings();
      }
      break;
    }

    case ESP_GATTC_NOTIFY_EVT: {
      if (param->notify.handle != this->notify_handle_) {
        break;
      }
      this->parse_notification(param->notify.value, param->notify.value_len);
      break;
    }

    default:
      break;
  }
}

void FbotComponent::poll_device() {
  if (!this->ready_ || !this->parent_->connected()) {
    return;
  }

  for (const auto &cmd : this->write_queue_) {
    if (cmd.size() >= 2 && cmd[1] == 0x04) {
      ESP_LOGD(TAG, "Poll 0x04 already queued, skipping duplicate");
      return;
    }
  }

  uint8_t cmd[8];
  build_command(0x04, 0x0000, 0x0050, cmd);
  this->queue_command(cmd, 8);
}

void FbotComponent::poll_settings() {
  if (!this->ready_ || !this->parent_->connected()) {
    return;
  }

  for (const auto &cmd : this->write_queue_) {
    if (cmd.size() >= 2 && cmd[1] == 0x03) {
      ESP_LOGD(TAG, "Poll 0x03 already queued, skipping duplicate");
      return;
    }
  }

  uint8_t cmd[8];
  build_command(0x03, 0x0000, 0x0050, cmd);
  this->queue_command(cmd, 8);
  ESP_LOGD(TAG, "Sent settings request");
}

void FbotComponent::send_command(uint16_t reg, uint16_t value) {
  if (!this->ready_ || !this->parent_->connected()) {
    ESP_LOGW(TAG, "Cannot send command, device not connected");
    return;
  }

  uint8_t cmd[8];
  build_command(0x06, reg, value, cmd);
  this->queue_command(cmd, 8);
  ESP_LOGD(TAG, "Queued command reg=0x%04X val=0x%04X (%u)", reg, value, value);

  this->set_timeout("post_cmd_poll", 300, [this]() {
    this->poll_device();
    this->poll_settings();
  });
}

void FbotComponent::set_usb_output(bool enable) {
  this->send_command(0x0018, enable ? 1 : 0);
}

void FbotComponent::set_dc_output(bool enable) {
  this->send_command(0x0019, enable ? 1 : 0);
}

void FbotComponent::set_ac_output(bool enable) {
  this->send_command(0x001A, enable ? 1 : 0);
}

void FbotComponent::set_light_mode(uint8_t mode) {
  this->send_command(0x001B, mode);
}

void FbotComponent::set_ac_silent(bool enable) {
  this->send_command(0x0039, enable ? 1 : 0);
}

void FbotComponent::set_key_sound(bool enable) {
  this->send_command(0x0038, enable ? 1 : 0);
}

void FbotComponent::set_charge_threshold(float percent) {
  uint16_t val = static_cast<uint16_t>(percent * 10);
  this->send_command(0x0042, val);
}

void FbotComponent::set_discharge_threshold(float percent) {
  uint16_t val = static_cast<uint16_t>(percent * 10);
  this->send_command(0x0043, val);
}

void FbotComponent::set_ac_charge_limit(uint8_t level) {
  this->send_command(0x001D, level);
}

void FbotComponent::parse_notification(const uint8_t *data, uint16_t length) {
  if (length < 5) {
    ESP_LOGW(TAG, "Notification too short: %d bytes", length);
    return;
  }

  if (data[0] != 0x11) {
    ESP_LOGW(TAG, "Unexpected header: 0x%02X", data[0]);
    return;
  }

  uint16_t received_crc = (static_cast<uint16_t>(data[length - 2]) << 8) | data[length - 1];
  uint16_t computed_crc = calc_modbus_crc(data, length - 2);
  if (received_crc != computed_crc) {
    ESP_LOGW(TAG, "CRC mismatch on cmd 0x%02X: recv=0x%04X calc=0x%04X", data[1], received_crc, computed_crc);
    return;
  }

  uint8_t cmd = data[1];

  if (cmd == 0x06) {
    ESP_LOGD(TAG, "Write command ACK received");
    return;
  }

  if (cmd == 0x03) {
    this->parse_settings_notification(data, length);
    return;
  }

  if (cmd != 0x04) {
    ESP_LOGD(TAG, "Unhandled command response: 0x%02X (len=%d)", cmd, length);
    return;
  }

  this->awaiting_response_ = false;
  this->consecutive_failures_ = 0;

  if (length < 85) {
    ESP_LOGW(TAG, "Status notification too short: %d bytes", length);
    return;
  }

  uint8_t byte_count = data[2];
  int num_regs = byte_count / 2;
  if (length < 3 + byte_count + 2 || num_regs > 80) {
    ESP_LOGW(TAG, "Invalid byte_count=%u for len=%u", byte_count, length);
    return;
  }

  uint16_t reg[80] = {0};
  for (int i = 0; i < num_regs; i++) {
    int offset = 3 + i * 2;
    reg[i] = (static_cast<uint16_t>(data[offset]) << 8) | data[offset + 1];
  }

  // Полный RAW-дамп и ненулевые регистры 0x04 при уровне лога DEBUG
  ESP_LOGD(TAG, "RX 0x04 (%d regs) RAW: %s", num_regs, format_hex_bytes(data, length).c_str());
  std::string regs_dump;
  char rbuf[24];
  for (int i = 0; i < num_regs; i++) {
    if (reg[i] != 0) {
      snprintf(rbuf, sizeof(rbuf), "r[%d]=%u ", i, reg[i]);
      regs_dump += rbuf;
    }
  }
  ESP_LOGD(TAG, "0x04 NON-ZERO: %s", regs_dump.c_str());

  // --- Мощности ---
  if (this->ac_input_watts_sensor_ != nullptr) {
    this->ac_input_watts_sensor_->publish_state(reg[3]);
  }
  if (this->dc_input_watts_sensor_ != nullptr) {
    this->dc_input_watts_sensor_->publish_state(reg[4]);
  }
  if (this->input_watts_sensor_ != nullptr) {
    this->input_watts_sensor_->publish_state(reg[6]);
  }

  if (this->charge_level_sensor_ != nullptr && num_regs > 13) {
    float charge_watts = 0.0f;
    switch (reg[13]) {
      case 0: charge_watts = 600.0f; break;
      case 1: charge_watts = 800.0f; break;
      case 2: charge_watts = 1000.0f; break;
      case 3: charge_watts = 1200.0f; break;
      case 4: charge_watts = 1500.0f; break;
      default: charge_watts = static_cast<float>(reg[13]); break;
    }
    this->charge_level_sensor_->publish_state(charge_watts);
  }

  if (this->ac_out_voltage_sensor_ != nullptr && num_regs > 18) {
    this->ac_out_voltage_sensor_->publish_state(reg[18] / 10.0f);
  }
  if (this->ac_out_frequency_sensor_ != nullptr && num_regs > 19) {
    this->ac_out_frequency_sensor_->publish_state(reg[19] / 10.0f);
  }
  if (this->total_watts_sensor_ != nullptr && num_regs > 20) {
    this->total_watts_sensor_->publish_state(reg[20]);
  }
  if (this->ac_in_voltage_sensor_ != nullptr && num_regs > 21) {
    this->ac_in_voltage_sensor_->publish_state(reg[21] / 10.0f);
  }
  if (this->ac_in_frequency_sensor_ != nullptr && num_regs > 22) {
    this->ac_in_frequency_sensor_->publish_state(reg[22] / 100.0f);
  }

  // --- Индивидуальные USB-порты (десятые доли Ватта) ---
  if (this->usb_a1_watts_sensor_ != nullptr && num_regs > 24) {
    this->usb_a1_watts_sensor_->publish_state(reg[24] / 10.0f);
  }
  if (this->usb_a2_watts_sensor_ != nullptr && num_regs > 25) {
    this->usb_a2_watts_sensor_->publish_state(reg[25] / 10.0f);
  }
  if (this->usb_c1_watts_sensor_ != nullptr && num_regs > 26) {
    this->usb_c1_watts_sensor_->publish_state(reg[26] / 10.0f);
  }
  if (this->usb_c2_watts_sensor_ != nullptr && num_regs > 27) {
    this->usb_c2_watts_sensor_->publish_state(reg[27] / 10.0f);
  }
  if (this->usb_c3_watts_sensor_ != nullptr && num_regs > 28) {
    this->usb_c3_watts_sensor_->publish_state(reg[28] / 10.0f);
  }
  if (this->usb_c4_watts_sensor_ != nullptr && num_regs > 29) {
    this->usb_c4_watts_sensor_->publish_state(reg[29] / 10.0f);
  }

  if (this->output_watts_sensor_ != nullptr && num_regs > 39) {
    this->output_watts_sensor_->publish_state(reg[39]);
  }

  uint16_t state_bits = (num_regs > 41) ? reg[41] : 0;
  bool usb_active = (state_bits & (1 << 9)) != 0;
  bool dc_active = (state_bits & (1 << 10)) != 0;
  bool ac_active = (state_bits & (1 << 11)) != 0;
  bool light_active = (state_bits & (1 << 12)) != 0;

  if (this->usb_active_binary_sensor_ != nullptr) {
    this->usb_active_binary_sensor_->publish_state(usb_active);
  }
  if (this->dc_active_binary_sensor_ != nullptr) {
    this->dc_active_binary_sensor_->publish_state(dc_active);
  }
  if (this->ac_active_binary_sensor_ != nullptr) {
    this->ac_active_binary_sensor_->publish_state(ac_active);
  }
  if (this->light_active_binary_sensor_ != nullptr) {
    this->light_active_binary_sensor_->publish_state(light_active);
  }

  float battery_pct = (num_regs > 56) ? (reg[56] / 10.0f) : 0.0f;
  if (this->battery_percent_sensor_ != nullptr && num_regs > 56) {
    this->battery_percent_sensor_->publish_state(battery_pct);
  }

  bool s1_connected = (num_regs > 52) && (reg[52] != 0) && (reg[52] != 0xFFFF);
  bool s2_connected = (num_regs > 53) && (reg[53] != 0) && (reg[53] != 0xFFFF);
  float s1_pct = (num_regs > 54) ? (reg[54] / 10.0f) : 0.0f;
  float s2_pct = (num_regs > 55) ? (reg[55] / 10.0f) : 0.0f;

  if (this->battery_s1_connected_binary_sensor_ != nullptr) {
    this->battery_s1_connected_binary_sensor_->publish_state(s1_connected);
  }
  if (this->battery_s2_connected_binary_sensor_ != nullptr) {
    this->battery_s2_connected_binary_sensor_->publish_state(s2_connected);
  }
  if (this->battery_s1_percent_sensor_ != nullptr) {
    this->battery_s1_percent_sensor_->publish_state(s1_connected ? s1_pct : NAN);
  }
  if (this->battery_s2_percent_sensor_ != nullptr) {
    this->battery_s2_percent_sensor_->publish_state(s2_connected ? s2_pct : NAN);
  }

  if (this->remaining_time_sensor_ != nullptr && num_regs > 59) {
    this->remaining_time_sensor_->publish_state(reg[59]);
  }
  if (this->time_to_full_sensor_ != nullptr && num_regs > 58) {
    this->time_to_full_sensor_->publish_state(reg[58]);
  }

  ESP_LOGD(TAG, "Battery: %.1f%% S1:%.1f%%(con:%d) S2:%.1f%%(con:%d), Input: %uW, Output: %uW, AC In: %.1fV, USB: %d, DC: %d, AC: %d",
           battery_pct, s1_connected ? s1_pct : NAN, s1_connected, s2_connected ? s2_pct : NAN, s2_connected,
           reg[6], num_regs > 39 ? reg[39] : 0, num_regs > 21 ? (reg[21] / 10.0f) : 0.0f,
           usb_active, dc_active, ac_active);
}

void FbotComponent::parse_settings_notification(const uint8_t *data, uint16_t length) {
  if (length < 5) {
    ESP_LOGW(TAG, "Settings notification too short: %d bytes", length);
    return;
  }

  uint8_t byte_count = data[2];
  int num_regs = byte_count / 2;
  if (length < 3 + byte_count + 2 || num_regs > 80) {
    ESP_LOGW(TAG, "Invalid settings byte_count=%u for len=%u", byte_count, length);
    return;
  }

  uint16_t reg[80] = {0};
  for (int i = 0; i < num_regs; i++) {
    int offset = 3 + i * 2;
    reg[i] = (static_cast<uint16_t>(data[offset]) << 8) | data[offset + 1];
  }

  // Полный RAW-дамп и ненулевые регистры 0x03 при уровне лога DEBUG
  ESP_LOGD(TAG, "RX 0x03 (%d regs) RAW: %s", num_regs, format_hex_bytes(data, length).c_str());
  std::string regs_dump;
  char rbuf[24];
  for (int i = 0; i < num_regs; i++) {
    if (reg[i] != 0) {
      snprintf(rbuf, sizeof(rbuf), "r[%d]=%u ", i, reg[i]);
      regs_dump += rbuf;
    }
  }
  ESP_LOGD(TAG, "0x03 NON-ZERO: %s", regs_dump.c_str());

  if (num_regs > 27 && this->light_mode_select_ != nullptr) {
    uint16_t lm = reg[27];
    const char *mode_str = "Off";
    if (lm == 1) mode_str = "Low";
    else if (lm == 2) mode_str = "High";
    else if (lm == 3) mode_str = "SOS";
    else if (lm == 4) mode_str = "Flash";
    this->light_mode_select_->publish_state(mode_str);
  }

  if (num_regs > 29 && this->ac_charge_limit_select_ != nullptr) {
    uint16_t lvl = reg[29];
    const char *lvl_str = "600W";
    if (lvl == 1) lvl_str = "800W";
    else if (lvl == 2) lvl_str = "1000W";
    else if (lvl == 3) lvl_str = "1200W";
    else if (lvl == 4) lvl_str = "1500W";
    this->ac_charge_limit_select_->publish_state(lvl_str);
  }

  if (num_regs > 56) {
    this->key_sound_state_ = (reg[56] != 0);
  }
  if (num_regs > 57) {
    this->ac_silent_state_ = (reg[57] != 0);
  }

  if (num_regs > 66) {
    float charge_max = reg[66] / 10.0f;
    if (this->charge_threshold_sensor_ != nullptr) {
      this->charge_threshold_sensor_->publish_state(charge_max);
    }
    if (this->charge_threshold_number_ != nullptr) {
      this->charge_threshold_number_->publish_state(charge_max);
    }
  }

  if (num_regs > 67) {
    float discharge_min = reg[67] / 10.0f;
    if (this->discharge_threshold_sensor_ != nullptr) {
      this->discharge_threshold_sensor_->publish_state(discharge_min);
    }
    if (this->discharge_threshold_number_ != nullptr) {
      this->discharge_threshold_number_->publish_state(discharge_min);
    }
  }

  ESP_LOGD(TAG, "Settings: Discharge threshold: %.1f%%, Charge threshold: %.1f%%, AC Silent: %d, Key Sound: %d",
           num_regs > 67 ? reg[67] / 10.0f : 0.0f,
           num_regs > 66 ? reg[66] / 10.0f : 0.0f,
           this->ac_silent_state_, this->key_sound_state_);
}

}  // namespace fbot
}  // namespace esphome
