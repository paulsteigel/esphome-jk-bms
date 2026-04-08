#include "jk_modbus.h"
#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"

namespace esphome {
namespace jk_modbus {

static const char *const TAG = "jk_modbus";

static const uint8_t FUNCTION_WRITE_REGISTER = 0x02;
static const uint8_t FUNCTION_READ_REGISTER = 0x03;
static const uint8_t FUNCTION_PASSWORD = 0x05;
static const uint8_t FUNCTION_READ_ALL_REGISTERS = 0x06;

static const uint8_t ADDRESS_READ_ALL = 0x00;
static const uint8_t FRAME_SOURCE_GPS = 0x02;

// Giới hạn tối đa để tránh buffer tràn khi IDF nạp nhanh hơn
static const size_t MAX_BUFFER_SIZE = 512;

void JkModbus::setup() {
  if (this->flow_control_pin_ != nullptr) {
    this->flow_control_pin_->setup();
  }
}

void JkModbus::loop() {
  const uint32_t now = millis();
  if (now - this->last_jk_modbus_byte_ > this->rx_timeout_) {
    if (!this->rx_buffer_.empty()) {
      ESP_LOGVV(TAG, "Buffer cleared due to timeout: %s",
                format_hex_pretty(&this->rx_buffer_.front(), this->rx_buffer_.size()).c_str());
      this->rx_buffer_.clear();
    }
    this->last_jk_modbus_byte_ = now;
  }

  while (this->available()) {
    uint8_t byte;
    this->read_byte(&byte);

    // Phòng tránh buffer overflow trong môi trường IDF
    if (this->rx_buffer_.size() >= MAX_BUFFER_SIZE) {
      ESP_LOGW(TAG, "Buffer overflow, clearing (%d bytes)", this->rx_buffer_.size());
      this->rx_buffer_.clear();
    }

    if (this->parse_jk_modbus_byte_(byte)) {
      this->last_jk_modbus_byte_ = now;
    } else {
      if (!this->rx_buffer_.empty()) {
        ESP_LOGVV(TAG, "Buffer cleared due to reset: %s",
                  format_hex_pretty(&this->rx_buffer_.front(), this->rx_buffer_.size()).c_str());
      }
      this->rx_buffer_.clear();
    }
  }
}

uint16_t chksum(const uint8_t data[], const uint16_t len) {
  uint16_t checksum = 0;
  for (uint16_t i = 0; i < len; i++) {
    checksum = checksum + data[i];
  }
  return checksum;
}

bool JkModbus::parse_jk_modbus_byte_(uint8_t byte) {
  size_t at = this->rx_buffer_.size();
  this->rx_buffer_.push_back(byte);
  const uint8_t *raw = &this->rx_buffer_[0];

  // Byte 0: Start sequence (0x4E)
  if (at == 0) {
    return raw[0] == 0x4E;
  }

  // Byte 1: Start sequence (0x57)
  if (at == 1) {
    if (raw[0] != 0x4E || raw[1] != 0x57) {
      ESP_LOGW(TAG, "Invalid header: 0x%02X 0x%02X", raw[0], raw[1]);
      return false;
    }
    return true;
  }

  // Byte 2: Size high byte
  if (at == 2)
    return true;

  // Byte 3: Size low byte
  if (at == 3)
    return true;

  uint16_t data_len = (uint16_t(raw[2]) << 8) | uint16_t(raw[3]);

  // Kiểm tra data_len hợp lệ để tránh treo trong IDF
  if (data_len < 11 || data_len > MAX_BUFFER_SIZE) {
    ESP_LOGW(TAG, "Invalid data_len: %d, clearing buffer", data_len);
    return false;
  }

  if (at <= data_len)
    return true;

  uint8_t function = raw[8];

  uint16_t computed_crc = chksum(raw, data_len);
  uint16_t remote_crc = (uint16_t(raw[data_len]) << 8) | uint16_t(raw[data_len + 1]);
  if (computed_crc != remote_crc) {
    ESP_LOGW(TAG, "CRC check failed! 0x%04X != 0x%04X", computed_crc, remote_crc);
    return false;
  }

  std::vector<uint8_t> data(this->rx_buffer_.begin() + 11, this->rx_buffer_.begin() + data_len - 3);

  bool found = false;
  for (auto *device : this->devices_) {
    if (device->address_ == raw[0]) {
      device->on_jk_modbus_data(function, data);
      found = true;
    }
  }
  if (!found) {
    ESP_LOGW(TAG, "Got JkModbus frame from unknown address 0x%02X!", raw[0]);
  }

  return false;
}

void JkModbus::dump_config() {
  ESP_LOGCONFIG(TAG, "JkModbus:");
  ESP_LOGCONFIG(TAG, "  RX timeout: %d ms", this->rx_timeout_);
  LOG_PIN("  Flow Control Pin: ", this->flow_control_pin_);
}

float JkModbus::get_setup_priority() const {
  return setup_priority::BUS - 1.0f;
}

void JkModbus::send(uint8_t function, uint8_t address, uint8_t value) {
  uint8_t frame[22];
  frame[0] = 0x4E;
  frame[1] = 0x57;
  frame[2] = 0x00;
  frame[3] = 0x14;
  frame[4] = 0x00;
  frame[5] = 0x00;
  frame[6] = 0x00;
  frame[7] = 0x00;
  frame[8] = function;
  frame[9] = FRAME_SOURCE_GPS;
  frame[10] = 0x00;
  frame[11] = address;
  frame[12] = value;
  frame[13] = 0x00;
  frame[14] = 0x00;
  frame[15] = 0x00;
  frame[16] = 0x00;
  frame[17] = 0x68;
  auto crc = chksum(frame, 18);
  frame[18] = 0x00;
  frame[19] = 0x00;
  frame[20] = crc >> 8;
  frame[21] = crc & 0xFF;

  if (this->flow_control_pin_ != nullptr)
    this->flow_control_pin_->digital_write(true);

  this->write_array(frame, 22);
  this->flush();

  if (this->flow_control_pin_ != nullptr)
    this->flow_control_pin_->digital_write(false);
}

void JkModbus::authenticate_() {
  this->send(FUNCTION_PASSWORD, 0x00, 0x00);
}

void JkModbus::write_register(uint8_t address, uint8_t value) {
  this->authenticate_();
  // Dùng delay() của ESPHome HAL — hoạt động trong cả Arduino lẫn IDF
  delay(150);
  this->send(FUNCTION_WRITE_REGISTER, address, value);
}

void JkModbus::read_registers() {
  uint8_t frame[21];
  frame[0] = 0x4E;
  frame[1] = 0x57;
  frame[2] = 0x00;
  frame[3] = 0x13;
  frame[4] = 0x00;
  frame[5] = 0x00;
  frame[6] = 0x00;
  frame[7] = 0x00;
  frame[8] = FUNCTION_READ_ALL_REGISTERS;
  frame[9] = FRAME_SOURCE_GPS;
  frame[10] = 0x00;
  frame[11] = ADDRESS_READ_ALL;
  frame[12] = 0x00;
  frame[13] = 0x00;
  frame[14] = 0x00;
  frame[15] = 0x00;
  frame[16] = 0x68;
  auto crc = chksum(frame, 17);
  frame[17] = 0x00;
  frame[18] = 0x00;
  frame[19] = crc >> 8;
  frame[20] = crc & 0xFF;

  if (this->flow_control_pin_ != nullptr)
    this->flow_control_pin_->digital_write(true);

  this->write_array(frame, 21);
  this->flush();

  if (this->flow_control_pin_ != nullptr)
    this->flow_control_pin_->digital_write(false);
}

}  // namespace jk_modbus
}  // namespace esphome