#pragma once

// ---------------------------------------------------------------------------
// READER layer for the JK-BMS "read all" (function 0x06) response.
//
// This file knows the wire format and nothing else: no ESPHome, no sensors,
// no logging. It validates a frame and exposes it as plain typed fields.
// Turning those fields into entities (scaling, publish_state, text) is the
// job of jk_bms.cpp.
//
// Frame data (what jk_modbus hands to on_jk_modbus_data) is:
//
//   0x79 <len> { <cell#> <mV hi> <mV lo> } * (len/3)      <- variable length
//   0x80 <hi> <lo>  0x81 <hi> <lo> ...  0xC0 <ver>        <- fixed JkStatusTail
//
// Every field after the cells is [token byte][value], values are big-endian.
// JkStatusTail mirrors that tail byte for byte, token bytes included, so the
// whole block is read by overlaying the struct on the receive buffer.
//
// Why overlaying is safe on ESP32/ESP8266/AVR alike:
//   * Every member is a uint8_t or an array of uint8_t (be16/be32 wrap byte
//     arrays), so alignof == 1: no padding, and no unaligned-access fault on
//     Xtensa, whatever the offset inside the buffer is.
//   * Multi-byte values are only read through be16/be32::get(), which
//     assembles them from bytes. The host byte order never matters.
//   * The struct is only overlaid after the length has been checked.
// ---------------------------------------------------------------------------

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esphome {
namespace jk_bms {

// Big-endian wire integers: stored as raw bytes, converted on read.
struct be16 {
  uint8_t b[2];
  uint16_t get() const { return (uint16_t(b[0]) << 8) | uint16_t(b[1]); }
  int16_t sget() const { return (int16_t) get(); }
};

struct be32 {
  uint8_t b[4];
  uint32_t get() const {
    return (uint32_t(b[0]) << 24) | (uint32_t(b[1]) << 16) | (uint32_t(b[2]) << 8) | uint32_t(b[3]);
  }
};

// Token byte that opens every record after the cell block.
static const uint8_t JK_TOKEN_CELLS = 0x79;
static const uint8_t JK_TOKEN_TEMP_POWER_TUBE = 0x80;
static const uint8_t JK_TOKEN_STATUS = 0x8C;
static const uint8_t JK_TOKEN_TOTAL_CAPACITY = 0xAA;
static const uint8_t JK_TOKEN_MANUFACTURER = 0xBA;
static const uint8_t JK_TOKEN_PROTOCOL_VERSION = 0xC0;

// The protocol allows up to 32 cells.
static const uint8_t JK_MAX_CELLS = 32;

// Comments say what the field is. "x10mV" etc. is the raw unit on the wire.
struct JkStatusTail {
  uint8_t tok_80;
  be16 temp_power_tube;  // see JkBms::get_temperature_: 0..100 = °C, 101..140 = -1..-40 °C
  uint8_t tok_81;
  be16 temp_sensor_1;  // battery box
  uint8_t tok_82;
  be16 temp_sensor_2;  // battery
  uint8_t tok_83;
  be16 total_voltage;  // x10mV
  uint8_t tok_84;
  be16 current;  // x10mA, sign handling depends on protocol_version
  uint8_t tok_85;
  uint8_t soc;  // %
  uint8_t tok_86;
  uint8_t temp_sensor_count;
  uint8_t tok_87;
  be16 charging_cycles;
  uint8_t tok_89;
  be32 total_charging_cycle_capacity;  // Ah
  uint8_t tok_8a;
  be16 battery_strings;
  uint8_t tok_8b;
  be16 errors_bitmask;
  uint8_t tok_8c;
  be16 operation_mode_bitmask;
  uint8_t tok_8e;
  be16 total_voltage_overvoltage_protection;  // x10mV
  uint8_t tok_8f;
  be16 total_voltage_undervoltage_protection;  // x10mV
  uint8_t tok_90;
  be16 cell_voltage_overvoltage_protection;  // mV
  uint8_t tok_91;
  be16 cell_voltage_overvoltage_recovery;  // mV
  uint8_t tok_92;
  be16 cell_voltage_overvoltage_delay;  // s
  uint8_t tok_93;
  be16 cell_voltage_undervoltage_protection;  // mV
  uint8_t tok_94;
  be16 cell_voltage_undervoltage_recovery;  // mV
  uint8_t tok_95;
  be16 cell_voltage_undervoltage_delay;  // s
  uint8_t tok_96;
  be16 cell_pressure_difference_protection;  // mV
  uint8_t tok_97;
  be16 discharging_overcurrent_protection;  // A
  uint8_t tok_98;
  be16 discharging_overcurrent_delay;  // s
  uint8_t tok_99;
  be16 charging_overcurrent_protection;  // A
  uint8_t tok_9a;
  be16 charging_overcurrent_delay;  // s
  uint8_t tok_9b;
  be16 balance_starting_voltage;  // mV
  uint8_t tok_9c;
  be16 balance_opening_pressure_difference;  // mV
  uint8_t tok_9d;
  uint8_t balancing_switch;  // 0/1
  uint8_t tok_9e;
  be16 power_tube_temperature_protection;
  uint8_t tok_9f;
  be16 power_tube_temperature_recovery;
  uint8_t tok_a0;
  be16 temperature_sensor_temperature_protection;
  uint8_t tok_a1;
  be16 temperature_sensor_temperature_recovery;
  uint8_t tok_a2;
  be16 temperature_sensor_temperature_difference_protection;
  uint8_t tok_a3;
  be16 charging_high_temperature_protection;
  uint8_t tok_a4;
  be16 discharging_high_temperature_protection;
  uint8_t tok_a5;
  be16 charging_low_temperature_protection;  // signed
  uint8_t tok_a6;
  be16 charging_low_temperature_recovery;  // signed
  uint8_t tok_a7;
  be16 discharging_low_temperature_protection;  // signed
  uint8_t tok_a8;
  be16 discharging_low_temperature_recovery;  // signed
  uint8_t tok_a9;
  uint8_t battery_string_setting;
  uint8_t tok_aa;
  be32 total_battery_capacity_setting;  // Ah
  uint8_t tok_ab;
  uint8_t charging_switch;  // 0/1
  uint8_t tok_ac;
  uint8_t discharging_switch;  // 0/1
  uint8_t tok_ad;
  be16 current_calibration;  // mA
  uint8_t tok_ae;
  uint8_t device_address;
  uint8_t tok_af;
  uint8_t battery_type;  // 0 LFP, 1 ternary, 2 LTO
  uint8_t tok_b0;
  be16 sleep_wait_time;  // s
  uint8_t tok_b1;
  uint8_t alarm_low_volume;  // %
  uint8_t tok_b2;
  char password[10];
  uint8_t tok_b3;
  uint8_t dedicated_charger_switch;  // 0/1
  uint8_t tok_b4;
  char device_type[8];
  uint8_t tok_b5;
  char manufacturing_date[4];  // "YYMM"
  uint8_t tok_b6;
  be32 total_runtime_minutes;
  uint8_t tok_b7;
  char software_version[15];
  uint8_t tok_b8;
  uint8_t start_current_calibration;
  uint8_t tok_b9;
  be32 actual_battery_capacity;  // Ah
  uint8_t tok_ba;
  char manufacturer[24];
  uint8_t tok_c0;
  uint8_t protocol_version;  // 0 or 1: selects how `current` is signed
};

// ---- Layout contract ------------------------------------------------------
// The "value offset" below is the distance from the first token byte (0x80)
// to the field's value, the same numbers the former hand written parser used
// (`offset + N` with offset = len + 3, i.e. one past the 0x80 token). A wrong
// or reordered member fails the build instead of silently shifting values.
static_assert(alignof(JkStatusTail) == 1, "JkStatusTail must have no alignment requirement");
static_assert(sizeof(be16) == 2 && sizeof(be32) == 4, "be16/be32 must be 2/4 bytes");
static_assert(sizeof(JkStatusTail) == 221, "JkStatusTail: expected 0x80 token .. 0xC0 value = 221 bytes");
#define JK_AT(field, value_offset) \
  static_assert(offsetof(JkStatusTail, field) == (value_offset) + 1, "JkStatusTail layout: " #field)
JK_AT(temp_power_tube, 0);
JK_AT(temp_sensor_1, 3);
JK_AT(temp_sensor_2, 6);
JK_AT(total_voltage, 9);
JK_AT(current, 12);
JK_AT(soc, 15);
JK_AT(temp_sensor_count, 17);
JK_AT(charging_cycles, 19);
JK_AT(total_charging_cycle_capacity, 22);
JK_AT(battery_strings, 27);
JK_AT(errors_bitmask, 30);
JK_AT(operation_mode_bitmask, 33);
JK_AT(total_voltage_overvoltage_protection, 36);
JK_AT(total_voltage_undervoltage_protection, 39);
JK_AT(cell_voltage_overvoltage_protection, 42);
JK_AT(cell_voltage_overvoltage_recovery, 45);
JK_AT(cell_voltage_overvoltage_delay, 48);
JK_AT(cell_voltage_undervoltage_protection, 51);
JK_AT(cell_voltage_undervoltage_recovery, 54);
JK_AT(cell_voltage_undervoltage_delay, 57);
JK_AT(cell_pressure_difference_protection, 60);
JK_AT(discharging_overcurrent_protection, 63);
JK_AT(discharging_overcurrent_delay, 66);
JK_AT(charging_overcurrent_protection, 69);
JK_AT(charging_overcurrent_delay, 72);
JK_AT(balance_starting_voltage, 75);
JK_AT(balance_opening_pressure_difference, 78);
JK_AT(balancing_switch, 81);
JK_AT(power_tube_temperature_protection, 83);
JK_AT(power_tube_temperature_recovery, 86);
JK_AT(temperature_sensor_temperature_protection, 89);
JK_AT(temperature_sensor_temperature_recovery, 92);
JK_AT(temperature_sensor_temperature_difference_protection, 95);
JK_AT(charging_high_temperature_protection, 98);
JK_AT(discharging_high_temperature_protection, 101);
JK_AT(charging_low_temperature_protection, 104);
JK_AT(charging_low_temperature_recovery, 107);
JK_AT(discharging_low_temperature_protection, 110);
JK_AT(discharging_low_temperature_recovery, 113);
JK_AT(battery_string_setting, 116);
JK_AT(total_battery_capacity_setting, 118);
JK_AT(charging_switch, 123);
JK_AT(discharging_switch, 125);
JK_AT(current_calibration, 127);
JK_AT(device_address, 130);
JK_AT(battery_type, 132);
JK_AT(sleep_wait_time, 134);
JK_AT(alarm_low_volume, 137);
JK_AT(password, 139);
JK_AT(dedicated_charger_switch, 150);
JK_AT(device_type, 152);
JK_AT(manufacturing_date, 161);
JK_AT(total_runtime_minutes, 166);
JK_AT(software_version, 171);
JK_AT(start_current_calibration, 187);
JK_AT(actual_battery_capacity, 189);
JK_AT(manufacturer, 194);
JK_AT(protocol_version, 219);
#undef JK_AT

enum class JkFrameError : uint8_t {
  OK = 0,
  TOO_SHORT,       // not even the cell block header is there
  BAD_CELL_BLOCK,  // 0x79 token missing, zero cells, too many cells or len not a multiple of 3
  TRUNCATED,       // frame ends before the fixed tail does
  BAD_TOKEN,       // a token byte is not where the layout says: a different firmware layout
};

inline const char *jk_frame_error_str(JkFrameError e) {
  switch (e) {
    case JkFrameError::OK:
      return "ok";
    case JkFrameError::TOO_SHORT:
      return "too short";
    case JkFrameError::BAD_CELL_BLOCK:
      return "bad cell block";
    case JkFrameError::TRUNCATED:
      return "truncated";
    case JkFrameError::BAD_TOKEN:
      return "unexpected token (unknown frame layout)";
  }
  return "?";
}

// A validated view over one status frame. It does not own the data: keep the
// receive buffer alive while using it.
class JkStatusFrame {
 public:
  JkFrameError parse(const uint8_t *data, size_t size) {
    if (size < 2)
      return JkFrameError::TOO_SHORT;
    const uint8_t cell_bytes = data[1];
    if (data[0] != JK_TOKEN_CELLS || cell_bytes == 0 || cell_bytes % 3 != 0 || cell_bytes / 3 > JK_MAX_CELLS)
      return JkFrameError::BAD_CELL_BLOCK;

    const size_t tail_start = 2u + cell_bytes;  // index of the 0x80 token
    if (size < tail_start + 1)
      return JkFrameError::TRUNCATED;
    const size_t avail = size - tail_start;

    // Everything up to and including the manufacturer string is mandatory. Some
    // firmwares stop before the 0xC0 protocol version record: accept that and
    // read the missing tail as zero, which selects protocol version 0.
    static const size_t REQUIRED = offsetof(JkStatusTail, tok_c0);
    if (avail < REQUIRED)
      return JkFrameError::TRUNCATED;

    if (avail >= sizeof(JkStatusTail)) {
      this->tail_ = reinterpret_cast<const JkStatusTail *>(data + tail_start);
    } else {
      memset(&this->padded_, 0, sizeof(this->padded_));
      memcpy(&this->padded_, data + tail_start, avail);
      this->tail_ = &this->padded_;
    }

    // Spot-check the token bytes: if they are not where we expect them the
    // layout differs and every value would be garbage.
    if (this->tail_->tok_80 != JK_TOKEN_TEMP_POWER_TUBE || this->tail_->tok_8c != JK_TOKEN_STATUS ||
        this->tail_->tok_aa != JK_TOKEN_TOTAL_CAPACITY || this->tail_->tok_ba != JK_TOKEN_MANUFACTURER)
      return JkFrameError::BAD_TOKEN;

    this->cells_ = data + 2;
    this->cell_count_ = cell_bytes / 3;
    return JkFrameError::OK;
  }

  uint8_t cell_count() const { return this->cell_count_; }

  // i is 0-based. Each cell record is [cell#][mV hi][mV lo].
  uint16_t cell_millivolt(uint8_t i) const {
    const uint8_t *p = this->cells_ + 3u * i + 1;
    return (uint16_t(p[0]) << 8) | uint16_t(p[1]);
  }

  const JkStatusTail &tail() const { return *this->tail_; }

 private:
  const uint8_t *cells_{nullptr};
  uint8_t cell_count_{0};
  const JkStatusTail *tail_{nullptr};
  JkStatusTail padded_;  // only used when the frame lacks the optional 0xC0 record
};

}  // namespace jk_bms
}  // namespace esphome
