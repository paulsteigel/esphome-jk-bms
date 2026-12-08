#include "jk_bms.h"
#include "jk_bms_frame.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"

namespace esphome {
namespace jk_bms {

static const char *const TAG = "jk_bms";

static const uint8_t MAX_NO_RESPONSE_COUNT = 5;

static const uint8_t FUNCTION_READ_ALL = 0x06;
static const uint8_t FUNCTION_WRITE_REGISTER = 0x02;

static const uint8_t ERRORS_SIZE = 14;
static const char *const ERRORS[ERRORS_SIZE] = {
    "Low capacity",                              // Byte 0.0, warning
    "Power tube overtemperature",                // Byte 0.1, alarm
    "Charging overvoltage",                      // Byte 0.2, alarm
    "Discharging undervoltage",                  // Byte 0.3, alarm
    "Battery over temperature",                  // Byte 0.4, alarm
    "Charging overcurrent",                      // Byte 0.5, alarm
    "Discharging overcurrent",                   // Byte 0.6, alarm
    "Cell pressure difference",                  // Byte 0.7, alarm
    "Overtemperature alarm in the battery box",  // Byte 1.0, alarm
    "Battery low temperature",                   // Byte 1.1, alarm
    "Cell overvoltage",                          // Byte 1.2, alarm
    "Cell undervoltage",                         // Byte 1.3, alarm
    "309_A protection",                          // Byte 1.4, alarm
    "309_A protection",                          // Byte 1.5, alarm
};

static const uint8_t OPERATION_MODES_SIZE = 4;
static const char *const OPERATION_MODES[OPERATION_MODES_SIZE] = {
    "Charging enabled",     // 0x00
    "Discharging enabled",  // 0x01
    "Balancer enabled",     // 0x02
    "Battery dropped",      // 0x03
};

static const uint8_t BATTERY_TYPES_SIZE = 3;
static const char *const BATTERY_TYPES[BATTERY_TYPES_SIZE] = {
    "Lithium Iron Phosphate",  // 0x00
    "Ternary Lithium",         // 0x01
    "Lithium Titanate",        // 0x02
};

void JkBms::on_jk_modbus_data(const uint8_t &function, const std::vector<uint8_t> &data) {
  this->reset_online_status_tracker_();

  if (function == FUNCTION_READ_ALL) {
    this->on_status_data_(data);
    return;
  }

  if (function == FUNCTION_WRITE_REGISTER) {
    ESP_LOGI(TAG, "Register 0x%02X updated", data[0]);
    return;
  }

  ESP_LOGW(TAG, "Unhandled response (%zu bytes) received: %s", data.size(),
           format_hex_pretty(&data.front(), data.size()).c_str());
}

// ---------------------------------------------------------------------------
// ENTITY layer: the frame has already been validated and decoded by the reader
// (jk_bms_frame.h). Everything below only scales values and publishes them.
// ---------------------------------------------------------------------------
void JkBms::on_status_data_(const std::vector<uint8_t> &data) {
  JkStatusFrame frame;
  const JkFrameError err = frame.parse(data.data(), data.size());
  if (err != JkFrameError::OK) {
    ESP_LOGW(TAG, "Status frame dropped (%zu bytes): %s", data.size(), jk_frame_error_str(err));
    return;
  }

  ESP_LOGI(TAG, "Status frame received");

  this->publish_cells_(frame);
  this->publish_status_(frame.tail());
}

void JkBms::publish_cells_(const JkStatusFrame &frame) {
  const uint8_t cells = frame.cell_count();

  float min_cell_voltage = 100.0f;
  float max_cell_voltage = -100.0f;
  float average_cell_voltage = 0.0f;
  uint8_t min_voltage_cell = 0;
  uint8_t max_voltage_cell = 0;
  for (uint8_t i = 0; i < cells; i++) {
    float cell_voltage = (float) frame.cell_millivolt(i) * 0.001f;
    average_cell_voltage = average_cell_voltage + cell_voltage;
    if (cell_voltage < min_cell_voltage) {
      min_cell_voltage = cell_voltage;
      min_voltage_cell = i + 1;
    }
    if (cell_voltage > max_cell_voltage) {
      max_cell_voltage = cell_voltage;
      max_voltage_cell = i + 1;
    }
    // The protocol allows up to 32 cells, but only as many sensors as cells_ holds exist.
    if (i < sizeof(this->cells_) / sizeof(this->cells_[0]))
      this->publish_state_(this->cells_[i].cell_voltage_sensor_, cell_voltage);
  }
  average_cell_voltage = average_cell_voltage / cells;

  this->publish_state_(this->min_cell_voltage_sensor_, min_cell_voltage);
  this->publish_state_(this->max_cell_voltage_sensor_, max_cell_voltage);
  this->publish_state_(this->min_voltage_cell_sensor_, (float) min_voltage_cell);
  this->publish_state_(this->max_voltage_cell_sensor_, (float) max_voltage_cell);
  this->publish_state_(this->delta_cell_voltage_sensor_, max_cell_voltage - min_cell_voltage);
  this->publish_state_(this->average_cell_voltage_sensor_, average_cell_voltage);
}

void JkBms::publish_status_(const JkStatusTail &t) {
  this->publish_state_(this->power_tube_temperature_sensor_, get_temperature_(t.temp_power_tube.get()));
  this->publish_state_(this->temperature_sensor_1_sensor_, get_temperature_(t.temp_sensor_1.get()));
  this->publish_state_(this->temperature_sensor_2_sensor_, get_temperature_(t.temp_sensor_2.get()));

  float total_voltage = (float) t.total_voltage.get() * 0.01f;
  this->publish_state_(this->total_voltage_sensor_, total_voltage);

  float current = get_current_(t.current.get(), t.protocol_version) * 0.01f;
  this->publish_state_(this->current_sensor_, current);

  float power = total_voltage * current;
  this->publish_state_(this->power_sensor_, power);
  this->publish_state_(this->charging_power_sensor_, std::max(0.0f, power));               // 500W vs 0W -> 500W
  this->publish_state_(this->discharging_power_sensor_, std::abs(std::min(0.0f, power)));  // -500W vs 0W -> 500W

  uint8_t raw_battery_remaining_capacity = t.soc;
  this->publish_state_(this->capacity_remaining_sensor_, (float) raw_battery_remaining_capacity);
  this->publish_state_(this->temperature_sensors_sensor_, (float) t.temp_sensor_count);
  this->publish_state_(this->charging_cycles_sensor_, (float) t.charging_cycles.get());
  this->publish_state_(this->total_charging_cycle_capacity_sensor_, (float) t.total_charging_cycle_capacity.get());
  this->publish_state_(this->battery_strings_sensor_, (float) t.battery_strings.get());

  uint16_t raw_errors_bitmask = t.errors_bitmask.get();
  this->publish_state_(this->errors_bitmask_sensor_, (float) raw_errors_bitmask);
  this->publish_state_(this->errors_text_sensor_, this->error_bits_to_string_(raw_errors_bitmask));

  uint16_t raw_modes_bitmask = t.operation_mode_bitmask.get();
  this->publish_state_(this->operation_mode_bitmask_sensor_, (float) raw_modes_bitmask);
  this->publish_state_(this->operation_mode_text_sensor_, this->mode_bits_to_string_(raw_modes_bitmask));
  this->publish_state_(this->charging_binary_sensor_, check_bit_(raw_modes_bitmask, 1));
  this->publish_state_(this->discharging_binary_sensor_, check_bit_(raw_modes_bitmask, 2));
  this->publish_state_(this->balancing_binary_sensor_, check_bit_(raw_modes_bitmask, 4));

  this->publish_state_(this->total_voltage_overvoltage_protection_sensor_,
                       (float) t.total_voltage_overvoltage_protection.get() * 0.01f);
  this->publish_state_(this->total_voltage_undervoltage_protection_sensor_,
                       (float) t.total_voltage_undervoltage_protection.get() * 0.01f);
  this->publish_state_(this->cell_voltage_overvoltage_protection_sensor_,
                       (float) t.cell_voltage_overvoltage_protection.get() * 0.001f);
  this->publish_state_(this->cell_voltage_overvoltage_recovery_sensor_,
                       (float) t.cell_voltage_overvoltage_recovery.get() * 0.001f);
  this->publish_state_(this->cell_voltage_overvoltage_delay_sensor_, (float) t.cell_voltage_overvoltage_delay.get());
  this->publish_state_(this->cell_voltage_undervoltage_protection_sensor_,
                       (float) t.cell_voltage_undervoltage_protection.get() * 0.001f);
  this->publish_state_(this->cell_voltage_undervoltage_recovery_sensor_,
                       (float) t.cell_voltage_undervoltage_recovery.get() * 0.001f);
  this->publish_state_(this->cell_voltage_undervoltage_delay_sensor_,
                       (float) t.cell_voltage_undervoltage_delay.get());
  this->publish_state_(this->cell_pressure_difference_protection_sensor_,
                       (float) t.cell_pressure_difference_protection.get() * 0.001f);
  this->publish_state_(this->discharging_overcurrent_protection_sensor_,
                       (float) t.discharging_overcurrent_protection.get());
  this->publish_state_(this->discharging_overcurrent_delay_sensor_, (float) t.discharging_overcurrent_delay.get());
  this->publish_state_(this->charging_overcurrent_protection_sensor_, (float) t.charging_overcurrent_protection.get());
  this->publish_state_(this->charging_overcurrent_delay_sensor_, (float) t.charging_overcurrent_delay.get());
  this->publish_state_(this->balance_starting_voltage_sensor_, (float) t.balance_starting_voltage.get() * 0.001f);
  this->publish_state_(this->balance_opening_pressure_difference_sensor_,
                       (float) t.balance_opening_pressure_difference.get() * 0.001f);

  this->publish_state_(this->balancing_switch_binary_sensor_, (bool) t.balancing_switch);
  this->publish_state_(this->balancer_switch_, (bool) t.balancing_switch);

  this->publish_state_(this->power_tube_temperature_protection_sensor_,
                       (float) t.power_tube_temperature_protection.get());
  this->publish_state_(this->power_tube_temperature_recovery_sensor_, (float) t.power_tube_temperature_recovery.get());
  this->publish_state_(this->temperature_sensor_temperature_protection_sensor_,
                       (float) t.temperature_sensor_temperature_protection.get());
  this->publish_state_(this->temperature_sensor_temperature_recovery_sensor_,
                       (float) t.temperature_sensor_temperature_recovery.get());
  this->publish_state_(this->temperature_sensor_temperature_difference_protection_sensor_,
                       (float) t.temperature_sensor_temperature_difference_protection.get());
  this->publish_state_(this->charging_high_temperature_protection_sensor_,
                       (float) t.charging_high_temperature_protection.get());
  this->publish_state_(this->discharging_high_temperature_protection_sensor_,
                       (float) t.discharging_high_temperature_protection.get());
  this->publish_state_(this->charging_low_temperature_protection_sensor_,
                       (float) t.charging_low_temperature_protection.sget());
  this->publish_state_(this->charging_low_temperature_recovery_sensor_,
                       (float) t.charging_low_temperature_recovery.sget());
  this->publish_state_(this->discharging_low_temperature_protection_sensor_,
                       (float) t.discharging_low_temperature_protection.sget());
  this->publish_state_(this->discharging_low_temperature_recovery_sensor_,
                       (float) t.discharging_low_temperature_recovery.sget());

  uint32_t raw_total_battery_capacity_setting = t.total_battery_capacity_setting.get();
  this->publish_state_(this->total_battery_capacity_setting_sensor_, (float) raw_total_battery_capacity_setting);
  this->publish_state_(this->capacity_remaining_derived_sensor_,
                       (float) (raw_total_battery_capacity_setting * (raw_battery_remaining_capacity * 0.01f)));

  this->publish_state_(this->charging_switch_binary_sensor_, (bool) t.charging_switch);
  this->publish_state_(this->charging_switch_, (bool) t.charging_switch);
  this->publish_state_(this->discharging_switch_binary_sensor_, (bool) t.discharging_switch);
  this->publish_state_(this->discharging_switch_, (bool) t.discharging_switch);

  this->publish_state_(this->current_calibration_sensor_, (float) t.current_calibration.get() * 0.001f);
  this->publish_state_(this->device_address_sensor_, (float) t.device_address);

  if (t.battery_type < BATTERY_TYPES_SIZE) {
    this->publish_state_(this->battery_type_text_sensor_, BATTERY_TYPES[t.battery_type]);
  } else {
    this->publish_state_(this->battery_type_text_sensor_, "Unknown");
  }

  this->publish_state_(this->sleep_wait_time_sensor_, (float) t.sleep_wait_time.get());
  this->publish_state_(this->alarm_low_volume_sensor_, (float) t.alarm_low_volume);

  this->publish_state_(this->password_text_sensor_, std::string(t.password, sizeof(t.password)));
  this->publish_state_(this->dedicated_charger_switch_binary_sensor_, (bool) t.dedicated_charger_switch);
  this->publish_state_(this->device_type_text_sensor_, std::string(t.device_type, sizeof(t.device_type)));

  uint32_t raw_runtime_minutes = t.total_runtime_minutes.get();
  this->publish_state_(this->total_runtime_sensor_, (float) raw_runtime_minutes * 0.0166666666667);
  this->publish_state_(this->total_runtime_formatted_text_sensor_, format_total_runtime_(raw_runtime_minutes * 60));

  this->publish_state_(this->software_version_text_sensor_,
                       std::string(t.software_version, sizeof(t.software_version)));
  this->publish_state_(this->actual_battery_capacity_sensor_, (float) t.actual_battery_capacity.get());
  this->publish_state_(this->manufacturer_text_sensor_, std::string(t.manufacturer, sizeof(t.manufacturer)));
  this->publish_state_(this->protocol_version_sensor_, (float) t.protocol_version);
}

void JkBms::update() {
  this->track_online_status_();
  this->read_registers();
}

void JkBms::track_online_status_() {
  if (this->no_response_count_ < MAX_NO_RESPONSE_COUNT) {
    this->no_response_count_++;
  }
  if (this->no_response_count_ == MAX_NO_RESPONSE_COUNT) {
    this->publish_device_unavailable_();
    this->no_response_count_++;
  }
}

void JkBms::reset_online_status_tracker_() {
  this->no_response_count_ = 0;
  this->publish_state_(this->online_status_binary_sensor_, true);
}

void JkBms::publish_device_unavailable_() {
  this->publish_state_(this->online_status_binary_sensor_, false);
  this->publish_state_(this->errors_text_sensor_, "Offline");

  this->publish_state_(min_cell_voltage_sensor_, NAN);
  this->publish_state_(max_cell_voltage_sensor_, NAN);
  this->publish_state_(min_voltage_cell_sensor_, NAN);
  this->publish_state_(max_voltage_cell_sensor_, NAN);
  this->publish_state_(delta_cell_voltage_sensor_, NAN);
  this->publish_state_(average_cell_voltage_sensor_, NAN);
  this->publish_state_(power_tube_temperature_sensor_, NAN);
  this->publish_state_(temperature_sensor_1_sensor_, NAN);
  this->publish_state_(temperature_sensor_2_sensor_, NAN);
  this->publish_state_(total_voltage_sensor_, NAN);
  this->publish_state_(current_sensor_, NAN);
  this->publish_state_(power_sensor_, NAN);
  this->publish_state_(charging_power_sensor_, NAN);
  this->publish_state_(discharging_power_sensor_, NAN);
  this->publish_state_(capacity_remaining_sensor_, NAN);
  this->publish_state_(capacity_remaining_derived_sensor_, NAN);
  this->publish_state_(temperature_sensors_sensor_, NAN);
  this->publish_state_(charging_cycles_sensor_, NAN);
  this->publish_state_(total_charging_cycle_capacity_sensor_, NAN);
  this->publish_state_(battery_strings_sensor_, NAN);
  this->publish_state_(errors_bitmask_sensor_, NAN);
  this->publish_state_(operation_mode_bitmask_sensor_, NAN);
  this->publish_state_(total_voltage_overvoltage_protection_sensor_, NAN);
  this->publish_state_(total_voltage_undervoltage_protection_sensor_, NAN);
  this->publish_state_(cell_voltage_overvoltage_protection_sensor_, NAN);
  this->publish_state_(cell_voltage_overvoltage_recovery_sensor_, NAN);
  this->publish_state_(cell_voltage_overvoltage_delay_sensor_, NAN);
  this->publish_state_(cell_voltage_undervoltage_protection_sensor_, NAN);
  this->publish_state_(cell_voltage_undervoltage_recovery_sensor_, NAN);
  this->publish_state_(cell_voltage_undervoltage_delay_sensor_, NAN);
  this->publish_state_(cell_pressure_difference_protection_sensor_, NAN);
  this->publish_state_(discharging_overcurrent_protection_sensor_, NAN);
  this->publish_state_(discharging_overcurrent_delay_sensor_, NAN);
  this->publish_state_(charging_overcurrent_protection_sensor_, NAN);
  this->publish_state_(charging_overcurrent_delay_sensor_, NAN);
  this->publish_state_(balance_starting_voltage_sensor_, NAN);
  this->publish_state_(balance_opening_pressure_difference_sensor_, NAN);
  this->publish_state_(power_tube_temperature_protection_sensor_, NAN);
  this->publish_state_(power_tube_temperature_recovery_sensor_, NAN);
  this->publish_state_(temperature_sensor_temperature_protection_sensor_, NAN);
  this->publish_state_(temperature_sensor_temperature_recovery_sensor_, NAN);
  this->publish_state_(temperature_sensor_temperature_difference_protection_sensor_, NAN);
  this->publish_state_(charging_high_temperature_protection_sensor_, NAN);
  this->publish_state_(discharging_high_temperature_protection_sensor_, NAN);
  this->publish_state_(charging_low_temperature_protection_sensor_, NAN);
  this->publish_state_(charging_low_temperature_recovery_sensor_, NAN);
  this->publish_state_(discharging_low_temperature_protection_sensor_, NAN);
  this->publish_state_(discharging_low_temperature_recovery_sensor_, NAN);
  this->publish_state_(total_battery_capacity_setting_sensor_, NAN);
  this->publish_state_(charging_sensor_, NAN);
  this->publish_state_(discharging_sensor_, NAN);
  this->publish_state_(current_calibration_sensor_, NAN);
  this->publish_state_(device_address_sensor_, NAN);
  this->publish_state_(sleep_wait_time_sensor_, NAN);
  this->publish_state_(alarm_low_volume_sensor_, NAN);
  this->publish_state_(password_sensor_, NAN);
  this->publish_state_(manufacturing_date_sensor_, NAN);
  this->publish_state_(total_runtime_sensor_, NAN);
  this->publish_state_(start_current_calibration_sensor_, NAN);
  this->publish_state_(actual_battery_capacity_sensor_, NAN);
  this->publish_state_(protocol_version_sensor_, NAN);

  for (auto &cell : this->cells_) {
    this->publish_state_(cell.cell_voltage_sensor_, NAN);
  }
}

void JkBms::publish_state_(binary_sensor::BinarySensor *binary_sensor, const bool &state) {
  if (binary_sensor == nullptr)
    return;

  binary_sensor->publish_state(state);
}

void JkBms::publish_state_(sensor::Sensor *sensor, float value) {
  if (sensor == nullptr)
    return;

  sensor->publish_state(value);
}

void JkBms::publish_state_(switch_::Switch *obj, const bool &state) {
  if (obj == nullptr)
    return;

  obj->publish_state(state);
}

void JkBms::publish_state_(text_sensor::TextSensor *text_sensor, const std::string &state) {
  if (text_sensor == nullptr)
    return;

  text_sensor->publish_state(state);
}

std::string JkBms::error_bits_to_string_(const uint16_t mask) {
  bool first = true;
  std::string errors_list = "";

  if (mask) {
    for (int i = 0; i < ERRORS_SIZE; i++) {
      if (mask & (1 << i)) {
        if (first) {
          first = false;
        } else {
          errors_list.append(";");
        }
        errors_list.append(ERRORS[i]);
      }
    }
  }

  return errors_list;
}

std::string JkBms::mode_bits_to_string_(const uint16_t mask) {
  bool first = true;
  std::string modes_list = "";

  if (mask) {
    for (int i = 0; i < OPERATION_MODES_SIZE; i++) {
      if (mask & (1 << i)) {
        if (first) {
          first = false;
        } else {
          modes_list.append(";");
        }
        modes_list.append(OPERATION_MODES[i]);
      }
    }
  }

  return modes_list;
}

void JkBms::dump_config() {  // NOLINT(google-readability-function-size,readability-function-size)
  ESP_LOGCONFIG(TAG, "JkBms:");
  ESP_LOGCONFIG(TAG, "  Address: 0x%02X", this->address_);
  LOG_BINARY_SENSOR("", "Balancing", this->balancing_binary_sensor_);
  LOG_BINARY_SENSOR("", "Balancing Switch", this->balancing_switch_binary_sensor_);
  LOG_BINARY_SENSOR("", "Charging", this->charging_binary_sensor_);
  LOG_BINARY_SENSOR("", "Charging Switch", this->charging_switch_binary_sensor_);
  LOG_BINARY_SENSOR("", "Discharging", this->discharging_binary_sensor_);
  LOG_BINARY_SENSOR("", "Discharging Switch", this->discharging_switch_binary_sensor_);
  LOG_BINARY_SENSOR("", "Dedicated Charger Switch", this->dedicated_charger_switch_binary_sensor_);
  LOG_BINARY_SENSOR("", "Online Status", this->online_status_binary_sensor_);
  LOG_SENSOR("", "Minimum Cell Voltage", this->min_cell_voltage_sensor_);
  LOG_SENSOR("", "Maximum Cell Voltage", this->max_cell_voltage_sensor_);
  LOG_SENSOR("", "Minimum Voltage Cell", this->min_voltage_cell_sensor_);
  LOG_SENSOR("", "Maximum Voltage Cell", this->max_voltage_cell_sensor_);
  LOG_SENSOR("", "Delta Cell Voltage", this->delta_cell_voltage_sensor_);
  LOG_SENSOR("", "Average Cell Voltage", this->average_cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 1", this->cells_[0].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 2", this->cells_[1].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 3", this->cells_[2].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 4", this->cells_[3].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 5", this->cells_[4].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 6", this->cells_[5].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 7", this->cells_[6].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 8", this->cells_[7].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 9", this->cells_[8].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 10", this->cells_[9].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 11", this->cells_[10].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 12", this->cells_[11].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 13", this->cells_[12].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 14", this->cells_[13].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 15", this->cells_[14].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 16", this->cells_[15].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 17", this->cells_[16].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 18", this->cells_[17].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 19", this->cells_[18].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 20", this->cells_[19].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 21", this->cells_[20].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 22", this->cells_[21].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 23", this->cells_[22].cell_voltage_sensor_);
  LOG_SENSOR("", "Cell Voltage 24", this->cells_[23].cell_voltage_sensor_);
  LOG_SENSOR("", "Power Tube Temperature", this->power_tube_temperature_sensor_);
  LOG_SENSOR("", "Temperature Sensor 1", this->temperature_sensor_1_sensor_);
  LOG_SENSOR("", "Temperature Sensor 2", this->temperature_sensor_2_sensor_);
  LOG_SENSOR("", "Total Voltage", this->total_voltage_sensor_);
  LOG_SENSOR("", "Current", this->current_sensor_);
  LOG_SENSOR("", "Power", this->power_sensor_);
  LOG_SENSOR("", "Charging Power", this->charging_power_sensor_);
  LOG_SENSOR("", "Discharging Power", this->discharging_power_sensor_);
  LOG_SENSOR("", "Capacity Remaining", this->capacity_remaining_sensor_);
  LOG_SENSOR("", "Capacity Remaining Derived", this->capacity_remaining_derived_sensor_);
  LOG_SENSOR("", "Temperature Sensors", this->temperature_sensors_sensor_);
  LOG_SENSOR("", "Charging Cycles", this->charging_cycles_sensor_);
  LOG_SENSOR("", "Total Charging Cycle Capacity", this->total_charging_cycle_capacity_sensor_);
  LOG_SENSOR("", "Battery Strings", this->battery_strings_sensor_);
  LOG_SENSOR("", "Errors Bitmask", this->errors_bitmask_sensor_);
  LOG_SENSOR("", "Operation Mode Bitmask", this->operation_mode_bitmask_sensor_);
  LOG_SENSOR("", "Total Voltage Overvoltage Protection", this->total_voltage_overvoltage_protection_sensor_);
  LOG_SENSOR("", "Total Voltage Undervoltage Protection", this->total_voltage_undervoltage_protection_sensor_);
  LOG_SENSOR("", "Cell Voltage Overvoltage Protection", this->cell_voltage_overvoltage_protection_sensor_);
  LOG_SENSOR("", "Cell Voltage Overvoltage Recovery", this->cell_voltage_overvoltage_recovery_sensor_);
  LOG_SENSOR("", "Cell Voltage Overvoltage Delay", this->cell_voltage_overvoltage_delay_sensor_);
  LOG_SENSOR("", "Cell Voltage Undervoltage Protection", this->cell_voltage_undervoltage_protection_sensor_);
  LOG_SENSOR("", "Cell Voltage Undervoltage Recovery", this->cell_voltage_undervoltage_recovery_sensor_);
  LOG_SENSOR("", "Cell Voltage Undervoltage Delay", this->cell_voltage_undervoltage_delay_sensor_);
  LOG_SENSOR("", "Cell Pressure Difference Protection", this->cell_pressure_difference_protection_sensor_);
  LOG_SENSOR("", "Discharging Overcurrent Protection", this->discharging_overcurrent_protection_sensor_);
  LOG_SENSOR("", "Discharging Overcurrent Delay", this->discharging_overcurrent_delay_sensor_);
  LOG_SENSOR("", "Charging Overcurrent Protection", this->charging_overcurrent_protection_sensor_);
  LOG_SENSOR("", "Charging Overcurrent Delay", this->charging_overcurrent_delay_sensor_);
  LOG_SENSOR("", "Balance Starting Voltage", this->balance_starting_voltage_sensor_);
  LOG_SENSOR("", "Balance Opening Pressure Difference", this->balance_opening_pressure_difference_sensor_);
  LOG_SENSOR("", "Power Tube Temperature Protection", this->power_tube_temperature_protection_sensor_);
  LOG_SENSOR("", "Power Tube Temperature Recovery", this->power_tube_temperature_recovery_sensor_);
  LOG_SENSOR("", "Temperature Sensor Temperature Protection", this->temperature_sensor_temperature_protection_sensor_);
  LOG_SENSOR("", "Temperature Sensor Temperature Recovery", this->temperature_sensor_temperature_recovery_sensor_);
  LOG_SENSOR("", "Temperature Sensor Temperature Difference Protection",
             this->temperature_sensor_temperature_difference_protection_sensor_);
  LOG_SENSOR("", "Charging High Temperature Protection", this->charging_high_temperature_protection_sensor_);
  LOG_SENSOR("", "Discharging High Temperature Protection", this->discharging_high_temperature_protection_sensor_);
  LOG_SENSOR("", "Charging Low Temperature Protection", this->charging_low_temperature_protection_sensor_);
  LOG_SENSOR("", "Charging Low Temperature Recovery", this->charging_low_temperature_recovery_sensor_);
  LOG_SENSOR("", "Discharging Low Temperature Protection", this->discharging_low_temperature_protection_sensor_);
  LOG_SENSOR("", "Discharging Low Temperature Recovery", this->discharging_low_temperature_recovery_sensor_);
  LOG_SENSOR("", "Total Battery Capacity Setting", this->total_battery_capacity_setting_sensor_);
  LOG_SENSOR("", "Current Calibration", this->current_calibration_sensor_);
  LOG_SENSOR("", "Device Address", this->device_address_sensor_);
  LOG_TEXT_SENSOR("", "Battery Type", this->battery_type_text_sensor_);
  LOG_SENSOR("", "Sleep Wait Time", this->sleep_wait_time_sensor_);
  LOG_SENSOR("", "Alarm Low Volume", this->alarm_low_volume_sensor_);
  LOG_TEXT_SENSOR("", "Password", this->password_text_sensor_);
  LOG_TEXT_SENSOR("", "Device Type", this->device_type_text_sensor_);
  LOG_SENSOR("", "Manufacturing Date", this->manufacturing_date_sensor_);
  LOG_SENSOR("", "Total Runtime", this->total_runtime_sensor_);
  LOG_TEXT_SENSOR("", "Software Version", this->software_version_text_sensor_);
  LOG_SENSOR("", "Start Current Calibration", this->start_current_calibration_sensor_);
  LOG_TEXT_SENSOR("", "Manufacturer", this->manufacturer_text_sensor_);
  LOG_SENSOR("", "Protocol Version", this->protocol_version_sensor_);
  LOG_SENSOR("", "Actual Battery Capacity", this->actual_battery_capacity_sensor_);
  LOG_TEXT_SENSOR("", "Total Runtime Formatted", this->total_runtime_formatted_text_sensor_);
  LOG_TEXT_SENSOR("", "Errors", this->errors_text_sensor_);
}

}  // namespace jk_bms
}  // namespace esphome
