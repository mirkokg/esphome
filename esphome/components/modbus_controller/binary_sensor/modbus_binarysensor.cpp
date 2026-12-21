#include "modbus_binarysensor.h"
#include "esphome/core/log.h"

namespace esphome::modbus_controller {

ESPHOME_LOG_TAG(TAG, "modbus_controller.binary_sensor");

void ModbusBinarySensor::dump_config() { LOG_BINARY_SENSOR("", "Modbus Controller Binary Sensor", this); }

void ModbusBinarySensor::parse_and_publish(std::span<const uint8_t> data) {
  auto value = this->payload_to_bool_(data);
  // Is there a lambda registered
  // call it with the pre converted value and the raw data array
  if (this->transform_func_.has_value()) {
    // the lambda can parse the response itself
    auto val = (*this->transform_func_)(this, value.value_or(false), data);
    if (val.has_value()) {
      ESP_LOGV(TAG, "Value overwritten by lambda");
      value = val.value();
    }
  }
  if (!value.has_value()) {
    ESP_LOGW(TAG, "Response for '%s' too short (%zu bytes, offset %u); state not published",
             LOG_STR_ARG(this->get_log_name()), data.size(), this->offset);
    return;
  }
  this->publish_state(*value);
}

}  // namespace esphome::modbus_controller
