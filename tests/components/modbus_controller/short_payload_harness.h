#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <initializer_list>
#include <utility>
#include <vector>

#include "esphome/components/modbus/modbus.h"
#include "esphome/components/modbus_controller/modbus_controller.h"
#include "esphome/components/uart/uart_component.h"
#include "esphome/core/helpers.h"

namespace esphome::modbus_controller::testing {

static constexpr uint8_t kBusAddress = 0x11;

// What a binary sensor or switch did with one reply.
struct ReplyEffect {
  bool published{false};
  bool state{false};

  bool operator==(const ReplyEffect &other) const { return published == other.published && state == other.state; }
  bool operator!=(const ReplyEffect &other) const { return !(*this == other); }
};

// One armed read and the effect of the reply that followed it.
struct Exchange {
  bool armed{false};
  uint8_t function{0};
  uint16_t quantity{0};
  uint8_t offset{0};
  ReplyEffect effect{};
};

// Bytes the device actually put on the wire: address, function, byte count, payload, CRC, then any
// extra bytes that ride in the same UART read but are not part of the frame.
inline std::vector<uint8_t> rtu_frame(uint8_t address, uint8_t function, uint8_t byte_count,
                                      std::initializer_list<uint8_t> payload,
                                      std::initializer_list<uint8_t> trailer = {}) {
  std::vector<uint8_t> frame;
  frame.reserve(5 + payload.size() + trailer.size());
  frame.push_back(address);
  frame.push_back(function);
  frame.push_back(byte_count);
  frame.insert(frame.end(), payload.begin(), payload.end());
  const uint16_t crc = crc16(frame.data(), static_cast<uint16_t>(frame.size()));
  frame.push_back(static_cast<uint8_t>(crc & 0xFF));
  frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
  frame.insert(frame.end(), trailer.begin(), trailer.end());
  return frame;
}

// Host stand-in for the UART the controller polls. It records what the node transmits and returns
// the bytes queued as the device's reply. No framing of its own: the hub's parser is what decides
// where the frame ends.
class BusUART : public uart::UARTComponent {
 public:
  std::deque<uint8_t> rx;
  std::vector<uint8_t> tx;

  void write_array(const uint8_t *data, size_t len) override { this->tx.insert(this->tx.end(), data, data + len); }

  bool read_array(uint8_t *data, size_t len) override {
    if (this->rx.size() < len)
      return false;
    for (size_t i = 0; i < len; i++) {
      data[i] = this->rx.front();
      this->rx.pop_front();
    }
    return true;
  }

  bool peek_byte(uint8_t *data) override {
    if (this->rx.empty())
      return false;
    *data = this->rx.front();
    return true;
  }

  size_t available() override { return this->rx.size(); }
  uart::UARTFlushResult flush() override { return uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS; }

 protected:
  void check_logger_conflict() override {}
};

// A controller, its hub, and one entity, driven through the hub's real send and parse loop.
template<typename Entity> class PollSession {
 public:
  template<typename... Args>
  explicit PollSession(Args &&...args) : controller_(&this->hub_, kBusAddress), entity_(std::forward<Args>(args)...) {
    this->uart_.set_baud_rate(9600);
    this->hub_.set_uart_parent(&this->uart_);
    this->hub_.setup();
  }

  Entity &entity() { return this->entity_; }
  void add(SensorItem *item) { this->anchors_.push_back(item); }

  // setup() builds the register ranges, update() queues the poll, and one hub loop puts it on the wire.
  bool arm() {
    for (auto *item : this->anchors_)
      this->controller_.add_sensor_item(item);
    this->controller_.add_sensor_item(&this->entity_);
    this->controller_.setup();
    this->controller_.update();
    this->hub_.loop();
    if (this->uart_.tx.size() < 6 || this->uart_.tx[0] != kBusAddress)
      return false;
    this->function_ = this->uart_.tx[1];
    this->quantity_ = static_cast<uint16_t>((this->uart_.tx[4] << 8) | this->uart_.tx[5]);
    this->uart_.tx.clear();
    return true;
  }

  uint8_t sent_function() const { return this->function_; }
  uint16_t sent_quantity() const { return this->quantity_; }
  uint8_t resolved_offset() const { return this->entity_.offset; }

  ReplyEffect deliver(const std::vector<uint8_t> &frame) {
    this->uart_.rx.insert(this->uart_.rx.end(), frame.begin(), frame.end());
    this->hub_.loop();
    return ReplyEffect{this->entity_.has_state(), this->entity_.state};
  }

 private:
  BusUART uart_;
  modbus::ModbusClientHub hub_;
  ModbusController controller_;
  std::vector<SensorItem *> anchors_;
  Entity entity_;
  uint8_t function_{0};
  uint16_t quantity_{0};
};

template<typename Entity, typename Prepare, typename... Args>
Exchange run_poll(Prepare prepare, std::vector<SensorItem *> anchors, const std::vector<uint8_t> &frame,
                  Args &&...args) {
  PollSession<Entity> session(std::forward<Args>(args)...);
  prepare(session.entity());
  for (auto *item : anchors)
    session.add(item);
  Exchange result;
  if (!session.arm())
    return result;
  result.armed = true;
  result.function = session.sent_function();
  result.quantity = session.sent_quantity();
  result.offset = session.resolved_offset();
  result.effect = session.deliver(frame);
  return result;
}

// The deprecated one-shot command item still parses a reply onto its sensors. Same wire path as a poll:
// the hub transmits the read, then the device's frame is parsed and handed to on_response.
template<typename Entity, typename Prepare, typename... Args>
Exchange run_command_item(Prepare prepare, EntityType type, uint16_t start, uint16_t count,
                          const std::vector<uint8_t> &frame, Args &&...args) {
  BusUART uart;
  uart.set_baud_rate(9600);
  modbus::ModbusClientHub hub;
  hub.set_uart_parent(&uart);
  hub.setup();
  ModbusController controller(&hub, kBusAddress);
  Entity entity(std::forward<Args>(args)...);
  prepare(entity);

  RegisterRange range{};
  range.start_address = start;
  range.register_type = type;
  range.register_count = count;
  range.sensors.insert(&entity);

  Exchange result;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  ModbusCommandItem item(controller, &hub, kBusAddress, std::move(range));
  if (!item.send())
    return result;
#pragma GCC diagnostic pop
  hub.loop();
  if (uart.tx.size() < 6 || uart.tx[0] != kBusAddress)
    return result;
  result.armed = true;
  result.function = uart.tx[1];
  result.quantity = static_cast<uint16_t>((uart.tx[4] << 8) | uart.tx[5]);
  result.offset = entity.offset;
  uart.tx.clear();
  uart.rx.insert(uart.rx.end(), frame.begin(), frame.end());
  hub.loop();
  result.effect = ReplyEffect{entity.has_state(), entity.state};
  return result;
}

}  // namespace esphome::modbus_controller::testing
