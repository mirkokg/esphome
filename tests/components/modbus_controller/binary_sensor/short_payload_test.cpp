#include <cstdlib>
#include <vector>

#include <gtest/gtest.h>

#include "esphome/components/modbus_controller/binary_sensor/modbus_binarysensor.h"

#include "../short_payload_harness.h"

namespace esphome::modbus_controller::testing {

namespace {

using modbus::EntityType;

struct RegisterKind {
  EntityType type;
  uint8_t function;
  const char *name;
};

struct BitKind {
  EntityType type;
  uint8_t function;
  const char *name;
};

constexpr RegisterKind kRegisters[] = {
    {EntityType::HOLDING, 0x03, "holding"},
    {EntityType::INPUT_REGISTER, 0x04, "input"},
};
constexpr BitKind kBits[] = {
    {EntityType::COIL, 0x01, "coil"},
    {EntityType::DISCRETE_INPUT, 0x02, "discrete"},
};

// Three adjacent registers. The sensor under test is the third, so its byte offset is 4 and a
// honest reply is 6 bytes. A 2-byte reply leaves that offset past the declared payload.
Exchange poll_register(const RegisterKind &kind, const std::vector<uint8_t> &frame) {
  ModbusBinarySensor first(kind.type, 0x0010, 0, 0xFFFF, RangeReuse::AUTO);
  ModbusBinarySensor second(kind.type, 0x0011, 0, 0xFFFF, RangeReuse::ALWAYS);
  return run_poll<ModbusBinarySensor>([](ModbusBinarySensor &) {}, {&first, &second}, frame, kind.type,
                                      uint16_t{0x0012}, uint8_t{0}, uint32_t{0xFF00}, RangeReuse::ALWAYS);
}

// One coil/discrete block whose bit 24 sits in the fourth payload byte. A 1-byte reply leaves that
// bit past the declared payload (and past the CRC that follows it).
Exchange poll_bit(const BitKind &kind, const std::vector<uint8_t> &frame) {
  return run_poll<ModbusBinarySensor>([](ModbusBinarySensor &) {}, {}, frame, kind.type, uint16_t{0x0000},
                                      uint8_t{24}, uint32_t{0xFFFF}, RangeReuse::NEVER);
}

void expect_armed_register(const Exchange &exchange, const RegisterKind &kind) {
  ASSERT_TRUE(exchange.armed) << kind.name;
  EXPECT_EQ(exchange.function, kind.function) << kind.name;
  EXPECT_EQ(exchange.quantity, 3) << kind.name;
  EXPECT_EQ(exchange.offset, 4) << kind.name;
}

void expect_armed_bit(const Exchange &exchange, const BitKind &kind) {
  ASSERT_TRUE(exchange.armed) << kind.name;
  EXPECT_EQ(exchange.function, kind.function) << kind.name;
  EXPECT_EQ(exchange.quantity, 25) << kind.name;
  EXPECT_EQ(exchange.offset, 24) << kind.name;
}

}  // namespace

// A reply that covers the sensor publishes the bit taken from those payload bytes. Bytes that follow
// the frame do not change it.
TEST(ModbusBinarySensorPayloadBounds, CoveredRegisterUsesOnlyItsPayload) {
  for (const auto &kind : kRegisters) {
    SCOPED_TRACE(kind.name);
    const auto on_quiet = poll_register(kind, rtu_frame(kBusAddress, kind.function, 6,
                                                        {0x00, 0x00, 0x00, 0x00, 0x80, 0x00}, {0x00}));
    const auto on_trailer = poll_register(kind, rtu_frame(kBusAddress, kind.function, 6,
                                                          {0x00, 0x00, 0x00, 0x00, 0x80, 0x00}, {0xFF}));
    const auto off_trailer = poll_register(kind, rtu_frame(kBusAddress, kind.function, 6,
                                                           {0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, {0xFF}));
    expect_armed_register(on_quiet, kind);
    expect_armed_register(on_trailer, kind);
    expect_armed_register(off_trailer, kind);
    EXPECT_TRUE(on_quiet.effect.published);
    EXPECT_TRUE(on_quiet.effect.state);
    EXPECT_EQ(on_quiet.effect, on_trailer.effect);
    EXPECT_TRUE(off_trailer.effect.published);
    EXPECT_FALSE(off_trailer.effect.state);
  }
}

// The two replies are the same checksum-valid frame. Only the byte after the frame changes. The
// sensor's register lives past the declared byte count, so that byte must not become the on/off state.
TEST(ModbusBinarySensorPayloadBounds, ShortRegisterIgnoresBytesPastTheFrame) {
  for (const auto &kind : kRegisters) {
    SCOPED_TRACE(kind.name);
    const auto quiet =
        rtu_frame(kBusAddress, kind.function, 2, {0x00, 0x00}, {0x00, 0x00});
    const auto marked =
        rtu_frame(kBusAddress, kind.function, 2, {0x00, 0x00}, {0x80, 0x00});
    ASSERT_EQ(std::vector<uint8_t>(quiet.begin(), quiet.end() - 2),
              std::vector<uint8_t>(marked.begin(), marked.end() - 2));
    const auto quiet_effect = poll_register(kind, quiet);
    const auto marked_effect = poll_register(kind, marked);
    expect_armed_register(quiet_effect, kind);
    expect_armed_register(marked_effect, kind);
    EXPECT_EQ(quiet_effect.effect, marked_effect.effect);
  }
}

TEST(ModbusBinarySensorPayloadBounds, CoveredCoilUsesOnlyItsPayload) {
  for (const auto &kind : kBits) {
    SCOPED_TRACE(kind.name);
    const auto on_quiet =
        poll_bit(kind, rtu_frame(kBusAddress, kind.function, 4, {0x00, 0x00, 0x00, 0x01}, {0x00}));
    const auto on_trailer =
        poll_bit(kind, rtu_frame(kBusAddress, kind.function, 4, {0x00, 0x00, 0x00, 0x01}, {0xFF}));
    const auto off_trailer =
        poll_bit(kind, rtu_frame(kBusAddress, kind.function, 4, {0x00, 0x00, 0x00, 0x00}, {0xFF}));
    expect_armed_bit(on_quiet, kind);
    expect_armed_bit(on_trailer, kind);
    expect_armed_bit(off_trailer, kind);
    EXPECT_TRUE(on_quiet.effect.published);
    EXPECT_TRUE(on_quiet.effect.state);
    EXPECT_EQ(on_quiet.effect, on_trailer.effect);
    EXPECT_TRUE(off_trailer.effect.published);
    EXPECT_FALSE(off_trailer.effect.state);
  }
}

TEST(ModbusBinarySensorPayloadBounds, ShortCoilIgnoresBytesPastTheFrame) {
  for (const auto &kind : kBits) {
    SCOPED_TRACE(kind.name);
    const auto quiet = rtu_frame(kBusAddress, kind.function, 1, {0x00}, {0x00});
    const auto marked = rtu_frame(kBusAddress, kind.function, 1, {0x00}, {0x01});
    ASSERT_EQ(std::vector<uint8_t>(quiet.begin(), quiet.end() - 1),
              std::vector<uint8_t>(marked.begin(), marked.end() - 1));
    const auto quiet_effect = poll_bit(kind, quiet);
    const auto marked_effect = poll_bit(kind, marked);
    expect_armed_bit(quiet_effect, kind);
    expect_armed_bit(marked_effect, kind);
    EXPECT_EQ(quiet_effect.effect, marked_effect.effect);
  }
}

// A byte count of 0 is a checksum-valid read reply with an empty payload. Decoding it must return,
// and bytes that follow the frame must not change what was published.
TEST(ModbusBinarySensorPayloadBounds, EmptyPayloadDoesNotFault) {
  for (const auto &kind : kRegisters) {
    SCOPED_TRACE(kind.name);
    EXPECT_EXIT(
        {
          const auto quiet = poll_register(kind, rtu_frame(kBusAddress, kind.function, 0, {}, {0x00}));
          const auto marked = poll_register(kind, rtu_frame(kBusAddress, kind.function, 0, {}, {0xFF}));
          if (!quiet.armed || !marked.armed || quiet.effect != marked.effect)
            exit(1);
          exit(0);
        },
        ::testing::ExitedWithCode(0), "");
  }
  for (const auto &kind : kBits) {
    SCOPED_TRACE(kind.name);
    EXPECT_EXIT(
        {
          const auto quiet = poll_bit(kind, rtu_frame(kBusAddress, kind.function, 0, {}, {0x00}));
          const auto marked = poll_bit(kind, rtu_frame(kBusAddress, kind.function, 0, {}, {0xFF}));
          if (!quiet.armed || !marked.armed || quiet.effect != marked.effect)
            exit(1);
          exit(0);
        },
        ::testing::ExitedWithCode(0), "");
  }
}

// queue_command() still delivers a parsed reply through ModbusCommandItem::on_response.
TEST(ModbusCommandItemPayloadBounds, ShortRegisterIgnoresBytesPastTheFrame) {
  const auto quiet = rtu_frame(kBusAddress, 0x03, 2, {0x00, 0x00}, {0x00, 0x00});
  const auto marked = rtu_frame(kBusAddress, 0x03, 2, {0x00, 0x00}, {0x80, 0x00});
  const auto quiet_effect = run_command_item<ModbusBinarySensor>([](ModbusBinarySensor &) {}, EntityType::HOLDING,
                                                                 0x0010, 3, quiet, EntityType::HOLDING, uint16_t{0x0010},
                                                                 uint8_t{4}, uint32_t{0xFF00}, RangeReuse::NEVER);
  const auto marked_effect = run_command_item<ModbusBinarySensor>(
      [](ModbusBinarySensor &) {}, EntityType::HOLDING, 0x0010, 3, marked, EntityType::HOLDING, uint16_t{0x0010},
      uint8_t{4}, uint32_t{0xFF00}, RangeReuse::NEVER);
  ASSERT_TRUE(quiet_effect.armed);
  ASSERT_TRUE(marked_effect.armed);
  EXPECT_EQ(quiet_effect.function, 0x03);
  EXPECT_EQ(quiet_effect.quantity, 3);
  EXPECT_EQ(quiet_effect.offset, 4);
  EXPECT_EQ(quiet_effect.effect, marked_effect.effect);
}

TEST(ModbusCommandItemPayloadBounds, ShortCoilIgnoresBytesPastTheFrame) {
  const auto quiet = rtu_frame(kBusAddress, 0x01, 1, {0x00}, {0x00});
  const auto marked = rtu_frame(kBusAddress, 0x01, 1, {0x00}, {0x01});
  const auto quiet_effect = run_command_item<ModbusBinarySensor>([](ModbusBinarySensor &) {}, EntityType::COIL, 0x0000,
                                                                 25, quiet, EntityType::COIL, uint16_t{0x0000},
                                                                 uint8_t{24}, uint32_t{0xFFFF}, RangeReuse::NEVER);
  const auto marked_effect = run_command_item<ModbusBinarySensor>([](ModbusBinarySensor &) {}, EntityType::COIL,
                                                                  0x0000, 25, marked, EntityType::COIL,
                                                                  uint16_t{0x0000}, uint8_t{24}, uint32_t{0xFFFF},
                                                                  RangeReuse::NEVER);
  ASSERT_TRUE(quiet_effect.armed);
  ASSERT_TRUE(marked_effect.armed);
  EXPECT_EQ(quiet_effect.function, 0x01);
  EXPECT_EQ(quiet_effect.quantity, 25);
  EXPECT_EQ(quiet_effect.offset, 24);
  EXPECT_EQ(quiet_effect.effect, marked_effect.effect);
}

TEST(ModbusCommandItemPayloadBounds, EmptyPayloadDoesNotFault) {
  EXPECT_EXIT(
      {
        const auto quiet = run_command_item<ModbusBinarySensor>(
            [](ModbusBinarySensor &) {}, EntityType::HOLDING, 0x0010, 3,
            rtu_frame(kBusAddress, 0x03, 0, {}, {0x00}), EntityType::HOLDING, uint16_t{0x0010}, uint8_t{0},
            uint32_t{0xFF00}, RangeReuse::NEVER);
        const auto marked = run_command_item<ModbusBinarySensor>(
            [](ModbusBinarySensor &) {}, EntityType::HOLDING, 0x0010, 3,
            rtu_frame(kBusAddress, 0x03, 0, {}, {0xFF}), EntityType::HOLDING, uint16_t{0x0010}, uint8_t{0},
            uint32_t{0xFF00}, RangeReuse::NEVER);
        if (!quiet.armed || !marked.armed || quiet.effect != marked.effect)
          exit(1);
        exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

}  // namespace esphome::modbus_controller::testing
