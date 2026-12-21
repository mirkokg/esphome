#include <cstdlib>
#include <vector>

#include <gtest/gtest.h>

#include "esphome/components/modbus_controller/binary_sensor/modbus_binarysensor.h"
#include "esphome/components/modbus_controller/switch/modbus_switch.h"
#include "esphome/components/switch/switch.h"

#include "../short_payload_harness.h"

namespace esphome::modbus_controller::testing {

namespace {

using modbus::EntityType;

void quiet_switch(ModbusSwitch &item) { item.restore_mode = switch_::SWITCH_ALWAYS_OFF; }

// The switch is the third holding register of the block (byte offset 4). A holding switch folds a
// configured byte offset into its address, so the offset under test is the one the range builder writes.
Exchange poll_holding(const std::vector<uint8_t> &frame) {
  ModbusBinarySensor first(EntityType::HOLDING, 0x0010, 0, 0xFFFF, RangeReuse::AUTO);
  ModbusBinarySensor second(EntityType::HOLDING, 0x0011, 0, 0xFFFF, RangeReuse::ALWAYS);
  return run_poll<ModbusSwitch>(quiet_switch, {&first, &second}, frame, EntityType::HOLDING, uint16_t{0x0012},
                                uint8_t{0}, uint32_t{0xFF00}, RangeReuse::ALWAYS);
}

// Coil address 24 joined onto a coil at 0, so the switch decodes bit 24 of the block.
Exchange poll_coil(const std::vector<uint8_t> &frame) {
  ModbusBinarySensor first(EntityType::COIL, 0x0000, 0, 0xFFFF, RangeReuse::AUTO);
  return run_poll<ModbusSwitch>(quiet_switch, {&first}, frame, EntityType::COIL, uint16_t{0}, uint8_t{24},
                                uint32_t{0xFFFF}, RangeReuse::ALWAYS);
}

// Discrete inputs are not folded into the address. The configured bit index is what gets decoded.
Exchange poll_discrete(const std::vector<uint8_t> &frame) {
  return run_poll<ModbusSwitch>(quiet_switch, {}, frame, EntityType::DISCRETE_INPUT, uint16_t{0}, uint8_t{24},
                                uint32_t{0xFFFF}, RangeReuse::NEVER);
}

}  // namespace

TEST(ModbusSwitchPayloadBounds, CoveredHoldingUsesOnlyItsPayload) {
  const auto on_quiet =
      poll_holding(rtu_frame(kBusAddress, 0x03, 6, {0x00, 0x00, 0x00, 0x00, 0x80, 0x00}, {0x00}));
  const auto on_trailer =
      poll_holding(rtu_frame(kBusAddress, 0x03, 6, {0x00, 0x00, 0x00, 0x00, 0x80, 0x00}, {0xFF}));
  const auto off_trailer =
      poll_holding(rtu_frame(kBusAddress, 0x03, 6, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, {0xFF}));
  ASSERT_TRUE(on_quiet.armed);
  EXPECT_EQ(on_quiet.function, 0x03);
  EXPECT_EQ(on_quiet.quantity, 3);
  EXPECT_EQ(on_quiet.offset, 4);
  EXPECT_TRUE(on_quiet.effect.published);
  EXPECT_TRUE(on_quiet.effect.state);
  EXPECT_EQ(on_quiet.effect, on_trailer.effect);
  EXPECT_TRUE(off_trailer.effect.published);
  EXPECT_FALSE(off_trailer.effect.state);
}

TEST(ModbusSwitchPayloadBounds, ShortHoldingIgnoresBytesPastTheFrame) {
  const auto quiet = rtu_frame(kBusAddress, 0x03, 2, {0x00, 0x00}, {0x00, 0x00});
  const auto marked = rtu_frame(kBusAddress, 0x03, 2, {0x00, 0x00}, {0x80, 0x00});
  ASSERT_EQ(std::vector<uint8_t>(quiet.begin(), quiet.end() - 2),
            std::vector<uint8_t>(marked.begin(), marked.end() - 2));
  const auto quiet_effect = poll_holding(quiet);
  const auto marked_effect = poll_holding(marked);
  ASSERT_TRUE(quiet_effect.armed);
  ASSERT_TRUE(marked_effect.armed);
  EXPECT_EQ(quiet_effect.offset, 4);
  EXPECT_EQ(quiet_effect.quantity, 3);
  EXPECT_EQ(quiet_effect.effect, marked_effect.effect);
}

TEST(ModbusSwitchPayloadBounds, CoveredCoilUsesOnlyItsPayload) {
  const auto on_quiet = poll_coil(rtu_frame(kBusAddress, 0x01, 4, {0x00, 0x00, 0x00, 0x01}, {0x00}));
  const auto on_trailer = poll_coil(rtu_frame(kBusAddress, 0x01, 4, {0x00, 0x00, 0x00, 0x01}, {0xFF}));
  const auto off_trailer = poll_coil(rtu_frame(kBusAddress, 0x01, 4, {0x00, 0x00, 0x00, 0x00}, {0xFF}));
  ASSERT_TRUE(on_quiet.armed);
  EXPECT_EQ(on_quiet.function, 0x01);
  EXPECT_EQ(on_quiet.quantity, 25);
  EXPECT_EQ(on_quiet.offset, 24);
  EXPECT_TRUE(on_quiet.effect.published);
  EXPECT_TRUE(on_quiet.effect.state);
  EXPECT_EQ(on_quiet.effect, on_trailer.effect);
  EXPECT_TRUE(off_trailer.effect.published);
  EXPECT_FALSE(off_trailer.effect.state);
}

TEST(ModbusSwitchPayloadBounds, ShortCoilIgnoresBytesPastTheFrame) {
  const auto quiet = rtu_frame(kBusAddress, 0x01, 1, {0x00}, {0x00});
  const auto marked = rtu_frame(kBusAddress, 0x01, 1, {0x00}, {0x01});
  const auto quiet_effect = poll_coil(quiet);
  const auto marked_effect = poll_coil(marked);
  ASSERT_TRUE(quiet_effect.armed);
  ASSERT_TRUE(marked_effect.armed);
  EXPECT_EQ(quiet_effect.offset, 24);
  EXPECT_EQ(quiet_effect.effect, marked_effect.effect);
}

TEST(ModbusSwitchPayloadBounds, ShortDiscreteInputIgnoresBytesPastTheFrame) {
  const auto quiet = rtu_frame(kBusAddress, 0x02, 1, {0x00}, {0x00});
  const auto marked = rtu_frame(kBusAddress, 0x02, 1, {0x00}, {0x01});
  const auto quiet_effect = poll_discrete(quiet);
  const auto marked_effect = poll_discrete(marked);
  ASSERT_TRUE(quiet_effect.armed);
  ASSERT_TRUE(marked_effect.armed);
  EXPECT_EQ(quiet_effect.function, 0x02);
  EXPECT_EQ(quiet_effect.offset, 24);
  EXPECT_EQ(quiet_effect.effect, marked_effect.effect);
}

TEST(ModbusSwitchPayloadBounds, EmptyPayloadDoesNotFault) {
  EXPECT_EXIT(
      {
        const auto quiet = poll_holding(rtu_frame(kBusAddress, 0x03, 0, {}, {0x00}));
        const auto marked = poll_holding(rtu_frame(kBusAddress, 0x03, 0, {}, {0xFF}));
        if (!quiet.armed || !marked.armed || quiet.effect != marked.effect)
          exit(1);
        exit(0);
      },
      ::testing::ExitedWithCode(0), "");
  EXPECT_EXIT(
      {
        const auto quiet = poll_coil(rtu_frame(kBusAddress, 0x01, 0, {}, {0x00}));
        const auto marked = poll_coil(rtu_frame(kBusAddress, 0x01, 0, {}, {0xFF}));
        if (!quiet.armed || !marked.armed || quiet.effect != marked.effect)
          exit(1);
        exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

}  // namespace esphome::modbus_controller::testing
