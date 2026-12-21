#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <vector>

#include "esphome/components/uponor_smatrix/uponor_smatrix.h"
#include "esphome/components/uart/uart_component.h"
#include "esphome/core/application.h"
#include "esphome/core/helpers.h"

namespace esphome::uponor_smatrix::testing {

namespace {

constexpr uint32_t DEVICE_ADDRESS = 0xA1B2C3D4;
// Shorter than the 50 ms silence that loop() uses to drop a partial frame.
constexpr uint32_t CHUNK_GAP_MS = 10;
constexpr size_t CHUNK_BYTES = 48;
// Default ESP32 loop task stack. esphome/components/esp32/__init__.py
// (CONF_LOOP_TASK_STACK_SIZE, minimum 8192) and the static loop task in
// esphome/components/esp32/core.cpp.
constexpr size_t LOOP_TASK_STACK_BYTES = 8192;

// Same acceptance rule as UponorSmatrixComponent::parse_byte_().
bool checksum_matches(const uint8_t *data, size_t size) {
  if (size < 7 || size - 2 > 0xFFFF)
    return false;
  const uint16_t claimed = encode_uint16(data[size - 1], data[size - 2]);
  const uint16_t computed = crc16(data, static_cast<uint16_t>(size - 2));
  return claimed == computed;
}

bool only_final_checksum_matches(const std::vector<uint8_t> &frame) {
  if (!checksum_matches(frame.data(), frame.size()))
    return false;
  for (size_t size = 7; size < frame.size(); size++) {
    if (checksum_matches(frame.data(), size))
      return false;
  }
  return true;
}

// Address, record triples, then the CRC-16 the parser checks. No shorter prefix is a valid frame.
std::vector<uint8_t> checksum_frame(size_t records) {
  for (uint16_t attempt = 0; attempt < 16; attempt++) {
    std::vector<uint8_t> bytes;
    bytes.reserve(6 + 3 * records);
    auto add = [&bytes](uint8_t byte) {
      bytes.push_back(byte);
      if (checksum_matches(bytes.data(), bytes.size()))
        bytes.back() = static_cast<uint8_t>(byte ^ 0x01);
    };
    add(static_cast<uint8_t>(DEVICE_ADDRESS >> 24));
    add(static_cast<uint8_t>(DEVICE_ADDRESS >> 16));
    add(static_cast<uint8_t>(DEVICE_ADDRESS >> 8));
    add(static_cast<uint8_t>(DEVICE_ADDRESS));
    for (size_t i = 0; i < records; i++) {
      const uint16_t value = (i == 0) ? static_cast<uint16_t>(0x0100 + attempt) : static_cast<uint16_t>(i);
      add(i == 0 ? UPONOR_ID_ROOM_TEMP : static_cast<uint8_t>(i));
      add(static_cast<uint8_t>(value >> 8));
      add(static_cast<uint8_t>(value));
    }
    if (bytes.size() > 0xFFFF)
      return {};
    const uint16_t crc = crc16(bytes.data(), static_cast<uint16_t>(bytes.size()));
    bytes.push_back(static_cast<uint8_t>(crc));
    if (checksum_matches(bytes.data(), bytes.size()))
      continue;
    bytes.push_back(static_cast<uint8_t>(crc >> 8));
    if (only_final_checksum_matches(bytes))
      return bytes;
  }
  return {};
}

// Decoded records are wider than the 3-byte wire triples, and parse_byte_() places one
// UponorSmatrixData per triple on the stack. This many records do not fit in the loop task stack.
size_t records_that_do_not_fit_on_the_loop_stack() {
  return LOOP_TASK_STACK_BYTES / sizeof(UponorSmatrixData) + 1;
}

class MockUARTComponent : public uart::UARTComponent {
 public:
  void push_rx(const uint8_t *data, size_t len) { this->rx_.insert(this->rx_.end(), data, data + len); }

  void write_array(const uint8_t * /*data*/, size_t /*len*/) override {}
  bool read_array(uint8_t *data, size_t len) override {
    if (this->rx_.size() < len)
      return false;
    std::copy(this->rx_.begin(), this->rx_.begin() + len, data);
    this->rx_.erase(this->rx_.begin(), this->rx_.begin() + len);
    return true;
  }
  bool peek_byte(uint8_t *data) override {
    if (this->rx_.empty())
      return false;
    *data = this->rx_.front();
    return true;
  }
  size_t available() override { return this->rx_.size(); }
  uart::UARTFlushResult flush() override { return uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS; }

 protected:
  void check_logger_conflict() override {}

  std::vector<uint8_t> rx_;
};

class RecordingDevice final : public UponorSmatrixDevice {
 public:
  size_t calls{0};
  size_t data_len{0};
  size_t payload_bytes{0};
  uint8_t first_id{0};
  uint16_t first_value{0};
  bool payload_in_calling_frame{false};

  void on_device_data(const UponorSmatrixData *data, size_t len) override {
    this->calls++;
    this->data_len = len;
    this->payload_bytes = len * sizeof(UponorSmatrixData);
    if (len == 0 || data == nullptr)
      return;
    this->first_id = data[0].id;
    this->first_value = data[0].value;
    uint8_t marker;
    const uintptr_t payload = reinterpret_cast<uintptr_t>(data);
    const uintptr_t local = reinterpret_cast<uintptr_t>(&marker);
    const uintptr_t distance = payload > local ? payload - local : local - payload;
    // parse_byte_() builds the array in its own frame, a short distance above this callback.
    this->payload_in_calling_frame = distance < 1024 * 1024;
  }
};

class UponorSmatrixTest : public ::testing::Test {
 protected:
  void SetUp() override {
    this->hub_.set_uart_parent(&this->uart_);
    this->device_.set_address(DEVICE_ADDRESS);
    this->hub_.register_device(&this->device_);
  }

  // Deliver bytes the way the UART driver does: a short chunk per loop pass, with less idle
  // time than the parser's silence window, so a partial frame stays buffered across passes.
  void feed_(const std::vector<uint8_t> &bytes, size_t chunk) {
    uint32_t now = 1000;
    for (size_t offset = 0; offset < bytes.size(); offset += chunk) {
      const size_t len = std::min(chunk, bytes.size() - offset);
      this->uart_.push_rx(bytes.data() + offset, len);
      LoopBlockingGuard guard{nullptr, nullptr, now};
      this->hub_.loop();
      now += CHUNK_GAP_MS;
    }
  }

  MockUARTComponent uart_;
  UponorSmatrixComponent hub_;
  RecordingDevice device_;
};

}  // namespace

TEST_F(UponorSmatrixTest, LegitimateFrameIsDelivered) {
  const std::vector<uint8_t> frame = checksum_frame(1);
  ASSERT_FALSE(frame.empty());
  ASSERT_TRUE(only_final_checksum_matches(frame));

  // One byte per pass. A cap on packet size must still reassemble a normal thermostat frame.
  this->feed_(frame, 1);

  ASSERT_EQ(this->device_.calls, 1u);
  EXPECT_EQ(this->device_.data_len, 1u);
  EXPECT_EQ(this->device_.first_id, frame[4]);
  EXPECT_EQ(this->device_.first_value, encode_uint16(frame[5], frame[6]));
  EXPECT_LT(this->device_.payload_bytes, LOOP_TASK_STACK_BYTES);
}

TEST_F(UponorSmatrixTest, ChecksumValidOversizedFrameIsNotDecodedOntoTheLoopTaskStack) {
  const size_t records = records_that_do_not_fit_on_the_loop_stack();
  const std::vector<uint8_t> frame = checksum_frame(records);
  ASSERT_FALSE(frame.empty());
  ASSERT_EQ(frame.size(), 6 + 3 * records);
  ASSERT_TRUE(only_final_checksum_matches(frame));
  ASSERT_GT(records * sizeof(UponorSmatrixData), LOOP_TASK_STACK_BYTES);

  this->feed_(frame, CHUNK_BYTES);

  if (this->device_.calls != 0) {
    EXPECT_EQ(this->device_.data_len, records);
    EXPECT_EQ(this->device_.first_id, frame[4]);
    EXPECT_EQ(this->device_.first_value, encode_uint16(frame[5], frame[6]));
  }
  EXPECT_LT(this->device_.payload_bytes, LOOP_TASK_STACK_BYTES)
      << "decoded " << this->device_.data_len << " records (" << this->device_.payload_bytes << " bytes)"
      << (this->device_.payload_in_calling_frame ? " in the calling stack frame" : "");
}

}  // namespace esphome::uponor_smatrix::testing
