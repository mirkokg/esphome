#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "esphome/components/logger/logger.h"
#include "esphome/components/uart/uart_component.h"
#include "esphome/components/uponor_smatrix/uponor_smatrix.h"
#include "esphome/core/application.h"
#include "esphome/core/helpers.h"

#ifndef __has_feature
#define __has_feature(x) 0
#endif
#if defined(__SANITIZE_ADDRESS__) || __has_feature(address_sanitizer)
#define UPONOR_TEST_ASAN
extern "C" size_t __sanitizer_get_current_allocated_bytes();
#endif

namespace esphome::uponor_smatrix::testing {

namespace {

// Serves bytes from a buffer reserved before the measurement, so only the hub's own allocations are counted.
class FrameUart : public uart::UARTComponent {
 public:
  void reserve(size_t len) { this->rx_.reserve(len); }
  void append(const uint8_t *data, size_t len) { this->rx_.insert(this->rx_.end(), data, data + len); }

  void write_array(const uint8_t *, size_t) override {}
  bool read_array(uint8_t *data, size_t len) override {
    if (this->available() < len)
      return false;
    std::copy_n(this->rx_.begin() + this->pos_, len, data);
    this->pos_ += len;
    return true;
  }
  size_t available() override { return this->rx_.size() - this->pos_; }
  bool peek_byte(uint8_t *data) override {
    if (this->available() == 0)
      return false;
    *data = this->rx_[this->pos_];
    return true;
  }
  uart::UARTFlushResult flush() override { return uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS; }
  void check_logger_conflict() override {}
#if defined(USE_ESP8266) || defined(USE_ESP32)
  void load_settings(bool dump_config) override {}
#endif

 protected:
  std::vector<uint8_t> rx_;
  size_t pos_{0};
};

class CountingDevice : public UponorSmatrixDevice {
 public:
  size_t packets{0};
  uint16_t last_value{0};
  void on_device_data(const UponorSmatrixData *data, size_t data_len) override {
    this->packets++;
    this->last_value = data[0].value;
  }
};

constexpr uint32_t KNOWN_ADDRESS = 0x110B0001;
constexpr uint32_t LOOP_TIME_MS = 1000;
constexpr size_t FRAMES_PER_LOOP = 32;
// The receive buffer and a fixed list fit easily; one heap node per unknown address does not.
constexpr size_t MAX_RETAINED_BYTES = 1024;

// A frame of `triples` data entries followed by the CRC. The value is bumped until no shorter prefix also ends in a
// valid CRC, which the parser would take as a frame of its own.
std::vector<uint8_t> make_frame(uint32_t address, size_t triples, uint16_t value) {
  for (;; value++) {
    std::vector<uint8_t> frame{static_cast<uint8_t>(address >> 24), static_cast<uint8_t>(address >> 16),
                               static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address)};
    for (size_t i = 0; i < triples; i++) {
      frame.push_back(UPONOR_ID_ROOM_TEMP);
      frame.push_back(static_cast<uint8_t>(value >> 8));
      frame.push_back(static_cast<uint8_t>(value));
    }
    const uint16_t crc = crc16(frame.data(), frame.size());
    frame.push_back(static_cast<uint8_t>(crc));
    frame.push_back(static_cast<uint8_t>(crc >> 8));
    bool early = false;
    for (size_t len = 7; len < frame.size() && !early; len++)
      early = encode_uint16(frame[len - 1], frame[len - 2]) == crc16(frame.data(), len - 2);
    if (!early)
      return frame;
  }
}

struct FloodCase {
  size_t addresses;
  size_t triples;
  size_t rounds;
};

class UponorSmatrixUnknownDevices : public ::testing::TestWithParam<FloodCase> {};

}  // namespace

TEST_P(UponorSmatrixUnknownDevices, FloodOfNewAddressesKeepsHeapBounded) {
#ifdef UPONOR_TEST_ASAN
  const FloodCase flood = GetParam();
  if (logger::global_logger != nullptr)
    logger::global_logger->set_log_level(ESPHOME_LOG_LEVEL_NONE);

  FrameUart uart;
  UponorSmatrixComponent hub;
  CountingDevice device;
  hub.set_uart_parent(&uart);
  device.set_parent(&hub);
  device.set_address(KNOWN_ADDRESS);
  hub.register_device(&device);

  // Build every frame up front so building them is not measured.
  std::vector<std::vector<uint8_t>> batches;
  size_t total = 0;
  size_t known_sent = 0;
  for (size_t round = 0; round < flood.rounds; round++) {
    for (size_t i = 0; i < flood.addresses;) {
      std::vector<uint8_t> batch;
      for (const size_t end = std::min(i + FRAMES_PER_LOOP, flood.addresses); i < end; i++) {
        const auto address = 0x80000000u + static_cast<uint32_t>(round * flood.addresses + i);
        const auto frame = make_frame(address, flood.triples, 1);
        batch.insert(batch.end(), frame.begin(), frame.end());
      }
      const auto known = make_frame(KNOWN_ADDRESS, 1, static_cast<uint16_t>(++known_sent));
      batch.insert(batch.end(), known.begin(), known.end());
      total += batch.size();
      batches.push_back(std::move(batch));
    }
  }
  uart.reserve(total);

  const size_t before = __sanitizer_get_current_allocated_bytes();
  for (const auto &batch : batches) {
    uart.append(batch.data(), batch.size());
    LoopBlockingGuard guard{&hub, nullptr, LOOP_TIME_MS};
    hub.loop();
  }
  const size_t after = __sanitizer_get_current_allocated_bytes();

  EXPECT_EQ(device.packets, known_sent);
  EXPECT_LT(after > before ? after - before : 0, MAX_RETAINED_BYTES)
      << flood.rounds * flood.addresses << " unknown addresses retained " << (after - before) << " bytes";
#else
  GTEST_SKIP() << "Counting heap bytes needs AddressSanitizer";
#endif
}

INSTANTIATE_TEST_SUITE_P(Floods, UponorSmatrixUnknownDevices,
                         ::testing::Values(FloodCase{4096, 1, 1}, FloodCase{20000, 1, 1}, FloodCase{2048, 4, 1},
                                           FloodCase{4096, 1, 3}));

}  // namespace esphome::uponor_smatrix::testing
