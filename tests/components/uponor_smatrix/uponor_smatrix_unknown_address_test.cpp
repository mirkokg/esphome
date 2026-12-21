#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "esphome/components/logger/logger.h"
#include "esphome/components/uart/uart_component.h"
#include "esphome/components/uponor_smatrix/uponor_smatrix.h"
#include "esphome/core/application.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

// Retained-heap accounting uses AddressSanitizer's malloc hooks. The unit-test
// runner enables the sanitizer on every platform where its runtime starts.
#ifndef __has_feature
#define __has_feature(x) 0
#endif
#if defined(__SANITIZE_ADDRESS__) || __has_feature(address_sanitizer)
extern "C" int __sanitizer_install_malloc_and_free_hooks(void (*malloc_hook)(const volatile void *, size_t),
                                                         void (*free_hook)(const volatile void *));
#define UPONOR_TEST_HAS_ALLOC_HOOKS 1
#endif

namespace esphome::uponor_smatrix::testing {

namespace {

// Bytes the bus delivered. read_array() copies them out in order, which is the
// contract of the UART drivers: they do not reorder or rewrite a received byte.
class BusUart : public uart::UARTComponent {
 public:
  void append(const uint8_t *data, size_t len) { this->rx_.insert(this->rx_.end(), data, data + len); }

  void write_array(const uint8_t *, size_t) override {}

  bool read_array(uint8_t *data, size_t len) override {
    if (this->rx_.size() - this->pos_ < len)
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

// One configured thermostat. Unknown addresses must not stop this device from
// receiving later samples.
class ProbeDevice : public UponorSmatrixDevice {
 public:
  size_t packets{0};
  uint16_t last_value{0};

  void on_device_data(const UponorSmatrixData *data, size_t data_len) override {
    this->packets++;
    if (data_len > 0)
      this->last_value = data[0].value;
  }
};

// Nine-byte frame: 4 address bytes, one data triple, CRC-16. The same layout
// UponorSmatrixComponent::send() writes, so parse_byte_() accepts it.
std::array<uint8_t, 9> frame_for(uint32_t address, uint16_t value) {
  std::array<uint8_t, 9> frame{};
  for (;;) {
    frame[0] = static_cast<uint8_t>(address >> 24);
    frame[1] = static_cast<uint8_t>(address >> 16);
    frame[2] = static_cast<uint8_t>(address >> 8);
    frame[3] = static_cast<uint8_t>(address);
    frame[4] = UPONOR_ID_ROOM_TEMP;
    frame[5] = static_cast<uint8_t>(value >> 8);
    frame[6] = static_cast<uint8_t>(value);
    const uint16_t crc = crc16(frame.data(), 7);
    frame[7] = static_cast<uint8_t>(crc);
    frame[8] = static_cast<uint8_t>(crc >> 8);

    // A shorter prefix whose trailing bytes happen to be a valid CRC would be
    // consumed early and the rest of the stream would no longer be frames.
    bool prefix_is_frame = false;
    for (size_t len = 7; len < frame.size(); len++) {
      const uint16_t claimed = encode_uint16(frame[len - 1], frame[len - 2]);
      if (claimed == crc16(frame.data(), len - 2))
        prefix_is_frame = true;
    }
    if (!prefix_is_frame)
      return frame;
    value++;
  }
}

#ifdef UPONOR_TEST_HAS_ALLOC_HOOKS
// Open-address table so the hooks never allocate. Pointers are aligned, so 1 is a free tombstone.
constexpr uintptr_t SLOT_EMPTY = 0;
constexpr uintptr_t SLOT_TOMB = 1;
constexpr size_t SLOT_COUNT = 1u << 16;

struct Slot {
  std::atomic<uintptr_t> key{SLOT_EMPTY};
  std::atomic<size_t> size{0};
};

Slot slots[SLOT_COUNT];
std::atomic<bool> tracking{false};
std::atomic<size_t> live_bytes{0};
std::atomic<bool> table_overflow{false};

size_t slot_index(uintptr_t key) {
  key ^= key >> 30;
  key *= 0xbf58476d1ce4e5b9ULL;
  key ^= key >> 27;
  return static_cast<size_t>(key) & (SLOT_COUNT - 1);
}

void on_alloc(const volatile void *ptr, size_t size) {
  if (!tracking.load(std::memory_order_relaxed) || ptr == nullptr)
    return;
  const uintptr_t key = reinterpret_cast<uintptr_t>(ptr);
  size_t index = slot_index(key);
  for (size_t n = 0; n < SLOT_COUNT; n++) {
    uintptr_t expected = slots[index].key.load(std::memory_order_relaxed);
    if (expected == key)
      return;
    if (expected == SLOT_EMPTY || expected == SLOT_TOMB) {
      if (slots[index].key.compare_exchange_strong(expected, key, std::memory_order_relaxed)) {
        slots[index].size.store(size, std::memory_order_relaxed);
        live_bytes.fetch_add(size, std::memory_order_relaxed);
        return;
      }
      continue;
    }
    index = (index + 1) & (SLOT_COUNT - 1);
  }
  table_overflow.store(true, std::memory_order_relaxed);
}

void on_free(const volatile void *ptr) {
  if (ptr == nullptr)
    return;
  const uintptr_t key = reinterpret_cast<uintptr_t>(ptr);
  size_t index = slot_index(key);
  for (size_t n = 0; n < SLOT_COUNT; n++) {
    const uintptr_t cur = slots[index].key.load(std::memory_order_relaxed);
    if (cur == SLOT_EMPTY)
      return;
    if (cur == key) {
      const size_t size = slots[index].size.exchange(0, std::memory_order_relaxed);
      slots[index].key.store(SLOT_TOMB, std::memory_order_relaxed);
      live_bytes.fetch_sub(size, std::memory_order_relaxed);
      return;
    }
    index = (index + 1) & (SLOT_COUNT - 1);
  }
}

const int hooks_installed = __sanitizer_install_malloc_and_free_hooks(on_alloc, on_free);
#endif

// Distinct unknown addresses. A few thousand nine-byte frames are enough to exhaust a
// typical ESP heap when each address is retained, so the flood is that large.
constexpr size_t DISTINCT_UNKNOWN_ADDRESSES = 4096;
// Room for a fixed log or a small ring, and for the receive buffer. Not enough for one
// heap node per unknown address.
constexpr size_t MAX_RETAINED_BYTES = 16 * 1024;
constexpr uint32_t KNOWN_ADDRESS = 0x4E210001;
constexpr uint16_t FINAL_SAMPLE = 0x0B17;
constexpr uint32_t LOOP_TIME_MS = 1000;
constexpr size_t FRAMES_PER_LOOP = 32;

}  // namespace

TEST(UponorSmatrixUnknownAddress, DistinctAddressesDoNotRetainHeapOrDropKnownDevice) {
#ifdef UPONOR_TEST_HAS_ALLOC_HOOKS
  ASSERT_NE(hooks_installed, 0);

  // Info lines for every new address would only add noise; the insert does not depend on them.
  if (logger::global_logger != nullptr)
    logger::global_logger->set_log_level(ESPHOME_LOG_LEVEL_NONE);

  BusUart uart;
  UponorSmatrixComponent hub;
  ProbeDevice probe;
  hub.set_uart_parent(&uart);
  probe.set_parent(&hub);
  probe.set_address(KNOWN_ADDRESS);
  hub.register_device(&probe);

  // The bus buffer's own growth must not be counted as retained unknown-address state.
  // 32 frames of 9 bytes, with spare for the vector's geometric growth.
  std::vector<uint8_t> batch;
  batch.reserve(FRAMES_PER_LOOP * 16);

  tracking.store(true, std::memory_order_relaxed);
  const size_t before = live_bytes.load(std::memory_order_relaxed);

  size_t queued_known = 0;
  for (size_t i = 0; i < DISTINCT_UNKNOWN_ADDRESSES;) {
    batch.clear();
    const size_t end = std::min(i + FRAMES_PER_LOOP, DISTINCT_UNKNOWN_ADDRESSES);
    for (; i < end; i++) {
      // Addresses sit in the upper half so none of them is the configured device.
      const auto frame = frame_for(0xA0000000u + static_cast<uint32_t>(i), 0x0001);
      batch.insert(batch.end(), frame.begin(), frame.end());
    }
    const auto known = frame_for(KNOWN_ADDRESS, static_cast<uint16_t>(queued_known + 1));
    batch.insert(batch.end(), known.begin(), known.end());
    queued_known++;
    uart.append(batch.data(), batch.size());
    LoopBlockingGuard guard{&hub, nullptr, LOOP_TIME_MS};
    hub.loop();
  }

  const auto final_frame = frame_for(KNOWN_ADDRESS, FINAL_SAMPLE);
  uart.append(final_frame.data(), final_frame.size());
  {
    LoopBlockingGuard guard{&hub, nullptr, LOOP_TIME_MS};
    hub.loop();
  }
  queued_known++;

  const size_t after = live_bytes.load(std::memory_order_relaxed);
  const bool overflow = table_overflow.load(std::memory_order_relaxed);
  tracking.store(false, std::memory_order_relaxed);

  ASSERT_FALSE(overflow) << "allocation table filled; the measurement is incomplete";
  ASSERT_GE(after, before);
  // The configured device is still parsed after the flood, on the same loop path.
  EXPECT_EQ(probe.packets, queued_known);
  EXPECT_EQ(probe.last_value, FINAL_SAMPLE);
  // Retained heap must stay bounded no matter how many distinct unknown addresses arrive.
  EXPECT_LT(after - before, MAX_RETAINED_BYTES)
      << "retained " << (after - before) << " bytes after " << DISTINCT_UNKNOWN_ADDRESSES << " unknown addresses";
#else
  GTEST_FAIL() << "This test has to count heap allocations, and AddressSanitizer is not enabled";
#endif
}

}  // namespace esphome::uponor_smatrix::testing
