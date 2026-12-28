#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <new>
#include <string>
#include <vector>

#include "esphome/components/api/proto.h"
#include "esphome/components/infrared/infrared.h"
#include "esphome/components/remote_base/remote_base.h"
#include "esphome/core/alloc_helpers.h"
#include "esphome/core/application.h"

namespace esphome::ir_rf_base::testing {

static constexpr int32_t MAX_TIMING_US = 500000;
static constexpr uint32_t MAX_REPEAT_COUNT = 100;

class RecordingTransmitter : public remote_base::RemoteTransmitterBase {
 public:
  RecordingTransmitter() : remote_base::RemoteTransmitterBase(nullptr) {}

  void reset() {
    this->called_ = false;
    this->send_times_ = 0;
    this->data_.clear();
  }

  bool called() const { return this->called_; }
  uint32_t send_times() const { return this->send_times_; }
  const std::vector<int32_t> &data() const { return this->data_; }

 protected:
  void send_internal(uint32_t send_times, uint32_t /*send_wait*/) override {
    this->called_ = true;
    this->send_times_ = send_times;
    this->data_ = this->temp_.get_data();
  }

  bool called_{false};
  uint32_t send_times_{0};
  std::vector<int32_t> data_;
};

static RecordingTransmitter transmitter;
static infrared::Infrared *entity = nullptr;

static bool transmit_packed(const std::vector<int32_t> &timings, uint32_t repeat) {
  std::vector<uint8_t> packed;
  for (int32_t timing : timings) {
    uint32_t value = api::encode_zigzag32(timing);
    while (value > 0x7F) {
      packed.push_back(static_cast<uint8_t>(value | 0x80));
      value >>= 7;
    }
    packed.push_back(static_cast<uint8_t>(value));
  }
  auto call = entity->make_call();
  call.set_raw_timings_packed(packed.data(), static_cast<uint16_t>(packed.size()),
                              static_cast<uint16_t>(timings.size()));
  call.set_repeat_count(repeat);
  return call.perform();
}

static bool transmit_base64(const std::vector<int32_t> &timings, uint32_t repeat) {
  std::vector<uint8_t> bytes;
  for (int32_t timing : timings) {
    const auto bits = static_cast<uint32_t>(timing);
    for (int shift = 0; shift < 32; shift += 8)
      bytes.push_back(static_cast<uint8_t>(bits >> shift));
  }
  const std::string encoded = base64_encode(bytes);  // NOLINT
  auto call = entity->make_call();
  call.set_raw_timings_base64url(encoded);
  call.set_repeat_count(repeat);
  return call.perform();
}

static bool transmit_vector(const std::vector<int32_t> &timings, uint32_t repeat) {
  auto call = entity->make_call();
  call.set_raw_timings(timings);
  call.set_repeat_count(repeat);
  return call.perform();
}

class TransmitLimitsTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    entity = app_lists::APP_INFRARED_LIST[0];
    // codegen only reserves the storage; the test main never runs the generated constructor
    new (entity) infrared::Infrared();
    entity->set_transmitter(&transmitter);
  }

  void SetUp() override {
    transmitter.reset();
    // a full minute since the previous test refills the shared air time credit
    loop_time_ms += 60000;
    set_loop_time(loop_time_ms);
  }

  static void set_loop_time(uint32_t now_ms) { LoopBlockingGuard guard{nullptr, nullptr, now_ms}; }

  static inline uint32_t loop_time_ms = 0;
};

TEST_F(TransmitLimitsTest, ShortFrameSends) {
  const std::vector<int32_t> timings{9000, -4500, 560, -1690, 560};
  EXPECT_TRUE(transmit_packed(timings, 3));
  EXPECT_EQ(transmitter.send_times(), 3u);
  EXPECT_EQ(transmitter.data(), timings);
}

TEST_F(TransmitLimitsTest, ZeroRepeatSendsOnce) {
  EXPECT_TRUE(transmit_vector({1000, -1000}, 0));
  EXPECT_EQ(transmitter.send_times(), 1u);
}

TEST_F(TransmitLimitsTest, TimingAtLimitSends) {
  EXPECT_TRUE(transmit_base64({MAX_TIMING_US, -MAX_TIMING_US}, 1));
  EXPECT_TRUE(transmitter.called());
}

TEST_F(TransmitLimitsTest, TimingAboveLimitIsRefused) {
  static constexpr int32_t TOO_LONG[] = {MAX_TIMING_US + 1, -MAX_TIMING_US - 1, -2000000,
                                         std::numeric_limits<int32_t>::max(), std::numeric_limits<int32_t>::min()};
  for (int32_t timing : TOO_LONG) {
    SCOPED_TRACE(timing);
    EXPECT_FALSE(transmit_packed({timing}, 1));
    EXPECT_FALSE(transmit_base64({timing}, 1));
    EXPECT_FALSE(transmit_vector({560, timing}, 1));
    EXPECT_FALSE(transmitter.called());
  }
}

TEST_F(TransmitLimitsTest, RepeatCountAtLimitSends) {
  EXPECT_TRUE(transmit_packed({1000, -1000}, MAX_REPEAT_COUNT));
  EXPECT_EQ(transmitter.send_times(), MAX_REPEAT_COUNT);
}

TEST_F(TransmitLimitsTest, RepeatCountAboveLimitIsRefused) {
  EXPECT_FALSE(transmit_packed({1000, -1000}, MAX_REPEAT_COUNT + 1));
  EXPECT_FALSE(transmit_base64({1000, -1000}, std::numeric_limits<uint32_t>::max()));
  EXPECT_FALSE(transmit_vector({1}, 1000000000));
  EXPECT_FALSE(transmitter.called());
}

TEST_F(TransmitLimitsTest, AirTimeAtLimitSends) {
  // ten pulses at the timing limit, 5 s in total
  EXPECT_TRUE(transmit_base64(std::vector<int32_t>(10, MAX_TIMING_US), 1));
  set_loop_time(loop_time_ms + 20000);
  EXPECT_TRUE(transmit_packed(std::vector<int32_t>(2, MAX_TIMING_US), 5));
}

TEST_F(TransmitLimitsTest, AirTimeAboveLimitIsRefused) {
  std::vector<int32_t> frame(10, MAX_TIMING_US);
  frame.push_back(-1);
  EXPECT_FALSE(transmit_base64(frame, 1));
  EXPECT_FALSE(transmit_base64(std::vector<int32_t>(20, MAX_TIMING_US), 20));
  EXPECT_FALSE(transmit_packed({MAX_TIMING_US, -MAX_TIMING_US}, 6));
  EXPECT_FALSE(transmit_vector({100000, -100000}, 26));
  EXPECT_FALSE(transmitter.called());
}

TEST_F(TransmitLimitsTest, BackToBackRequestsShareTheAirTime) {
  const std::vector<int32_t> frame(10, MAX_TIMING_US);
  EXPECT_TRUE(transmit_packed(frame, 1));
  // later requests in the same loop pass find the air time used up
  transmitter.reset();
  for (int i = 0; i < 10; i++)
    EXPECT_FALSE(transmit_packed(frame, 1));
  EXPECT_FALSE(transmit_packed({1000}, 1));
  EXPECT_FALSE(transmitter.called());
  // it refills at a quarter of the time that passes
  set_loop_time(loop_time_ms + 4000);
  EXPECT_TRUE(transmit_packed({MAX_TIMING_US, -MAX_TIMING_US}, 1));
  EXPECT_FALSE(transmit_packed({1000}, 1));
  set_loop_time(loop_time_ms + 24000);
  EXPECT_TRUE(transmit_packed(frame, 1));
}

}  // namespace esphome::ir_rf_base::testing
