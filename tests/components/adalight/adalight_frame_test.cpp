#ifdef USE_HOST

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

#include "esphome/components/adalight/adalight_light_effect.h"
#include "esphome/components/light/addressable_light.h"
#include "esphome/components/light/light_state.h"
#include "esphome/components/uart/uart_component.h"

namespace esphome::adalight::testing {

namespace {

constexpr int STRIP_LEDS = 4;
constexpr size_t STRIP_FRAME_BYTES = 6 + STRIP_LEDS * 3;

class TestableEffect : public AdalightLightEffect {
 public:
  using AdalightLightEffect::AdalightLightEffect;

  size_t frame_capacity() const { return this->frame_.capacity(); }
  size_t frame_size() const { return this->frame_.size(); }
};

// Receive-only UART fed by the test. Records the largest frame buffer the effect held while it was reading.
class RxUart : public uart::UARTComponent {
 public:
  void watch(const TestableEffect *effect) { this->effect_ = effect; }

  void write_array(const uint8_t *data, size_t len) override {}
  bool peek_byte(uint8_t *data) override {
    if (this->offset_ >= this->rx_.size())
      return false;
    *data = this->rx_[this->offset_];
    return true;
  }
  bool read_array(uint8_t *data, size_t len) override {
    if (this->effect_ != nullptr)
      this->max_frame_capacity_ = std::max(this->max_frame_capacity_, this->effect_->frame_capacity());
    if (this->offset_ + len > this->rx_.size())
      return false;
    memcpy(data, this->rx_.data() + this->offset_, len);
    this->offset_ += len;
    return true;
  }
  size_t available() override { return this->rx_.size() - this->offset_; }
  uart::UARTFlushResult flush() override { return uart::UARTFlushResult::UART_FLUSH_RESULT_ASSUMED_SUCCESS; }
  void check_logger_conflict() override {}

  void inject(const std::vector<uint8_t> &bytes) { this->rx_.insert(this->rx_.end(), bytes.begin(), bytes.end()); }
  size_t max_frame_capacity() const { return this->max_frame_capacity_; }

 private:
  const TestableEffect *effect_{nullptr};
  std::vector<uint8_t> rx_;
  size_t offset_{0};
  size_t max_frame_capacity_{0};
};

class Strip : public light::AddressableLight {
 public:
  Strip() : internal_accessor_(nullptr, nullptr, light::ChannelColors{0, 1, 2}, &this->correction_) {
    this->internal_accessor_.set_buffer(this->buffer_.data(), STRIP_LEDS);
    this->accessor_ = &this->internal_accessor_;
  }
  int32_t size() const override { return STRIP_LEDS; }
  void clear_effect_data() override {}
  light::LightTraits get_traits() override { return {}; }
  void write_state(light::LightState *state) override {}
  void attach(light::LightState *state) { this->state_parent_ = state; }

 private:
  std::array<uint8_t, STRIP_LEDS * 4> buffer_{};
  light::CorrectedBufferColorAccessor internal_accessor_;
};

// "Ada", count high, count low, checksum, then 3 bytes per LED. The count field is the LED count minus one.
std::vector<uint8_t> make_frame(uint16_t count_field, size_t payload_bytes, uint8_t fill) {
  const uint8_t hi = count_field >> 8;
  const uint8_t lo = count_field & 0xFF;
  std::vector<uint8_t> bytes{'A', 'd', 'a', hi, lo, static_cast<uint8_t>(hi ^ lo ^ 0x55)};
  bytes.insert(bytes.end(), payload_bytes, fill);
  return bytes;
}

class AdalightFrameTest : public ::testing::Test {
 protected:
  AdalightFrameTest() : state_(&this->strip_) {}

  void SetUp() override {
    this->strip_.attach(&this->state_);
    this->uart_.watch(&this->effect_);
    this->effect_.set_uart_parent(&this->uart_);
    this->effect_.init_internal(&this->state_);
    this->effects_[0] = &this->effect_;
    this->state_.add_effects(this->effects_, 1);
    this->state_.make_call().set_state(true).set_effect(1).set_publish(false).set_save(false).perform();
  }

  void expect_frame_buffer_bounded() {
    EXPECT_LE(this->uart_.max_frame_capacity(), STRIP_FRAME_BYTES);
    EXPECT_LE(this->effect_.frame_capacity(), STRIP_FRAME_BYTES);
    EXPECT_LE(this->effect_.frame_size(), STRIP_FRAME_BYTES);
  }

  RxUart uart_;
  Strip strip_;
  light::LightState state_;
  TestableEffect effect_{"Adalight"};
  light::LightEffect *effects_[1]{};
};

}  // namespace

TEST_F(AdalightFrameTest, StripFrameIsApplied) {
  auto frame = make_frame(STRIP_LEDS - 1, STRIP_LEDS * 3, 0);
  frame[6] = 10;
  frame[7] = 20;
  frame[8] = 30;
  this->uart_.inject(frame);
  this->state_.loop();

  EXPECT_EQ(this->strip_[0].get(), Color(10, 20, 30));
  EXPECT_EQ(this->effect_.frame_size(), 0u);
  this->expect_frame_buffer_bounded();
}

TEST_F(AdalightFrameTest, LargestCountDoesNotGrowFrameBuffer) {
  for (uint16_t count_field : {0xFFFE, 0xFFFF}) {
    this->uart_.inject(make_frame(count_field, 4096, 0x5A));
    this->state_.loop();
    this->expect_frame_buffer_bounded();
  }
}

TEST_F(AdalightFrameTest, LongerFramePaintsStripAndKeepsSync) {
  constexpr int frame_leds = 100;
  this->uart_.inject(make_frame(frame_leds - 1, frame_leds * 3, 0x11));
  this->state_.loop();

  for (int led = 0; led < STRIP_LEDS; led++)
    EXPECT_EQ(this->strip_[led].get(), Color(0x11, 0x11, 0x11));
  EXPECT_EQ(this->effect_.frame_size(), 0u);
  this->expect_frame_buffer_bounded();

  // The next frame starts right after the discarded payload.
  this->uart_.inject(make_frame(STRIP_LEDS - 1, STRIP_LEDS * 3, 0x22));
  this->state_.loop();
  EXPECT_EQ(this->strip_[0].get(), Color(0x22, 0x22, 0x22));
  this->expect_frame_buffer_bounded();
}

TEST_F(AdalightFrameTest, LongerFrameSplitAcrossLoopsIsAppliedOnce) {
  constexpr int frame_leds = 50;
  const auto frame = make_frame(frame_leds - 1, frame_leds * 3, 0x33);
  const size_t half = frame.size() / 2;

  this->uart_.inject({frame.begin(), frame.begin() + half});
  this->state_.loop();
  EXPECT_NE(this->strip_[0].get(), Color(0x33, 0x33, 0x33));

  this->uart_.inject({frame.begin() + half, frame.end()});
  this->state_.loop();
  EXPECT_EQ(this->strip_[0].get(), Color(0x33, 0x33, 0x33));
  EXPECT_EQ(this->effect_.frame_size(), 0u);
  this->expect_frame_buffer_bounded();
}

}  // namespace esphome::adalight::testing

#endif  // USE_HOST
