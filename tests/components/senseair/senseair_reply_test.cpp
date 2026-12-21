#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <fcntl.h>
#include <stdlib.h>
#include <string>
#include <termios.h>
#include <unistd.h>

#include "esphome/components/senseair/senseair.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/uart/uart_component_host.h"
#include "esphome/core/helpers.h"

namespace esphome::senseair::testing {

namespace {

constexpr size_t REPLY_LENGTH = 13;
// Four input registers: the CO2 word is the last of them, at bytes 9 and 10 of a 13-byte reply.
constexpr uint8_t LENGTH_OF_FOUR_REGISTERS = 8;
constexpr size_t CO2_OFFSET = 9;

using Reply = std::array<uint8_t, REPLY_LENGTH>;

// Header, one length byte, eight data bytes, then the CRC of the first 11 bytes in the last two.
// That is the checksum SenseAirComponent::update compares, so a length other than 8 still matches.
Reply reply_with_length(uint8_t length) {
  Reply reply{};
  reply[0] = 0xFE;
  reply[1] = 0x04;
  reply[2] = length;
  // Status word. Bit 5 is the out-of-range flag, which is left clear so a 0 ppm result is not dropped.
  reply[3] = 0x00;
  reply[4] = 0x01;
  reply[5] = 0x11;
  reply[6] = 0x22;
  reply[7] = 0x33;
  reply[8] = 0x44;
  reply[9] = 0x01;
  reply[10] = 0x90;
  put_le16(reply.data() + 11, crc16(reply.data(), 11));
  return reply;
}

// True when `state` is a 16-bit value taken from two adjacent bytes of `reply`.
bool reading_is_inside_reply(float state, const Reply &reply) {
  if (!std::isfinite(state) || state < 0.0f || state > 65535.0f)
    return false;
  const auto reading = static_cast<uint16_t>(state);
  if (static_cast<float>(reading) != state)
    return false;
  const uint8_t hi = static_cast<uint8_t>(reading >> 8);
  const uint8_t lo = static_cast<uint8_t>(reading);
  for (size_t i = 0; i + 1 < reply.size(); i++) {
    if (reply[i] == hi && reply[i + 1] == lo)
      return true;
  }
  return false;
}

// Host UART on one end of a pseudoterminal. Bytes written to the master are what read_array() copies,
// and it copies only the length the caller asks for.
class ReplyPort {
 public:
  ReplyPort() {
    this->master_ = ::posix_openpt(O_RDWR | O_NOCTTY);
    if (this->master_ < 0)
      return;
    if (::grantpt(this->master_) != 0 || ::unlockpt(this->master_) != 0) {
      ::close(this->master_);
      this->master_ = -1;
      return;
    }
    const char *name = ::ptsname(this->master_);
    if (name == nullptr) {
      ::close(this->master_);
      this->master_ = -1;
      return;
    }
    this->slave_name_ = name;
    termios options{};
    if (::tcgetattr(this->master_, &options) == 0) {
      ::cfmakeraw(&options);
      ::tcsetattr(this->master_, TCSANOW, &options);
    }
    ::fcntl(this->master_, F_SETFL, O_NONBLOCK);
  }

  ~ReplyPort() {
    if (this->master_ >= 0)
      ::close(this->master_);
  }

  bool open() const { return this->master_ >= 0; }
  const std::string &slave_name() const { return this->slave_name_; }

  bool write_reply(const Reply &reply) {
    const ssize_t wrote = ::write(this->master_, reply.data(), reply.size());
    return wrote == static_cast<ssize_t>(reply.size());
  }

  // Drop what the component transmitted so a later write on the slave cannot fill the pty.
  void drain() {
    uint8_t buf[64];
    while (::read(this->master_, buf, sizeof(buf)) > 0) {
    }
  }

 private:
  int master_{-1};
  std::string slave_name_;
};

class SenseAirReplyTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(this->port_.open());
    this->uart_.set_name(this->port_.slave_name());
    this->uart_.set_baud_rate(9600);
    this->uart_.set_data_bits(8);
    this->uart_.set_stop_bits(1);
    this->uart_.set_parity(uart::UART_CONFIG_PARITY_NONE);
    this->uart_.setup();
    ASSERT_FALSE(this->uart_.is_failed());

    this->sut_.set_uart_parent(&this->uart_);
    this->sut_.set_co2_sensor(&this->co2_);
    this->co2_.add_on_state_callback([this](float state) {
      this->published_count_++;
      this->published_value_ = state;
    });
  }

  // Returns false when the reply could not be queued. update() is then not called.
  bool feed_(const Reply &reply) {
    this->published_count_ = 0;
    this->published_value_ = NAN;
    if (!this->port_.write_reply(reply))
      return false;
    this->sut_.update();
    this->port_.drain();
    return true;
  }

  ReplyPort port_;
  uart::HostUartComponent uart_;
  SenseAirComponent sut_;
  sensor::Sensor co2_;
  int published_count_{0};
  float published_value_{NAN};
};

}  // namespace

// The poller asks for four registers. The CO2 word in that reply is published to subscribers.
TEST_F(SenseAirReplyTest, PublishesCarbonDioxideFromInsideTheReply) {
  const Reply reply = reply_with_length(LENGTH_OF_FOUR_REGISTERS);
  ASSERT_TRUE(this->feed_(reply));

  ASSERT_EQ(this->published_count_, 1);
  EXPECT_EQ(static_cast<uint16_t>(this->published_value_), encode_uint16(reply[CO2_OFFSET], reply[CO2_OFFSET + 1]));
  EXPECT_FALSE(this->sut_.status_has_warning());
}

// A length above 10 still has a matching checksum, and response[length + 1] is past the 13-byte reply.
// Subscribers may receive a value only when both of its bytes sit inside the reply that was read.
TEST_F(SenseAirReplyTest, OverlongLengthDoesNotPublishBytesOutsideTheReply) {
  const Reply good = reply_with_length(LENGTH_OF_FOUR_REGISTERS);
  ASSERT_TRUE(this->feed_(good));
  ASSERT_EQ(this->published_count_, 1) << "the UART reply path did not run";

  static constexpr uint8_t LENGTHS[] = {11, 12, 13, 20, 255};
  for (const uint8_t length : LENGTHS) {
    const Reply reply = reply_with_length(length);
    ASSERT_TRUE(this->feed_(reply)) << "length " << static_cast<int>(length);
    if (this->published_count_ == 0)
      continue;
    EXPECT_TRUE(reading_is_inside_reply(this->published_value_, reply))
        << "length " << static_cast<int>(length) << " published " << this->published_value_
        << ", which is not two adjacent bytes of the 13-byte reply";
  }
}

}  // namespace esphome::senseair::testing
