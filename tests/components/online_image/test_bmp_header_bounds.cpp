#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "esphome/components/http_request/http_request.h"
#include "esphome/components/online_image/online_image.h"
#include "esphome/core/color.h"

namespace esphome::online_image::testing {
namespace {

constexpr uint8_t OUTSIDE_B = 0x11;
constexpr uint8_t OUTSIDE_G = 0x22;
constexpr uint8_t OUTSIDE_R = 0x33;
constexpr size_t DOWNLOAD_BUFFER = 4096;
constexpr size_t PALETTE_AT = 512;
constexpr size_t SHORT_DOWNLOAD = 20;

void put_u32(uint8_t *p, uint32_t value) {
  p[0] = value & 0xFF;
  p[1] = (value >> 8) & 0xFF;
  p[2] = (value >> 16) & 0xFF;
  p[3] = (value >> 24) & 0xFF;
}

// 1x1 8-bit BMP laid out in a buffer the size of the download allocation.
// The decoder is only supposed to see the first `claimed` bytes; the color at
// `palette_at` is past that length and stands in for a neighboring heap byte.
std::vector<uint8_t> bmp_with_outside_palette(size_t claimed, size_t palette_at, uint32_t header_size,
                                              uint32_t data_offset) {
  std::vector<uint8_t> bmp(DOWNLOAD_BUFFER, 0);
  bmp[0] = 'B';
  bmp[1] = 'M';
  put_u32(&bmp[2], static_cast<uint32_t>(claimed));
  put_u32(&bmp[10], data_offset);
  put_u32(&bmp[14], header_size);
  put_u32(&bmp[18], 1);
  put_u32(&bmp[22], 1);
  bmp[26] = 1;
  bmp[28] = 8;
  put_u32(&bmp[46], 1);
  if (static_cast<size_t>(data_offset) < bmp.size())
    bmp[data_offset] = 0;
  if (palette_at + 3 < bmp.size()) {
    bmp[palette_at] = OUTSIDE_B;
    bmp[palette_at + 1] = OUTSIDE_G;
    bmp[palette_at + 2] = OUTSIDE_R;
  }
  return bmp;
}

class FakeContainer : public http_request::HttpContainer {
 public:
  FakeContainer(std::vector<uint8_t> body, size_t available)
      : body_(std::move(body)), available_(std::min(available, this->body_.size())) {
    this->status_code = 200;
    this->content_length = this->body_.size();
  }

  int read(uint8_t *buf, size_t max_len) override {
    size_t len = std::min(max_len, this->available_ - this->bytes_read_);
    std::memcpy(buf, this->body_.data() + this->bytes_read_, len);
    this->bytes_read_ += len;
    return static_cast<int>(len);
  }
  void end() override {}

 protected:
  std::vector<uint8_t> body_;
  size_t available_;
};

class FakeHttpRequest : public http_request::HttpRequestComponent {
 public:
  std::shared_ptr<http_request::HttpContainer> next;

 protected:
  std::shared_ptr<http_request::HttpContainer> perform(const char *url, const char *method, const std::string &body,
                                                       const std::vector<http_request::Header> &request_headers,
                                                       const std::vector<std::string> &collect_headers,
                                                       uint32_t timeout) override {
    return std::move(this->next);
  }
};

class OnlineImageBmpBounds : public ::testing::Test {
 protected:
  std::unique_ptr<OnlineImage> make_image_() {
    auto image =
        std::make_unique<OnlineImage>("http://example.com/image.bmp", 0, 0, runtime_image::BMP, image::IMAGE_TYPE_RGB,
                                      image::TRANSPARENCY_OPAQUE, nullptr, DOWNLOAD_BUFFER);
    image->set_progressive_display(true);
    image->set_parent(&this->http_);
    image->add_on_finished_callback([this](bool) { this->finished_++; });
    image->add_on_error_callback([this]() { this->errors_++; });
    return image;
  }

  FakeHttpRequest http_;
  int finished_{0};
  int errors_{0};
};

bool shows_outside_color(OnlineImage &image) {
  if (image.get_width() <= 0 || image.get_height() <= 0)
    return false;
  const Color pixel = image.get_pixel(0, 0);
  return pixel.r == OUTSIDE_R && pixel.g == OUTSIDE_G && pixel.b == OUTSIDE_B;
}

void run_download(OnlineImage &image, FakeHttpRequest &http, std::vector<uint8_t> body) {
  const size_t length = body.size();
  http.next = std::make_shared<FakeContainer>(std::move(body), length);
  image.update();
  for (int i = 0; i < 6; i++)
    image.loop();
}

// The download buffer is larger than one response. A later response is shorter than
// the DIB and the color table, but bytes left in the allocation from the previous
// response are what an unchecked read would draw.
TEST_F(OnlineImageBmpBounds, ShortDownloadDoesNotDrawPalettePastItsBytes) {
  constexpr uint32_t header_size = PALETTE_AT - 14;
  std::vector<uint8_t> full = bmp_with_outside_palette(SHORT_DOWNLOAD, PALETTE_AT, header_size, /*data_offset=*/16);
  // Plant the neighboring bytes, then fail the response before the decoder parses a BMP.
  std::vector<uint8_t> plant = full;
  plant[0] = 'X';
  plant[1] = 'X';
  auto image = this->make_image_();
  run_download(*image, this->http_, std::move(plant));
  ASSERT_EQ(this->finished_, 0);
  ASSERT_GE(this->errors_, 1);
  ASSERT_FALSE(shows_outside_color(*image));

  this->finished_ = 0;
  this->errors_ = 0;
  std::vector<uint8_t> attack(full.begin(), full.begin() + SHORT_DOWNLOAD);
  run_download(*image, this->http_, std::move(attack));

  EXPECT_EQ(this->finished_, 0);
  EXPECT_GE(this->errors_, 1);
  EXPECT_FALSE(shows_outside_color(*image));
}

// A server sends a short BMP whose header-size field is about one megabyte.
// The download buffer cannot hold that palette; decoding must fail closed.
TEST_F(OnlineImageBmpBounds, MegabyteHeaderFromDownloadIsRejected) {
  constexpr size_t claimed = 64;
  constexpr uint32_t header_size = 1u << 20;
  std::vector<uint8_t> bmp(claimed, 0);
  bmp[0] = 'B';
  bmp[1] = 'M';
  put_u32(&bmp[2], static_cast<uint32_t>(claimed));
  put_u32(&bmp[10], 54);
  put_u32(&bmp[14], header_size);
  put_u32(&bmp[18], 1);
  put_u32(&bmp[22], 1);
  bmp[26] = 1;
  bmp[28] = 8;
  put_u32(&bmp[46], 1);
  bmp[54] = 0;

  auto image = this->make_image_();
  run_download(*image, this->http_, std::move(bmp));

  EXPECT_EQ(this->finished_, 0);
  EXPECT_GE(this->errors_, 1);
  EXPECT_FALSE(shows_outside_color(*image));
}

}  // namespace
}  // namespace esphome::online_image::testing
