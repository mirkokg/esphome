#include <gtest/gtest.h>

#include <sys/mman.h>
#include <unistd.h>

#include <cstdint>
#include <cstring>
#include <vector>

#include "esphome/components/runtime_image/runtime_image.h"
#include "esphome/core/color.h"

namespace esphome::runtime_image::testing {
namespace {

constexpr uint8_t OUTSIDE_B = 0x11;
constexpr uint8_t OUTSIDE_G = 0x22;
constexpr uint8_t OUTSIDE_R = 0x33;

void put_u32(uint8_t *p, uint32_t value) {
  p[0] = value & 0xFF;
  p[1] = (value >> 8) & 0xFF;
  p[2] = (value >> 16) & 0xFF;
  p[3] = (value >> 24) & 0xFF;
}

// 1x1 8-bit BMP. `claimed` is the length the decoder is told it may read.
// Fields and the outside color may sit past that length when `storage` is larger.
void write_bmp(std::vector<uint8_t> &storage, uint32_t header_size, uint32_t data_offset, size_t claimed,
               uint32_t colors, uint8_t index, uint8_t b, uint8_t g, uint8_t r) {
  if (storage.size() < claimed)
    storage.resize(claimed, 0);
  storage[0] = 'B';
  storage[1] = 'M';
  put_u32(&storage[2], static_cast<uint32_t>(claimed));
  put_u32(&storage[10], data_offset);
  put_u32(&storage[14], header_size);
  put_u32(&storage[18], 1);
  put_u32(&storage[22], 1);
  storage[26] = 1;
  storage[28] = 8;
  put_u32(&storage[30], 0);
  put_u32(&storage[46], colors);
  if (static_cast<size_t>(data_offset) + 4 <= storage.size())
    storage[data_offset] = index;
  const size_t palette = static_cast<size_t>(14) + header_size + static_cast<size_t>(index) * 4;
  if (palette + 4 <= storage.size()) {
    storage[palette] = b;
    storage[palette + 1] = g;
    storage[palette + 2] = r;
    storage[palette + 3] = 0;
  }
}

struct DecodeOutcome {
  int consumed{0};
  bool finished{false};
  int width{0};
  int height{0};
  Color pixel{};
};

DecodeOutcome decode_bmp(uint8_t *data, size_t claimed) {
  RuntimeImage image(BMP, image::IMAGE_TYPE_RGB, image::TRANSPARENCY_OPAQUE);
  image.set_progressive_display(true);
  DecodeOutcome out;
  if (!image.begin_decode(claimed, BMP)) {
    out.consumed = -1;
    return out;
  }
  out.consumed = image.feed_data(data, claimed);
  out.finished = image.is_decode_finished();
  out.width = image.get_width();
  out.height = image.get_height();
  if (out.width > 0 && out.height > 0)
    out.pixel = image.get_pixel(0, 0);
  if (out.finished)
    image.end_decode();
  return out;
}

bool used_outside_color(const DecodeOutcome &out) {
  return out.pixel.r == OUTSIDE_R && out.pixel.g == OUTSIDE_G && out.pixel.b == OUTSIDE_B;
}

// Bytes the caller may read end at a page boundary. The next page cannot be read.
struct TailGuard {
  uint8_t *map{nullptr};
  size_t map_len{0};
  uint8_t *data{nullptr};
  size_t claimed{0};

  explicit TailGuard(size_t logical) : claimed(logical) {
    const long page = sysconf(_SC_PAGESIZE);
    this->map_len = static_cast<size_t>(page) * 2;
    this->map = static_cast<uint8_t *>(
        mmap(nullptr, this->map_len, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
    if (this->map == MAP_FAILED) {
      this->map = nullptr;
      return;
    }
    if (mprotect(this->map + page, static_cast<size_t>(page), PROT_NONE) != 0) {
      munmap(this->map, this->map_len);
      this->map = nullptr;
      return;
    }
    this->data = this->map + page - static_cast<long>(logical);
  }

  ~TailGuard() {
    if (this->map != nullptr)
      munmap(this->map, this->map_len);
  }
};

// The page that contains `fault_index` cannot be read. Bytes before that page can.
struct PageGuard {
  uint8_t *map{nullptr};
  size_t map_len{0};

  explicit PageGuard(size_t fault_index) {
    const long page = sysconf(_SC_PAGESIZE);
    const size_t protect = fault_index & ~static_cast<size_t>(page - 1);
    this->map_len = protect + static_cast<size_t>(page);
    this->map = static_cast<uint8_t *>(
        mmap(nullptr, this->map_len, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
    if (this->map == MAP_FAILED) {
      this->map = nullptr;
      return;
    }
    if (mprotect(this->map + protect, static_cast<size_t>(page), PROT_NONE) != 0) {
      munmap(this->map, this->map_len);
      this->map = nullptr;
    }
  }

  ~PageGuard() {
    if (this->map != nullptr)
      munmap(this->map, this->map_len);
  }
};

TEST(BmpHeaderBounds, ValidEightBitImageDecodes) {
  std::vector<uint8_t> bmp(62, 0);
  write_bmp(bmp, 40, 58, bmp.size(), 1, 0, 0x10, 0x20, 0x30);
  const DecodeOutcome out = decode_bmp(bmp.data(), bmp.size());
  EXPECT_GT(out.consumed, 0);
  EXPECT_TRUE(out.finished);
  EXPECT_EQ(out.width, 1);
  EXPECT_EQ(out.height, 1);
  EXPECT_EQ(out.pixel.r, 0x30);
  EXPECT_EQ(out.pixel.g, 0x20);
  EXPECT_EQ(out.pixel.b, 0x10);
}

// Header size is the usual 40 bytes, but the color table starts past the length
// the caller supplied. Those bytes must not become the drawn color.
TEST(BmpHeaderBounds, PalettePastSuppliedLengthIsNotDrawn) {
  constexpr size_t kClaimed = 54;  // pixel row ends at byte 53; palette starts at 54
  std::vector<uint8_t> storage(kClaimed + 4, 0);
  write_bmp(storage, 40, 50, kClaimed, 1, 0, OUTSIDE_B, OUTSIDE_G, OUTSIDE_R);
  const DecodeOutcome out = decode_bmp(storage.data(), kClaimed);
  EXPECT_FALSE(out.finished);
  EXPECT_FALSE(used_outside_color(out)) << "consumed " << out.consumed;
}

// A zero color count means 256 entries. The last entry sits past the supplied length.
TEST(BmpHeaderBounds, ColorTableThatExtendsPastBufferIsNotDrawn) {
  constexpr uint32_t kHeader = 40;
  constexpr size_t kPalette = 14 + kHeader;
  constexpr size_t kLast = kPalette + 255 * 4;
  constexpr size_t kClaimed = kLast;  // first byte of the last entry is already outside
  std::vector<uint8_t> storage(kLast + 4, 0);
  write_bmp(storage, kHeader, 50, kClaimed, 0, 255, OUTSIDE_B, OUTSIDE_G, OUTSIDE_R);
  const DecodeOutcome out = decode_bmp(storage.data(), kClaimed);
  EXPECT_FALSE(out.finished);
  EXPECT_FALSE(used_outside_color(out)) << "consumed " << out.consumed;
}

// The length is only a short header, and the color the pixel would use lives far past it.
TEST(BmpHeaderBounds, MegabyteHeaderDoesNotSupplyTheDrawnColor) {
  constexpr uint32_t kHeader = 1u << 20;
  constexpr size_t kPalette = 14 + kHeader;
  constexpr size_t kClaimed = 64;
  std::vector<uint8_t> storage(kPalette + 4, 0);
  write_bmp(storage, kHeader, 54, kClaimed, 1, 0, OUTSIDE_B, OUTSIDE_G, OUTSIDE_R);
  const DecodeOutcome out = decode_bmp(storage.data(), kClaimed);
  EXPECT_FALSE(out.finished);
  EXPECT_FALSE(used_outside_color(out)) << "consumed " << out.consumed;
}

// Same offset as MegabyteHeaderDoesNotSupplyTheDrawnColor, with that page unmapped.
// Decoding has to reject the image without touching the page.
TEST(BmpHeaderBounds, MegabyteHeaderDoesNotReadUnmappedPalette) {
  constexpr uint32_t kHeader = 1u << 20;
  constexpr size_t kPalette = 14 + kHeader;
  constexpr size_t kClaimed = 64;
  PageGuard guard(kPalette);
  ASSERT_NE(guard.map, nullptr);
  std::vector<uint8_t> header(kClaimed, 0);
  write_bmp(header, kHeader, 54, kClaimed, 1, 0, OUTSIDE_B, OUTSIDE_G, OUTSIDE_R);
  std::memcpy(guard.map, header.data(), kClaimed);
  const DecodeOutcome out = decode_bmp(guard.map, kClaimed);
  EXPECT_FALSE(out.finished);
  EXPECT_FALSE(used_outside_color(out));
}

// The buffer is longer than the pixel-data offset and shorter than the DIB fields
// the decoder reads (through byte 49). Those bytes are on the next page.
TEST(BmpHeaderBounds, DibFieldsPastSuppliedLengthAreNotRead) {
  constexpr size_t kClaimed = 32;
  TailGuard guard(kClaimed);
  ASSERT_NE(guard.map, nullptr);
  std::memset(guard.data, 0, kClaimed);
  guard.data[0] = 'B';
  guard.data[1] = 'M';
  put_u32(guard.data + 10, 20);  // pixel-data offset, so the length check lets parsing continue
  put_u32(guard.data + 14, 40);
  put_u32(guard.data + 18, 1);
  put_u32(guard.data + 22, 1);
  guard.data[26] = 1;
  guard.data[28] = 8;
  const DecodeOutcome out = decode_bmp(guard.data, kClaimed);
  EXPECT_FALSE(out.finished);
  EXPECT_FALSE(used_outside_color(out));
}

}  // namespace
}  // namespace esphome::runtime_image::testing
