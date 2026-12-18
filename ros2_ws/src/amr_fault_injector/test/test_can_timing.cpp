#include <gtest/gtest.h>

#include <random>

#include "amr_fault_injector/can_timing.hpp"

using amr::can::Frame;
using namespace amr::fault_injector;

TEST(CanTiming, Crc15CheckValue) {
  // CRC-15/CAN catalogue check: "123456789" (MSB first) -> 0x059E.
  const char* text = "123456789";
  uint8_t bits[72];
  uint32_t n = 0;
  for (int i = 0; i < 9; ++i) {
    for (int b = 7; b >= 0; --b) {
      bits[n++] = static_cast<uint8_t>((static_cast<uint8_t>(text[i]) >> b) & 1u);
    }
  }
  EXPECT_EQ(can_crc15(bits, n), 0x059E);
}

TEST(CanTiming, AllZeroFrameStuffsEveryFiveBits) {
  // ID 0, DLC 0: 34 dominant bits (CRC of zeros is zero) -> a stuff bit after every
  // run of five: 6 stuff bits. 34 + 6 + 13 = 53.
  Frame f{};
  EXPECT_EQ(frame_bits(f), 53u);
}

TEST(CanTiming, WorstAndBestCaseBounds) {
  EXPECT_EQ(frame_bits_worst(8), 135u);  // the classic 8-byte worst case
  EXPECT_EQ(frame_bits_best(8), 111u);
  std::mt19937 rng(7);
  for (int i = 0; i < 20000; ++i) {
    Frame f{};
    f.id = rng() & 0x7FFu;
    f.dlc = static_cast<uint8_t>(rng() % 9u);
    for (auto& b : f.data) {
      b = static_cast<uint8_t>(rng());
    }
    const uint32_t bits = frame_bits(f);
    ASSERT_GE(bits, frame_bits_best(f.dlc));
    ASSERT_LE(bits, frame_bits_worst(f.dlc));
  }
}

TEST(CanTiming, OnlyPayloadBytesWithinDlcCount) {
  Frame a{};
  a.id = 0x100;
  a.dlc = 2;
  Frame b = a;
  b.data[5] = 0xAB;  // beyond the DLC: not on the wire
  EXPECT_EQ(frame_bits(a), frame_bits(b));
}
