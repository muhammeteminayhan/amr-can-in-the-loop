#include <gtest/gtest.h>

#include <cstring>

#include "amr_can_protocol/e2e.hpp"
#include "amr_can_protocol/messages.hpp"

using amr::can::E2ECounter;
using amr::can::E2EReceiver;
using amr::can::E2EStatus;
using amr::can::Frame;

TEST(Crc8, SaeJ1850CheckValue) {
  // Catalogue check value for CRC-8/SAE-J1850 ("123456789" -> 0x4B), the CRC used by
  // AUTOSAR E2E profile 1.
  const char* msg = "123456789";
  EXPECT_EQ(amr::can::crc8_sae_j1850(reinterpret_cast<const uint8_t*>(msg), std::strlen(msg)),
            0x4B);
}

TEST(Crc8, EmptyInput) {
  EXPECT_EQ(amr::can::crc8_sae_j1850(nullptr, 0), 0x00);  // 0xFF init ^ 0xFF xor-out
}

namespace {
Frame cmd(uint8_t counter) {
  return amr::can::encode(amr::can::WheelCmd{1.0f, -1.0f, 0}, counter);
}
E2EReceiver receiver() {
  return amr::can::make_receiver<amr::can::WheelCmd>();
}
}  // namespace

TEST(E2E, ProtectedFrameIsAccepted) {
  auto rx = receiver();
  EXPECT_EQ(rx.check(cmd(0)), E2EStatus::kInitial);
  EXPECT_EQ(rx.check(cmd(1)), E2EStatus::kOk);
}

TEST(E2E, EverySingleBitFlipIsDetected) {
  // CRC-8 with this polynomial detects all single-bit errors; check every bit of a
  // 6-byte frame, including the CRC byte itself.
  const Frame good = cmd(5);
  for (unsigned byte = 0; byte < good.dlc; ++byte) {
    for (unsigned bit = 0; bit < 8; ++bit) {
      auto rx = receiver();
      Frame bad = good;
      bad.data[byte] = static_cast<uint8_t>(bad.data[byte] ^ (1u << bit));
      EXPECT_EQ(rx.check(bad), E2EStatus::kWrongCrc) << "byte " << byte << " bit " << bit;
    }
  }
}

TEST(E2E, PayloadUnderWrongIdFailsCrc) {
  // Data ID in the CRC: a WHEEL_CMD payload arriving as another 6-byte ID is rejected.
  Frame masquerade = cmd(1);
  masquerade.id = 0x101;
  E2EReceiver rx(0x101, 6);
  EXPECT_EQ(rx.check(masquerade), E2EStatus::kWrongCrc);
}

TEST(E2E, WrongLengthRejected) {
  Frame f = cmd(1);
  f.dlc = 5;
  auto rx = receiver();
  EXPECT_EQ(rx.check(f), E2EStatus::kWrongLength);
}

TEST(E2E, RepeatedCounterRejectedAndStaysRejected) {
  auto rx = receiver();
  ASSERT_TRUE(amr::can::e2e_accepted(rx.check(cmd(3))));
  // Duplicate frame and a stuck sender look the same: counter does not move.
  EXPECT_EQ(rx.check(cmd(3)), E2EStatus::kRepeated);
  EXPECT_EQ(rx.check(cmd(3)), E2EStatus::kRepeated);
  EXPECT_EQ(rx.check(cmd(4)), E2EStatus::kOk);
}

TEST(E2E, LostFramesWithinWindowAccepted) {
  auto rx = receiver();
  rx.check(cmd(14));
  EXPECT_EQ(rx.check(cmd(1)), E2EStatus::kOkSomeLost);  // 14 -> 1 wraps: delta 3
  EXPECT_EQ(rx.check(cmd(8)), E2EStatus::kOkSomeLost);  // delta 7, edge of the window
}

TEST(E2E, ReorderedOldFrameRejectedThenResync) {
  auto rx = receiver();
  rx.check(cmd(5));
  rx.check(cmd(6));
  EXPECT_EQ(rx.check(cmd(5)), E2EStatus::kWrongSequence);  // delta 15 = older frame
  EXPECT_EQ(rx.check(cmd(6)), E2EStatus::kOk);             // re-synchronised on the rejected one
}

TEST(E2E, CounterWrapsAfter15) {
  E2ECounter c;
  auto rx = receiver();
  for (int i = 0; i < 40; ++i) {
    const auto s = rx.check(cmd(c.next()));
    EXPECT_TRUE(s == E2EStatus::kOk || (i == 0 && s == E2EStatus::kInitial)) << i;
  }
}

TEST(WrapDelta, HandlesWraparound) {
  using amr::can::wrap_delta_u16;
  EXPECT_EQ(wrap_delta_u16(5, 65530), 11);
  EXPECT_EQ(wrap_delta_u16(65530, 5), -11);
  EXPECT_EQ(wrap_delta_u16(100, 100), 0);
  EXPECT_EQ(wrap_delta_u16(32767, 0), 32767);
  // Beyond half the range the sign flips: the caller must sample often enough.
  EXPECT_EQ(wrap_delta_u16(32768, 0), -32768);
}
