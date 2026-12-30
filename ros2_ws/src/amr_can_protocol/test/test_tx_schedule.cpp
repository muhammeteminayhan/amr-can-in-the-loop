#include "amr_can_protocol/tx_schedule.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

namespace {

using amr::can::TxSchedule;

// A 10 ms loop whose ticks wobble by +-0.3 ms: the case seen on the bus (50 or 60 ms
// heartbeats with the "time since last send" rule).
std::vector<uint64_t> send_times(TxSchedule& s, uint64_t tick_us, uint64_t ticks) {
  std::vector<uint64_t> out;
  for (uint64_t k = 0; k < ticks; ++k) {
    const uint64_t wobble = (k % 2u == 0u) ? 0u : 600u;  // alternately 0.3 ms early/late
    const uint64_t now = 1'000'000u + k * tick_us + wobble - 300u;
    if (s.due(now)) {
      out.push_back(now);
    }
  }
  return out;
}

TEST(TxSchedule, FirstCallIsDue) {
  TxSchedule s(50'000, 5'000);
  EXPECT_TRUE(s.due(123));
  EXPECT_FALSE(s.due(124));
}

TEST(TxSchedule, JitteryTenMillisecondLoopGivesFiftyMillisecondIntervals) {
  TxSchedule s(50'000, 5'000);
  const auto t = send_times(s, 10'000, 1000);  // 10 s
  ASSERT_EQ(t.size(), 200u);
  for (std::size_t i = 1; i < t.size(); ++i) {
    const uint64_t dt = t[i] - t[i - 1];
    EXPECT_GE(dt, 49'000u) << i;
    EXPECT_LE(dt, 51'000u) << i;
  }
}

TEST(TxSchedule, FasterLoopKeepsTheMeanExact) {
  // 250 Hz loop: intervals move by one tick at most, the mean is the period.
  TxSchedule s(50'000, 5'000);
  const auto t = send_times(s, 4'000, 2500);  // 10 s
  ASSERT_GE(t.size(), 199u);
  for (std::size_t i = 1; i < t.size(); ++i) {
    const uint64_t dt = t[i] - t[i - 1];
    EXPECT_GE(dt, 46'000u) << i;
    EXPECT_LE(dt, 54'000u) << i;
  }
  const double mean = static_cast<double>(t.back() - t.front()) / static_cast<double>(t.size() - 1);
  EXPECT_NEAR(mean, 50'000.0, 50.0);
}

TEST(TxSchedule, StallRestartsTheGridWithoutABurst) {
  TxSchedule s(50'000, 5'000);
  ASSERT_TRUE(s.due(0));
  EXPECT_TRUE(s.due(300'000));  // 250 ms late: one frame
  EXPECT_FALSE(s.due(310'000));
  EXPECT_FALSE(s.due(340'000));
  EXPECT_TRUE(s.due(350'000));  // one period after the late frame
}

TEST(TxSchedule, EventSendMovesTheNextDueTime) {
  TxSchedule s(50'000, 5'000);
  s.sent_at(1'000);
  EXPECT_FALSE(s.due(40'000));
  EXPECT_TRUE(s.due(46'000));
  s.reset();
  EXPECT_TRUE(s.due(47'000));
}

TEST(TxSchedule, EarlyIsCutBelowThePeriod) {
  TxSchedule s(10, 50);
  ASSERT_TRUE(s.due(0));
  EXPECT_FALSE(s.due(4));
  EXPECT_TRUE(s.due(5));
}

}  // namespace
