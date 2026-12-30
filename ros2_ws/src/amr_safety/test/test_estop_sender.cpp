// EstopSender on an in-memory bus: frame content and the repeat timing.
#include "amr_safety/estop_sender.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "amr_can_io/memory_bus.hpp"

namespace {

using amr::can::EstopCmd;
using amr::can::Frame;
using amr::can::MsgInfo;
using amr::safety::EstopSender;
using amr::safety::EstopSenderConfig;

struct Bench {
  amr::can::MemoryBus bus;
  amr::can::MemoryBus::Endpoint& node{bus.add_endpoint()};
  amr::can::MemoryBus::Endpoint& probe{bus.add_endpoint()};
  EstopSender sender{EstopSenderConfig{}, node};
  std::vector<std::pair<uint64_t, EstopCmd>> frames;

  void collect(uint64_t now) {
    Frame f;
    while (probe.receive(f)) {
      EstopCmd m;
      if (f.id == MsgInfo<EstopCmd>::kId && amr::can::decode(f, m)) {
        frames.emplace_back(now, m);
      }
    }
  }
};

// The recorded session showed the repeat every 50 or 60 ms from estop_node's 10 ms
// timer. On TxSchedule's grid it is 50 ms from the first frame.
TEST(EstopSender, RepeatsEveryFiftyMillisecondsFromAJitteryTenMillisecondTick) {
  Bench b;
  const uint64_t t0 = 1'000'000'000ull;
  b.sender.set_active(true, t0 + 3'000'000ull);  // between two ticks
  b.collect(t0 + 3'000'000ull);
  for (uint64_t k = 1; k <= 100; ++k) {  // 1 s; odd ticks 0.3 ms late
    const uint64_t now = t0 + k * 10'000'000ull + (k % 2u ? 300'000u : 0u);
    b.sender.tick(now);
    b.collect(now);
  }
  ASSERT_GE(b.frames.size(), 20u);
  for (const auto& [t, m] : b.frames) {
    EXPECT_TRUE(m.active);
    EXPECT_FALSE(m.reset_request);
  }
  for (std::size_t i = 1; i < b.frames.size(); ++i) {
    const double dt = static_cast<double>(b.frames[i].first - b.frames[i - 1].first);
    EXPECT_NEAR(dt, 50e6, 10e6) << i;  // one tick of 10 ms at most
  }
  const double mean = static_cast<double>(b.frames.back().first - b.frames[1].first) /
                      static_cast<double>(b.frames.size() - 2);
  EXPECT_NEAR(mean, 50e6, 0.5e6);
}

TEST(EstopSender, ReleaseOnlyWhenDisengaged) {
  Bench b;
  b.sender.set_active(true, 0);
  EXPECT_FALSE(b.sender.request_reset(1));
  b.sender.set_active(false, 2);
  EXPECT_TRUE(b.sender.request_reset(3));
  b.collect(3);
  ASSERT_EQ(b.frames.size(), 2u);
  EXPECT_TRUE(b.frames[0].second.active);
  EXPECT_FALSE(b.frames[1].second.active);
  EXPECT_TRUE(b.frames[1].second.reset_request);
}

}  // namespace
