#include <gtest/gtest.h>

#include <vector>

#include "amr_fault_injector/can_timing.hpp"
#include "amr_fault_injector/injector.hpp"

using amr::can::Frame;
using namespace amr::fault_injector;

namespace {

constexpr uint64_t kT0 = 1'000'000'000;
constexpr uint64_t kMs = 1'000'000;

struct Delivered {
  Side to;
  Frame frame;
  uint64_t at_ns;
};

struct Recorder final : FrameSink {
  void deliver(Side to, const Frame& f) override { out.push_back({to, f, now}); }
  std::vector<Delivered> out;
  uint64_t now{0};
};

Frame make(uint32_t id, uint8_t seq, uint8_t dlc = 8) {
  Frame f{};
  f.id = id;
  f.dlc = dlc;
  for (uint8_t i = 0; i < dlc; ++i) {
    f.data[i] = static_cast<uint8_t>(seq + i);
  }
  return f;
}

Scenario no_bus(std::vector<FaultRule> faults = {}) {
  Scenario s;
  s.bus_model = false;
  s.faults = std::move(faults);
  return s;
}

FaultRule rule(FaultType t, double p = 1.0) {
  FaultRule r;
  r.type = t;
  r.probability = p;
  return r;
}

// Drives the injector in 10 us steps up to `until`.
void run(Injector& inj, Recorder& rec, uint64_t from, uint64_t until) {
  for (uint64_t t = from; t <= until; t += 10'000) {
    rec.now = t;
    inj.advance(t, rec);
  }
}

}  // namespace

TEST(Injector, PassesFramesToTheOtherSide) {
  Injector inj(no_bus(), kT0);
  Recorder rec;
  inj.on_rx(Side::kHost, make(0x100, 1), kT0);
  inj.on_rx(Side::kEcu, make(0x180, 2), kT0);
  rec.now = kT0;
  inj.advance(kT0, rec);
  ASSERT_EQ(rec.out.size(), 2u);
  EXPECT_EQ(rec.out[0].to, Side::kEcu);
  EXPECT_EQ(rec.out[0].frame.id, 0x100u);
  EXPECT_EQ(rec.out[1].to, Side::kHost);
  EXPECT_EQ(inj.stats().received[0], 1u);
  EXPECT_EQ(inj.stats().delivered[1], 1u);
}

TEST(Injector, BusModelTakesTheFrameTimeAndArbitratesById) {
  Scenario s;  // bus model on, 500 kbit/s
  Injector inj(s, kT0);
  Recorder rec;
  const Frame low = make(0x700, 1, 2);
  const Frame high = make(0x100, 2, 6);
  // Both queued at the same instant: 0x100 wins arbitration although it came second.
  inj.on_rx(Side::kEcu, low, kT0);
  inj.on_rx(Side::kHost, high, kT0);
  run(inj, rec, kT0, kT0 + 2 * kMs);
  ASSERT_EQ(rec.out.size(), 2u);
  EXPECT_EQ(rec.out[0].frame.id, 0x100u);
  EXPECT_EQ(rec.out[1].frame.id, 0x700u);
  const uint64_t t_high = frame_bits(high) * 2'000ull;  // 2 us per bit
  const uint64_t t_low = frame_bits(low) * 2'000ull;
  EXPECT_NEAR(static_cast<double>(rec.out[0].at_ns - kT0), static_cast<double>(t_high), 10'000);
  EXPECT_NEAR(static_cast<double>(rec.out[1].at_ns - kT0), static_cast<double>(t_high + t_low),
              10'000);
  EXPECT_EQ(inj.stats().queue_delay_max_ns, t_high) << "0x700 waited one frame";
  EXPECT_NEAR(inj.bus_load(kT0 + 2 * kMs), static_cast<double>(t_high + t_low) / 2e6, 1e-9);
}

TEST(Injector, DropRateMatchesProbabilityAndIsReproducible) {
  auto drop_pattern = [](uint64_t seed) {
    auto s = no_bus({rule(FaultType::kDrop, 0.05)});
    s.seed = seed;
    Injector inj(s, kT0);
    Recorder rec;
    std::vector<bool> passed;
    for (int i = 0; i < 100000; ++i) {
      const std::size_t before = rec.out.size();
      inj.on_rx(Side::kHost, make(0x100, static_cast<uint8_t>(i)), kT0 + static_cast<uint64_t>(i));
      inj.advance(kT0 + static_cast<uint64_t>(i), rec);
      passed.push_back(rec.out.size() > before);
    }
    EXPECT_NEAR(static_cast<double>(inj.applied(FaultType::kDrop)) / 1e5, 0.05, 0.003);
    return passed;
  };
  EXPECT_EQ(drop_pattern(1), drop_pattern(1));
  EXPECT_NE(drop_pattern(1), drop_pattern(2));
}

TEST(Injector, CutOnlyInsideItsWindowAndDirection) {
  FaultRule cut = rule(FaultType::kCut);
  cut.direction = Direction::kEcuToHost;
  cut.start_ns = 10 * kMs;
  cut.end_ns = 20 * kMs;
  Injector inj(no_bus({cut}), kT0);
  Recorder rec;
  for (uint64_t ms = 0; ms < 30; ++ms) {
    inj.on_rx(Side::kEcu, make(0x180, static_cast<uint8_t>(ms)), kT0 + ms * kMs);
    inj.on_rx(Side::kHost, make(0x100, static_cast<uint8_t>(ms)), kT0 + ms * kMs);
  }
  inj.advance(kT0 + 30 * kMs, rec);
  EXPECT_EQ(inj.applied(FaultType::kCut), 10u);
  EXPECT_EQ(inj.stats().delivered[0], 20u);  // to the host: 30 - 10
  EXPECT_EQ(inj.stats().delivered[1], 30u);  // to the ECU: untouched
}

TEST(Injector, CorruptFlipsExactlyOnePayloadBit) {
  Injector inj(no_bus({rule(FaultType::kCorrupt)}), kT0);
  Recorder rec;
  for (int i = 0; i < 200; ++i) {
    const Frame f = make(0x100, static_cast<uint8_t>(i), 6);
    inj.on_rx(Side::kHost, f, kT0);
    inj.advance(kT0, rec);
    const Frame& g = rec.out.back().frame;
    int flipped = 0;
    for (int b = 0; b < 8; ++b) {
      flipped += __builtin_popcount(static_cast<unsigned>(f.data[b] ^ g.data[b]));
    }
    ASSERT_EQ(flipped, 1);
    ASSERT_EQ(g.id, f.id);
    ASSERT_EQ(g.dlc, f.dlc);
  }
}

TEST(Injector, DuplicateDeliversTwice) {
  Injector inj(no_bus({rule(FaultType::kDuplicate)}), kT0);
  Recorder rec;
  inj.on_rx(Side::kHost, make(0x100, 7), kT0);
  inj.advance(kT0, rec);
  ASSERT_EQ(rec.out.size(), 2u);
  EXPECT_EQ(rec.out[0].frame.data, rec.out[1].frame.data);
}

TEST(Injector, ReorderSwapsWithTheNextFrameOrTimesOut) {
  Injector inj(no_bus({rule(FaultType::kReorder, 1.0)}), kT0);
  Recorder rec;
  inj.on_rx(Side::kHost, make(0x100, 1), kT0);        // held
  inj.on_rx(Side::kHost, make(0x100, 2), kT0 + kMs);  // passes, then releases #1
  inj.advance(kT0 + kMs, rec);
  ASSERT_EQ(rec.out.size(), 2u);
  EXPECT_EQ(rec.out[0].frame.data[0], 2);
  EXPECT_EQ(rec.out[1].frame.data[0], 1);
  // A held frame with nothing behind it is released after 50 ms at the latest.
  inj.on_rx(Side::kHost, make(0x100, 3), kT0 + 2 * kMs);
  EXPECT_LE(inj.next_event_ns(), kT0 + 52 * kMs);
  inj.advance(kT0 + 51 * kMs, rec);
  EXPECT_EQ(rec.out.size(), 2u);
  inj.advance(kT0 + 52 * kMs, rec);
  ASSERT_EQ(rec.out.size(), 3u);
  EXPECT_EQ(rec.out[2].frame.data[0], 3);
}

TEST(Injector, StuckSenderReplaysTheLastFrameBeforeTheFault) {
  FaultRule stuck = rule(FaultType::kStuck);
  stuck.ids = {0x100};
  stuck.start_ns = 5 * kMs;
  Injector inj(no_bus({stuck}), kT0);
  Recorder rec;
  for (uint64_t ms = 0; ms < 10; ++ms) {
    inj.on_rx(Side::kHost, make(0x100, static_cast<uint8_t>(ms)), kT0 + ms * kMs);
    inj.on_rx(Side::kHost, make(0x050, static_cast<uint8_t>(ms)), kT0 + ms * kMs);
  }
  inj.advance(kT0 + 10 * kMs, rec);
  std::vector<int> seen;
  for (const auto& d : rec.out) {
    if (d.frame.id == 0x100) {
      seen.push_back(d.frame.data[0]);
    }
  }
  EXPECT_EQ(seen, (std::vector<int>{0, 1, 2, 3, 4, 4, 4, 4, 4, 4}));
  EXPECT_EQ(inj.applied(FaultType::kStuck), 5u);
}

TEST(Injector, DelayHoldsFramesForTheConfiguredTime) {
  FaultRule d = rule(FaultType::kDelay);
  d.delay_ns = 5 * kMs;
  Injector inj(no_bus({d}), kT0);
  Recorder rec;
  inj.on_rx(Side::kHost, make(0x100, 1), kT0);
  EXPECT_EQ(inj.next_event_ns(), kT0 + 5 * kMs);
  run(inj, rec, kT0, kT0 + 10 * kMs);
  ASSERT_EQ(rec.out.size(), 1u);
  EXPECT_EQ(rec.out[0].at_ns, kT0 + 5 * kMs);
}

TEST(Injector, HighPriorityFloodStarvesLowerIds) {
  Scenario s;
  FaultRule flood = rule(FaultType::kFlood);
  flood.flood_id = 0x001;
  flood.flood_rate_hz = 10000;  // more than the bus carries
  s.faults = {flood};
  Injector inj(s, kT0);
  Recorder rec;
  for (uint64_t ms = 0; ms < 100; ++ms) {
    inj.on_rx(Side::kHost, make(0x100, static_cast<uint8_t>(ms)), kT0 + ms * kMs);
    run(inj, rec, kT0 + ms * kMs, kT0 + (ms + 1) * kMs - 10'000);
  }
  int commands = 0;
  for (const auto& d : rec.out) {
    commands += d.frame.id == 0x100 ? 1 : 0;
  }
  EXPECT_EQ(commands, 0) << "no WHEEL_CMD gets through a saturating 0x001 flood";
  EXPECT_GT(inj.bus_load(kT0 + 100 * kMs), 0.99);
  EXPECT_GT(inj.stats().flood_frames, 300u);
}

TEST(Injector, HalfLoadFloodOnlyAddsLatency) {
  Scenario s;
  FaultRule flood = rule(FaultType::kFlood);
  flood.flood_id = 0x001;
  flood.flood_rate_hz = 1800;
  s.faults = {flood};
  Injector inj(s, kT0);
  Recorder rec;
  for (uint64_t ms = 0; ms < 1000; ++ms) {
    inj.on_rx(Side::kHost, make(0x100, static_cast<uint8_t>(ms)), kT0 + ms * kMs);
    run(inj, rec, kT0 + ms * kMs, kT0 + (ms + 1) * kMs - 10'000);
  }
  int commands = 0;
  uint64_t command_bits = 0;
  for (const auto& d : rec.out) {
    if (d.frame.id == 0x100) {
      ++commands;
      command_bits += frame_bits(d.frame);
    }
  }
  EXPECT_GE(commands, 999);
  // Flood alone ~47 % (8 zero bytes stuff to 130 bits = 260 us, 1800 Hz); the 1 kHz
  // commands add their own ~24 %.
  Frame flood_frame{};
  flood_frame.id = 0x001;
  flood_frame.dlc = 8;
  const double flood_share =
      static_cast<double>(inj.stats().flood_frames * frame_bits(flood_frame)) * 2e-6;
  EXPECT_NEAR(flood_share, 0.47, 0.01);
  EXPECT_NEAR(inj.bus_load(kT0 + 1000 * kMs),
              flood_share + static_cast<double>(command_bits) * 2e-6, 0.001);
  EXPECT_LE(inj.stats().queue_delay_max_ns, 300'000u) << "at most one flood frame ahead";
}
