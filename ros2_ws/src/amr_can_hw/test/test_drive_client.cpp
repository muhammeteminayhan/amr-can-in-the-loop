#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "amr_can_hw/drive_client.hpp"
#include "amr_ecu_sim/sim_ecu.hpp"

using amr::can::EcuState;
using amr::can::HostState;
using amr::can::ModeRequest;
using amr::can_hw::DriveClient;
using amr::can_hw::DriveClientConfig;
using amr::ecu_sim::SimEcu;

namespace {
struct Pair {
  Pair() : ecu(bus), host_ep(bus.add_endpoint()), client(DriveClientConfig{}, host_ep) {
    client.reset(ecu.clock.ns);
  }
  // 1 ms tick; the host runs its cycle every `period_ms`.
  void run_ms(int ms, int period_ms = 10, bool send_cmd = true) {
    for (int i = 0; i < ms; ++i) {
      ecu.step_1ms();
      ++t_ms;
      if (t_ms % period_ms == 0) {
        client.poll(ecu.clock.ns);
        if (send_cmd) {
          client.send_command(cmd[0], cmd[1], ecu.clock.ns);
        }
        client.send_heartbeat_if_due(HostState::kActive, ecu.clock.ns);
      }
    }
  }
  amr::can::MemoryBus bus;
  SimEcu ecu;
  amr::can::MemoryBus::Endpoint& host_ep;
  DriveClient client;
  float cmd[2]{0.0f, 0.0f};
  int t_ms{0};
};
}  // namespace

TEST(DriveClient, SeesEcuAndEnables) {
  Pair p;
  p.run_ms(200);
  EXPECT_TRUE(p.client.link_ok(p.ecu.clock.ns));
  EXPECT_EQ(p.client.ecu().state, EcuState::kReady);
  p.client.send_mode(ModeRequest::kEnable);
  p.run_ms(20);
  EXPECT_EQ(p.client.ecu().state, EcuState::kEnabled);
}

TEST(DriveClient, PositionAndVelocityTrackTheWheels) {
  Pair p;
  p.run_ms(200);
  p.client.send_mode(ModeRequest::kEnable);
  p.cmd[0] = 8.0f;
  p.cmd[1] = -3.0f;
  p.run_ms(4000);
  const auto& w = p.client.wheels();
  EXPECT_NEAR(w[0].velocity, 8.0, 0.15);
  EXPECT_NEAR(w[1].velocity, -3.0, 0.15);
  // Unwrapped position equals the true wheel angle to within one count plus the
  // motion since the last feedback sample (< 10 ms).
  EXPECT_NEAR(w[0].position, p.ecu.drive.motor(0).angle(), 8.0 * 0.011);
  EXPECT_NEAR(w[1].position, p.ecu.drive.motor(1).angle(), 3.0 * 0.011);
  // ~4 s at 8 rad/s is ~31 rad = ~81 000 counts: the 16-bit counter wrapped at least once.
  EXPECT_GT(std::fabs(w[0].position), 2.0 * M_PI * 65536.0 / 16384.0);
  EXPECT_EQ(p.client.stats().e2e_errors, 0u);
}

TEST(DriveClient, RoundTripMeasuredFromCounterEcho) {
  Pair p;
  p.run_ms(200);
  p.client.send_mode(ModeRequest::kEnable);
  p.run_ms(500);
  const auto& s = p.client.stats();
  EXPECT_GT(s.rtt_samples, 40u);
  // Command at t, ECU answers in its next 1 ms step, host polls 10 ms later.
  EXPECT_EQ(s.last_rtt_ns, 10'000'000u);
}

TEST(DriveClient, LinkTimeoutWhenEcuStops) {
  Pair p;
  p.run_ms(200);
  ASSERT_TRUE(p.client.link_ok(p.ecu.clock.ns));
  p.ecu.running = false;  // ECU crash: no more frames
  int lost_after = -1;
  for (int i = 1; i <= 300 && lost_after < 0; ++i) {
    p.run_ms(1);
    if (!p.client.link_ok(p.ecu.clock.ns)) {
      lost_after = i;
    }
  }
  // Last frame up to one host period before the crash, timeout 100 ms.
  EXPECT_GE(lost_after, 90);
  EXPECT_LE(lost_after, 111);
}

TEST(DriveClient, CorruptedFeedbackRejected) {
  Pair p;
  p.run_ms(200);
  // Flip a bit of the CRC byte in every frame the ECU sends from now on (byte 0 exists in
  // every frame; a payload byte would miss the 2-byte heartbeat).
  struct Corrupt final : amr::can::CanBus {
    amr::can::CanBus& inner;
    explicit Corrupt(amr::can::CanBus& b) : inner(b) {}
    bool send(const amr::can::Frame& f) override { return inner.send(f); }
    bool receive(amr::can::Frame& f) override {
      if (!inner.receive(f)) {
        return false;
      }
      f.data[0] ^= 0x10;
      return true;
    }
  } corrupt(p.host_ep);
  DriveClient c(DriveClientConfig{}, corrupt);
  c.reset(p.ecu.clock.ns);
  for (int i = 0; i < 200; ++i) {
    p.ecu.step_1ms();
    c.poll(p.ecu.clock.ns);
  }
  EXPECT_FALSE(c.feedback_seen());
  EXPECT_FALSE(c.link_ok(p.ecu.clock.ns));
  EXPECT_GT(c.stats().e2e_errors, 10u);
}

// The recorded session showed HB_HOST every 50 or 60 ms from the 10 ms write() cycle.
// On TxSchedule's grid it is 50 ms +- the cycle's jitter.
TEST(DriveClient, HeartbeatEveryFiftyMillisecondsFromAJitteryTenMillisecondCycle) {
  amr::can::MemoryBus bus;
  auto& host = bus.add_endpoint();
  auto& probe = bus.add_endpoint();
  DriveClient client(DriveClientConfig{}, host);
  client.reset(0);
  std::vector<uint64_t> sent;
  for (uint64_t k = 0; k < 1000; ++k) {  // 10 s; odd cycles 0.3 ms late
    const uint64_t now = 1'000'000'000ull + k * 10'000'000ull + (k % 2u ? 300'000u : 0u);
    client.send_heartbeat_if_due(HostState::kActive, now);
    amr::can::Frame f;
    while (probe.receive(f)) {
      if (f.id == amr::can::MsgInfo<amr::can::HbHost>::kId) {
        sent.push_back(now);
      }
    }
  }
  ASSERT_EQ(sent.size(), 200u);
  for (std::size_t i = 1; i < sent.size(); ++i) {
    EXPECT_NEAR(static_cast<double>(sent[i] - sent[i - 1]), 50e6, 0.5e6) << i;
  }
}
