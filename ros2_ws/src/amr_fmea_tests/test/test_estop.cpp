// E-stop over CAN, end to end on simulated time (FMEA rows E1-E6): latch latency,
// stopping time and distance, release rules, independence from the control path,
// behaviour under frame loss, under a bus flood, and after a sender restart.
#include <gtest/gtest.h>

#include <string>

#include "sim_rig.hpp"

using namespace amr::fmea;

namespace {

struct StopResult {
  int latch_ms;
  int stop_ms;
  double distance_m;
};

StopResult press_and_measure(Rig& rig) {
  const double d0 = rig.distance_m;
  rig.estop.set_active(true, rig.now());
  const int latch_ms = rig.ms_until([&] { return rig.ecu.ecu.state() == EcuState::kEstop; }, 1.0);
  const int more_ms = rig.ms_until([&] { return rig.wheels_stopped(); }, 3.0);
  return {latch_ms, more_ms < 0 ? -1 : latch_ms + more_ms, rig.distance_m - d0};
}

}  // namespace

class EstopStop : public ::testing::TestWithParam<double> {};

// E1: stopping time and distance from 0.5 and 1.0 m/s (category 1: controlled stop at
// 30 rad/s^2 = 2.25 m/s^2, then torque off). Ideal distance v^2 / 2a.
TEST_P(EstopStop, E1_StopTimeAndDistance) {
  const double v = GetParam();
  Rig rig("name: nominal\nfaults: []\n");
  rig.cmd = static_cast<float>(v / kWheelRadius);
  rig.run_until(3.0);
  ASSERT_TRUE(rig.active);
  ASSERT_NEAR(rig.ground_speed(), v, 0.02);

  const StopResult r = press_and_measure(rig);
  ASSERT_GE(r.latch_ms, 0);
  ASSERT_GE(r.stop_ms, 0);
  EXPECT_LE(r.latch_ms, 2) << "one frame on the bus + one ECU step";
  const double decel = 30.0 * kWheelRadius;
  const double ideal_d = v * v / (2.0 * decel);
  EXPECT_GT(r.distance_m, 0.9 * ideal_d);
  EXPECT_LT(r.distance_m, 1.15 * ideal_d + v * 0.005);
  EXPECT_LT(static_cast<double>(r.stop_ms) * 1e-3, v / decel + 0.05);
  RecordProperty("speed_mps", std::to_string(v));
  RecordProperty("latch_ms", r.latch_ms);
  RecordProperty("stop_ms", r.stop_ms);
  RecordProperty("stop_distance_mm", static_cast<int>(r.distance_m * 1000.0 + 0.5));
  // Torque off once the wheels have been below the threshold for stop_hold (30 ms).
  const int off_ms = rig.ms_until([&] { return !rig.ecu.ecu.torque_enabled(); }, 1.0);
  EXPECT_GE(off_ms, 0);
  EXPECT_LE(off_ms, 40);
  RecordProperty("torque_off_ms", r.stop_ms + off_ms);
}

INSTANTIATE_TEST_SUITE_P(Speeds, EstopStop, ::testing::Values(0.5, 1.0));

// E2: the latch holds until a release at standstill, and the drive does not restart on
// its own after the release.
TEST(Estop, E2_ReleaseOnlyAtStandstillAndNoRestart) {
  Rig rig("name: nominal\nfaults: []\n");
  rig.run_until(3.0);
  rig.estop.set_active(true, rig.now());
  rig.run_until(3.05);
  ASSERT_EQ(rig.ecu.ecu.state(), EcuState::kEstop);
  ASSERT_TRUE(rig.ecu.ecu.stopping());

  EXPECT_FALSE(rig.estop.request_reset(rig.now())) << "still engaged: refused locally";
  rig.estop.set_active(false, rig.now());
  EXPECT_TRUE(rig.estop.request_reset(rig.now()));
  rig.run_until(3.1);
  EXPECT_EQ(rig.ecu.ecu.state(), EcuState::kEstop) << "release while moving is ignored";

  rig.ms_until([&] { return !rig.ecu.ecu.torque_enabled(); }, 2.0);
  EXPECT_TRUE(rig.estop.request_reset(rig.now()));
  rig.run_until(rig.t_s() + 0.02);
  EXPECT_EQ(rig.ecu.ecu.state(), EcuState::kReady);
  rig.run_until(rig.t_s() + 1.0);
  EXPECT_EQ(rig.ecu.ecu.state(), EcuState::kReady) << "no automatic restart";
  EXPECT_FALSE(rig.ecu.ecu.torque_enabled());
}

// E3: independent of the control path: the host keeps commanding 1 m/s (hung
// supervision), the e-stop still wins.
TEST(Estop, E3_WinsOverAHostThatKeepsCommanding) {
  Rig rig("name: nominal\nfaults: []\n");
  rig.run_until(3.0);
  rig.make_host_ignore_errors();
  const StopResult r = press_and_measure(rig);
  EXPECT_LE(r.latch_ms, 2);
  ASSERT_GE(r.stop_ms, 0);
  rig.run_until(rig.t_s() + 1.0);
  EXPECT_TRUE(rig.wheels_stopped()) << "commands are ignored while latched";
  EXPECT_EQ(rig.ecu.ecu.state(), EcuState::kEstop);
}

// E4: under 5 % frame loss the e-stop is repeated every 50 ms; a lost first frame
// costs one period. 40 seeded trials.
TEST(Estop, E4_LatencyUnderFivePercentLoss) {
  int worst = 0;
  int delayed = 0;
  for (int seed = 1; seed <= 40; ++seed) {
    Rig rig("name: loss\nseed: " + std::to_string(seed) +
            "\nfaults: [{type: drop, direction: both, probability: 0.05}]\n");
    rig.run_until(1.0 + 0.0137 * seed);  // press at varying phases
    const int latch = press_and_measure(rig).latch_ms;
    ASSERT_GE(latch, 0) << "seed " << seed;
    worst = std::max(worst, latch);
    delayed += latch > 2 ? 1 : 0;
  }
  EXPECT_LE(worst, 2 * 50 + 2);
  RecordProperty("trials", 40);
  RecordProperty("worst_latch_ms", worst);
  RecordProperty("trials_over_2ms", delayed);
}

// E5 (known limitation): a babbling node with a higher priority than ESTOP_CMD (ID
// below 0x010) blocks the e-stop frame. The ECU still stops, on its command timeout.
// On a real robot the e-stop is a hardwired circuit (STO), not a CAN message.
TEST(Estop, E5_FloodAboveEstopPriorityBlocksItButTheCommandTimeoutStops) {
  Rig rig(
      "name: flood\nfaults: [{type: flood, flood_id: 0x001, rate_hz: 10000, "
      "start_s: 2.0}]\n");
  rig.run_until(2.02);
  rig.estop.set_active(true, rig.now());
  const int stop_ms = rig.ms_until([&] { return rig.wheels_stopped(); }, 3.0);
  ASSERT_GE(stop_ms, 0);
  EXPECT_EQ(rig.ecu.ecu.state(), EcuState::kFault) << "the e-stop frame never arrived";
  EXPECT_EQ(rig.ecu.ecu.fault(), FaultCode::kCmdTimeout);
  RecordProperty("stop_ms_after_press", stop_ms);
}

// E6: a restarted e-stop sender starts its counter at 0: out of sequence for the ECU.
// The ECU honours an e-stop with a valid CRC regardless (fail-safe acceptance).
TEST(Estop, E6_RestartedSenderIsHonouredImmediately) {
  Rig rig("name: nominal\nfaults: []\n");
  rig.run_until(2.0);
  for (int i = 0; i < 3; ++i) {  // advance the old sender's counter
    rig.estop.set_active(true, rig.now());
    rig.run_until(rig.t_s() + 0.01);
    rig.estop.set_active(false, rig.now());
  }
  rig.ms_until([&] { return !rig.ecu.ecu.torque_enabled(); }, 2.0);
  rig.estop.request_reset(rig.now());
  rig.run_until(rig.t_s() + 0.02);
  ASSERT_EQ(rig.ecu.ecu.state(), EcuState::kReady);

  amr::safety::EstopSender restarted(amr::safety::EstopSenderConfig{}, rig.estop_endpoint());
  restarted.set_active(true, rig.now());
  const int latch = rig.ms_until([&] { return rig.ecu.ecu.state() == EcuState::kEstop; }, 1.0);
  EXPECT_GE(latch, 0);
  EXPECT_LE(latch, 2);
  EXPECT_GE(rig.ecu.ecu.stats().estop_out_of_sequence, 1u);
}
