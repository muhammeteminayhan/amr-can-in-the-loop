// System-level fault tests on simulated time: host DriveClient <-> fault injector (with
// the bus model) <-> real ECU firmware core + motor model. One test per FMEA row
// (docs/FMEA.md); each asserts the detection, the reaction and its timing.
#include <gtest/gtest.h>

#include "sim_rig.hpp"

using namespace amr::fmea;

// F0: nominal bus with bit timing: the drive runs, round trip within one host period.
TEST(FaultInjection, F0_NominalBusRuns) {
  Rig rig("name: nominal\nfaults: []\n");
  rig.run_until(5.0);
  ASSERT_TRUE(rig.active);
  EXPECT_TRUE(rig.host_alive) << rig.host_error;
  EXPECT_EQ(rig.ecu.ecu.state(), EcuState::kEnabled);
  EXPECT_NEAR(rig.client.wheels()[0].velocity, 13.33, 0.3);
  EXPECT_NEAR(rig.client.wheels()[1].velocity, 13.33, 0.3);
  EXPECT_EQ(rig.client.stats().e2e_errors, 0u);
  EXPECT_EQ(rig.ecu.ecu.stats().rx_crc_errors, 0u);
  EXPECT_LE(rig.client.stats().max_rtt_ns, 10 * kMs) << "answered before the next host cycle";
  EXPECT_GT(rig.inj.bus_load(rig.now()), 0.03);
  EXPECT_LT(rig.inj.bus_load(rig.now()), 0.10);
}

// F1: 5 % independent loss both ways for 60 s: no trip (10 lost commands in a row are
// needed for the 100 ms command timeout).
TEST(FaultInjection, F1_FivePercentLossDoesNotTrip) {
  Rig rig("name: loss\nseed: 3\nfaults: [{type: drop, direction: both, probability: 0.05}]\n");
  rig.run_until(60.0);
  EXPECT_TRUE(rig.host_alive) << rig.host_error << " at " << rig.host_error_ms << " ms";
  EXPECT_EQ(rig.ecu.ecu.state(), EcuState::kEnabled);
  EXPECT_GT(rig.inj.applied(FaultType::kDrop), 300u);
  EXPECT_GT(rig.ecu.ecu.stats().cmd_accepted, 5000u);
  EXPECT_NEAR(rig.client.wheels()[0].velocity, 13.33, 0.3);
}

// F2: connector pulled at 2 s. ECU: command timeout -> FAULT -> controlled stop.
// Host: link timeout -> read() ERROR.
TEST(FaultInjection, F2_CableCutStopsTheWheels) {
  Rig rig("name: cut\nfaults: [{type: cut, direction: both, start_s: 2.0}]\n");
  rig.run_until(2.0);
  ASSERT_TRUE(rig.active);
  ASSERT_NEAR(rig.ecu.drive.motor(0).velocity(), 13.33, 0.3);

  const int fault_ms = rig.ms_until([&] { return rig.ecu.ecu.state() == EcuState::kFault; }, 1.0);
  EXPECT_EQ(rig.ecu.ecu.fault(), FaultCode::kCmdTimeout);
  // Last command up to one host period before the cut, then the 100 ms timeout.
  EXPECT_GE(fault_ms, 90);
  EXPECT_LE(fault_ms, 112);
  const int stop_ms = rig.ms_until([&] { return rig.wheels_stopped(); }, 2.0);
  ASSERT_GE(stop_ms, 0);
  // 13.3 rad/s at 30 rad/s^2: ~0.44 s of controlled deceleration.
  EXPECT_LE(fault_ms + stop_ms, 112 + 600);
  RecordProperty("fault_ms", fault_ms);
  RecordProperty("stop_ms_after_fault", stop_ms);
  EXPECT_FALSE(rig.host_alive);
  EXPECT_EQ(rig.host_error, "link");
}

// F3: sustained partial corruption (30 % of host frames): the E2E error-rate monitor
// trips, although no 100 ms command gap ever occurs.
TEST(FaultInjection, F3_PartialCorruptionTripsTheErrorRateMonitor) {
  Rig rig(
      "name: emi\nseed: 5\nfaults: [{type: corrupt, direction: host_to_ecu, probability: 0.3, "
      "start_s: 2.0}]\n");
  rig.run_until(2.0);
  ASSERT_TRUE(rig.active);
  const int fault_ms = rig.ms_until([&] { return rig.ecu.ecu.state() == EcuState::kFault; }, 5.0);
  ASSERT_GE(fault_ms, 0);
  EXPECT_EQ(rig.ecu.ecu.fault(), FaultCode::kE2eErrorRate);
  EXPECT_GT(rig.ecu.ecu.stats().rx_crc_errors, 20u);
  EXPECT_GT(fault_ms, 500) << "a burst of single errors is tolerated";
  RecordProperty("fault_ms", fault_ms);
  EXPECT_GE(rig.ms_until([&] { return rig.wheels_stopped(); }, 2.0), 0);
}

// F4: total corruption burst: the command timeout fires first (no valid command for
// 100 ms), before the error-rate threshold (32 consecutive bad frames ~ 270 ms).
TEST(FaultInjection, F4_CorruptionBurstTripsTheCommandTimeout) {
  Rig rig(
      "name: burst\nfaults: [{type: corrupt, direction: host_to_ecu, start_s: 2.0, "
      "end_s: 2.5}]\n");
  rig.run_until(2.0);
  ASSERT_TRUE(rig.active);
  const int fault_ms = rig.ms_until([&] { return rig.ecu.ecu.state() == EcuState::kFault; }, 1.0);
  EXPECT_EQ(rig.ecu.ecu.fault(), FaultCode::kCmdTimeout);
  EXPECT_LE(fault_ms, 112);
  EXPECT_GE(rig.ecu.ecu.stats().rx_crc_errors, 8u);
  RecordProperty("fault_ms", fault_ms);
}

// F5: host CAN controller repeats a stale WHEEL_CMD (same counter): rejected as
// repeated, command timeout, stop.
TEST(FaultInjection, F5_StuckCommandIsNotAFreshCommand) {
  Rig rig(
      "name: stuck\nfaults: [{type: stuck, direction: host_to_ecu, ids: [0x100], "
      "start_s: 2.0}]\n");
  rig.run_until(2.0);
  ASSERT_TRUE(rig.active);
  const int fault_ms = rig.ms_until([&] { return rig.ecu.ecu.state() == EcuState::kFault; }, 1.0);
  EXPECT_EQ(rig.ecu.ecu.fault(), FaultCode::kCmdTimeout);
  EXPECT_LE(fault_ms, 112);
  EXPECT_GE(rig.ecu.ecu.stats().rx_repeated, 9u);
  RecordProperty("fault_ms", fault_ms);
}

// F6: ECU transmitter dead (it still receives): host link timeout, host stops sending,
// then the ECU times out on its own.
TEST(FaultInjection, F6_SilentEcuIsDetectedByTheHost) {
  Rig rig("name: silent\nfaults: [{type: cut, direction: ecu_to_host, start_s: 2.0}]\n");
  rig.run_until(2.0);
  ASSERT_TRUE(rig.active);
  const uint64_t t_fault = rig.elapsed_ms;
  const int host_ms = rig.ms_until([&] { return !rig.host_alive; }, 1.0);
  EXPECT_EQ(rig.host_error, "link");
  EXPECT_GE(host_ms, 100);
  EXPECT_LE(host_ms, 120);
  const int ecu_ms = rig.ms_until([&] { return rig.ecu.ecu.state() == EcuState::kFault; }, 1.0);
  EXPECT_EQ(rig.ecu.ecu.fault(), FaultCode::kCmdTimeout);
  EXPECT_LE(rig.elapsed_ms - t_fault, 240u) << host_ms << " + " << ecu_ms;
  RecordProperty("host_detect_ms", host_ms);
  RecordProperty("ecu_fault_ms", static_cast<int>(rig.elapsed_ms - t_fault));
}

// F7: babbling high-priority node saturates the bus: commands starve, ECU times out.
TEST(FaultInjection, F7_SaturatingFloodStarvesCommands) {
  Rig rig(
      "name: flood\nfaults: [{type: flood, flood_id: 0x001, rate_hz: 10000, "
      "start_s: 2.0}]\n");
  rig.run_until(2.0);
  ASSERT_TRUE(rig.active);
  const uint64_t busy0 = rig.inj.stats().bus_busy_ns;
  const uint64_t t0 = rig.now();
  const int fault_ms = rig.ms_until([&] { return rig.ecu.ecu.state() == EcuState::kFault; }, 1.0);
  ASSERT_GE(fault_ms, 0);
  EXPECT_EQ(rig.ecu.ecu.fault(), FaultCode::kCmdTimeout);
  EXPECT_LE(fault_ms, 115);
  RecordProperty("fault_ms", fault_ms);
  const double load = static_cast<double>(rig.inj.stats().bus_busy_ns - busy0) /
                      static_cast<double>(rig.now() - t0);
  EXPECT_GT(load, 0.99) << "the flood holds the bus";
}

// F8: half the bus taken by a flood: higher queueing delay, no trip.
TEST(FaultInjection, F8_HalfLoadFloodOnlyAddsDelay) {
  Rig rig(
      "name: flood50\nfaults: [{type: flood, flood_id: 0x001, rate_hz: 1800, "
      "start_s: 2.0}]\n");
  rig.run_until(20.0);
  EXPECT_TRUE(rig.host_alive) << rig.host_error;
  EXPECT_EQ(rig.ecu.ecu.state(), EcuState::kEnabled);
  EXPECT_GT(rig.inj.stats().queue_delay_max_ns, 100'000u);
  EXPECT_LT(rig.inj.stats().queue_delay_max_ns, 1 * kMs);
}

// F9: 5 +- 2 ms gateway delay: round trip grows, no trip.
TEST(FaultInjection, F9_GatewayDelayOnlyAddsLatency) {
  Rig rig(
      "name: delay\nseed: 2\nfaults: [{type: delay, direction: both, delay_ms: 5, "
      "jitter_ms: 2}]\n");
  rig.run_until(20.0);
  EXPECT_TRUE(rig.host_alive) << rig.host_error;
  EXPECT_EQ(rig.ecu.ecu.state(), EcuState::kEnabled);
  EXPECT_GE(rig.client.stats().max_rtt_ns, 10 * kMs) << "now often misses the host cycle";
  EXPECT_LE(rig.client.stats().max_rtt_ns, 30 * kMs);
}

// F10: duplicates and reordering at 2 %: flagged by E2E, tolerated.
TEST(FaultInjection, F10_DuplicatesAndReorderingAreTolerated) {
  Rig rig(
      "name: dup\nseed: 9\nfaults: [{type: duplicate, probability: 0.02}, "
      "{type: reorder, probability: 0.02}]\n");
  rig.run_until(30.0);
  EXPECT_TRUE(rig.host_alive) << rig.host_error;
  EXPECT_EQ(rig.ecu.ecu.state(), EcuState::kEnabled);
  EXPECT_GT(rig.ecu.ecu.stats().rx_repeated, 10u);
  EXPECT_GT(rig.client.stats().duplicates, 10u);
}
