#include <gtest/gtest.h>

#include "ecu_rig.hpp"

using amr::can::EcuState;
using amr::can::FaultCode;
using amr::can::ModeRequest;
using amr::ecu::Config;
using amr::ecu::EstopStop;
using amr::ecu::test::Rig;
namespace can = amr::can;

TEST(StateMachine, BootsIntoReadyAfterBootTime) {
  Rig rig;
  rig.run_ms(50);
  EXPECT_EQ(rig.ecu.state(), EcuState::kBoot);
  rig.run_ms(60);
  EXPECT_EQ(rig.ecu.state(), EcuState::kReady);
  EXPECT_FALSE(rig.ecu.torque_enabled());
}

TEST(StateMachine, EnableRefusedWithoutHostHeartbeat) {
  Rig rig;
  rig.run_ms(150);
  rig.send_mode(ModeRequest::kEnable);
  rig.run_ms(5);
  EXPECT_EQ(rig.ecu.state(), EcuState::kReady);
  rig.hb_on = true;
  rig.run_ms(60);
  rig.send_mode(ModeRequest::kEnable);
  rig.run_ms(2);
  EXPECT_EQ(rig.ecu.state(), EcuState::kEnabled);
  EXPECT_TRUE(rig.ecu.torque_enabled());
}

TEST(StateMachine, CommandTimeoutLatchesFault) {
  Rig rig;
  rig.enable();
  ASSERT_EQ(rig.ecu.state(), EcuState::kEnabled);
  rig.stream_cmd = false;
  const int ms = rig.run_until([&] { return rig.ecu.state() == EcuState::kFault; }, 500);
  // Last command at most one command period before the stream stopped.
  EXPECT_GE(ms, 100 - 10);
  EXPECT_LE(ms, 100 + 2);
  EXPECT_EQ(rig.ecu.fault(), FaultCode::kCmdTimeout);
  EXPECT_EQ(rig.fault_frames, 1u) << "ECU_FAULT is sent in the step that enters FAULT";
  EXPECT_EQ(rig.last_fault.code, FaultCode::kCmdTimeout);

  // Latched: commands resuming and ENABLE do not leave FAULT.
  rig.stream_cmd = true;
  rig.run_ms(100);
  rig.send_mode(ModeRequest::kEnable);
  rig.run_ms(100);
  EXPECT_EQ(rig.ecu.state(), EcuState::kFault);

  // Explicit reset -> READY, then ENABLE -> ENABLED.
  rig.send_mode(ModeRequest::kFaultReset);
  rig.run_ms(2);
  EXPECT_EQ(rig.ecu.state(), EcuState::kReady);
  EXPECT_EQ(rig.ecu.fault(), FaultCode::kNone);
  rig.send_mode(ModeRequest::kEnable);
  rig.run_ms(2);
  EXPECT_EQ(rig.ecu.state(), EcuState::kEnabled);
}

TEST(StateMachine, HeartbeatTimeoutFaults) {
  Rig rig;
  rig.enable();
  rig.hb_on = false;  // commands continue, heartbeat stops
  const int ms = rig.run_until([&] { return rig.ecu.state() == EcuState::kFault; }, 600);
  ASSERT_GT(ms, 0);
  EXPECT_EQ(rig.ecu.fault(), FaultCode::kHbTimeout);
  EXPECT_LE(ms, 250 + 2);
}

TEST(StateMachine, FaultResetRefusedWhileWheelsStillStopping) {
  Rig rig;
  rig.enable();
  rig.cmd = {15.0f, 15.0f};
  rig.run_ms(500);
  rig.stream_cmd = false;
  rig.run_until([&] { return rig.ecu.state() == EcuState::kFault; }, 200);
  ASSERT_TRUE(rig.ecu.stopping());
  rig.send_mode(ModeRequest::kFaultReset);
  rig.run_ms(1);
  EXPECT_EQ(rig.ecu.state(), EcuState::kFault) << "reset only at standstill";
}

TEST(StateMachine, EstopLatchesAndNeedsReleaseWithReset) {
  Rig rig;
  rig.enable();
  rig.cmd = {10.0f, 10.0f};
  rig.run_ms(400);
  rig.send_estop(true, false);
  rig.run_ms(1);
  EXPECT_EQ(rig.ecu.state(), EcuState::kEstop);
  EXPECT_TRUE(rig.ecu.stopping()) << "category 1: controlled stop first";
  ASSERT_GT(rig.run_until([&] { return !rig.ecu.torque_enabled(); }, 2000), 0);
  EXPECT_LT(std::abs(rig.plant.speed(0)), 0.5);

  // ENABLE, FAULT_RESET and "inactive without reset" all leave it latched.
  rig.send_mode(ModeRequest::kEnable);
  rig.send_mode(ModeRequest::kFaultReset);
  rig.send_estop(false, false);
  rig.run_ms(20);
  EXPECT_EQ(rig.ecu.state(), EcuState::kEstop);

  rig.send_estop(false, true);
  rig.run_ms(1);
  EXPECT_EQ(rig.ecu.state(), EcuState::kReady) << "never straight back to ENABLED";
  rig.send_mode(ModeRequest::kEnable);
  rig.run_ms(1);
  EXPECT_EQ(rig.ecu.state(), EcuState::kEnabled);
}

TEST(StateMachine, EstopIsHonouredOutOfSequenceButReleaseIsNot) {
  Rig rig;
  rig.enable();
  rig.cmd = {5.0f, 5.0f};
  rig.send_estop(false, false);  // gives the ECU's E2E receiver a reference counter
  rig.run_ms(200);
  // A restarted e-stop sender: counter jumps (delta 8..15 = wrong sequence).
  for (int i = 0; i < 9; ++i) {
    rig.estop_c.next();
  }
  rig.send_estop(true, false);
  rig.run_ms(1);
  EXPECT_EQ(rig.ecu.state(), EcuState::kEstop) << "valid CRC, odd counter: still a stop";
  EXPECT_EQ(rig.ecu.stats().estop_out_of_sequence, 1u);
  rig.run_until([&] { return !rig.ecu.torque_enabled(); }, 2000);

  // A corrupted e-stop frame (bad CRC) is not trusted, even with active set.
  can::Frame bad =
      can::encode(can::EstopCmd{true, false, can::EstopSource::kTest}, rig.estop_c.next());
  bad.data[0] ^= 0xFF;
  const auto crc_errors = rig.ecu.stats().rx_crc_errors;
  rig.send(bad);
  rig.run_ms(1);
  EXPECT_EQ(rig.ecu.stats().rx_crc_errors, crc_errors + 1);

  // Release out of sequence: ignored.
  for (int i = 0; i < 9; ++i) {
    rig.estop_c.next();
  }
  rig.send_estop(false, true);
  rig.run_ms(1);
  EXPECT_EQ(rig.ecu.state(), EcuState::kEstop) << "release needs an in-sequence frame";
  rig.send_estop(false, true);  // next counter: in sequence again
  rig.run_ms(1);
  EXPECT_EQ(rig.ecu.state(), EcuState::kReady);
}

TEST(StateMachine, EstopCategory0CutsTorqueImmediately) {
  Config cfg;
  cfg.estop_stop = EstopStop::kCategory0;
  Rig rig(cfg);
  rig.enable();
  rig.cmd = {10.0f, 10.0f};
  rig.run_ms(400);
  rig.send_estop(true, false);
  rig.run_ms(1);
  EXPECT_EQ(rig.ecu.state(), EcuState::kEstop);
  EXPECT_FALSE(rig.ecu.torque_enabled());
  EXPECT_FALSE(rig.plant.enabled());
}

TEST(StateMachine, EstopOverridesFault) {
  Rig rig;
  rig.enable();
  rig.stream_cmd = false;
  rig.run_ms(150);
  ASSERT_EQ(rig.ecu.state(), EcuState::kFault);
  rig.send_estop(true, false);
  rig.run_ms(1);
  EXPECT_EQ(rig.ecu.state(), EcuState::kEstop);
}

TEST(StateMachine, DisableStopsThenRemovesTorque) {
  Rig rig;
  rig.enable();
  rig.cmd = {12.0f, -12.0f};
  rig.run_ms(400);
  rig.send_mode(ModeRequest::kDisable);
  rig.run_ms(1);
  EXPECT_EQ(rig.ecu.state(), EcuState::kReady);
  EXPECT_TRUE(rig.ecu.torque_enabled());
  ASSERT_GT(rig.run_until([&] { return !rig.ecu.torque_enabled(); }, 2000), 0);
  EXPECT_LT(std::abs(rig.plant.speed(0)), 0.5);
  EXPECT_LT(std::abs(rig.plant.speed(1)), 0.5);
}

TEST(StateMachine, ControlledStopTimeMatchesDecelLimit) {
  Rig rig;
  rig.enable();
  rig.cmd = {13.3f, 13.3f};  // ~1.0 m/s with a 75 mm wheel
  rig.run_ms(800);
  ASSERT_NEAR(rig.plant.speed(0), 13.3, 0.3);
  rig.stream_cmd = false;
  rig.run_until([&] { return rig.ecu.state() == EcuState::kFault; }, 200);
  const int stop_ms = rig.run_until([&] { return std::abs(rig.plant.speed(0)) < 0.3; }, 2000);
  // 13.3 rad/s at 30 rad/s^2 = 443 ms of ramp; PI lag adds a little.
  EXPECT_GT(stop_ms, 400);
  EXPECT_LT(stop_ms, 600);
}

TEST(StateMachine, EncoderPlausibilityDetectsBlockedWheel) {
  Rig rig;
  rig.enable();
  rig.plant.blocked[1] = true;
  rig.cmd = {8.0f, 8.0f};
  const int ms = rig.run_until([&] { return rig.ecu.state() == EcuState::kFault; }, 2000);
  ASSERT_GT(ms, 0);
  EXPECT_EQ(rig.ecu.fault(), FaultCode::kEncoderPlausibility);
  rig.run_ms(1);
  EXPECT_EQ(rig.last_fault.detail, 1) << "detail names the wheel";
}

TEST(Config, DefaultsAreValidAndBadValuesRejected) {
  EXPECT_EQ(amr::ecu::validate(Config{}), nullptr);
  Config c;
  c.cmd_timeout_us = 1000;
  EXPECT_NE(amr::ecu::validate(c), nullptr);
  c = Config{};
  c.max_counter_delta = 15;
  EXPECT_NE(amr::ecu::validate(c), nullptr);
}
