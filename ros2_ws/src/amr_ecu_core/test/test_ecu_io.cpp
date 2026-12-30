// CAN-level behaviour of the ECU: E2E rejection, feedback content, bounded work.
#include <gtest/gtest.h>

#include "amr_can_protocol/e2e.hpp"
#include "ecu_rig.hpp"

using amr::can::EcuState;
using amr::can::FaultCode;
using amr::can::Frame;
using amr::ecu::test::Rig;

TEST(EcuIo, CorruptedCommandsDoNotRefreshTheTimeout) {
  Rig rig;
  rig.enable();
  rig.tamper = [](Frame& f) {
    if (f.id == 0x100) {
      f.data[3] ^= 0x01;  // single bit flip in the left speed
    }
    return true;
  };
  rig.cmd = {5.0f, 5.0f};
  const int ms = rig.run_until([&] { return rig.ecu.state() == EcuState::kFault; }, 500);
  ASSERT_GT(ms, 0);
  // Every command is rejected; the timeout (100 ms) fires before the E2E error
  // bucket (8 per error, threshold 256 -> 32 errors = 320 ms at 100 Hz) does.
  EXPECT_EQ(rig.ecu.fault(), FaultCode::kCmdTimeout);
  EXPECT_GE(rig.ecu.stats().rx_crc_errors, 9u);
  EXPECT_LT(std::abs(rig.ecu.command()[0]), 1e-6f) << "no corrupted value was applied";
}

TEST(EcuIo, SporadicCorruptionTolerated) {
  Rig rig;
  rig.enable();
  int n = 0;
  rig.tamper = [&n](Frame& f) {
    if (f.id == 0x100 && (++n % 20) == 0) {
      f.data[0] ^= 0xFF;  // 5 % of commands corrupted
    }
    return true;
  };
  rig.cmd = {5.0f, 5.0f};
  rig.run_ms(5000);
  EXPECT_EQ(rig.ecu.state(), EcuState::kEnabled);
  EXPECT_GE(rig.ecu.stats().rx_crc_errors, 20u);
}

TEST(EcuIo, SustainedCorruptionTripsErrorRate) {
  Rig rig;
  rig.enable();
  int n = 0;
  rig.tamper = [&n](Frame& f) {
    if (f.id == 0x100 && (++n % 2) == 0) {
      f.data[0] ^= 0xFF;  // every other command corrupted: commands still arrive
    }
    return true;
  };
  rig.cmd = {5.0f, 5.0f};
  const int ms = rig.run_until([&] { return rig.ecu.state() == EcuState::kFault; }, 10000);
  ASSERT_GT(ms, 0);
  EXPECT_EQ(rig.ecu.fault(), FaultCode::kE2eErrorRate);
}

TEST(EcuIo, StuckCounterDetectedByTimeout) {
  Rig rig;
  rig.enable();
  rig.tamper = [](Frame& f) {
    if (f.id == 0x100) {
      amr::can::e2e_protect(f, 7);  // sender keeps transmitting counter 7
    }
    return true;
  };
  const int ms = rig.run_until([&] { return rig.ecu.state() == EcuState::kFault; }, 500);
  ASSERT_GT(ms, 0);
  EXPECT_EQ(rig.ecu.fault(), FaultCode::kCmdTimeout);
  EXPECT_GT(rig.ecu.stats().rx_repeated, 5u);
}

TEST(EcuIo, ReorderedStaleCommandIsNotApplied) {
  Rig rig;
  rig.enable();
  rig.stream_cmd = false;
  const Frame old_frame = amr::can::encode(amr::can::WheelCmd{9.0f, 9.0f, 0}, rig.cmd_c.next());
  rig.send_cmd(2.0f, 2.0f);
  rig.run_ms(1);
  ASSERT_NEAR(rig.ecu.command()[0], 2.0f, 1e-3f);
  rig.host_ep.send(old_frame);  // arrives after the newer one
  rig.run_ms(1);
  EXPECT_NEAR(rig.ecu.command()[0], 2.0f, 1e-3f);
  EXPECT_EQ(rig.ecu.stats().rx_seq_errors, 1u);
}

TEST(EcuIo, FeedbackEchoesCommandCounterAndWrapsTicks) {
  Rig rig;
  rig.plant.tick_offset = 0xFFFFFFF0u;  // hardware counter about to wrap
  rig.enable();
  rig.cmd = {6.0f, -6.0f};
  rig.run_ms(300);
  rig.stream_cmd = false;
  rig.send_cmd(6.0f, -6.0f);
  const uint8_t expected_echo = static_cast<uint8_t>((rig.cmd_c.next() + 15) & 0x0F);
  rig.run_ms(1);
  EXPECT_EQ(rig.last_fb.cmd_counter_echo, expected_echo);

  // Host-side unwrap of the 16-bit ticks reproduces the plant angle.
  const uint16_t t0 = rig.last_fb.left_ticks;
  const double a0 = rig.plant.angle(0);
  rig.stream_cmd = true;
  rig.run_ms(500);
  rig.stream_cmd = false;
  rig.send_cmd(6.0f, -6.0f);  // feedback sampled in this step, like t0
  rig.run_ms(1);
  const int32_t dt = amr::can::wrap_delta_u16(rig.last_fb.left_ticks, t0);
  EXPECT_NEAR(dt * 2.0 * M_PI / 16384.0, rig.plant.angle(0) - a0, 2e-3);
}

TEST(EcuIo, FeedbackOnCommandAndPeriodic) {
  Rig rig;
  rig.hb_on = true;
  rig.run_ms(200);
  const uint64_t idle_fb = rig.fb_count;
  EXPECT_NEAR(static_cast<double>(idle_fb), 20.0, 2.0) << "100 Hz periodic feedback when idle";
  rig.send_mode(amr::can::ModeRequest::kEnable);
  rig.stream_cmd = true;
  rig.cmd_period_ms = 2;  // 500 Hz commands
  rig.run_ms(100);
  EXPECT_GE(rig.fb_count - idle_fb, 50u) << "one feedback per command";
}

TEST(EcuIo, FloodIsBoundedPerStep) {
  Rig rig;
  rig.enable();
  // 200 frames of an unknown high-priority id every millisecond.
  Frame junk;
  junk.id = 0x001;
  junk.dlc = 8;
  for (int ms = 0; ms < 200; ++ms) {
    for (int i = 0; i < 200; ++i) {
      rig.host_ep.send(junk);
    }
    rig.run_ms(1);
  }
  EXPECT_GT(rig.ecu.stats().rx_budget_exhausted, 150u);
  // On a real bus the flood would also starve the commands (arbitration); here they
  // queue behind it and the command timeout is what protects the robot.
  EXPECT_NE(rig.ecu.state(), EcuState::kEnabled);
  EXPECT_EQ(rig.ecu.fault(), FaultCode::kCmdTimeout);
}

TEST(EcuIo, StatusAndHeartbeatPeriods) {
  Rig rig;
  rig.hb_on = true;
  rig.run_ms(1000);
  EXPECT_NEAR(static_cast<double>(rig.hb_rx), 20.0, 1.0);
  EXPECT_EQ(rig.last_status.state, EcuState::kReady);
  EXPECT_TRUE(rig.last_status.flags & amr::can::status_flags::kHostHbOk);
}

namespace {

// Every host counter jumps by 9 (more than max_counter_delta = 7), as when the host
// opens a new socket and starts its counters anywhere.
void jump_host_counters(Rig& rig) {
  for (int i = 0; i < 8; ++i) {
    rig.hb_c.next();
    rig.cmd_c.next();
    rig.mode_c.next();
  }
}

}  // namespace

// The recorded session (amr_can_protocol/test/fixtures): after the e-stop the host's
// drive is configured again and its counters restart. After a silence longer than the
// heartbeat timeout that is a new host session: no sequence errors, and the first
// ENABLE is accepted.
TEST(EcuIo, HostCountersRestartAfterASilenceStartANewSession) {
  Rig rig;
  rig.enable();
  rig.run_ms(100);
  rig.send_mode(amr::can::ModeRequest::kDisable);
  rig.run_ms(5);
  ASSERT_EQ(rig.ecu.state(), EcuState::kReady);
  rig.hb_on = false;
  rig.stream_cmd = false;
  rig.run_ms(1000);

  jump_host_counters(rig);
  rig.hb_on = true;
  rig.run_ms(60);
  rig.send_mode(amr::can::ModeRequest::kEnable);
  rig.stream_cmd = true;
  rig.run_ms(2);
  EXPECT_EQ(rig.ecu.state(), EcuState::kEnabled) << "first ENABLE accepted";
  EXPECT_EQ(rig.ecu.stats().rx_seq_errors, 0u);
  EXPECT_EQ(rig.ecu.stats().host_session_restarts, 1u);
}

// Within a session a jump is still a sequence error.
TEST(EcuIo, HostCounterJumpWithoutASilenceIsASequenceError) {
  Rig rig;
  rig.hb_on = true;
  rig.run_ms(300);
  jump_host_counters(rig);
  rig.run_ms(60);
  EXPECT_EQ(rig.ecu.stats().rx_seq_errors, 1u);
  EXPECT_EQ(rig.ecu.stats().host_session_restarts, 0u);
  EXPECT_EQ(rig.ecu.state(), EcuState::kReady);
}

// The restart cannot enable the drive from one stale frame: ENABLE needs a heartbeat.
TEST(EcuIo, AfterASilenceALoneEnableDoesNotEnable) {
  Rig rig;
  rig.hb_on = true;
  rig.run_ms(300);
  rig.hb_on = false;
  rig.run_ms(1000);
  jump_host_counters(rig);
  rig.send_mode(amr::can::ModeRequest::kEnable);
  rig.run_ms(5);
  EXPECT_EQ(rig.ecu.state(), EcuState::kReady);
}
