#include <gtest/gtest.h>

#include "amr_can_protocol/messages.hpp"

namespace can = amr::can;

TEST(Messages, IdsAreInPriorityOrder) {
  // Lower identifier wins arbitration: e-stop must beat everything else.
  EXPECT_LT(can::MsgInfo<can::EstopCmd>::kId, can::MsgInfo<can::EcuFault>::kId);
  EXPECT_LT(can::MsgInfo<can::EcuFault>::kId, can::MsgInfo<can::ModeReq>::kId);
  EXPECT_LT(can::MsgInfo<can::ModeReq>::kId, can::MsgInfo<can::WheelCmd>::kId);
  EXPECT_LT(can::MsgInfo<can::WheelCmd>::kId, can::MsgInfo<can::WheelFb>::kId);
  EXPECT_LT(can::MsgInfo<can::WheelFb>::kId, can::MsgInfo<can::EcuStatus>::kId);
  EXPECT_LT(can::MsgInfo<can::EcuStatus>::kId, can::MsgInfo<can::HbHost>::kId);
  EXPECT_LE(can::MsgInfo<can::HbEcu>::kId, 0x7FFu);  // 11-bit
}

TEST(Messages, WheelCmdRoundTrip) {
  const can::WheelCmd in{1.234f, -5.678f, 0};
  const can::Frame f = can::encode(in, 9);
  EXPECT_EQ(f.id, 0x100u);
  EXPECT_EQ(f.dlc, 6);
  can::WheelCmd out;
  ASSERT_TRUE(can::decode(f, out));
  EXPECT_NEAR(out.left_rad_s, 1.234f, 0.0005f);
  EXPECT_NEAR(out.right_rad_s, -5.678f, 0.0005f);
  EXPECT_EQ(can::e2e_counter(f), 9);
}

TEST(Messages, WheelCmdSaturatesOutOfRange) {
  can::WheelCmd out;
  ASSERT_TRUE(can::decode(can::encode(can::WheelCmd{100.0f, -100.0f, 0}, 0), out));
  EXPECT_NEAR(out.left_rad_s, 32.767f, 1e-3f);
  EXPECT_NEAR(out.right_rad_s, -32.768f, 1e-3f);
}

TEST(Messages, SmallNegativeRoundsToZero) {
  can::WheelCmd out;
  ASSERT_TRUE(can::decode(can::encode(can::WheelCmd{-0.0004f, 0.0004f, 0}, 0), out));
  EXPECT_EQ(out.left_rad_s, 0.0f);
  EXPECT_EQ(out.right_rad_s, 0.0f);
}

TEST(Messages, WheelFbRoundTrip) {
  const can::WheelFb in{11, 65535, 1, 54321};
  can::WheelFb out;
  ASSERT_TRUE(can::decode(can::encode(in, 2), out));
  EXPECT_EQ(out.cmd_counter_echo, 11);
  EXPECT_EQ(out.left_ticks, 65535);
  EXPECT_EQ(out.right_ticks, 1);
  EXPECT_EQ(out.sample_time_100us, 54321);
}

TEST(Messages, StatusRoundTrip) {
  const can::EcuStatus in{can::EcuState::kEstop,
                          can::FaultCode::kHbTimeout,
                          can::status_flags::kEstopLatched | can::status_flags::kStopping,
                          -1.0f,
                          0.37f,
                          255,
                          3};
  can::EcuStatus out;
  ASSERT_TRUE(can::decode(can::encode(in, 15), out));
  EXPECT_EQ(out.state, can::EcuState::kEstop);
  EXPECT_EQ(out.fault, can::FaultCode::kHbTimeout);
  EXPECT_EQ(out.flags, in.flags);
  EXPECT_NEAR(out.left_duty, -1.0f, 0.006f);
  EXPECT_NEAR(out.right_duty, 0.37f, 0.006f);
  EXPECT_EQ(out.rx_crc_errors, 255);
}

TEST(Messages, SmallMessagesRoundTrip) {
  can::EstopCmd e;
  ASSERT_TRUE(can::decode(can::encode(can::EstopCmd{true, true, can::EstopSource::kRemote}, 1), e));
  EXPECT_TRUE(e.active);
  EXPECT_TRUE(e.reset_request);
  EXPECT_EQ(e.source, can::EstopSource::kRemote);

  can::ModeReq m;
  ASSERT_TRUE(can::decode(can::encode(can::ModeReq{can::ModeRequest::kFaultReset}, 1), m));
  EXPECT_EQ(m.request, can::ModeRequest::kFaultReset);

  can::EcuFault fl;
  ASSERT_TRUE(can::decode(
      can::encode(can::EcuFault{can::EcuState::kFault, can::FaultCode::kInternal, 42}, 1), fl));
  EXPECT_EQ(fl.code, can::FaultCode::kInternal);
  EXPECT_EQ(fl.detail, 42);

  can::HbHost h;
  ASSERT_TRUE(can::decode(can::encode(can::HbHost{can::HostState::kError}, 1), h));
  EXPECT_EQ(h.state, can::HostState::kError);
  can::HbEcu he;
  ASSERT_TRUE(can::decode(can::encode(can::HbEcu{can::EcuState::kEnabled}, 1), he));
  EXPECT_EQ(he.state, can::EcuState::kEnabled);
}

TEST(Messages, DecodeRejectsOtherIds) {
  can::WheelCmd out;
  EXPECT_FALSE(can::decode(can::encode(can::WheelFb{}, 0), out));
}
