#include <gtest/gtest.h>

#include <limits>

#include "amr_safety/command_gate.hpp"

using amr::safety::CommandGate;
using amr::safety::GateConfig;
using amr::safety::GateState;

namespace {
constexpr uint64_t kMs = 1'000'000;
}

TEST(CommandGate, ZeroUntilTheFirstCommand) {
  CommandGate g(GateConfig{});
  const auto out = g.evaluate(5 * kMs);
  EXPECT_EQ(out.state, GateState::kNoInput);
  EXPECT_EQ(out.cmd.vx, 0.0);
}

TEST(CommandGate, PassesFreshCommandsAndGoesStale) {
  CommandGate g(GateConfig{});
  g.on_command({0.4, 0.3}, 100 * kMs);
  auto out = g.evaluate(150 * kMs);
  EXPECT_EQ(out.state, GateState::kPass);
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.4);
  EXPECT_DOUBLE_EQ(out.cmd.wz, 0.3);
  EXPECT_EQ(g.evaluate(300 * kMs).state, GateState::kPass);  // exactly 200 ms old
  out = g.evaluate(301 * kMs);
  EXPECT_EQ(out.state, GateState::kStale);
  EXPECT_EQ(out.cmd.vx, 0.0);
  g.on_command({0.1, 0.0}, 310 * kMs);
  EXPECT_EQ(g.evaluate(311 * kMs).state, GateState::kPass) << "recovers with fresh input";
}

TEST(CommandGate, ClampsToTheEnvelope) {
  CommandGate g(GateConfig{});
  g.on_command({3.0, -5.0}, 0);
  auto out = g.evaluate(1);
  EXPECT_EQ(out.state, GateState::kClamped);
  EXPECT_DOUBLE_EQ(out.cmd.vx, 1.0);
  EXPECT_DOUBLE_EQ(out.cmd.wz, -2.0);
  g.on_command({-2.0, 0.0}, 0);
  EXPECT_DOUBLE_EQ(g.evaluate(1).cmd.vx, -0.5) << "reverse is slower";
}

TEST(CommandGate, NonFiniteIsZero) {
  CommandGate g(GateConfig{});
  g.on_command({std::numeric_limits<double>::quiet_NaN(), 0.0}, 0);
  EXPECT_EQ(g.evaluate(1).state, GateState::kNonFinite);
  g.on_command({0.2, std::numeric_limits<double>::infinity()}, 0);
  const auto out = g.evaluate(1);
  EXPECT_EQ(out.state, GateState::kNonFinite);
  EXPECT_EQ(out.cmd.wz, 0.0);
}

TEST(CommandGate, EstopWinsUntilCleared) {
  CommandGate g(GateConfig{});
  g.on_command({0.5, 0.0}, 0);
  g.set_estop(true);
  EXPECT_EQ(g.evaluate(1).state, GateState::kEstop);
  EXPECT_EQ(g.evaluate(1).cmd.vx, 0.0);
  g.set_estop(false);
  EXPECT_EQ(g.evaluate(1).state, GateState::kPass);
}
