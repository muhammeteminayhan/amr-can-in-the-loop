#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "amr_ecu_core/pi_controller.hpp"
#include "ecu_rig.hpp"

using amr::ecu::PiController;
using amr::ecu::PiGains;

namespace {
// Closed loop against a first-order plant (gain 25 rad/s per duty, tau 80 ms).
struct NaivePi {
  explicit NaivePi(PiGains g) : g_(g) {}
  float update(float ref, float meas, float dt) {
    const float err = ref - meas;
    integ += g_.ki * err * dt;
    return std::clamp(g_.kff * ref + g_.kp * err + integ, -1.0f, 1.0f);
  }
  PiGains g_;
  float integ{0.0f};
};

template <typename Controller>
struct Loop {
  explicit Loop(PiGains g) : pi(g) {}
  float step(float ref, double dt = 0.001) {
    const float u = pi.update(ref, static_cast<float>(w), static_cast<float>(dt));
    const double target = blocked ? 0.0 : 25.0 * u;
    w = blocked ? 0.0 : w + (target - w) * (1.0 - std::exp(-dt / 0.08));
    return u;
  }
  Controller pi;
  double w{0.0};
  bool blocked{false};
};
}  // namespace

TEST(Pi, TracksStepWithoutSteadyStateError) {
  Loop<PiController> loop(PiGains{});
  for (int i = 0; i < 1000; ++i) {
    loop.step(10.0f);
  }
  EXPECT_NEAR(loop.w, 10.0, 0.05);
}

TEST(Pi, OutputIsSaturated) {
  PiController pi(PiGains{});
  EXPECT_FLOAT_EQ(pi.update(1000.0f, 0.0f, 0.001f), 1.0f);
  EXPECT_FLOAT_EQ(pi.update(-1000.0f, 0.0f, 0.001f), -1.0f);
}

TEST(Pi, AntiWindupKeepsIntegratorBoundedAndRecoversFast) {
  // Wheel blocked for 2 s with a large error, then released. Compared with the same
  // PI without anti-windup, whose integral winds up to ki * err * t = 16 duty.
  auto run = [](auto& loop, double& peak, int& settle_ms) {
    loop.blocked = true;
    for (int i = 0; i < 2000; ++i) {
      loop.step(10.0f);
    }
    loop.blocked = false;
    peak = 0.0;
    settle_ms = -1;
    for (int i = 0; i < 3000; ++i) {
      loop.step(10.0f);
      peak = std::max(peak, loop.w);
      if (std::fabs(loop.w - 10.0) > 0.2) {
        settle_ms = -1;
      } else if (settle_ms < 0) {
        settle_ms = i;
      }
    }
  };
  Loop<PiController> aw(PiGains{});
  Loop<NaivePi> naive(PiGains{});
  double aw_peak = 0.0;
  double naive_peak = 0.0;
  int aw_settle = 0;
  int naive_settle = 0;
  run(aw, aw_peak, aw_settle);
  run(naive, naive_peak, naive_settle);

  EXPECT_LE(std::fabs(aw.pi.integrator()), 1.0f);
  EXPECT_NEAR(aw.w, 10.0, 0.05);
  ASSERT_GE(aw_settle, 0);
  EXPECT_LT(aw_peak, 10.0 * 1.4);
  EXPECT_GT(naive_peak, 24.0) << "naive PI runs into saturation after release";
  EXPECT_TRUE(naive_settle < 0 || naive_settle > 4 * aw_settle)
      << "anti-windup settles at least 4x faster (aw " << aw_settle << " ms, naive " << naive_settle
      << " ms)";
}

TEST(Pi, SaturationFlagWhileBlocked) {
  Loop<PiController> loop(PiGains{});
  loop.blocked = true;
  for (int i = 0; i < 500; ++i) {
    loop.step(10.0f);
  }
  EXPECT_TRUE(loop.pi.saturated());
}

TEST(Pi, ResetClearsState) {
  PiController pi(PiGains{});
  for (int i = 0; i < 100; ++i) {
    pi.update(5.0f, 0.0f, 0.001f);
  }
  ASSERT_GT(pi.integrator(), 0.0f);
  pi.reset();
  EXPECT_EQ(pi.integrator(), 0.0f);
}

TEST(Pi, EcuTracksCommandOnTestPlant) {
  amr::ecu::test::Rig rig;
  rig.enable();
  rig.cmd = {8.0f, -4.0f};
  rig.run_ms(600);
  EXPECT_NEAR(rig.plant.speed(0), 8.0, 0.2);
  EXPECT_NEAR(rig.plant.speed(1), -4.0, 0.2);
  EXPECT_NEAR(rig.ecu.measured_velocity()[0], 8.0f, 0.3f);
}
