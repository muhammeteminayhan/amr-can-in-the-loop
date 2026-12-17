#include <gtest/gtest.h>

#include <cmath>

#include "amr_ecu_core/velocity_estimator.hpp"

using amr::ecu::VelocityEstimator;

TEST(VelocityEstimator, ConstantSpeed) {
  VelocityEstimator est(16384, 10);
  // 1 rev/s = 2*pi rad/s = 16384 counts/s -> 16.384 counts/ms
  for (int i = 0; i <= 100; ++i) {
    const auto ticks = static_cast<uint32_t>(std::llround(16.384 * i));
    est.update(static_cast<uint64_t>(i) * 1000u, ticks);
  }
  // One count over the 10 ms window is 2*pi/16384/0.01 = 0.038 rad/s of quantisation.
  EXPECT_NEAR(est.velocity(), 2.0 * M_PI, 0.04);
}

TEST(VelocityEstimator, CounterWrapAroundIsTransparent) {
  VelocityEstimator est(16384, 10);
  const uint32_t start = 0xFFFFFF00u;  // wraps after 256 counts
  for (int i = 0; i <= 100; ++i) {
    const uint32_t ticks = start + static_cast<uint32_t>(i * 20);
    est.update(static_cast<uint64_t>(i) * 1000u, ticks);
  }
  // 20 counts/ms = 20000 counts/s
  EXPECT_NEAR(est.velocity(), 20000.0 * 2.0 * M_PI / 16384.0, 1e-3);
}

TEST(VelocityEstimator, NegativeSpeed) {
  VelocityEstimator est(1000, 5);
  for (int i = 0; i <= 20; ++i) {
    est.update(static_cast<uint64_t>(i) * 1000u, static_cast<uint32_t>(-i * 3));
  }
  EXPECT_NEAR(est.velocity(), -3000.0 * 2.0 * M_PI / 1000.0, 1e-2);
}

TEST(VelocityEstimator, FirstSampleIsZero) {
  VelocityEstimator est(1000, 5);
  EXPECT_EQ(est.update(0, 12345), 0.0f);
}
