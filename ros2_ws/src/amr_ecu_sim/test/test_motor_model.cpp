#include <gtest/gtest.h>

#include <cmath>

#include "amr_ecu_sim/motor_model.hpp"

using amr::ecu_sim::MotorModel;
using amr::ecu_sim::MotorParams;

namespace {
void run(MotorModel& m, double duty, bool enabled, double seconds) {
  for (int i = 0; i < static_cast<int>(seconds * 1000.0 + 0.5); ++i) {
    m.advance(duty, enabled, 0.001);
  }
}
}  // namespace

TEST(MotorModel, FirstOrderStepResponse) {
  MotorParams p;
  p.deadband_duty = 0.0;
  p.coulomb_decel_rad_s2 = 0.0;
  MotorModel m(p);
  run(m, 0.5, true, p.tau_s);  // one time constant: 63.2 %
  EXPECT_NEAR(m.velocity(), 0.632 * 12.5, 0.05);
  run(m, 0.5, true, 1.0);
  EXPECT_NEAR(m.velocity(), 12.5, 0.01);
}

TEST(MotorModel, DeadbandAndStiction) {
  MotorParams p;  // deadband 0.04, Coulomb 1.5 rad/s^2
  MotorModel m(p);
  run(m, 0.03, true, 1.0);
  EXPECT_EQ(m.velocity(), 0.0) << "inside the dead band";
  // Just outside the dead band the drive term (25*0.0104/0.08 = 3.3 rad/s^2) beats
  // friction, the steady state is below the ideal 0.26 rad/s by c*tau = 0.12 rad/s.
  run(m, 0.05, true, 1.0);
  EXPECT_GT(m.velocity(), 0.0);
  EXPECT_LT(m.velocity(), 25.0 * (0.05 - 0.04) / 0.96);
}

TEST(MotorModel, SaturatesAtFullDuty) {
  MotorModel m;
  run(m, 3.0, true, 1.0);
  // max speed minus the friction loss c * tau
  EXPECT_NEAR(m.velocity(), 25.0 - 1.5 * 0.08, 0.05);
}

TEST(MotorModel, TorqueOffCoastsAndFrictionStops) {
  MotorModel m;
  run(m, 0.6, true, 1.0);
  const double w0 = m.velocity();
  run(m, 0.0, false, 0.1);
  EXPECT_LT(m.velocity(), w0);
  EXPECT_GT(m.velocity(), 0.8 * w0) << "coasting is slow (tau_coast = 1 s)";
  run(m, 0.0, false, 10.0);
  EXPECT_EQ(m.velocity(), 0.0) << "Coulomb friction brings it to rest, no reversal";
}

TEST(MotorModel, EncoderQuantisesAndWraps) {
  MotorParams p;
  p.encoder_cpr = 4096;
  MotorModel m(p);
  m.set_angle(2.0 * M_PI);  // one revolution
  EXPECT_EQ(m.ticks(), 4096u);
  m.set_angle(-2.0 * M_PI / 4096.0 * 0.5);  // half a count backwards
  EXPECT_EQ(m.ticks(), 0xFFFFFFFFu) << "-1 as a free-running 32-bit counter";
}

TEST(MotorModel, Validation) {
  MotorParams p;
  EXPECT_EQ(amr::ecu_sim::validate(p), nullptr);
  p.deadband_duty = 1.0;
  EXPECT_NE(amr::ecu_sim::validate(p), nullptr);
}
