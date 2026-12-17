// Brushed DC wheel drive, as seen from the ECU: duty in, wheel angle out.
//   torque on : dw/dt = (w_max * u_eff - w) / tau - c * sign(w)
//   torque off: dw/dt = -w / tau_coast - c * sign(w)
//   u_eff = sign(u) * max(0, |u| - deadband) / (1 - deadband), |u| <= 1 (saturation)
// c is Coulomb friction (with stiction: the wheel stays at rest until the drive term
// exceeds it). tau lumps motor and reflected robot inertia. The encoder quantises the
// angle to `encoder_cpr` counts per revolution into a free-running 32-bit counter.
#pragma once

#include <cstdint>

namespace amr::ecu_sim {

struct MotorParams {
  double max_speed_rad_s{25.0};
  double tau_s{0.08};
  double coast_tau_s{1.0};
  double deadband_duty{0.04};
  double coulomb_decel_rad_s2{1.5};
  double gain_scale{1.0};  // per-motor mismatch
  double encoder_cpr{16384.0};
  double substep_s{1e-4};
};

const char* validate(const MotorParams& p);

class MotorModel {
public:
  explicit MotorModel(const MotorParams& p = {}) : p_(p) {}

  // Integrate `dt` seconds with the given input (sub-stepped internally).
  void advance(double duty, bool enabled, double dt);

  double velocity() const { return w_; }
  double angle() const { return theta_; }
  uint32_t ticks() const;
  // Externally imposed state (e.g. the Gazebo joint is the truth for the angle).
  void set_angle(double theta) { theta_ = theta; }
  void reset() {
    w_ = 0.0;
    theta_ = 0.0;
  }
  const MotorParams& params() const { return p_; }

private:
  void substep(double duty, bool enabled, double h);

  MotorParams p_;
  double w_{0.0};
  double theta_{0.0};
};

}  // namespace amr::ecu_sim
