#include "amr_ecu_sim/motor_model.hpp"

#include <algorithm>
#include <cmath>

namespace amr::ecu_sim {

const char* validate(const MotorParams& p) {
  if (p.max_speed_rad_s <= 0.0 || p.tau_s <= 0.0 || p.coast_tau_s <= 0.0) {
    return "max_speed_rad_s, tau_s and coast_tau_s must be > 0";
  }
  if (p.deadband_duty < 0.0 || p.deadband_duty >= 1.0) {
    return "deadband_duty must be in [0, 1)";
  }
  if (p.coulomb_decel_rad_s2 < 0.0 || p.encoder_cpr <= 0.0 || p.substep_s <= 0.0) {
    return "coulomb_decel_rad_s2 >= 0, encoder_cpr > 0, substep_s > 0 required";
  }
  return nullptr;
}

void MotorModel::advance(double duty, bool enabled, double dt) {
  if (!(dt > 0.0)) {
    return;
  }
  const auto n = static_cast<int>(std::ceil(dt / p_.substep_s));
  const double h = dt / n;
  for (int i = 0; i < n; ++i) {
    substep(duty, enabled, h);
  }
}

void MotorModel::substep(double duty, bool enabled, double h) {
  double drive = 0.0;  // rad/s^2 before friction
  if (enabled) {
    const double u = std::clamp(duty, -1.0, 1.0);
    const double mag = std::max(0.0, std::fabs(u) - p_.deadband_duty) / (1.0 - p_.deadband_duty);
    const double u_eff = std::copysign(mag, u);
    drive = (p_.max_speed_rad_s * p_.gain_scale * u_eff - w_) / p_.tau_s;
  } else {
    drive = -w_ / p_.coast_tau_s;
  }
  const double c = p_.coulomb_decel_rad_s2;
  if (w_ == 0.0) {
    // Stiction: no motion until the drive overcomes friction.
    if (std::fabs(drive) <= c) {
      return;
    }
    w_ += (drive - std::copysign(c, drive)) * h;
  } else {
    const double w_next = w_ + (drive - std::copysign(c, w_)) * h;
    // Friction cannot reverse the motion within one step.
    w_ = (w_next * w_ < 0.0 && std::fabs(drive) <= c) ? 0.0 : w_next;
  }
  theta_ += w_ * h;
}

uint32_t MotorModel::ticks() const {
  const double counts = std::floor(theta_ * p_.encoder_cpr / (2.0 * M_PI));
  // Two's complement wrap of the signed count into a 32-bit hardware counter.
  return static_cast<uint32_t>(static_cast<int64_t>(counts));
}

}  // namespace amr::ecu_sim
