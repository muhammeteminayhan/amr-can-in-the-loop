// PI velocity controller with feed-forward and anti-windup by conditional
// integration (clamping): the integrator only moves when that does not push an
// already saturated output further into saturation.
#pragma once

#include <algorithm>

#include "amr_ecu_core/config.hpp"

namespace amr::ecu {

class PiController {
public:
  explicit PiController(const PiGains& g = {}, float out_limit = 1.0f) : g_(g), limit_(out_limit) {}

  float update(float ref, float meas, float dt) {
    const float err = ref - meas;
    const float p_ff = g_.kff * ref + g_.kp * err;
    const float candidate = integ_ + g_.ki * err * dt;
    const float unsat = p_ff + candidate;
    const bool high = unsat > limit_;
    const bool low = unsat < -limit_;
    // Integrate unless saturated in the direction the error pushes.
    if (!((high && err > 0.0f) || (low && err < 0.0f))) {
      integ_ = std::clamp(candidate, -limit_, limit_);
    }
    const float out = p_ff + integ_;
    saturated_ = out >= limit_ || out <= -limit_;
    return std::clamp(out, -limit_, limit_);
  }

  void reset() {
    integ_ = 0.0f;
    saturated_ = false;
  }
  float integrator() const { return integ_; }
  bool saturated() const { return saturated_; }
  void set_gains(const PiGains& g) { g_ = g; }

private:
  PiGains g_;
  float limit_;
  float integ_{0.0f};
  bool saturated_{false};
};

}  // namespace amr::ecu
