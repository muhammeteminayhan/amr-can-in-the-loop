// Last software gate before the drive controller: passes the velocity command only
// while it is fresh, finite, within limits, and no e-stop is engaged or latched.
// Otherwise it outputs zero (the drive controller and the ECU ramp down). ROS-free.
#pragma once

#include <cstdint>

namespace amr::safety {

struct GateConfig {
  uint64_t stale_timeout_ns{200'000'000};  // tighter than diff_drive's 0.5 s
  double max_linear{1.0};
  double min_linear{-0.5};
  double max_angular{2.0};
};

struct Twist2D {
  double vx{0.0};
  double wz{0.0};
};

enum class GateState : uint8_t {
  kPass,       // command forwarded unchanged
  kClamped,    // forwarded, limited to the configured envelope
  kNoInput,    // nothing received yet
  kStale,      // last command older than stale_timeout
  kNonFinite,  // NaN / inf in the last command
  kEstop,      // e-stop engaged or latched in the ECU
};

const char* to_string(GateState s);

class CommandGate {
public:
  explicit CommandGate(const GateConfig& cfg) : cfg_(cfg) {}

  void on_command(const Twist2D& cmd, uint64_t now_ns);
  void set_estop(bool engaged) { estop_ = engaged; }

  struct Output {
    Twist2D cmd;
    GateState state{GateState::kNoInput};
  };
  Output evaluate(uint64_t now_ns) const;

private:
  GateConfig cfg_;
  Twist2D last_{};
  uint64_t last_ns_{0};
  bool have_cmd_{false};
  bool estop_{false};
};

}  // namespace amr::safety
