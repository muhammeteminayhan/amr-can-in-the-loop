#include "amr_safety/command_gate.hpp"

#include <algorithm>
#include <cmath>

namespace amr::safety {

const char* to_string(GateState s) {
  switch (s) {
    case GateState::kPass:
      return "pass";
    case GateState::kClamped:
      return "clamped";
    case GateState::kNoInput:
      return "no input";
    case GateState::kStale:
      return "stale command";
    case GateState::kNonFinite:
      return "non-finite command";
    case GateState::kEstop:
      return "e-stop";
  }
  return "?";
}

void CommandGate::on_command(const Twist2D& cmd, uint64_t now_ns) {
  last_ = cmd;
  last_ns_ = now_ns;
  have_cmd_ = true;
}

CommandGate::Output CommandGate::evaluate(uint64_t now_ns) const {
  if (estop_) {
    return {{}, GateState::kEstop};
  }
  if (!have_cmd_) {
    return {{}, GateState::kNoInput};
  }
  if (now_ns - last_ns_ > cfg_.stale_timeout_ns) {
    return {{}, GateState::kStale};
  }
  if (!std::isfinite(last_.vx) || !std::isfinite(last_.wz)) {
    return {{}, GateState::kNonFinite};
  }
  Twist2D out{std::clamp(last_.vx, cfg_.min_linear, cfg_.max_linear),
              std::clamp(last_.wz, -cfg_.max_angular, cfg_.max_angular)};
  const bool clamped = out.vx != last_.vx || out.wz != last_.wz;
  return {out, clamped ? GateState::kClamped : GateState::kPass};
}

}  // namespace amr::safety
