#include "amr_ecu_core/config.hpp"

namespace amr::ecu {

const char* validate(const Config& c) {
  if (c.loop_period_us == 0) {
    return "loop_period_us must be > 0";
  }
  if (c.cmd_timeout_us < 2 * c.loop_period_us) {
    return "cmd_timeout_us must cover at least two loop periods";
  }
  if (c.hb_timeout_us < 2 * c.hb_period_us) {
    return "hb_timeout_us must cover at least two heartbeat periods";
  }
  if (c.encoder_cpr == 0) {
    return "encoder_cpr must be > 0";
  }
  if (c.max_wheel_speed <= 0.0f || c.accel_limit <= 0.0f || c.stop_decel <= 0.0f) {
    return "max_wheel_speed, accel_limit and stop_decel must be > 0";
  }
  if (c.max_counter_delta < 1 || c.max_counter_delta > 14) {
    return "max_counter_delta must be in 1..14";
  }
  if (c.max_rx_per_step == 0) {
    return "max_rx_per_step must be > 0";
  }
  return nullptr;
}

}  // namespace amr::ecu
