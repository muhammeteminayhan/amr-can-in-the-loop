#pragma once

#include <cstdint>

namespace amr::ecu {

struct PiGains {
  float kp{0.04f};   // duty per rad/s of error
  float ki{0.8f};    // duty per rad of integrated error
  float kff{0.04f};  // velocity feed-forward, duty per rad/s (~ 1 / no-load speed)
};

// How the ECU removes motion on e-stop (IEC 60204-1 stop categories, modelled in
// software only; a real robot does this with STO hardware and brakes).
enum class EstopStop : uint8_t {
  kCategory0 = 0,  // torque off immediately, wheels coast
  kCategory1 = 1,  // controlled deceleration, then torque off (SS1-like)
};

struct Config {
  // Timing
  uint32_t loop_period_us{1000};
  uint32_t boot_time_us{100'000};
  uint32_t cmd_timeout_us{100'000};  // no valid WHEEL_CMD while ENABLED -> FAULT
  uint32_t hb_timeout_us{250'000};   // no valid HB_HOST -> FAULT (when ENABLED)
  uint32_t fb_period_us{10'000};     // WHEEL_FB at least this often
  bool fb_on_command{true};          // also send WHEEL_FB right after each accepted command
  uint32_t status_period_us{50'000};
  uint32_t hb_period_us{50'000};

  // Motion
  uint32_t encoder_cpr{16384};       // counts per wheel revolution (after quadrature)
  uint32_t vel_window_samples{10};   // velocity estimate over this many loop periods
  float max_wheel_speed{20.0f};      // rad/s, command clamp
  float accel_limit{40.0f};          // rad/s^2 set-point slew in normal operation
  float stop_decel{30.0f};           // rad/s^2 for controlled stops (fault, e-stop cat. 1, disable)
  float stop_speed_threshold{0.3f};  // rad/s: below this the wheel counts as stopped
  uint32_t stop_hold_us{30'000};     // stopped for this long -> torque off
  uint32_t stop_max_time_us{1'500'000};  // torque off at the latest after this
  EstopStop estop_stop{EstopStop::kCategory1};
  PiGains pi{};

  // Diagnostics
  uint8_t max_counter_delta{7};
  // E2E error "leaky bucket", like CAN error confinement: +inc per rejected frame,
  // -1 per accepted frame, FAULT at threshold. Sporadic errors never trip it;
  // a sustained error ratio above 1/(inc+1) does.
  uint16_t e2e_error_increment{8};
  uint16_t e2e_error_threshold{256};
  // Encoder plausibility: |duty| above this while |speed| stays below the speed
  // threshold for longer than the time -> FAULT (encoder lost or wheel blocked).
  float plaus_duty{0.6f};
  float plaus_speed{0.5f};
  uint32_t plaus_time_us{300'000};
  uint32_t max_rx_per_step{16};  // bounded work per cycle, even under a frame flood
};

// Returns nullptr if valid, else a short description of the first problem.
const char* validate(const Config& c);

}  // namespace amr::ecu
