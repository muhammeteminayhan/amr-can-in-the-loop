// Linux implementation of the ECU HAL: CLOCK_MONOTONIC, simulated wheel drives,
// and real-time helpers for the 1 kHz loop.
#pragma once

#include <array>
#include <cstdint>
#include <string>

#include "amr_ecu_core/hal.hpp"
#include "amr_ecu_sim/motor_model.hpp"

namespace amr::ecu_sim {

class MonotonicClock final : public ecu::Clock {
public:
  uint64_t now_us() override;
};

uint64_t monotonic_ns();

// Two motor models behind the MotorDriver / EncoderReader interfaces. In the
// standalone plant the models integrate the wheel angle themselves ("wheels in the
// air"). In the Gazebo plant the encoder angle comes from the simulator instead.
class SimDrive final : public ecu::MotorDriver, public ecu::EncoderReader {
public:
  explicit SimDrive(const std::array<MotorParams, 2>& params)
      : motors_{MotorModel(params[0]), MotorModel(params[1])} {}

  void apply(const ecu::WheelArray& duty, bool enabled) override {
    duty_ = duty;
    enabled_ = enabled;
  }
  void read(std::array<uint32_t, ecu::kNumWheels>& ticks) override {
    for (std::size_t w = 0; w < ecu::kNumWheels; ++w) {
      ticks[w] = motors_[w].ticks();
    }
  }

  void advance(double dt) {
    for (std::size_t w = 0; w < ecu::kNumWheels; ++w) {
      motors_[w].advance(static_cast<double>(duty_[w]), enabled_, dt);
    }
  }

  const MotorModel& motor(std::size_t w) const { return motors_[w]; }
  MotorModel& motor(std::size_t w) { return motors_[w]; }
  const ecu::WheelArray& duty() const { return duty_; }
  bool enabled() const { return enabled_; }

private:
  std::array<MotorModel, 2> motors_;
  ecu::WheelArray duty_{};
  bool enabled_{false};
};

struct RtOptions {
  int priority{0};  // SCHED_FIFO priority, 0 = keep SCHED_OTHER
  int cpu{-1};      // pin to this CPU, -1 = no affinity
  bool lock_memory{false};
};

// Applies the options to the calling thread. Returns an empty string on success,
// otherwise a description (e.g. missing rtprio limit) and leaves the thread as it was.
std::string apply_rt_options(const RtOptions& opt);

}  // namespace amr::ecu_sim
