// A controller that claims no interfaces and records, for every update(), the monotonic
// time at entry and the period the controller manager passed in. Samples go into a
// buffer preallocated in on_configure (no allocation in update()) and are written to
// `output_csv` on deactivation (or destruction). Used by the M4 loop-jitter runs:
// the probe measures the real controller_manager loop, not a copy of it.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"

namespace amr::controllers {

struct PeriodStats {
  std::size_t count{0};  // number of periods (samples - 1)
  double mean_us{0.0};
  double stddev_us{0.0};
  double min_us{0.0};
  double max_us{0.0};
  double p99_us{0.0};
};

// Statistics of the differences of consecutive timestamps (ns).
PeriodStats compute_period_stats(const std::vector<int64_t>& t_ns);

class LoopProbe : public controller_interface::ControllerInterface {
public:
  ~LoopProbe() override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;

  std::size_t sample_count() const { return count_; }
  uint64_t dropped() const { return dropped_; }
  // Writes the samples recorded so far; returns false if the file cannot be written.
  bool write_csv(const std::string& path) const;

private:
  struct Sample {
    int64_t mono_ns;    // CLOCK_MONOTONIC at update() entry
    int64_t cm_ns;      // `time` from the controller manager
    int64_t period_ns;  // `period` from the controller manager
  };
  void finish();

  std::vector<Sample> samples_;
  std::size_t count_{0};
  uint64_t dropped_{0};
  std::string output_csv_;
  bool pending_write_{false};
};

}  // namespace amr::controllers
