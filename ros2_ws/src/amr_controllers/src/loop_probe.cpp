#include "amr_controllers/loop_probe.hpp"

#include <time.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>

#include "pluginlib/class_list_macros.hpp"

namespace amr::controllers {

PeriodStats compute_period_stats(const std::vector<int64_t>& t_ns) {
  PeriodStats s;
  if (t_ns.size() < 2) {
    return s;
  }
  std::vector<double> p;
  p.reserve(t_ns.size() - 1);
  for (std::size_t i = 1; i < t_ns.size(); ++i) {
    p.push_back(static_cast<double>(t_ns[i] - t_ns[i - 1]) * 1e-3);
  }
  s.count = p.size();
  double sum = 0.0;
  for (double x : p) {
    sum += x;
  }
  s.mean_us = sum / static_cast<double>(p.size());
  double var = 0.0;
  for (double x : p) {
    var += (x - s.mean_us) * (x - s.mean_us);
  }
  s.stddev_us = std::sqrt(var / static_cast<double>(p.size()));
  std::sort(p.begin(), p.end());
  s.min_us = p.front();
  s.max_us = p.back();
  // Nearest-rank percentile.
  const auto rank = static_cast<std::size_t>(std::ceil(0.99 * static_cast<double>(p.size())));
  s.p99_us = p[std::max<std::size_t>(rank, 1) - 1];
  return s;
}

LoopProbe::~LoopProbe() {
  finish();
}

controller_interface::CallbackReturn LoopProbe::on_init() {
  try {
    auto_declare<int64_t>("max_samples", 400000);
    auto_declare<std::string>("output_csv", "");
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration LoopProbe::command_interface_configuration() const {
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::InterfaceConfiguration LoopProbe::state_interface_configuration() const {
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::CallbackReturn LoopProbe::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  const int64_t max_samples = get_node()->get_parameter("max_samples").as_int();
  if (max_samples < 2 || max_samples > 50'000'000) {
    RCLCPP_ERROR(get_node()->get_logger(), "max_samples out of range [2, 5e7]");
    return controller_interface::CallbackReturn::ERROR;
  }
  output_csv_ = get_node()->get_parameter("output_csv").as_string();
  samples_.assign(static_cast<std::size_t>(max_samples), Sample{0, 0, 0});
  count_ = 0;
  dropped_ = 0;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LoopProbe::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  count_ = 0;
  dropped_ = 0;
  pending_write_ = true;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type LoopProbe::update(const rclcpp::Time& time,
                                                    const rclcpp::Duration& period) {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  if (count_ < samples_.size()) {
    samples_[count_++] = Sample{static_cast<int64_t>(ts.tv_sec) * 1'000'000'000LL + ts.tv_nsec,
                                time.nanoseconds(), period.nanoseconds()};
  } else {
    ++dropped_;
  }
  return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn LoopProbe::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  finish();
  return controller_interface::CallbackReturn::SUCCESS;
}

bool LoopProbe::write_csv(const std::string& path) const {
  std::ofstream out(path);
  if (!out) {
    return false;
  }
  out << "# loop_probe samples; update_rate_hz=" << get_update_rate() << " dropped=" << dropped_
      << "\n";
  out << "mono_ns,cm_time_ns,period_ns\n";
  for (std::size_t i = 0; i < count_; ++i) {
    out << samples_[i].mono_ns << ',' << samples_[i].cm_ns << ',' << samples_[i].period_ns << '\n';
  }
  return static_cast<bool>(out);
}

void LoopProbe::finish() {
  if (!pending_write_) {
    return;
  }
  pending_write_ = false;
  std::vector<int64_t> t;
  t.reserve(count_);
  for (std::size_t i = 0; i < count_; ++i) {
    t.push_back(samples_[i].mono_ns);
  }
  const PeriodStats s = compute_period_stats(t);
  auto node = get_node();
  RCLCPP_INFO(node->get_logger(),
              "loop period over %zu cycles: mean %.1f us, sd %.1f, min %.1f, p99 %.1f, max %.1f "
              "(dropped %llu)",
              s.count, s.mean_us, s.stddev_us, s.min_us, s.p99_us, s.max_us,
              static_cast<unsigned long long>(dropped_));
  if (!output_csv_.empty()) {
    if (write_csv(output_csv_)) {
      RCLCPP_INFO(node->get_logger(), "wrote %zu samples to %s", count_, output_csv_.c_str());
    } else {
      RCLCPP_ERROR(node->get_logger(), "cannot write %s", output_csv_.c_str());
    }
  }
}

}  // namespace amr::controllers

PLUGINLIB_EXPORT_CLASS(amr::controllers::LoopProbe, controller_interface::ControllerInterface)
