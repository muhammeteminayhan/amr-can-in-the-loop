#include "amr_ecu_sim/config_yaml.hpp"

#include <yaml-cpp/yaml.h>

#include <set>
#include <stdexcept>
#include <vector>

namespace amr::ecu_sim {
namespace {

class Reader {
public:
  // A missing or empty (null) section means "all defaults".
  Reader(const YAML::Node& node, std::string section)
      : node_(node), present_(node.IsDefined() && !node.IsNull()), section_(std::move(section)) {
    if (present_ && !node_.IsMap()) {
      throw std::runtime_error(section_ + ": expected a mapping");
    }
  }
  ~Reader() = default;
  Reader(const Reader&) = delete;
  Reader& operator=(const Reader&) = delete;

  template <typename T>
  void get(const char* key, T& out) {
    used_.insert(key);
    if (!present_ || !node_[key]) {
      return;
    }
    try {
      out = node_[key].as<T>();
    } catch (const YAML::Exception& e) {
      throw std::runtime_error(section_ + "." + key + ": " + e.what());
    }
  }

  // Call after reading every key of the section: rejects keys nobody asked for.
  void finish() const {
    if (!present_) {
      return;
    }
    for (const auto& kv : node_) {
      const auto key = kv.first.as<std::string>();
      if (used_.count(key) == 0) {
        throw std::runtime_error(section_ + "." + key + ": unknown key");
      }
    }
  }

  YAML::Node child(const char* key) {
    used_.insert(key);
    return present_ ? node_[key] : YAML::Node(YAML::NodeType::Undefined);
  }

private:
  YAML::Node node_;
  bool present_;
  std::string section_;
  std::set<std::string> used_;
};

void read_ecu(const YAML::Node& n, ecu::Config& c) {
  Reader r(n, "ecu");
  r.get("loop_period_us", c.loop_period_us);
  r.get("boot_time_us", c.boot_time_us);
  r.get("cmd_timeout_us", c.cmd_timeout_us);
  r.get("hb_timeout_us", c.hb_timeout_us);
  r.get("fb_period_us", c.fb_period_us);
  r.get("fb_on_command", c.fb_on_command);
  r.get("status_period_us", c.status_period_us);
  r.get("hb_period_us", c.hb_period_us);
  r.get("encoder_cpr", c.encoder_cpr);
  r.get("vel_window_samples", c.vel_window_samples);
  r.get("max_wheel_speed", c.max_wheel_speed);
  r.get("accel_limit", c.accel_limit);
  r.get("stop_decel", c.stop_decel);
  r.get("stop_speed_threshold", c.stop_speed_threshold);
  r.get("stop_hold_us", c.stop_hold_us);
  r.get("stop_max_time_us", c.stop_max_time_us);
  int cat = static_cast<int>(c.estop_stop);
  r.get("estop_stop_category", cat);
  if (cat != 0 && cat != 1) {
    throw std::runtime_error("ecu.estop_stop_category: must be 0 or 1");
  }
  c.estop_stop = cat == 0 ? ecu::EstopStop::kCategory0 : ecu::EstopStop::kCategory1;
  {
    Reader pi(r.child("pi"), "ecu.pi");
    pi.get("kp", c.pi.kp);
    pi.get("ki", c.pi.ki);
    pi.get("kff", c.pi.kff);
    pi.finish();
  }
  int max_delta = c.max_counter_delta;
  r.get("max_counter_delta", max_delta);
  c.max_counter_delta = static_cast<uint8_t>(max_delta);
  r.get("e2e_error_increment", c.e2e_error_increment);
  r.get("e2e_error_threshold", c.e2e_error_threshold);
  r.get("plaus_duty", c.plaus_duty);
  r.get("plaus_speed", c.plaus_speed);
  r.get("plaus_time_us", c.plaus_time_us);
  r.get("max_rx_per_step", c.max_rx_per_step);
  r.finish();
  if (const char* err = ecu::validate(c)) {
    throw std::runtime_error(std::string("ecu: ") + err);
  }
}

void read_motor(const YAML::Node& n, std::array<MotorParams, 2>& m) {
  Reader r(n, "motor");
  MotorParams p;
  r.get("max_speed_rad_s", p.max_speed_rad_s);
  r.get("tau_s", p.tau_s);
  r.get("coast_tau_s", p.coast_tau_s);
  r.get("deadband_duty", p.deadband_duty);
  r.get("coulomb_decel_rad_s2", p.coulomb_decel_rad_s2);
  r.get("encoder_cpr", p.encoder_cpr);
  r.get("substep_s", p.substep_s);
  std::vector<double> scale{1.0, 1.0};
  r.get("gain_scale", scale);
  r.finish();
  if (scale.size() != 2) {
    throw std::runtime_error("motor.gain_scale: expected [left, right]");
  }
  for (std::size_t w = 0; w < 2; ++w) {
    m[w] = p;
    m[w].gain_scale = scale[w];
  }
  if (const char* err = validate(p)) {
    throw std::runtime_error(std::string("motor: ") + err);
  }
}

SimConfig from_node(const YAML::Node& root) {
  SimConfig cfg;
  Reader r(root, "<root>");
  read_ecu(r.child("ecu"), cfg.ecu);
  read_motor(r.child("motor"), cfg.motors);
  r.finish();
  if (static_cast<double>(cfg.ecu.encoder_cpr) != cfg.motors[0].encoder_cpr) {
    throw std::runtime_error("ecu.encoder_cpr and motor.encoder_cpr must match");
  }
  return cfg;
}

}  // namespace

SimConfig load_sim_config(const std::string& path) {
  try {
    return from_node(YAML::LoadFile(path));
  } catch (const YAML::Exception& e) {
    throw std::runtime_error(path + ": " + e.what());
  }
}

SimConfig parse_sim_config(const std::string& yaml_text) {
  return from_node(YAML::Load(yaml_text));
}

}  // namespace amr::ecu_sim
