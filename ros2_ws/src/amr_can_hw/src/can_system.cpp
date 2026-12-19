#include "amr_can_hw/can_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace amr::can_hw {

const std::array<const char*, kGpioCount> kGpioNames = {
    "state",   "fault_code",         "status_flags",     "rx_crc_errors",  "rx_seq_errors",
    "link_ok", "host_rx_e2e_errors", "host_tx_failures", "feedback_age_ms"};

namespace {

constexpr double kMaxWheelSpeed = 20.0;  // rad/s, same clamp as the ECU

const std::string* find_param(const hardware_interface::HardwareInfo& info,
                              const std::string& key) {
  const auto it = info.hardware_parameters.find(key);
  return it == info.hardware_parameters.end() ? nullptr : &it->second;
}

}  // namespace

const char* to_string(ErrorReason r) {
  switch (r) {
    case ErrorReason::kNone:
      return "none";
    case ErrorReason::kCanOpenFailed:
      return "cannot open the CAN interface";
    case ErrorReason::kActivationFailed:
      return "activation failed";
    case ErrorReason::kLinkTimeout:
      return "ECU link timeout";
    case ErrorReason::kEcuNotEnabled:
      return "ECU left ENABLED";
  }
  return "?";
}

CanSystem::CanSystem() : logger_(rclcpp::get_logger("amr_can_hw.CanSystem")) {}

uint64_t CanSystem::now_ns() const {
  if (hooks_.now_ns) {
    return hooks_.now_ns();
  }
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch())
                                   .count());
}

uint64_t CanSystem::host_now(const rclcpp::Time* loop_time) {
  const uint64_t steady = now_ns();
  if (!ros_time_) {
    return steady;
  }
  const int64_t loop_ns = loop_time != nullptr ? loop_time->nanoseconds() : -1;
  if (!host_started_) {
    host_started_ = true;
    host_ns_ = steady;
  } else if (loop_time == nullptr) {
    host_ns_ += steady > last_steady_ns_ ? steady - last_steady_ns_ : 0;
    rx_restart_pending_ = true;
  } else if (last_loop_ns_ >= 0 && loop_ns > last_loop_ns_) {
    host_ns_ += static_cast<uint64_t>(loop_ns - last_loop_ns_);
    if (rx_restart_pending_ && client_) {
      client_->restart_rx_timers(host_ns_);
    }
    rx_restart_pending_ = false;
  }
  last_loop_ns_ = loop_ns;
  last_steady_ns_ = steady;
  return host_ns_;
}

void CanSystem::wait_1ms() const {
  if (hooks_.wait_1ms) {
    hooks_.wait_1ms();
  } else {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

CallbackReturn CanSystem::on_init(const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  try {
    const std::string* p = find_param(info, "can_interface");
    can_interface_ = p != nullptr ? *p : "vcan0";
    p = find_param(info, "left_joint");
    joints_[0] = p != nullptr ? *p : "left_wheel_joint";
    p = find_param(info, "right_joint");
    joints_[1] = p != nullptr ? *p : "right_wheel_joint";
    if ((p = find_param(info, "encoder_cpr")) != nullptr) {
      client_cfg_.encoder_cpr = static_cast<uint32_t>(std::stoul(*p));
    }
    if ((p = find_param(info, "heartbeat_timeout_ms")) != nullptr) {
      client_cfg_.link_timeout_ns = std::stoull(*p) * 1'000'000ull;
    }
    if ((p = find_param(info, "heartbeat_period_ms")) != nullptr) {
      client_cfg_.hb_period_ns = std::stoull(*p) * 1'000'000ull;
    }
    if ((p = find_param(info, "activation_timeout_ms")) != nullptr) {
      activation_timeout_ms_ = static_cast<uint32_t>(std::stoul(*p));
    }
    if ((p = find_param(info, "time_base")) != nullptr) {
      if (*p != "steady" && *p != "ros") {
        RCLCPP_ERROR(logger_, "time_base must be steady or ros, got '%s'", p->c_str());
        return CallbackReturn::ERROR;
      }
      ros_time_ = *p == "ros";
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger_, "invalid hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  if (client_cfg_.encoder_cpr == 0 || client_cfg_.link_timeout_ns == 0) {
    RCLCPP_ERROR(logger_, "encoder_cpr and heartbeat_timeout_ms must be > 0");
    return CallbackReturn::ERROR;
  }

  // Exactly the two wheel joints, each with velocity command + position/velocity state.
  if (info_.joints.size() != 2) {
    RCLCPP_ERROR(logger_, "expected 2 joints, got %zu", info_.joints.size());
    return CallbackReturn::ERROR;
  }
  for (const auto& name : joints_) {
    const auto it = std::find_if(info_.joints.begin(), info_.joints.end(),
                                 [&](const auto& j) { return j.name == name; });
    if (it == info_.joints.end()) {
      RCLCPP_ERROR(logger_, "joint '%s' not in the ros2_control block", name.c_str());
      return CallbackReturn::ERROR;
    }
    if (it->command_interfaces.size() != 1 ||
        it->command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY) {
      RCLCPP_ERROR(logger_, "joint '%s' needs exactly one velocity command interface",
                   name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  RCLCPP_INFO(logger_, "CAN drive on %s, link timeout %llu ms, %s time base",
              can_interface_.c_str(),
              static_cast<unsigned long long>(client_cfg_.link_timeout_ns / 1'000'000ull),
              ros_time_ ? "ROS (sim)" : "steady");
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> CanSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> out;
  for (std::size_t w = 0; w < 2; ++w) {
    out.emplace_back(joints_[w], hardware_interface::HW_IF_POSITION, &positions_[w]);
    out.emplace_back(joints_[w], hardware_interface::HW_IF_VELOCITY, &velocities_[w]);
  }
  for (const auto& gpio : info_.gpios) {
    for (const auto& si : gpio.state_interfaces) {
      for (std::size_t i = 0; i < kGpioCount; ++i) {
        if (si.name == kGpioNames[i]) {
          out.emplace_back(gpio.name, si.name, &gpio_[i]);
        }
      }
    }
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> CanSystem::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> out;
  for (std::size_t w = 0; w < 2; ++w) {
    out.emplace_back(joints_[w], hardware_interface::HW_IF_VELOCITY, &commands_[w]);
  }
  return out;
}

CallbackReturn CanSystem::on_configure(const rclcpp_lifecycle::State& /*previous_state*/) {
  if (hooks_.bus != nullptr) {
    bus_ = hooks_.bus;
  } else {
    amr::can::SocketCanOptions opt;
    // Only what the host consumes: feedback, status, heartbeat, fault.
    opt.filters[0] = {can::MsgInfo<can::WheelFb>::kId, 0x7FF};
    opt.filters[1] = {can::MsgInfo<can::EcuStatus>::kId, 0x7FF};
    opt.filters[2] = {can::MsgInfo<can::HbEcu>::kId, 0x7FF};
    opt.filters[3] = {can::MsgInfo<can::EcuFault>::kId, 0x7FF};
    opt.num_filters = 4;
    if (const int err = socket_.open(can_interface_, opt); err != 0) {
      RCLCPP_ERROR(logger_, "cannot open %s: %s", can_interface_.c_str(), std::strerror(err));
      error_reason_ = ErrorReason::kCanOpenFailed;
      return CallbackReturn::ERROR;
    }
    bus_ = &socket_;
  }
  client_ = std::make_unique<DriveClient>(client_cfg_, *bus_);
  client_->reset(host_now());
  positions_ = {};
  velocities_ = {};
  commands_ = {};
  gpio_ = {};
  error_reason_ = ErrorReason::kNone;
  active_ = false;
  return CallbackReturn::SUCCESS;
}

CallbackReturn CanSystem::on_cleanup(const rclcpp_lifecycle::State& /*previous_state*/) {
  client_.reset();
  socket_.close();
  bus_ = nullptr;
  return CallbackReturn::SUCCESS;
}

bool CanSystem::wait_for(const std::function<bool()>& done, uint32_t timeout_ms,
                         const std::function<void(uint32_t, uint64_t)>& tick) {
  for (uint32_t i = 0; i < timeout_ms; ++i) {
    const uint64_t t = host_now();
    client_->poll(t);
    if (done()) {
      return true;
    }
    client_->send_heartbeat_if_due(can::HostState::kInactive, t);
    if (tick) {
      tick(i, t);
    }
    wait_1ms();
  }
  client_->poll(host_now());
  return done();
}

CallbackReturn CanSystem::on_activate(const rclcpp_lifecycle::State& /*previous_state*/) {
  if (!client_) {
    return CallbackReturn::ERROR;
  }
  error_reason_ = ErrorReason::kActivationFailed;  // until the end of this function
  const auto ecu_state = [this] { return client_->ecu().state; };
  // The ECU drops a mode request it cannot take yet (host heartbeat not seen, wheels
  // still stopping), so requests are repeated every 50 ms while waiting.
  const auto repeat = [this](can::ModeRequest req, bool zero_cmd) {
    return [this, req, zero_cmd](uint32_t i, uint64_t t) {
      if (zero_cmd && i % 10 == 0) {
        client_->send_command(0.0f, 0.0f, t);
      }
      if (i % 50 == 0) {
        client_->send_mode(req);
      }
    };
  };

  // 1. The ECU must be alive, and its state fresh: a report received during this call,
  //    not one cached from before (e.g. an e-stop that has been released since).
  const uint64_t reports_before = client_->ecu().state_reports;
  if (!wait_for(
          [&] {
            return client_->link_ok(host_now()) && client_->ecu().state_reports > reports_before;
          },
          activation_timeout_ms_)) {
    RCLCPP_ERROR(logger_, "activate: no heartbeat from the ECU on %s", can_interface_.c_str());
    return CallbackReturn::ERROR;
  }
  wait_for([&] { return ecu_state() != can::EcuState::kBoot; }, activation_timeout_ms_);

  // 2. A latched e-stop is released only through the e-stop path, never from here.
  if (ecu_state() == can::EcuState::kEstop) {
    RCLCPP_ERROR(logger_, "activate: ECU e-stop is latched; release it first");
    return CallbackReturn::ERROR;
  }
  // 3. Activating the hardware is the explicit operator action that resets a FAULT.
  if (ecu_state() == can::EcuState::kFault) {
    RCLCPP_WARN(logger_, "activate: resetting ECU fault %s", can::to_string(client_->ecu().fault));
    if (!wait_for([&] { return ecu_state() == can::EcuState::kReady; }, activation_timeout_ms_,
                  repeat(can::ModeRequest::kFaultReset, false))) {
      RCLCPP_ERROR(logger_, "activate: ECU did not leave FAULT (state %s)",
                   can::to_string(ecu_state()));
      return CallbackReturn::ERROR;
    }
  }
  // 4. Enable with zero commands flowing, so the ECU's command timeout is satisfied.
  commands_ = {};
  if (ecu_state() != can::EcuState::kEnabled) {
    client_->send_command(0.0f, 0.0f, host_now());
    if (!wait_for([&] { return ecu_state() == can::EcuState::kEnabled; }, activation_timeout_ms_,
                  repeat(can::ModeRequest::kEnable, true))) {
      RCLCPP_ERROR(logger_, "activate: ECU did not reach ENABLED (state %s)",
                   can::to_string(ecu_state()));
      return CallbackReturn::ERROR;
    }
  }
  error_reason_ = ErrorReason::kNone;
  active_ = true;
  publish_gpio(host_now());
  RCLCPP_INFO(logger_, "activated: ECU ENABLED");
  return CallbackReturn::SUCCESS;
}

CallbackReturn CanSystem::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/) {
  active_ = false;
  commands_ = {};
  if (!client_) {
    return CallbackReturn::SUCCESS;
  }
  client_->send_command(0.0f, 0.0f, host_now());
  client_->send_mode(can::ModeRequest::kDisable);
  // The ECU ramps down and goes to READY; waiting is best effort.
  wait_for([&] { return client_->ecu().state != can::EcuState::kEnabled; }, activation_timeout_ms_);
  publish_gpio(host_now());
  return CallbackReturn::SUCCESS;
}

CallbackReturn CanSystem::on_error(const rclcpp_lifecycle::State& /*previous_state*/) {
  // Best effort: ask the ECU to stop now instead of waiting for its timeout.
  active_ = false;
  commands_ = {};
  if (client_) {
    client_->send_command(0.0f, 0.0f, host_now());
    client_->send_mode(can::ModeRequest::kDisable);
  }
  RCLCPP_ERROR(logger_, "on_error: %s", to_string(error_reason_));
  client_.reset();
  socket_.close();
  bus_ = nullptr;
  return CallbackReturn::SUCCESS;  // -> UNCONFIGURED: configure + activate to recover
}

void CanSystem::publish_gpio(uint64_t t) {
  const auto& e = client_->ecu();
  const auto& s = client_->stats();
  gpio_[kGpioState] = static_cast<double>(static_cast<uint8_t>(e.state));
  gpio_[kGpioFaultCode] = static_cast<double>(static_cast<uint8_t>(e.fault));
  gpio_[kGpioStatusFlags] = e.flags;
  gpio_[kGpioRxCrcErrors] = e.rx_crc_errors;
  gpio_[kGpioRxSeqErrors] = e.rx_seq_errors;
  gpio_[kGpioLinkOk] = client_->link_ok(t) ? 1.0 : 0.0;
  gpio_[kGpioHostRxE2eErrors] = static_cast<double>(s.e2e_errors);
  gpio_[kGpioHostTxFailures] = static_cast<double>(s.tx_failures);
  gpio_[kGpioFeedbackAgeMs] =
      client_->feedback_seen() ? static_cast<double>(client_->feedback_age_ns(t)) * 1e-6 : -1.0;
}

hardware_interface::return_type CanSystem::read(const rclcpp::Time& time,
                                                const rclcpp::Duration& /*period*/) {
  if (!client_) {
    return hardware_interface::return_type::ERROR;
  }
  const uint64_t t = host_now(&time);
  client_->poll(t);
  const auto& wheels = client_->wheels();
  for (std::size_t w = 0; w < 2; ++w) {
    positions_[w] = wheels[w].position;
    velocities_[w] = wheels[w].velocity;
  }
  publish_gpio(t);

  if (active_) {
    if (!client_->link_ok(t)) {
      error_reason_ = ErrorReason::kLinkTimeout;
      return hardware_interface::return_type::ERROR;
    }
    if (client_->ecu().state != can::EcuState::kEnabled) {
      error_reason_ = ErrorReason::kEcuNotEnabled;
      return hardware_interface::return_type::ERROR;
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type CanSystem::write(const rclcpp::Time& time,
                                                 const rclcpp::Duration& /*period*/) {
  if (!client_) {
    return hardware_interface::return_type::ERROR;
  }
  const uint64_t t = host_now(&time);
  if (active_) {
    std::array<float, 2> cmd{};
    for (std::size_t w = 0; w < 2; ++w) {
      const double c = std::isfinite(commands_[w]) ? commands_[w] : 0.0;
      cmd[w] = static_cast<float>(std::clamp(c, -kMaxWheelSpeed, kMaxWheelSpeed));
    }
    client_->send_command(cmd[0], cmd[1], t);
  }
  client_->send_heartbeat_if_due(active_ ? can::HostState::kActive : can::HostState::kInactive, t);
  return hardware_interface::return_type::OK;
}

}  // namespace amr::can_hw

PLUGINLIB_EXPORT_CLASS(amr::can_hw::CanSystem, hardware_interface::SystemInterface)
