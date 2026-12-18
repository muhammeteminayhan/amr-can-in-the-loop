#include "amr_controllers/ecu_status_broadcaster.hpp"

#include <cmath>
#include <cstdio>

#include "amr_can_protocol/messages.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace amr::controllers {

namespace {

using can::EcuState;

bool grew(double now, double before) {
  return std::isfinite(now) && now > before + 0.5;
}

// Copies `n` bytes into a string whose capacity was reserved: no allocation if it fits.
void set_text(std::string& out, const char* text) {
  out.assign(text);
}

template <typename... Args>
void set_format(std::string& out, const char* fmt, Args... args) {
  char buf[64];
  const int n = std::snprintf(buf, sizeof(buf), fmt, args...);
  out.assign(buf, n < 0 ? 0u : static_cast<std::size_t>(std::min(n, 63)));
}

constexpr std::size_t kTextCapacity = 64;

}  // namespace

const char* to_string(Finding f) {
  switch (f) {
    case Finding::kEnabled:
      return "enabled";
    case Finding::kReady:
      return "ready, torque off";
    case Finding::kBooting:
      return "ECU booting";
    case Finding::kNoLink:
      return "no link to the ECU";
    case Finding::kFault:
      return "ECU fault latched";
    case Finding::kEstop:
      return "e-stop latched";
    case Finding::kE2eErrors:
      return "E2E errors since the last report";
    case Finding::kTxFailures:
      return "CAN transmit failures since the last report";
    case Finding::kUnknownState:
      return "unknown ECU state";
  }
  return "?";
}

Health evaluate(const EcuValues& now, const EcuValues& previous) {
  if (!(now[kLinkOk] > 0.5)) {
    return {Level::kError, Finding::kNoLink};
  }
  const double s = now[kState];
  if (s == static_cast<double>(EcuState::kFault)) {
    return {Level::kError, Finding::kFault};
  }
  if (s == static_cast<double>(EcuState::kEstop)) {
    return {Level::kError, Finding::kEstop};
  }
  if (s == static_cast<double>(EcuState::kBoot)) {
    return {Level::kWarn, Finding::kBooting};
  }
  if (s != static_cast<double>(EcuState::kReady) && s != static_cast<double>(EcuState::kEnabled)) {
    return {Level::kError, Finding::kUnknownState};
  }
  if (grew(now[kRxCrcErrors], previous[kRxCrcErrors]) ||
      grew(now[kRxSeqErrors], previous[kRxSeqErrors]) ||
      grew(now[kHostRxE2eErrors], previous[kHostRxE2eErrors])) {
    return {Level::kWarn, Finding::kE2eErrors};
  }
  if (grew(now[kHostTxFailures], previous[kHostTxFailures])) {
    return {Level::kWarn, Finding::kTxFailures};
  }
  return s == static_cast<double>(EcuState::kEnabled) ? Health{Level::kOk, Finding::kEnabled}
                                                      : Health{Level::kOk, Finding::kReady};
}

controller_interface::CallbackReturn EcuStatusBroadcaster::on_init() {
  try {
    auto_declare<std::string>("gpio_name", "ecu");
    auto_declare<std::string>("hardware_id", "amr_drive");
    auto_declare<double>("publish_rate", 2.0);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration EcuStatusBroadcaster::command_interface_configuration()
    const {
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::InterfaceConfiguration EcuStatusBroadcaster::state_interface_configuration()
    const {
  controller_interface::InterfaceConfiguration cfg{
      controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const char* name : kEcuValueNames) {
    cfg.names.push_back(gpio_name_ + "/" + name);
  }
  return cfg;
}

controller_interface::CallbackReturn EcuStatusBroadcaster::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  auto node = get_node();
  gpio_name_ = node->get_parameter("gpio_name").as_string();
  const double rate = node->get_parameter("publish_rate").as_double();
  if (!(rate > 0.0) || gpio_name_.empty()) {
    RCLCPP_ERROR(node->get_logger(), "publish_rate must be > 0 and gpio_name non-empty");
    return controller_interface::CallbackReturn::ERROR;
  }
  publish_period_s_ = 1.0 / rate;

  publisher_ = node->create_publisher<Msg>("/diagnostics", rclcpp::SystemDefaultsQoS());
  rt_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<Msg>>(publisher_);

  // Preallocate the message: one status, one key/value per gpio value.
  rt_publisher_->lock();
  auto& msg = rt_publisher_->msg_;
  msg.status.resize(1);
  auto& st = msg.status[0];
  st.name = std::string(node->get_name()) + ": CAN motor ECU";
  st.hardware_id = node->get_parameter("hardware_id").as_string();
  st.message.reserve(kTextCapacity);
  st.values.resize(kEcuValueCount);
  for (std::size_t i = 0; i < kEcuValueCount; ++i) {
    st.values[i].key = kEcuValueNames[i];
    st.values[i].value.reserve(kTextCapacity);
  }
  rt_publisher_->unlock();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn EcuStatusBroadcaster::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  if (state_interfaces_.size() != kEcuValueCount) {
    RCLCPP_ERROR(get_node()->get_logger(), "expected %zu state interfaces, got %zu",
                 static_cast<std::size_t>(kEcuValueCount), state_interfaces_.size());
    return controller_interface::CallbackReturn::ERROR;
  }
  have_previous_ = false;
  published_once_ = false;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type EcuStatusBroadcaster::update(const rclcpp::Time& time,
                                                               const rclcpp::Duration& /*period*/) {
  if (published_once_ && (time - last_publish_).seconds() < publish_period_s_) {
    return controller_interface::return_type::OK;
  }
  if (!rt_publisher_->trylock()) {
    return controller_interface::return_type::OK;  // publisher busy: try next cycle
  }
  EcuValues v{};
  for (std::size_t i = 0; i < kEcuValueCount; ++i) {
    v[i] = state_interfaces_[i].get_value();
  }
  const Health h = evaluate(v, have_previous_ ? previous_ : v);
  previous_ = v;
  have_previous_ = true;

  auto& msg = rt_publisher_->msg_;
  msg.header.stamp = time;
  auto& st = msg.status[0];
  st.level = static_cast<uint8_t>(h.level);
  if (h.finding == Finding::kFault) {
    set_format(st.message, "ECU fault latched: %s",
               can::to_string(static_cast<can::FaultCode>(static_cast<int>(v[kFaultCode]))));
  } else {
    set_text(st.message, to_string(h.finding));
  }
  set_text(st.values[kState].value,
           can::to_string(static_cast<EcuState>(static_cast<int>(v[kState]))));
  set_text(st.values[kFaultCode].value,
           can::to_string(static_cast<can::FaultCode>(static_cast<int>(v[kFaultCode]))));
  set_format(st.values[kStatusFlags].value, "0x%02x", static_cast<unsigned>(v[kStatusFlags]));
  set_format(st.values[kFeedbackAgeMs].value, "%.1f", v[kFeedbackAgeMs]);
  for (std::size_t i : {kRxCrcErrors, kRxSeqErrors, kLinkOk, kHostRxE2eErrors, kHostTxFailures}) {
    set_format(st.values[i].value, "%.0f", v[i]);
  }
  rt_publisher_->unlockAndPublish();
  last_publish_ = time;
  published_once_ = true;
  return controller_interface::return_type::OK;
}

}  // namespace amr::controllers

PLUGINLIB_EXPORT_CLASS(amr::controllers::EcuStatusBroadcaster,
                       controller_interface::ControllerInterface)
