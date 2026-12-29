// Publishes the CAN motor ECU health on /diagnostics (diagnostic_msgs/DiagnosticArray).
//
// The hardware component has no node of its own in Humble, so it exports the ECU state as
// gpio state interfaces ("ecu/state", "ecu/link_ok", ...). This broadcaster reads them
// in the control loop and publishes at `publish_rate` through a realtime publisher;
// update() does not allocate (strings are reserved in on_configure).
#pragma once

#include <memory>
#include <string>

#include "amr_controllers/ecu_health.hpp"
#include "controller_interface/controller_interface.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "realtime_tools/realtime_publisher.hpp"

namespace amr::controllers {

class EcuStatusBroadcaster : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;

private:
  using Msg = diagnostic_msgs::msg::DiagnosticArray;

  std::string gpio_name_{"ecu"};
  double publish_period_s_{0.5};
  rclcpp::Publisher<Msg>::SharedPtr publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Msg>> rt_publisher_;
  EcuValues previous_{};
  bool have_previous_{false};
  rclcpp::Time last_publish_{0, 0, RCL_ROS_TIME};
  bool published_once_{false};
};

}  // namespace amr::controllers
