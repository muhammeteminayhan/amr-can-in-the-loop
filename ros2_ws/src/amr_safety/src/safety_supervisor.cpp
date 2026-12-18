// safety_supervisor: last gate on the velocity command chain.
//   sub  cmd_vel_in     (geometry_msgs/Twist) from the collision monitor / mux
//   sub  estop          (std_msgs/Bool) operator e-stop
//   sub  estop/latched  (std_msgs/Bool) ECU reports ESTOP (estop_node)
//   pub  cmd_vel_out    (geometry_msgs/Twist) to diff_drive_controller/cmd_vel_unstamped
// Publishes at `rate_hz`; zero unless the input is fresh, finite and no e-stop is set.
#include <chrono>
#include <memory>
#include <stdexcept>

#include "amr_safety/command_gate.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace {

uint64_t steady_ns() {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch())
                                   .count());
}

class SafetySupervisor : public rclcpp::Node {
public:
  SafetySupervisor() : Node("safety_supervisor") {
    amr::safety::GateConfig cfg;
    cfg.stale_timeout_ns =
        static_cast<uint64_t>(declare_parameter<double>("stale_timeout_s", 0.2) * 1e9);
    cfg.max_linear = declare_parameter<double>("max_linear", 1.0);
    cfg.min_linear = declare_parameter<double>("min_linear", -0.5);
    cfg.max_angular = declare_parameter<double>("max_angular", 2.0);
    const double rate = declare_parameter<double>("rate_hz", 50.0);
    if (!(rate > 0.0) || cfg.min_linear > 0.0 || cfg.max_linear < 0.0 || cfg.max_angular < 0.0) {
      throw std::invalid_argument("bad safety_supervisor parameters");
    }
    gate_ = std::make_unique<amr::safety::CommandGate>(cfg);

    pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_out", 10);
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel_in", 10, [this](const geometry_msgs::msg::Twist& m) {
          gate_->on_command({m.linear.x, m.angular.z}, steady_ns());
        });
    estop_sub_ = create_subscription<std_msgs::msg::Bool>("estop", rclcpp::QoS(10).reliable(),
                                                          [this](const std_msgs::msg::Bool& m) {
                                                            engaged_ = m.data;
                                                            gate_->set_estop(engaged_ || latched_);
                                                          });
    latched_sub_ = create_subscription<std_msgs::msg::Bool>(
        "estop/latched", rclcpp::QoS(1).reliable().transient_local(),
        [this](const std_msgs::msg::Bool& m) {
          latched_ = m.data;
          gate_->set_estop(engaged_ || latched_);
        });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { tick(); });
  }

private:
  void tick() {
    const auto out = gate_->evaluate(steady_ns());
    geometry_msgs::msg::Twist t;
    t.linear.x = out.cmd.vx;
    t.angular.z = out.cmd.wz;
    pub_->publish(t);
    if (out.state != last_state_) {
      const bool bad = out.state == amr::safety::GateState::kEstop ||
                       out.state == amr::safety::GateState::kNonFinite ||
                       (out.state == amr::safety::GateState::kStale &&
                        last_state_ == amr::safety::GateState::kPass);
      if (bad) {
        RCLCPP_WARN(get_logger(), "gate: %s", amr::safety::to_string(out.state));
      } else {
        RCLCPP_INFO(get_logger(), "gate: %s", amr::safety::to_string(out.state));
      }
      last_state_ = out.state;
    }
  }

  std::unique_ptr<amr::safety::CommandGate> gate_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr latched_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool engaged_{false};
  bool latched_{false};
  amr::safety::GateState last_state_{amr::safety::GateState::kNoInput};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<SafetySupervisor>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("safety_supervisor"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
