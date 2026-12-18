// estop_node: software e-stop over CAN on its own socket.
//   sub  estop          (std_msgs/Bool)   true engages, false disengages (no release)
//   srv  ~/reset        (std_srvs/Trigger) release request; the ECU accepts it at standstill
//   pub  estop/latched  (std_msgs/Bool, transient local) ECU reports ESTOP
//   pub  estop/ecu_state (std_msgs/String) ECU state as seen on this socket
#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

#include "amr_can_io/socketcan_bus.hpp"
#include "amr_safety/estop_sender.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace {

uint64_t steady_ns() {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch())
                                   .count());
}

amr::can::EstopSource parse_source(const std::string& s) {
  if (s == "supervisor") {
    return amr::can::EstopSource::kSupervisor;
  }
  if (s == "remote") {
    return amr::can::EstopSource::kRemote;
  }
  if (s == "test") {
    return amr::can::EstopSource::kTest;
  }
  return amr::can::EstopSource::kButton;
}

class EstopNode : public rclcpp::Node {
public:
  EstopNode() : Node("estop_node") {
    const auto ifname = declare_parameter<std::string>("can_interface", "vcan0");
    amr::safety::EstopSenderConfig cfg;
    cfg.source = parse_source(declare_parameter<std::string>("source", "button"));
    cfg.period_ns = static_cast<uint64_t>(declare_parameter<int>("period_ms", 50)) * 1'000'000u;
    const auto tick_ms = declare_parameter<int>("tick_ms", 10);

    amr::can::SocketCanOptions opt;
    opt.filters[0] = {amr::can::MsgInfo<amr::can::EcuStatus>::kId, 0x7FF};
    opt.filters[1] = {amr::can::MsgInfo<amr::can::HbEcu>::kId, 0x7FF};
    opt.filters[2] = {amr::can::MsgInfo<amr::can::EcuFault>::kId, 0x7FF};
    opt.num_filters = 3;
    if (const int err = socket_.open(ifname, opt); err != 0) {
      throw std::runtime_error("cannot open " + ifname + ": " + std::strerror(err));
    }
    sender_ = std::make_unique<amr::safety::EstopSender>(cfg, socket_);

    latched_pub_ = create_publisher<std_msgs::msg::Bool>(
        "estop/latched", rclcpp::QoS(1).reliable().transient_local());
    state_pub_ = create_publisher<std_msgs::msg::String>("estop/ecu_state", 10);
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
        "estop", rclcpp::QoS(10).reliable(), [this](const std_msgs::msg::Bool& m) {
          if (m.data != sender_->active()) {
            RCLCPP_WARN(get_logger(), "e-stop %s", m.data ? "ENGAGED" : "disengaged");
          }
          sender_->set_active(m.data, steady_ns());
        });
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
        "~/reset",
        // rclcpp passes the request and response by shared_ptr value.
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,   // NOLINT
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {  // NOLINT
          if (sender_->active()) {
            res->success = false;
            res->message = "e-stop still engaged: disengage it first";
            return;
          }
          res->success = sender_->request_reset(steady_ns());
          res->message = res->success ? "release sent (accepted by the ECU only at standstill)"
                                      : "CAN send failed";
          RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(tick_ms), [this] { tick(); });
    RCLCPP_INFO(get_logger(), "e-stop on %s (own socket), repeat every %llu ms", ifname.c_str(),
                static_cast<unsigned long long>(cfg.period_ns / 1'000'000u));
  }

private:
  void tick() {
    const uint64_t now = steady_ns();
    sender_->tick(now);
    const bool known = sender_->ecu_state_known(now);
    const bool latched = known && sender_->ecu_latched();
    if (!have_published_ || latched != last_latched_ || now - last_pub_ns_ > 1'000'000'000u) {
      std_msgs::msg::Bool b;
      b.data = latched;
      latched_pub_->publish(b);
      std_msgs::msg::String s;
      s.data = known ? amr::can::to_string(sender_->ecu_state()) : "UNKNOWN";
      state_pub_->publish(s);
      last_latched_ = latched;
      last_pub_ns_ = now;
      have_published_ = true;
    }
  }

  amr::can::SocketCanBus socket_;
  std::unique_ptr<amr::safety::EstopSender> sender_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr latched_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool last_latched_{false};
  bool have_published_{false};
  uint64_t last_pub_ns_{0};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<EstopNode>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("estop_node"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
