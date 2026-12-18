// ECU simulator with Gazebo as the plant (M6 can mode): the same firmware core, motor
// models and loop as ecu_sim, with the wheels in Gazebo and the loop in lockstep with
// /clock (gz_plant.hpp says why). The ROS side runs in its own thread at normal priority
// and only relays through ros_gz_bridge (topics configured in amr_gazebo); the ECU loop
// never calls ROS.
//
//   ecu_sim_gz --config FILE [--can IF] [--clock sim|wall] [--rt-prio N] [--cpu N]
//              [--quiet] [--ros-args ...]
// --clock wall reproduces the inconsistent set-up (ECU on the wall clock, host on sim
// time); it is kept only to demonstrate that failure.
//
// ROS parameters: joint_state_topic, left_cmd_topic, right_cmd_topic, left_joint,
// right_joint, cmd_rate_hz.
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <string>
#include <thread>

#include "amr_can_io/socketcan_bus.hpp"
#include "amr_ecu_core/ecu.hpp"
#include "amr_ecu_sim/config_yaml.hpp"
#include "amr_ecu_sim/ecu_loop.hpp"
#include "amr_ecu_sim/gz_plant.hpp"
#include "amr_ecu_sim/linux_hal.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"

namespace {

volatile std::sig_atomic_t g_stop = 0;
void on_signal(int /*sig*/) {
  g_stop = 1;
}

// The ROS half: joint angles in, joint speed commands out at a fixed wall-clock rate.
class GzLink {
public:
  GzLink(const rclcpp::Node::SharedPtr& node, amr::ecu_sim::GzExchange& x) : node_(node), x_(x) {
    const auto state_topic =
        node->declare_parameter<std::string>("joint_state_topic", "/amr/wheel_joint_state");
    const auto left_topic =
        node->declare_parameter<std::string>("left_cmd_topic", "/amr/left_wheel/cmd_vel");
    const auto right_topic =
        node->declare_parameter<std::string>("right_cmd_topic", "/amr/right_wheel/cmd_vel");
    joints_[0] = node->declare_parameter<std::string>("left_joint", "left_wheel_joint");
    joints_[1] = node->declare_parameter<std::string>("right_joint", "right_wheel_joint");
    const double rate_hz = node->declare_parameter<double>("cmd_rate_hz", 500.0);

    pub_[0] = node->create_publisher<std_msgs::msg::Float64>(left_topic, 10);
    pub_[1] = node->create_publisher<std_msgs::msg::Float64>(right_topic, 10);
    sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
        state_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::JointState& m) { on_state(m); });
    clock_sub_ = node->create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock", rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
        [this](const rosgraph_msgs::msg::Clock& m) {
          x_.sim_ns.store(static_cast<uint64_t>(rclcpp::Time(m.clock).nanoseconds()),
                          std::memory_order_release);
        });
    timer_ = node->create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz),
                                     [this] { send(false); });
  }

  // Joint speed commands from the ECU loop; `zero` stops the wheels (shutdown).
  void send(bool zero) {
    for (std::size_t w = 0; w < 2; ++w) {
      std_msgs::msg::Float64 m;
      m.data = zero ? 0.0 : x_.velocity_cmd[w].load(std::memory_order_relaxed);
      pub_[w]->publish(m);
    }
  }

  uint64_t states() const { return states_; }

private:
  void on_state(const sensor_msgs::msg::JointState& m) {
    if (idx_[0] < 0 || idx_[1] < 0) {
      for (std::size_t i = 0; i < m.name.size(); ++i) {
        for (std::size_t w = 0; w < 2; ++w) {
          if (m.name[i] == joints_[w]) {
            idx_[w] = static_cast<long>(i);
          }
        }
      }
      if (idx_[0] < 0 || idx_[1] < 0) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "joint state without %s / %s", joints_[0].c_str(), joints_[1].c_str());
        return;
      }
    }
    const auto l = static_cast<std::size_t>(idx_[0]);
    const auto r = static_cast<std::size_t>(idx_[1]);
    if (l >= m.position.size() || r >= m.position.size()) {
      return;
    }
    x_.publish_angles(m.position[l], m.position[r]);
    ++states_;
  }

  rclcpp::Node::SharedPtr node_;
  amr::ecu_sim::GzExchange& x_;
  std::string joints_[2];
  long idx_[2]{-1, -1};
  uint64_t states_{0};
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_[2];
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

namespace {

int run(int argc, char** argv) {
  amr::ecu_sim::EcuSimArgs args;
  args.clock = "sim";
  if (!amr::ecu_sim::parse_ecu_sim_args(argc, argv, args)) {
    amr::ecu_sim::print_ecu_sim_usage("ecu_sim_gz");
    return 2;
  }
  args.loop.name = "ecu_sim_gz";

  amr::ecu_sim::SimConfig cfg;
  try {
    cfg = amr::ecu_sim::load_sim_config(args.config);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "ecu_sim_gz: config error: %s\n", e.what());
    return 2;
  }
  amr::can::SocketCanBus bus;
  if (const int err = bus.open(args.can); err != 0) {
    std::fprintf(stderr, "ecu_sim_gz: cannot open %s: %s (sudo bash scripts/vcan_up.sh)\n",
                 args.can.c_str(), std::strerror(err));
    return 1;
  }

  // Our own handlers: the loop decides when to stop, then the ROS side is shut down.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  amr::ecu_sim::GzExchange exchange;
  const bool sim_clock = args.clock == "sim";
  auto node = std::make_shared<rclcpp::Node>(
      "ecu_sim_gz", rclcpp::NodeOptions().parameter_overrides({{"use_sim_time", sim_clock}}));
  GzLink link(node, exchange);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  // Started before the RT options so it keeps SCHED_OTHER and no CPU pinning.
  std::thread ros_thread([&exec] { exec.spin(); });

  amr::ecu_sim::SimTime sim_time(exchange);
  amr::ecu_sim::MonotonicClock wall_clock;
  amr::ecu_sim::MonotonicTime wall_time;
  amr::ecu::Clock& ecu_clock = sim_clock ? static_cast<amr::ecu::Clock&>(sim_time) : wall_clock;
  amr::ecu_sim::LoopClock& loop_time =
      sim_clock ? static_cast<amr::ecu_sim::LoopClock&>(sim_time) : wall_time;
  amr::ecu_sim::SimDrive drive(cfg.motors);
  amr::ecu::Ecu ecu(cfg.ecu, amr::ecu::Hal{ecu_clock, drive, drive, bus});
  int rc = 0;
  if (const std::string err = amr::ecu_sim::apply_rt_options(args.rt); !err.empty()) {
    std::fprintf(stderr, "ecu_sim_gz: %s\n", err.c_str());
    rc = 1;
  } else {
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    args.loop.period_us = cfg.ecu.loop_period_us;
    if (!args.loop.quiet) {
      std::fprintf(stderr,
                   "ecu_sim_gz: running on %s, %u us loop on the %s clock, rt prio %d, cpu %d\n",
                   args.can.c_str(), cfg.ecu.loop_period_us, sim_clock ? "sim" : "wall",
                   args.rt.priority, args.rt.cpu);
    }
    amr::ecu_sim::GzPlant plant(exchange);
    rc = amr::ecu_sim::run_ecu_loop(ecu, drive, plant, loop_time, args.loop, g_stop);
  }

  // JointController keeps the last command: leave the wheels stopped.
  exchange.velocity_cmd[0].store(0.0);
  exchange.velocity_cmd[1].store(0.0);
  link.send(true);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  exec.cancel();
  ros_thread.join();
  std::fprintf(stderr, "ecu_sim_gz: joint states received=%llu\n",
               static_cast<unsigned long long>(link.states()));
  rclcpp::shutdown();
  return rc;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "ecu_sim_gz: %s\n", e.what());
  } catch (...) {
    std::fprintf(stderr, "ecu_sim_gz: unknown exception\n");
  }
  return 1;
}
