// Lifecycle of the CanSystem plugin against the real firmware core on simulated time:
// configure, activate, deactivate, error (link loss, ECU fault), recovery, e-stop.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "amr_can_hw/can_system.hpp"
#include "amr_ecu_sim/sim_ecu.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pluginlib/class_loader.hpp"

using amr::can::EcuState;
using amr::can_hw::CanSystem;
using amr::can_hw::ErrorReason;
using amr::ecu_sim::SimEcu;
using hardware_interface::return_type;
using CR = amr::can_hw::CallbackReturn;

namespace {

const char* kUrdf = R"(
<robot name="amr">
  <ros2_control name="amr_drive" type="system">
    <hardware>
      <plugin>amr_can_hw/CanSystem</plugin>
      <param name="can_interface">vcan0</param>
      <param name="left_joint">left_wheel_joint</param>
      <param name="right_joint">right_wheel_joint</param>
      <param name="encoder_cpr">16384</param>
      <param name="heartbeat_timeout_ms">100</param>
      <param name="heartbeat_period_ms">50</param>
    </hardware>
    <joint name="left_wheel_joint">
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="right_wheel_joint">
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <gpio name="ecu">
      <state_interface name="state"/>
      <state_interface name="fault_code"/>
      <state_interface name="link_ok"/>
    </gpio>
  </ros2_control>
</robot>
)";

rclcpp_lifecycle::State state(uint8_t id) {
  return rclcpp_lifecycle::State(id, "test");
}
const auto kUnconfigured = state(lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
const auto kInactive = state(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
const auto kActive = state(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

class CanSystemTest : public ::testing::Test {
protected:
  CanSystemTest() : ecu(bus), host_ep(bus.add_endpoint()), safety_ep(bus.add_endpoint()) {
    CanSystem::TestHooks hooks;
    hooks.bus = &host_ep;
    hooks.now_ns = [this] { return ecu.clock.ns; };
    hooks.wait_1ms = [this] { ecu.step_1ms(); };
    sys.set_test_hooks(hooks);
  }

  void init() {
    const auto infos = hardware_interface::parse_control_resources_from_urdf(kUrdf);
    ASSERT_EQ(infos.size(), 1u);
    ASSERT_EQ(sys.on_init(infos[0]), CR::SUCCESS);
    states = sys.export_state_interfaces();
    commands = sys.export_command_interfaces();
  }

  double state_value(const std::string& name, const std::string& iface) const {
    for (const auto& s : states) {
      if (s.get_prefix_name() == name && s.get_interface_name() == iface) {
        return s.get_value();
      }
    }
    ADD_FAILURE() << "no state interface " << name << "/" << iface;
    return 0.0;
  }

  void set_command(double left, double right) {
    commands[0].set_value(left);
    commands[1].set_value(right);
  }

  // controller_manager cycle at 100 Hz: read, (controllers), write; ECU at 1 kHz.
  // Returns the first non-OK read() result, or OK.
  return_type run_ms(int ms, bool do_write = true) {
    for (int i = 0; i < ms; ++i) {
      ecu.step_1ms();
      if (++t_ms % 10 == 0) {
        const rclcpp::Time t(static_cast<int64_t>(ecu.clock.ns));
        const auto r = sys.read(t, rclcpp::Duration::from_seconds(0.01));
        if (r != return_type::OK) {
          return r;
        }
        if (do_write) {
          sys.write(t, rclcpp::Duration::from_seconds(0.01));
        }
      }
    }
    return return_type::OK;
  }

  void configure_and_activate() {
    init();
    ASSERT_EQ(sys.on_configure(kUnconfigured), CR::SUCCESS);
    run_ms(150);  // ECU boots, heartbeats flow
    ASSERT_EQ(sys.on_activate(kInactive), CR::SUCCESS);
    ASSERT_EQ(ecu.ecu.state(), EcuState::kEnabled);
  }

  amr::can::MemoryBus bus;
  SimEcu ecu;
  amr::can::MemoryBus::Endpoint& host_ep;
  amr::can::MemoryBus::Endpoint& safety_ep;
  CanSystem sys;
  std::vector<hardware_interface::StateInterface> states;
  std::vector<hardware_interface::CommandInterface> commands;
  int t_ms{0};
};

}  // namespace

TEST_F(CanSystemTest, InitRejectsMissingJoint) {
  std::string urdf = kUrdf;
  urdf.replace(urdf.find("<param name=\"left_joint\">left_wheel_joint"),
               std::string("<param name=\"left_joint\">left_wheel_joint").size(),
               "<param name=\"left_joint\">front_wheel_joint");
  const auto infos = hardware_interface::parse_control_resources_from_urdf(urdf);
  EXPECT_EQ(sys.on_init(infos[0]), CR::ERROR);
}

TEST_F(CanSystemTest, ExportsWheelAndGpioInterfaces) {
  init();
  EXPECT_EQ(commands.size(), 2u);
  EXPECT_EQ(states.size(), 4u + 3u);  // 2 joints x (position, velocity) + 3 gpio in the URDF
}

TEST_F(CanSystemTest, ConfigureActivateDriveDeactivate) {
  configure_and_activate();
  EXPECT_EQ(state_value("ecu", "state"), 2.0);  // ENABLED
  EXPECT_EQ(state_value("ecu", "link_ok"), 1.0);

  set_command(6.0, 6.0);
  ASSERT_EQ(run_ms(1500), return_type::OK);
  EXPECT_NEAR(state_value("left_wheel_joint", hardware_interface::HW_IF_VELOCITY), 6.0, 0.2);
  EXPECT_NEAR(state_value("right_wheel_joint", hardware_interface::HW_IF_VELOCITY), 6.0, 0.2);
  EXPECT_GT(state_value("left_wheel_joint", hardware_interface::HW_IF_POSITION), 5.0);

  ASSERT_EQ(sys.on_deactivate(kActive), CR::SUCCESS);
  EXPECT_EQ(ecu.ecu.state(), EcuState::kReady);
  ASSERT_EQ(run_ms(1000), return_type::OK) << "inactive: heartbeat only, no error";
  EXPECT_LT(std::abs(ecu.drive.motor(0).velocity()), 0.3) << "wheels stopped after disable";
  EXPECT_FALSE(ecu.ecu.torque_enabled());

  ASSERT_EQ(sys.on_activate(kInactive), CR::SUCCESS);
  EXPECT_EQ(ecu.ecu.state(), EcuState::kEnabled);
}

TEST_F(CanSystemTest, ReactivationRightAfterDeactivationWaitsForTheStop) {
  configure_and_activate();
  set_command(10.0, 10.0);
  ASSERT_EQ(run_ms(1500), return_type::OK);
  ASSERT_EQ(sys.on_deactivate(kActive), CR::SUCCESS);
  ASSERT_TRUE(ecu.ecu.stopping()) << "test premise: the wheels are still ramping down";
  // The ECU refuses ENABLE while stopping; the plugin repeats the request until it is taken.
  ASSERT_EQ(sys.on_activate(kInactive), CR::SUCCESS);
  EXPECT_EQ(ecu.ecu.state(), EcuState::kEnabled);
  EXPECT_FALSE(ecu.ecu.stopping());
}

TEST_F(CanSystemTest, NonFiniteCommandIsSentAsZero) {
  configure_and_activate();
  set_command(std::numeric_limits<double>::quiet_NaN(), 4.0);
  ASSERT_EQ(run_ms(500), return_type::OK);
  EXPECT_NEAR(ecu.ecu.command()[0], 0.0f, 1e-6f);
  EXPECT_NEAR(ecu.ecu.command()[1], 4.0f, 1e-3f);
}

TEST_F(CanSystemTest, SilentEcuGivesReadErrorWithinLinkTimeout) {
  configure_and_activate();
  set_command(5.0, 5.0);
  ASSERT_EQ(run_ms(500), return_type::OK);

  ecu.running = false;  // ECU firmware hangs: no more frames
  const int before = t_ms;
  return_type r = return_type::OK;
  while (r == return_type::OK && t_ms - before < 500) {
    r = run_ms(1);
  }
  ASSERT_EQ(r, return_type::ERROR);
  EXPECT_EQ(sys.error_reason(), ErrorReason::kLinkTimeout);
  // Last frame at most one feedback period before the hang, 100 ms link timeout,
  // detected at the next 10 ms read().
  EXPECT_LE(t_ms - before, 100 + 10 + 10);
  EXPECT_EQ(sys.on_error(kActive), CR::SUCCESS);

  // The ECU recovers; configure + activate brings the drive back.
  ecu.running = true;
  ASSERT_EQ(sys.on_configure(kUnconfigured), CR::SUCCESS);
  ASSERT_EQ(sys.on_activate(kInactive), CR::SUCCESS);
  EXPECT_EQ(ecu.ecu.state(), EcuState::kEnabled);
}

TEST_F(CanSystemTest, CableCutLatchesEcuFaultAndReactivationResetsIt) {
  configure_and_activate();
  set_command(5.0, 5.0);
  ASSERT_EQ(run_ms(1000), return_type::OK);

  ecu.ep.set_connected(false);  // connector pulled at the ECU: both directions lost
  const int before = t_ms;
  return_type r = return_type::OK;
  while (r == return_type::OK && t_ms - before < 500) {
    r = run_ms(1);
  }
  ASSERT_EQ(r, return_type::ERROR);
  EXPECT_EQ(sys.error_reason(), ErrorReason::kLinkTimeout);
  EXPECT_EQ(sys.on_error(kActive), CR::SUCCESS);  // its DISABLE is lost on the cut cable

  // The ECU, on its own, stopped the wheels on the command timeout and latched the fault.
  for (int i = 0; i < 1000; ++i) {
    ecu.step_1ms();
  }
  EXPECT_EQ(ecu.ecu.state(), EcuState::kFault);
  EXPECT_EQ(ecu.ecu.fault(), amr::can::FaultCode::kCmdTimeout);
  EXPECT_FALSE(ecu.ecu.torque_enabled());
  EXPECT_LT(std::abs(ecu.drive.motor(0).velocity()), 0.3);

  // Cable back: the fault stays latched until the operator re-activates the hardware.
  ecu.ep.set_connected(true);
  ASSERT_EQ(sys.on_configure(kUnconfigured), CR::SUCCESS);
  ASSERT_EQ(run_ms(100), return_type::OK);
  EXPECT_EQ(ecu.ecu.state(), EcuState::kFault);
  ASSERT_EQ(sys.on_activate(kInactive), CR::SUCCESS);
  EXPECT_EQ(ecu.ecu.state(), EcuState::kEnabled);
}

TEST_F(CanSystemTest, EcuFaultWhileActiveGivesReadError) {
  configure_and_activate();
  set_command(5.0, 5.0);
  ASSERT_EQ(run_ms(300), return_type::OK);
  // The controller manager stalls: no write() for 150 ms -> ECU command timeout.
  return_type r = run_ms(150, /*do_write=*/false);
  if (r == return_type::OK) {
    r = run_ms(100);
  }
  EXPECT_EQ(r, return_type::ERROR);
  EXPECT_EQ(sys.error_reason(), ErrorReason::kEcuNotEnabled);
  EXPECT_EQ(ecu.ecu.fault(), amr::can::FaultCode::kCmdTimeout);
}

TEST_F(CanSystemTest, LatchedEstopBlocksActivation) {
  init();
  ASSERT_EQ(sys.on_configure(kUnconfigured), CR::SUCCESS);
  run_ms(150);
  safety_ep.send(
      amr::can::encode(amr::can::EstopCmd{true, false, amr::can::EstopSource::kButton}, 0));
  run_ms(60);
  ASSERT_EQ(ecu.ecu.state(), EcuState::kEstop);
  EXPECT_EQ(sys.on_activate(kInactive), CR::ERROR);
  EXPECT_EQ(ecu.ecu.state(), EcuState::kEstop) << "the drive never releases an e-stop";

  // E-stop released by the safety node -> READY; activation enables again.
  safety_ep.send(
      amr::can::encode(amr::can::EstopCmd{false, true, amr::can::EstopSource::kButton}, 1));
  run_ms(10);
  ASSERT_EQ(ecu.ecu.state(), EcuState::kReady);
  EXPECT_EQ(sys.on_activate(kInactive), CR::SUCCESS);
}

TEST_F(CanSystemTest, ActivationFailsWithoutEcu) {
  init();
  ecu.running = false;
  ASSERT_EQ(sys.on_configure(kUnconfigured), CR::SUCCESS);
  EXPECT_EQ(sys.on_activate(kInactive), CR::ERROR);
  EXPECT_EQ(sys.error_reason(), ErrorReason::kActivationFailed);
}

namespace {

// M6: under use_sim_time, /clock can reach the nodes in a burst after a stall, so sim
// time (the ECU, the controller loop and the time passed to read()/write()) runs far
// ahead of the steady clock for a moment, or stands still while the steady clock moves.
// Here the two clocks are separate: `wall_ns` is the steady clock.
class CanSystemClockTest : public CanSystemTest, public ::testing::WithParamInterface<bool> {
protected:
  CanSystemClockTest() {
    CanSystem::TestHooks hooks;
    hooks.bus = &host_ep;
    hooks.now_ns = [this] { return wall_ns; };
    hooks.wait_1ms = [this] {
      ecu.step_1ms();
      wall_ns += 1'000'000;
    };
    sys.set_test_hooks(hooks);
  }

  bool ros_time_base() const { return GetParam(); }

  void init_with_time_base() {
    std::string urdf = kUrdf;
    const std::string period = "<param name=\"heartbeat_period_ms\">50</param>";
    urdf.insert(urdf.find(period) + period.size(), std::string("<param name=\"time_base\">") +
                                                       (ros_time_base() ? "ros" : "steady") +
                                                       "</param>");
    const auto infos = hardware_interface::parse_control_resources_from_urdf(urdf);
    ASSERT_EQ(infos.size(), 1u);
    ASSERT_EQ(sys.on_init(infos[0]), CR::SUCCESS);
    states = sys.export_state_interfaces();
    commands = sys.export_command_interfaces();
  }

  // `ms` of sim time, `wall_us_per_ms` of steady time each.
  return_type run_sim(int ms, uint64_t wall_us_per_ms) {
    for (int i = 0; i < ms; ++i) {
      wall_ns += wall_us_per_ms * 1000u;
      ecu.step_1ms();
      if (++t_ms % 10 == 0) {
        const rclcpp::Time t(static_cast<int64_t>(ecu.clock.ns));
        const auto r = sys.read(t, rclcpp::Duration::from_seconds(0.01));
        if (r != return_type::OK) {
          return r;
        }
        sys.write(t, rclcpp::Duration::from_seconds(0.01));
      }
    }
    return return_type::OK;
  }

  void enable() {
    init_with_time_base();
    ASSERT_EQ(sys.on_configure(kUnconfigured), CR::SUCCESS);
    run_sim(150, 1000);
    ASSERT_EQ(sys.on_activate(kInactive), CR::SUCCESS);
    ASSERT_EQ(ecu.ecu.state(), EcuState::kEnabled);
    set_command(2.0, 2.0);
    ASSERT_EQ(run_sim(500, 1000), return_type::OK);
  }

  uint64_t wall_ns{5'000'000'000};
};

}  // namespace

TEST_P(CanSystemClockTest, LoopTimeFromBeforeActivationIsNoLinkLoss) {
  // Seen in M6: the controller loop blocks on the lifecycle lock during on_activate, then
  // calls read() with the time it took before blocking and write() with a fresh one: one
  // loop-time step of 193 ms after the frames received in the callback. Here the loop has
  // been waiting 60 ms before the callback starts; with the callback the step is >100 ms,
  // longer than the link timeout.
  init_with_time_base();
  ASSERT_EQ(sys.on_configure(kUnconfigured), CR::SUCCESS);
  ASSERT_EQ(run_sim(150, 1000), return_type::OK);
  const rclcpp::Time stale(static_cast<int64_t>(ecu.clock.ns));
  for (int i = 0; i < 60; ++i) {
    ecu.step_1ms();
    wall_ns += 1'000'000;
  }
  ASSERT_EQ(sys.on_activate(kInactive), CR::SUCCESS);
  const rclcpp::Time fresh(static_cast<int64_t>(ecu.clock.ns));
  ASSERT_GT((fresh - stale).nanoseconds(), 100'000'000);
  const auto dt = rclcpp::Duration::from_seconds(0.01);
  EXPECT_EQ(sys.read(stale, dt), return_type::OK);
  EXPECT_EQ(sys.write(fresh, dt), return_type::OK);
  EXPECT_EQ(sys.read(fresh, dt), return_type::OK) << to_string(sys.error_reason());
  EXPECT_EQ(run_sim(300, 1000), return_type::OK);
  EXPECT_EQ(ecu.ecu.state(), EcuState::kEnabled);

  // The restart does not hide a dead ECU.
  ecu.running = false;
  EXPECT_EQ(run_sim(200, 1000), return_type::ERROR);
  EXPECT_EQ(sys.error_reason(), ErrorReason::kLinkTimeout);
}

TEST_P(CanSystemClockTest, ClockBurstKeepsTheHeartbeatOnlyOnTheRosTimeBase) {
  enable();
  // 600 ms of sim time in 30 ms of steady time (measured in M6: up to 398 ms of sim time
  // in 100 ms of wall time). A 50 ms steady-clock heartbeat sends at most one frame in
  // it, so one gap is >= 300 ms of ECU time: over the ECU's 250 ms timeout.
  amr::can::Frame f;
  while (safety_ep.receive(f)) {
  }
  const return_type r = run_sim(600, 50);
  int hb = 0;
  while (safety_ep.receive(f)) {
    hb += f.id == amr::can::MsgInfo<amr::can::HbHost>::kId ? 1 : 0;
  }
  if (ros_time_base()) {
    EXPECT_EQ(r, return_type::OK);
    EXPECT_EQ(hb, 12);  // every 50 ms of sim time
    EXPECT_EQ(ecu.ecu.state(), EcuState::kEnabled);
    EXPECT_EQ(run_sim(200, 1000), return_type::OK);
  } else {
    // The steady-clock heartbeat falls behind the sim-time ECU: the failure seen in M6.
    EXPECT_LE(hb, 1);
    EXPECT_EQ(ecu.ecu.state(), EcuState::kFault);
    EXPECT_EQ(ecu.ecu.fault(), amr::can::FaultCode::kHbTimeout);
  }
}

TEST_P(CanSystemClockTest, ClockStallIsNoLinkLossOnTheRosTimeBase) {
  enable();
  wall_ns += 300'000'000;  // /clock stands still: neither the loop nor the ECU runs
  // When /clock resumes, the controller loop may read before the ECU has sent anything.
  const rclcpp::Time t(static_cast<int64_t>(ecu.clock.ns));
  const return_type r = sys.read(t, rclcpp::Duration::from_seconds(0.01));
  if (ros_time_base()) {
    EXPECT_EQ(r, return_type::OK);
    EXPECT_EQ(run_sim(50, 1000), return_type::OK);
    EXPECT_EQ(ecu.ecu.state(), EcuState::kEnabled);
  } else {
    EXPECT_EQ(r, return_type::ERROR);
    EXPECT_EQ(sys.error_reason(), ErrorReason::kLinkTimeout);
  }
}

TEST_P(CanSystemClockTest, SilentEcuStillGivesLinkTimeoutInSimTime) {
  enable();
  ecu.running = false;
  const int before = t_ms;
  return_type r = return_type::OK;
  while (r == return_type::OK && t_ms - before < 500) {
    r = run_sim(1, 1000);
  }
  ASSERT_EQ(r, return_type::ERROR);
  EXPECT_EQ(sys.error_reason(), ErrorReason::kLinkTimeout);
  EXPECT_LE(t_ms - before, 100 + 10 + 10);
}

INSTANTIATE_TEST_SUITE_P(TimeBase, CanSystemClockTest, ::testing::Values(false, true),
                         [](const auto& info) { return info.param ? "ros" : "steady"; });

TEST(CanSystemParams, RejectsAnUnknownTimeBase) {
  std::string urdf = kUrdf;
  const std::string period = "<param name=\"heartbeat_period_ms\">50</param>";
  urdf.insert(urdf.find(period) + period.size(), "<param name=\"time_base\">sim</param>");
  const auto infos = hardware_interface::parse_control_resources_from_urdf(urdf);
  CanSystem sys;
  EXPECT_EQ(sys.on_init(infos[0]), CR::ERROR);
}

TEST(CanSystemSocket, ConfigureFailsCleanlyWithoutInterface) {
  const std::string urdf =
      std::string(kUrdf).replace(std::string(kUrdf).find(">vcan0<"), 7, ">amr_no_such_can0<");
  const auto infos = hardware_interface::parse_control_resources_from_urdf(urdf);
  CanSystem sys;
  ASSERT_EQ(sys.on_init(infos[0]), CR::SUCCESS);
  EXPECT_EQ(sys.on_configure(kUnconfigured), CR::ERROR);
  EXPECT_EQ(sys.error_reason(), ErrorReason::kCanOpenFailed);
  EXPECT_EQ(sys.on_error(kUnconfigured), CR::SUCCESS);
  EXPECT_EQ(sys.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)), return_type::ERROR)
      << "read() without a configured bus must not crash";
}

TEST(CanSystemPlugin, LoadsThroughPluginlib) {
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
      "hardware_interface", "hardware_interface::SystemInterface");
  auto instance = loader.createSharedInstance("amr_can_hw/CanSystem");
  EXPECT_NE(instance, nullptr);
}
