// ros2_control SystemInterface for the CAN motor-driver ECU.
//
//   read()  : drain the non-blocking socket, unwrap encoders, supervise the link.
//             Returns ERROR when the ECU link times out or the ECU leaves ENABLED
//             while the component is active (FAULT, ESTOP): the controller manager
//             then stops calling write(), and the ECU's own command timeout stops the
//             wheels.
//   write() : one WHEEL_CMD per cycle (active only) and HB_HOST every 50 ms.
// Neither allocates nor blocks. Lifecycle callbacks may wait (bounded) for the ECU.
#pragma once

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "amr_can_hw/drive_client.hpp"
#include "amr_can_io/socketcan_bus.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace amr::can_hw {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

// gpio "ecu" state interfaces, in export order.
enum EcuGpio : std::size_t {
  kGpioState = 0,
  kGpioFaultCode,
  kGpioStatusFlags,
  kGpioRxCrcErrors,
  kGpioRxSeqErrors,
  kGpioLinkOk,
  kGpioHostRxE2eErrors,
  kGpioHostTxFailures,
  kGpioFeedbackAgeMs,
  kGpioCount
};
extern const std::array<const char*, kGpioCount> kGpioNames;

enum class ErrorReason : uint8_t {
  kNone,
  kCanOpenFailed,     // on_configure: interface missing or down
  kActivationFailed,  // on_activate: ECU silent, e-stop latched, fault not resettable
  kLinkTimeout,       // read(): no valid frame within heartbeat_timeout_ms
  kEcuNotEnabled,     // read(): ECU left ENABLED (FAULT, ESTOP) while active
};
const char* to_string(ErrorReason r);

class CanSystem : public hardware_interface::SystemInterface {
public:
  CanSystem();

  CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State& previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time,
                                        const rclcpp::Duration& period) override;

  // ---- test seams (not used in production) ----
  struct TestHooks {
    can::CanBus* bus{nullptr};         // used instead of SocketCAN
    std::function<uint64_t()> now_ns;  // monotonic clock
    std::function<void()> wait_1ms;    // called while lifecycle callbacks wait
  };
  void set_test_hooks(TestHooks hooks) { hooks_ = std::move(hooks); }

  ErrorReason error_reason() const { return error_reason_; }
  const DriveClient* client() const { return client_.get(); }
  double command(std::size_t w) const { return commands_[w]; }

private:
  uint64_t now_ns() const;
  // The DriveClient's time: heartbeat period, link timeout, round trip. time_base
  // "steady" (hardware): the steady clock. time_base "ros" (simulation): in read() and
  // write() it advances with the time ros2_control passes in, which is /clock under
  // use_sim_time, so the heartbeat and the link timeout share the time base of the
  // command rate and of the ECU; in lifecycle callbacks, which get no ROS time, it
  // advances with the steady clock. Monotonic in both modes. Lifecycle callbacks and
  // read()/write() are serialized by the resource manager's lock.
  // The loop blocks on that lock during a callback and may then pass a time taken before
  // it blocked, so the callback's span is counted twice: once on the steady clock, once
  // as a loop-time step. Frames received in the callback would then look old by that
  // step. So at the first loop-time step after a callback, the rx timers restart (a
  // silent ECU still gives a link timeout, at most one timeout later).
  uint64_t host_now(const rclcpp::Time* loop_time = nullptr);
  void wait_1ms() const;
  // Pumps rx and keeps the heartbeat going until `done()` or `timeout_ms` elapsed.
  // `tick(i, now)` runs once per millisecond before waiting (resending requests that the
  // ECU may have dropped, keeping zero commands flowing). Returns done().
  bool wait_for(const std::function<bool()>& done, uint32_t timeout_ms,
                const std::function<void(uint32_t, uint64_t)>& tick = {});
  void publish_gpio(uint64_t t);

  std::string can_interface_;
  std::array<std::string, 2> joints_;
  DriveClientConfig client_cfg_{};
  uint32_t activation_timeout_ms_{1000};
  bool ros_time_{false};
  bool host_started_{false};
  uint64_t host_ns_{0};
  uint64_t last_steady_ns_{0};
  int64_t last_loop_ns_{-1};        // ROS time of the last read()/write(); -1 after a callback
  bool rx_restart_pending_{false};  // a callback ran since the last loop-time step

  can::SocketCanBus socket_;
  can::CanBus* bus_{nullptr};
  std::unique_ptr<DriveClient> client_;
  TestHooks hooks_;

  std::array<double, 2> positions_{};
  std::array<double, 2> velocities_{};
  std::array<double, 2> commands_{};
  std::array<double, kGpioCount> gpio_{};

  bool active_{false};
  ErrorReason error_reason_{ErrorReason::kNone};
  rclcpp::Logger logger_;
};

}  // namespace amr::can_hw
