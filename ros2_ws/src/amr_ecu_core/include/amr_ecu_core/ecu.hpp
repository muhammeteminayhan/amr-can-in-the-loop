// Motor-driver ECU firmware core.
//
//   BOOT --boot time--> READY --ENABLE (host heartbeat ok)--> ENABLED
//   ENABLED --DISABLE--> READY (controlled stop, then torque off)
//   ENABLED --cmd timeout | hb timeout | E2E error rate | encoder implausible--> FAULT
//   any --valid ESTOP_CMD(active)--> ESTOP
//   FAULT --FAULT_RESET at standstill--> READY          (latched: never straight to ENABLED)
//   ESTOP --ESTOP_CMD(inactive, reset) at standstill--> READY
//
// step() must be called every Config::loop_period_us. It does bounded work: at most
// Config::max_rx_per_step frames, no allocation, no blocking calls.
#pragma once

#include <array>
#include <cstdint>

#include "amr_can_protocol/messages.hpp"
#include "amr_ecu_core/config.hpp"
#include "amr_ecu_core/hal.hpp"
#include "amr_ecu_core/pi_controller.hpp"
#include "amr_ecu_core/velocity_estimator.hpp"

namespace amr::ecu {

struct EcuStats {
  uint32_t rx_frames{0};
  uint32_t rx_crc_errors{0};
  uint32_t rx_seq_errors{0};
  uint32_t rx_repeated{0};
  uint32_t rx_length_errors{0};
  uint32_t rx_unknown{0};
  uint32_t rx_budget_exhausted{0};  // steps that hit max_rx_per_step
  uint32_t tx_failures{0};
  uint32_t cmd_accepted{0};
  uint32_t estop_out_of_sequence{0};  // honoured although the E2E sequence check failed
  uint32_t host_session_restarts{0};  // host silent > hb_timeout: its counters start anew
  uint32_t transitions{0};
};

class Ecu {
public:
  Ecu(const Config& config, const Hal& hal);

  void step();

  can::EcuState state() const { return state_; }
  can::FaultCode fault() const { return fault_; }
  const EcuStats& stats() const { return stats_; }
  const WheelArray& measured_velocity() const { return vel_; }
  const WheelArray& duty() const { return duty_; }
  const WheelArray& setpoint() const { return setpoint_; }
  const WheelArray& command() const { return cmd_; }
  bool torque_enabled() const { return torque_on_; }
  bool stopping() const { return stopping_; }
  bool host_hb_ok() const { return hb_ok_; }
  uint16_t e2e_error_level() const { return e2e_level_; }
  const Config& config() const { return cfg_; }

private:
  void process_rx(uint64_t now);
  void handle(const can::Frame& f, uint64_t now);
  void restart_host_session_if_silent(uint64_t now);
  bool e2e(can::E2EReceiver& rx, const can::Frame& f);
  void update_state(uint64_t now);
  void control(uint64_t now, float dt);
  void transmit(uint64_t now);
  void enter(can::EcuState next, can::FaultCode fault, uint8_t detail, uint64_t now);
  void begin_stop(uint64_t now);
  void torque_off();
  uint8_t status_flags() const;

  Config cfg_;
  Hal hal_;

  can::EcuState state_{can::EcuState::kBoot};
  can::FaultCode fault_{can::FaultCode::kNone};
  uint64_t boot_us_{0};
  uint64_t last_step_us_{0};
  bool first_step_{true};

  // Inputs
  can::E2EReceiver rx_estop_;
  can::E2EReceiver rx_mode_;
  can::E2EReceiver rx_cmd_;
  can::E2EReceiver rx_hb_;
  WheelArray cmd_{};
  uint64_t last_cmd_us_{0};
  uint8_t last_cmd_counter_{0};
  bool new_cmd_{false};
  uint64_t last_hb_us_{0};
  bool hb_seen_{false};
  bool hb_ok_{false};
  uint64_t last_host_rx_us_{0};  // last accepted HB_HOST, WHEEL_CMD or MODE_REQ
  bool host_seen_{false};
  can::ModeRequest pending_mode_{can::ModeRequest::kNone};
  bool estop_request_{false};
  bool estop_release_request_{false};
  uint8_t estop_source_{0};
  uint16_t e2e_level_{0};

  // Control
  std::array<uint32_t, kNumWheels> ticks_{};
  std::array<VelocityEstimator, kNumWheels> est_;
  std::array<PiController, kNumWheels> pi_;
  WheelArray vel_{};
  WheelArray setpoint_{};
  WheelArray duty_{};
  bool torque_on_{false};
  bool stopping_{false};
  uint64_t stop_start_us_{0};
  uint64_t stop_hold_start_us_{0};
  bool stop_hold_active_{false};
  std::array<uint64_t, kNumWheels> plaus_start_us_{};
  std::array<bool, kNumWheels> plaus_active_{};

  // Outputs
  can::E2ECounter tx_fb_;
  can::E2ECounter tx_status_;
  can::E2ECounter tx_hb_;
  can::E2ECounter tx_fault_;
  uint64_t last_fb_us_{0};
  uint64_t last_status_us_{0};
  uint64_t last_hb_tx_us_{0};
  bool tx_fb_started_{false};
  bool tx_status_started_{false};
  bool tx_hb_started_{false};
  bool fault_event_pending_{false};
  uint8_t fault_event_detail_{0};

  EcuStats stats_{};
};

}  // namespace amr::ecu
