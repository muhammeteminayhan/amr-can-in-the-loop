// E-stop over CAN, on its own socket: independent of the ros2_control path (a hung
// controller manager or hardware plugin does not block it). ROS-free core.
//
// Protocol (docs/protocol.md): ESTOP_CMD(active) on change, then every 50 ms while
// active; release = ESTOP_CMD(inactive, reset) which the ECU accepts only at standstill.
// The ECU then goes to READY: the drive must be enabled again on purpose.
//
// Not a safety function in the ISO 13849 sense: a real robot needs a hardwired
// e-stop circuit with safe torque off (STO). This models the software side.
#pragma once

#include <cstdint>

#include "amr_can_protocol/e2e.hpp"
#include "amr_can_protocol/frame.hpp"
#include "amr_can_protocol/messages.hpp"
#include "amr_can_protocol/tx_schedule.hpp"

namespace amr::safety {

struct EstopSenderConfig {
  uint64_t period_ns{50'000'000};
  can::EstopSource source{can::EstopSource::kButton};
  uint64_t status_timeout_ns{250'000'000};  // ECU state unknown after this
};

class EstopSender {
public:
  EstopSender(const EstopSenderConfig& cfg, can::CanBus& bus);

  // Engages (true) or disengages (false) the e-stop request. Disengaging does not
  // release the ECU: that takes request_reset().
  void set_active(bool active, uint64_t now_ns);
  // Sends the release request. Refused (false) while the e-stop is still engaged.
  bool request_reset(uint64_t now_ns);
  // Call periodically (>= 20 Hz): reads ECU state frames, repeats the active frame.
  void tick(uint64_t now_ns);

  bool active() const { return active_; }
  bool ecu_state_known(uint64_t now_ns) const;
  can::EcuState ecu_state() const { return ecu_state_; }
  bool ecu_latched() const { return ecu_state_ == can::EcuState::kEstop; }
  uint64_t frames_sent() const { return sent_; }
  uint64_t send_failures() const { return send_failures_; }

private:
  bool send(bool active, bool reset);

  EstopSenderConfig cfg_;
  can::CanBus& bus_;
  can::E2ECounter counter_;
  can::E2EReceiver rx_status_;
  can::E2EReceiver rx_hb_;
  can::E2EReceiver rx_fault_;
  bool active_{false};
  can::TxSchedule repeat_;
  can::EcuState ecu_state_{can::EcuState::kBoot};
  uint64_t ecu_seen_ns_{0};
  bool ecu_seen_{false};
  uint64_t sent_{0};
  uint64_t send_failures_{0};
};

}  // namespace amr::safety
