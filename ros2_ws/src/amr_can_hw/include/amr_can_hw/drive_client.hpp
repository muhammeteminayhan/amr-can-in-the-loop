// Host side of the drive protocol, free of ROS: E2E checks, encoder unwrapping,
// heartbeat, link supervision. CanSystem (the ros2_control plugin) wraps it.
// Bounded work per call, no allocation after construction.
#pragma once

#include <array>
#include <cstdint>

#include "amr_can_protocol/e2e.hpp"
#include "amr_can_protocol/frame.hpp"
#include "amr_can_protocol/messages.hpp"
#include "amr_can_protocol/tx_schedule.hpp"

namespace amr::can_hw {

struct DriveClientConfig {
  uint32_t encoder_cpr{16384};
  uint64_t link_timeout_ns{100'000'000};  // no valid WHEEL_FB / HB_ECU for this long -> link lost
  uint64_t hb_period_ns{50'000'000};
  uint32_t velocity_window_100us{100};  // speed over >= 10 ms of ECU time
  uint8_t max_counter_delta{7};
  uint32_t max_rx_per_poll{64};
};

struct WheelState {
  double position{0.0};  // rad, unwrapped
  double velocity{0.0};  // rad/s, from ECU sample times
};

struct EcuSnapshot {
  can::EcuState state{can::EcuState::kBoot};
  can::FaultCode fault{can::FaultCode::kNone};
  uint8_t flags{0};
  uint8_t rx_crc_errors{0};
  uint8_t rx_seq_errors{0};
  float left_duty{0.0f};
  float right_duty{0.0f};
  bool state_known{false};
  uint64_t state_reports{0};  // accepted frames that carried the ECU state
};

struct ClientStats {
  uint64_t fb_frames{0};
  uint64_t status_frames{0};
  uint64_t hb_frames{0};
  uint64_t fault_frames{0};
  uint64_t e2e_errors{0};  // rejected: CRC, length, sequence (not duplicates)
  uint64_t duplicates{0};
  uint64_t tx_failures{0};
  uint64_t rtt_samples{0};
  uint64_t last_rtt_ns{0};  // command sent -> its echo seen in poll()
  uint64_t max_rtt_ns{0};
};

class DriveClient {
public:
  DriveClient(const DriveClientConfig& config, can::CanBus& bus);

  // Forget all history (positions restart at 0).
  void reset(uint64_t now_ns);

  // Drain received frames (at most max_rx_per_poll).
  void poll(uint64_t now_ns);

  bool send_command(float left_rad_s, float right_rad_s, uint64_t now_ns);
  bool send_heartbeat_if_due(can::HostState state, uint64_t now_ns);
  bool send_mode(can::ModeRequest request);

  // Take `now_ns` as the time of the last valid frame and of the last feedback, if any
  // were seen: for a time base that had a gap in which frames could not be timed.
  void restart_rx_timers(uint64_t now_ns) {
    if (link_seen_ && now_ns > last_valid_rx_ns_) {
      last_valid_rx_ns_ = now_ns;
    }
    if (fb_seen_ && now_ns > last_fb_ns_) {
      last_fb_ns_ = now_ns;
    }
  }
  bool link_ok(uint64_t now_ns) const {
    return link_seen_ && now_ns - last_valid_rx_ns_ <= cfg_.link_timeout_ns;
  }
  bool feedback_seen() const { return fb_seen_; }
  uint64_t feedback_age_ns(uint64_t now_ns) const { return now_ns - last_fb_ns_; }
  const std::array<WheelState, 2>& wheels() const { return wheels_; }
  const EcuSnapshot& ecu() const { return ecu_; }
  const ClientStats& stats() const { return stats_; }
  const DriveClientConfig& config() const { return cfg_; }

private:
  struct Sample {
    uint16_t time_100us;
    int64_t ticks[2];
  };

  void handle(const can::Frame& f, uint64_t now_ns);
  bool accept(can::E2EReceiver& rx, const can::Frame& f);
  void on_feedback(const can::WheelFb& fb, uint64_t now_ns);

  DriveClientConfig cfg_;
  can::CanBus& bus_;
  double rad_per_tick_;

  can::E2EReceiver rx_fb_;
  can::E2EReceiver rx_status_;
  can::E2EReceiver rx_hb_;
  can::E2EReceiver rx_fault_;
  can::E2ECounter tx_cmd_;
  can::E2ECounter tx_hb_;
  can::E2ECounter tx_mode_;

  std::array<WheelState, 2> wheels_{};
  EcuSnapshot ecu_{};
  ClientStats stats_{};

  bool fb_seen_{false};
  bool link_seen_{false};
  uint64_t last_valid_rx_ns_{0};
  uint64_t last_fb_ns_{0};
  can::TxSchedule hb_tx_;
  uint16_t last_ticks_[2]{0, 0};
  int64_t acc_ticks_[2]{0, 0};
  uint8_t last_echo_{0};
  bool echo_seen_{false};

  // Ring of recent feedback samples for the speed estimate.
  static constexpr std::size_t kRing = 16;
  std::array<Sample, kRing> ring_{};
  std::size_t ring_head_{0};
  std::size_t ring_count_{0};

  // Send time of each command counter value, for the round-trip measurement.
  std::array<uint64_t, 16> cmd_sent_ns_{};
};

}  // namespace amr::can_hw
