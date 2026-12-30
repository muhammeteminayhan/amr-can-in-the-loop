#include "amr_can_hw/drive_client.hpp"

#include <cmath>

namespace amr::can_hw {

DriveClient::DriveClient(const DriveClientConfig& config, can::CanBus& bus)
    : cfg_(config),
      bus_(bus),
      rad_per_tick_(2.0 * M_PI / static_cast<double>(config.encoder_cpr)),
      rx_fb_(can::make_receiver<can::WheelFb>(config.max_counter_delta)),
      rx_status_(can::make_receiver<can::EcuStatus>(config.max_counter_delta)),
      rx_hb_(can::make_receiver<can::HbEcu>(config.max_counter_delta)),
      rx_fault_(can::make_receiver<can::EcuFault>(config.max_counter_delta)),
      // Fixed grid, up to a tenth of a period early: from the 10 ms write() cycle the
      // heartbeat goes out every 50 ms, not every 50 or 60 (TxSchedule).
      hb_tx_(config.hb_period_ns, config.hb_period_ns / 10u) {}

void DriveClient::reset(uint64_t now_ns) {
  rx_fb_.reset();
  rx_status_.reset();
  rx_hb_.reset();
  rx_fault_.reset();
  wheels_ = {};
  ecu_ = {};
  fb_seen_ = false;
  link_seen_ = false;
  last_valid_rx_ns_ = now_ns;
  last_fb_ns_ = now_ns;
  hb_tx_.reset();
  acc_ticks_[0] = acc_ticks_[1] = 0;
  ring_count_ = 0;
  echo_seen_ = false;
}

bool DriveClient::accept(can::E2EReceiver& rx, const can::Frame& f) {
  const can::E2EStatus s = rx.check(f);
  if (can::e2e_accepted(s)) {
    return true;
  }
  if (s == can::E2EStatus::kRepeated) {
    ++stats_.duplicates;
  } else {
    ++stats_.e2e_errors;
  }
  return false;
}

void DriveClient::poll(uint64_t now_ns) {
  can::Frame f;
  for (uint32_t i = 0; i < cfg_.max_rx_per_poll && bus_.receive(f); ++i) {
    handle(f, now_ns);
  }
}

void DriveClient::handle(const can::Frame& f, uint64_t now_ns) {
  if (f.id == can::MsgInfo<can::WheelFb>::kId) {
    can::WheelFb fb;
    if (accept(rx_fb_, f) && can::decode(f, fb)) {
      on_feedback(fb, now_ns);
    }
  } else if (f.id == can::MsgInfo<can::EcuStatus>::kId) {
    can::EcuStatus st;
    if (accept(rx_status_, f) && can::decode(f, st)) {
      ++stats_.status_frames;
      ecu_.state = st.state;
      ecu_.fault = st.fault;
      ecu_.flags = st.flags;
      ecu_.rx_crc_errors = st.rx_crc_errors;
      ecu_.rx_seq_errors = st.rx_seq_errors;
      ecu_.left_duty = st.left_duty;
      ecu_.right_duty = st.right_duty;
      ecu_.state_known = true;
      ++ecu_.state_reports;
    }
  } else if (f.id == can::MsgInfo<can::HbEcu>::kId) {
    can::HbEcu hb;
    if (accept(rx_hb_, f) && can::decode(f, hb)) {
      ++stats_.hb_frames;
      ecu_.state = hb.state;
      ecu_.state_known = true;
      ++ecu_.state_reports;
      link_seen_ = true;
      last_valid_rx_ns_ = now_ns;
    }
  } else if (f.id == can::MsgInfo<can::EcuFault>::kId) {
    can::EcuFault fault;
    if (accept(rx_fault_, f) && can::decode(f, fault)) {
      ++stats_.fault_frames;
      ecu_.state = fault.state;
      ecu_.fault = fault.code;
      ecu_.state_known = true;
      ++ecu_.state_reports;
    }
  }
  // Frames of other nodes (our own commands echoed by a bridge, e-stop) are ignored.
}

void DriveClient::on_feedback(const can::WheelFb& fb, uint64_t now_ns) {
  ++stats_.fb_frames;
  const uint16_t ticks[2] = {fb.left_ticks, fb.right_ticks};
  if (!fb_seen_) {
    fb_seen_ = true;
    last_ticks_[0] = ticks[0];
    last_ticks_[1] = ticks[1];
  }
  for (std::size_t w = 0; w < 2; ++w) {
    acc_ticks_[w] += can::wrap_delta_u16(ticks[w], last_ticks_[w]);
    last_ticks_[w] = ticks[w];
    wheels_[w].position = static_cast<double>(acc_ticks_[w]) * rad_per_tick_;
  }

  // Speed over the newest sample that is at least velocity_window old (ECU time).
  ring_[ring_head_] = Sample{fb.sample_time_100us, {acc_ticks_[0], acc_ticks_[1]}};
  const std::size_t newest = ring_head_;
  ring_head_ = (ring_head_ + 1) % kRing;
  if (ring_count_ < kRing) {
    ++ring_count_;
  }
  for (std::size_t k = 1; k < ring_count_; ++k) {
    const Sample& old = ring_[(newest + kRing - k) % kRing];
    const int32_t dt = can::wrap_delta_u16(fb.sample_time_100us, old.time_100us);
    if (dt <= 0) {
      break;  // duplicate or out of order: keep the previous estimate
    }
    if (static_cast<uint32_t>(dt) >= cfg_.velocity_window_100us || k == ring_count_ - 1) {
      for (std::size_t w = 0; w < 2; ++w) {
        wheels_[w].velocity = static_cast<double>(acc_ticks_[w] - old.ticks[w]) * rad_per_tick_ /
                              (static_cast<double>(dt) * 1e-4);
      }
      break;
    }
  }

  if (!echo_seen_ || fb.cmd_counter_echo != last_echo_) {
    const uint64_t sent = cmd_sent_ns_[fb.cmd_counter_echo & 0x0Fu];
    if (echo_seen_ && sent != 0 && now_ns >= sent) {
      stats_.last_rtt_ns = now_ns - sent;
      stats_.max_rtt_ns =
          stats_.last_rtt_ns > stats_.max_rtt_ns ? stats_.last_rtt_ns : stats_.max_rtt_ns;
      ++stats_.rtt_samples;
    }
    echo_seen_ = true;
    last_echo_ = fb.cmd_counter_echo;
  }

  link_seen_ = true;
  last_valid_rx_ns_ = now_ns;
  last_fb_ns_ = now_ns;
}

bool DriveClient::send_command(float left_rad_s, float right_rad_s, uint64_t now_ns) {
  const uint8_t c = tx_cmd_.next();
  cmd_sent_ns_[c] = now_ns;
  if (!bus_.send(can::encode(can::WheelCmd{left_rad_s, right_rad_s, 0}, c))) {
    ++stats_.tx_failures;
    return false;
  }
  return true;
}

bool DriveClient::send_heartbeat_if_due(can::HostState state, uint64_t now_ns) {
  if (!hb_tx_.due(now_ns)) {
    return true;
  }
  if (!bus_.send(can::encode(can::HbHost{state}, tx_hb_.next()))) {
    ++stats_.tx_failures;
    return false;
  }
  return true;
}

bool DriveClient::send_mode(can::ModeRequest request) {
  if (!bus_.send(can::encode(can::ModeReq{request}, tx_mode_.next()))) {
    ++stats_.tx_failures;
    return false;
  }
  return true;
}

}  // namespace amr::can_hw
