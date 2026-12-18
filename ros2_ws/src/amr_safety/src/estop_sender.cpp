#include "amr_safety/estop_sender.hpp"

namespace amr::safety {

EstopSender::EstopSender(const EstopSenderConfig& cfg, can::CanBus& bus)
    : cfg_(cfg),
      bus_(bus),
      rx_status_(can::make_receiver<can::EcuStatus>()),
      rx_hb_(can::make_receiver<can::HbEcu>()),
      rx_fault_(can::make_receiver<can::EcuFault>()) {}

bool EstopSender::send(bool active, bool reset, uint64_t now_ns) {
  const can::EstopCmd msg{active, reset, cfg_.source};
  const bool ok = bus_.send(can::encode(msg, counter_.next()));
  last_sent_ns_ = now_ns;
  if (ok) {
    ++sent_;
  } else {
    ++send_failures_;
  }
  return ok;
}

void EstopSender::set_active(bool active, uint64_t now_ns) {
  if (active == active_) {
    return;
  }
  active_ = active;
  if (active_) {
    send(true, false, now_ns);  // immediately, not at the next period
  }
}

bool EstopSender::request_reset(uint64_t now_ns) {
  if (active_) {
    return false;
  }
  return send(false, true, now_ns);
}

void EstopSender::tick(uint64_t now_ns) {
  can::Frame f;
  for (int i = 0; i < 64 && bus_.receive(f); ++i) {
    if (f.id == can::MsgInfo<can::EcuStatus>::kId) {
      can::EcuStatus st;
      if (can::e2e_accepted(rx_status_.check(f)) && can::decode(f, st)) {
        ecu_state_ = st.state;
        ecu_seen_ns_ = now_ns;
        ecu_seen_ = true;
      }
    } else if (f.id == can::MsgInfo<can::HbEcu>::kId) {
      can::HbEcu hb;
      if (can::e2e_accepted(rx_hb_.check(f)) && can::decode(f, hb)) {
        ecu_state_ = hb.state;
        ecu_seen_ns_ = now_ns;
        ecu_seen_ = true;
      }
    } else if (f.id == can::MsgInfo<can::EcuFault>::kId) {
      can::EcuFault ef;
      if (can::e2e_accepted(rx_fault_.check(f)) && can::decode(f, ef)) {
        ecu_state_ = ef.state;
        ecu_seen_ns_ = now_ns;
        ecu_seen_ = true;
      }
    }
  }
  if (active_ && now_ns - last_sent_ns_ >= cfg_.period_ns) {
    send(true, false, now_ns);
  }
}

bool EstopSender::ecu_state_known(uint64_t now_ns) const {
  return ecu_seen_ && now_ns - ecu_seen_ns_ <= cfg_.status_timeout_ns;
}

}  // namespace amr::safety
