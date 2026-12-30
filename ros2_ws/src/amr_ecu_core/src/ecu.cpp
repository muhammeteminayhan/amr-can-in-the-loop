#include "amr_ecu_core/ecu.hpp"

#include <algorithm>
#include <cmath>

namespace amr::ecu {

namespace {

using can::EcuState;
using can::FaultCode;

float clampf(float v, float lim) {
  return std::clamp(v, -lim, lim);
}

float slew(float current, float target, float max_step) {
  return current + std::clamp(target - current, -max_step, max_step);
}

uint8_t ms_since(uint64_t now, uint64_t then) {
  const uint64_t ms = (now - then) / 1000u;
  return static_cast<uint8_t>(ms > 255u ? 255u : ms);
}

uint8_t sat8(uint32_t v) {
  return static_cast<uint8_t>(v > 255u ? 255u : v);
}

}  // namespace

Ecu::Ecu(const Config& config, const Hal& hal)
    : cfg_(config),
      hal_(hal),
      rx_estop_(can::make_receiver<can::EstopCmd>(config.max_counter_delta)),
      rx_mode_(can::make_receiver<can::ModeReq>(config.max_counter_delta)),
      rx_cmd_(can::make_receiver<can::WheelCmd>(config.max_counter_delta)),
      rx_hb_(can::make_receiver<can::HbHost>(config.max_counter_delta)),
      est_{VelocityEstimator(config.encoder_cpr, config.vel_window_samples),
           VelocityEstimator(config.encoder_cpr, config.vel_window_samples)},
      pi_{PiController(config.pi), PiController(config.pi)} {}

void Ecu::step() {
  const uint64_t now = hal_.clock.now_us();
  float dt = static_cast<float>(cfg_.loop_period_us) * 1e-6f;
  if (first_step_) {
    first_step_ = false;
    boot_us_ = now;
  } else {
    // A late or early wake-up changes dt; clamp so one bad sample cannot upset the PI.
    dt = std::clamp(static_cast<float>(now - last_step_us_) * 1e-6f, 0.1f * dt, 20.0f * dt);
  }
  last_step_us_ = now;

  hal_.encoder.read(ticks_);
  for (std::size_t w = 0; w < kNumWheels; ++w) {
    vel_[w] = est_[w].update(now, ticks_[w]);
  }

  new_cmd_ = false;
  process_rx(now);
  update_state(now);
  control(now, dt);
  transmit(now);
}

void Ecu::process_rx(uint64_t now) {
  can::Frame f;
  uint32_t n = 0;
  for (; n < cfg_.max_rx_per_step; ++n) {
    if (!hal_.can.receive(f)) {
      return;
    }
    handle(f, now);
  }
  ++stats_.rx_budget_exhausted;
}

bool Ecu::e2e(can::E2EReceiver& rx, const can::Frame& f) {
  const can::E2EStatus s = rx.check(f);
  if (can::e2e_accepted(s)) {
    if (e2e_level_ > 0) {
      --e2e_level_;
    }
    return true;
  }
  switch (s) {
    case can::E2EStatus::kRepeated:
      // Duplicates are harmless; a stuck counter is caught by the command timeout.
      ++stats_.rx_repeated;
      return false;
    case can::E2EStatus::kWrongCrc:
      ++stats_.rx_crc_errors;
      break;
    case can::E2EStatus::kWrongLength:
      ++stats_.rx_length_errors;
      break;
    default:
      ++stats_.rx_seq_errors;
      break;
  }
  const uint32_t level = static_cast<uint32_t>(e2e_level_) + cfg_.e2e_error_increment;
  e2e_level_ = static_cast<uint16_t>(std::min<uint32_t>(level, cfg_.e2e_error_threshold));
  return false;
}

// A host that sent nothing valid for longer than the heartbeat timeout has lost the
// link: it restarted, or its drive went to error and was configured again with a new
// socket. Its counters then start anywhere (the recorded session showed 0 after a
// re-configure), which the receivers would count as sequence errors, rejecting the
// first ENABLE. So its next frames start new references instead. Safe: after that
// silence the ECU is not ENABLED (command timeout), and ENABLE needs a heartbeat
// accepted within hb_timeout, so one stale or replayed frame accepted this way cannot
// move the wheels. ESTOP_CMD comes from another node and keeps its own reference.
void Ecu::restart_host_session_if_silent(uint64_t now) {
  if (host_seen_ && now - last_host_rx_us_ > cfg_.hb_timeout_us) {
    rx_hb_.reset();
    rx_cmd_.reset();
    rx_mode_.reset();
    host_seen_ = false;
    ++stats_.host_session_restarts;
  }
}

void Ecu::handle(const can::Frame& f, uint64_t now) {
  ++stats_.rx_frames;
  const bool from_host = f.id == can::MsgInfo<can::WheelCmd>::kId ||
                         f.id == can::MsgInfo<can::HbHost>::kId ||
                         f.id == can::MsgInfo<can::ModeReq>::kId;
  if (from_host) {
    restart_host_session_if_silent(now);
  }
  if (f.id == can::MsgInfo<can::WheelCmd>::kId) {
    can::WheelCmd m;
    if (e2e(rx_cmd_, f) && can::decode(f, m)) {
      cmd_[kLeft] = clampf(m.left_rad_s, cfg_.max_wheel_speed);
      cmd_[kRight] = clampf(m.right_rad_s, cfg_.max_wheel_speed);
      if (!std::isfinite(cmd_[kLeft]) || !std::isfinite(cmd_[kRight])) {
        cmd_ = {};
      }
      last_cmd_us_ = now;
      last_cmd_counter_ = can::e2e_counter(f);
      new_cmd_ = true;
      ++stats_.cmd_accepted;
      last_host_rx_us_ = now;
      host_seen_ = true;
    }
  } else if (f.id == can::MsgInfo<can::HbHost>::kId) {
    can::HbHost m;
    if (e2e(rx_hb_, f) && can::decode(f, m)) {
      last_hb_us_ = now;
      hb_seen_ = true;
      last_host_rx_us_ = now;
      host_seen_ = true;
    }
  } else if (f.id == can::MsgInfo<can::EstopCmd>::kId) {
    // Fail-safe acceptance: an e-stop request with a valid CRC is honoured even when its
    // counter is out of sequence or repeated (sender restarted, frames lost): a false
    // stop is safe, a missed one is not. A release needs the full E2E check.
    can::EstopCmd m;
    const bool in_sequence = e2e(rx_estop_, f);
    const bool crc_ok = f.dlc == can::MsgInfo<can::EstopCmd>::kDlc &&
                        can::e2e_crc(f.id, f.data.data(), f.dlc) == f.data[0];
    if (crc_ok && can::decode(f, m)) {
      if (m.active) {
        estop_request_ = true;
        estop_source_ = static_cast<uint8_t>(m.source);
        if (!in_sequence) {
          ++stats_.estop_out_of_sequence;
        }
      } else if (m.reset_request && in_sequence) {
        estop_release_request_ = true;
      }
    }
  } else if (f.id == can::MsgInfo<can::ModeReq>::kId) {
    can::ModeReq m;
    if (e2e(rx_mode_, f) && can::decode(f, m)) {
      pending_mode_ = m.request;
      last_host_rx_us_ = now;
      host_seen_ = true;
    }
  } else {
    ++stats_.rx_unknown;
  }
}

void Ecu::update_state(uint64_t now) {
  hb_ok_ = hb_seen_ && (now - last_hb_us_) <= cfg_.hb_timeout_us;

  // E-stop has precedence over everything and re-latches even while in ESTOP.
  if (estop_request_) {
    estop_request_ = false;
    estop_release_request_ = false;
    if (state_ != EcuState::kEstop) {
      enter(EcuState::kEstop, FaultCode::kNone, estop_source_, now);
    }
  }

  const can::ModeRequest mode = pending_mode_;
  pending_mode_ = can::ModeRequest::kNone;
  const bool release = estop_release_request_;
  estop_release_request_ = false;

  switch (state_) {
    case EcuState::kBoot:
      if (now - boot_us_ >= cfg_.boot_time_us) {
        enter(EcuState::kReady, FaultCode::kNone, 0, now);
      }
      break;

    case EcuState::kReady:
      if (mode == can::ModeRequest::kEnable && hb_ok_ && !stopping_) {
        enter(EcuState::kEnabled, FaultCode::kNone, 0, now);
      }
      break;

    case EcuState::kEnabled: {
      if (mode == can::ModeRequest::kDisable) {
        enter(EcuState::kReady, FaultCode::kNone, 0, now);
        break;
      }
      if (now - last_cmd_us_ > cfg_.cmd_timeout_us) {
        enter(EcuState::kFault, FaultCode::kCmdTimeout, ms_since(now, last_cmd_us_), now);
        break;
      }
      if (!hb_ok_) {
        enter(EcuState::kFault, FaultCode::kHbTimeout, ms_since(now, last_hb_us_), now);
        break;
      }
      if (e2e_level_ >= cfg_.e2e_error_threshold) {
        enter(EcuState::kFault, FaultCode::kE2eErrorRate, sat8(e2e_level_), now);
        break;
      }
      for (std::size_t w = 0; w < kNumWheels; ++w) {
        const bool suspicious =
            std::fabs(duty_[w]) > cfg_.plaus_duty && std::fabs(vel_[w]) < cfg_.plaus_speed;
        if (!suspicious) {
          plaus_active_[w] = false;
        } else if (!plaus_active_[w]) {
          plaus_active_[w] = true;
          plaus_start_us_[w] = now;
        } else if (now - plaus_start_us_[w] > cfg_.plaus_time_us) {
          enter(EcuState::kFault, FaultCode::kEncoderPlausibility, static_cast<uint8_t>(w), now);
          break;
        }
      }
      break;
    }

    case EcuState::kFault:
      if (mode == can::ModeRequest::kFaultReset && hb_ok_ && !stopping_) {
        enter(EcuState::kReady, FaultCode::kNone, 0, now);
      }
      break;

    case EcuState::kEstop:
      if (release && !stopping_) {
        enter(EcuState::kReady, FaultCode::kNone, 0, now);
      }
      break;
  }
}

void Ecu::enter(EcuState next, FaultCode fault, uint8_t detail, uint64_t now) {
  const EcuState prev = state_;
  state_ = next;
  fault_ = next == EcuState::kFault ? fault : FaultCode::kNone;
  ++stats_.transitions;

  switch (next) {
    case EcuState::kEnabled:
      for (std::size_t w = 0; w < kNumWheels; ++w) {
        pi_[w].reset();
        setpoint_[w] = vel_[w];
        plaus_active_[w] = false;
      }
      cmd_ = {};
      last_cmd_us_ = now;  // the first command must arrive within cmd_timeout
      torque_on_ = true;
      stopping_ = false;
      break;
    case EcuState::kReady:
      if (prev == EcuState::kEnabled) {
        begin_stop(now);
      }
      if (prev == EcuState::kFault || prev == EcuState::kEstop) {
        e2e_level_ = 0;
      }
      break;
    case EcuState::kFault:
      begin_stop(now);
      fault_event_pending_ = true;
      fault_event_detail_ = detail;
      break;
    case EcuState::kEstop:
      if (cfg_.estop_stop == EstopStop::kCategory0) {
        torque_off();
      } else {
        begin_stop(now);
      }
      fault_event_pending_ = true;
      fault_event_detail_ = detail;
      break;
    case EcuState::kBoot:
      break;
  }
}

void Ecu::begin_stop(uint64_t now) {
  if (!torque_on_ || stopping_) {
    return;
  }
  stopping_ = true;
  stop_start_us_ = now;
  stop_hold_active_ = false;
  // Ramp down from where the wheel actually is (bumpless).
  for (std::size_t w = 0; w < kNumWheels; ++w) {
    setpoint_[w] = vel_[w];
  }
}

void Ecu::torque_off() {
  torque_on_ = false;
  stopping_ = false;
  stop_hold_active_ = false;
  for (std::size_t w = 0; w < kNumWheels; ++w) {
    pi_[w].reset();
    setpoint_[w] = 0.0f;
    duty_[w] = 0.0f;
  }
}

void Ecu::control(uint64_t now, float dt) {
  if (torque_on_ && state_ == EcuState::kEnabled && !stopping_) {
    const float step = cfg_.accel_limit * dt;
    for (std::size_t w = 0; w < kNumWheels; ++w) {
      setpoint_[w] = slew(setpoint_[w], cmd_[w], step);
      duty_[w] = pi_[w].update(setpoint_[w], vel_[w], dt);
    }
  } else if (stopping_) {
    const float step = cfg_.stop_decel * dt;
    bool still = true;
    for (std::size_t w = 0; w < kNumWheels; ++w) {
      setpoint_[w] = slew(setpoint_[w], 0.0f, step);
      duty_[w] = pi_[w].update(setpoint_[w], vel_[w], dt);
      still = still && setpoint_[w] == 0.0f && std::fabs(vel_[w]) < cfg_.stop_speed_threshold;
    }
    if (!still) {
      stop_hold_active_ = false;
    } else if (!stop_hold_active_) {
      stop_hold_active_ = true;
      stop_hold_start_us_ = now;
    }
    const bool held = stop_hold_active_ && now - stop_hold_start_us_ >= cfg_.stop_hold_us;
    if (held || now - stop_start_us_ >= cfg_.stop_max_time_us) {
      torque_off();
    }
  } else {
    torque_off();
  }
  hal_.motor.apply(duty_, torque_on_);
}

uint8_t Ecu::status_flags() const {
  namespace sf = can::status_flags;
  uint8_t flags = 0;
  if (fault_ == FaultCode::kCmdTimeout) {
    flags |= sf::kCmdTimeout;
  }
  if (hb_ok_) {
    flags |= sf::kHostHbOk;
  }
  if (state_ == EcuState::kEstop) {
    flags |= sf::kEstopLatched;
  }
  if (pi_[kLeft].saturated()) {
    flags |= sf::kLeftSaturated;
  }
  if (pi_[kRight].saturated()) {
    flags |= sf::kRightSaturated;
  }
  if (torque_on_) {
    flags |= sf::kTorqueEnabled;
  }
  if (stopping_) {
    flags |= sf::kStopping;
  }
  return flags;
}

void Ecu::transmit(uint64_t now) {
  auto send = [this](const can::Frame& f) {
    if (!hal_.can.send(f)) {
      ++stats_.tx_failures;
    }
  };

  // Feedback first: it is the latency-critical frame.
  if ((cfg_.fb_on_command && new_cmd_) || !tx_fb_started_ ||
      now - last_fb_us_ >= cfg_.fb_period_us) {
    tx_fb_started_ = true;
    last_fb_us_ = now;
    can::WheelFb fb;
    fb.cmd_counter_echo = last_cmd_counter_;
    fb.left_ticks = static_cast<uint16_t>(ticks_[kLeft] & 0xFFFFu);
    fb.right_ticks = static_cast<uint16_t>(ticks_[kRight] & 0xFFFFu);
    fb.sample_time_100us = static_cast<uint16_t>((now / 100u) & 0xFFFFu);
    send(can::encode(fb, tx_fb_.next()));
  }

  if (fault_event_pending_) {
    fault_event_pending_ = false;
    send(can::encode(can::EcuFault{state_, fault_, fault_event_detail_}, tx_fault_.next()));
  }

  if (!tx_status_started_ || now - last_status_us_ >= cfg_.status_period_us) {
    tx_status_started_ = true;
    last_status_us_ = now;
    can::EcuStatus st;
    st.state = state_;
    st.fault = fault_;
    st.flags = status_flags();
    st.left_duty = duty_[kLeft];
    st.right_duty = duty_[kRight];
    st.rx_crc_errors = sat8(stats_.rx_crc_errors);
    st.rx_seq_errors = sat8(stats_.rx_seq_errors);
    send(can::encode(st, tx_status_.next()));
  }

  if (!tx_hb_started_ || now - last_hb_tx_us_ >= cfg_.hb_period_us) {
    tx_hb_started_ = true;
    last_hb_tx_us_ = now;
    send(can::encode(can::HbEcu{state_}, tx_hb_.next()));
  }
}

}  // namespace amr::ecu
