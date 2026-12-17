#include "amr_can_protocol/messages.hpp"

#include "amr.h"

namespace amr::can {

// The C++ enums must match the DBC value tables.
static_assert(static_cast<unsigned>(EcuState::kBoot) == AMR_ECU_STATUS_ECU_STATE_BOOT_CHOICE);
static_assert(static_cast<unsigned>(EcuState::kReady) == AMR_ECU_STATUS_ECU_STATE_READY_CHOICE);
static_assert(static_cast<unsigned>(EcuState::kEnabled) == AMR_ECU_STATUS_ECU_STATE_ENABLED_CHOICE);
static_assert(static_cast<unsigned>(EcuState::kFault) == AMR_ECU_STATUS_ECU_STATE_FAULT_CHOICE);
static_assert(static_cast<unsigned>(EcuState::kEstop) == AMR_ECU_STATUS_ECU_STATE_ESTOP_CHOICE);
static_assert(static_cast<unsigned>(FaultCode::kNone) == AMR_ECU_STATUS_FAULT_CODE_NONE_CHOICE);
static_assert(static_cast<unsigned>(FaultCode::kCmdTimeout) ==
              AMR_ECU_STATUS_FAULT_CODE_CMD_TIMEOUT_CHOICE);
static_assert(static_cast<unsigned>(FaultCode::kHbTimeout) ==
              AMR_ECU_STATUS_FAULT_CODE_HB_TIMEOUT_CHOICE);
static_assert(static_cast<unsigned>(FaultCode::kEncoderPlausibility) ==
              AMR_ECU_STATUS_FAULT_CODE_ENCODER_PLAUSIBILITY_CHOICE);
static_assert(static_cast<unsigned>(FaultCode::kE2eErrorRate) ==
              AMR_ECU_STATUS_FAULT_CODE_E2_E_ERROR_RATE_CHOICE);
static_assert(static_cast<unsigned>(FaultCode::kInternal) ==
              AMR_ECU_STATUS_FAULT_CODE_INTERNAL_CHOICE);
static_assert(static_cast<unsigned>(ModeRequest::kEnable) == AMR_MODE_REQ_REQUEST_ENABLE_CHOICE);
static_assert(static_cast<unsigned>(ModeRequest::kDisable) == AMR_MODE_REQ_REQUEST_DISABLE_CHOICE);
static_assert(static_cast<unsigned>(ModeRequest::kFaultReset) ==
              AMR_MODE_REQ_REQUEST_FAULT_RESET_CHOICE);
static_assert(static_cast<unsigned>(HostState::kActive) == AMR_HB_HOST_HOST_STATE_ACTIVE_CHOICE);
static_assert(static_cast<unsigned>(EstopSource::kSupervisor) ==
              AMR_ESTOP_CMD_SOURCE_SUPERVISOR_CHOICE);

#define AMR_CAN_DEFINE_INFO(Type, PREFIX, CYCLE)         \
  const uint32_t MsgInfo<Type>::kId = PREFIX##_FRAME_ID; \
  const uint8_t MsgInfo<Type>::kDlc = PREFIX##_LENGTH;   \
  const uint32_t MsgInfo<Type>::kCycleTimeMs = CYCLE;
AMR_CAN_DEFINE_INFO(EstopCmd, AMR_ESTOP_CMD, AMR_ESTOP_CMD_CYCLE_TIME_MS)
AMR_CAN_DEFINE_INFO(EcuFault, AMR_ECU_FAULT, 0u)
AMR_CAN_DEFINE_INFO(ModeReq, AMR_MODE_REQ, 0u)
AMR_CAN_DEFINE_INFO(WheelCmd, AMR_WHEEL_CMD, AMR_WHEEL_CMD_CYCLE_TIME_MS)
AMR_CAN_DEFINE_INFO(WheelFb, AMR_WHEEL_FB, AMR_WHEEL_FB_CYCLE_TIME_MS)
AMR_CAN_DEFINE_INFO(EcuStatus, AMR_ECU_STATUS, AMR_ECU_STATUS_CYCLE_TIME_MS)
AMR_CAN_DEFINE_INFO(HbHost, AMR_HB_HOST, AMR_HB_HOST_CYCLE_TIME_MS)
AMR_CAN_DEFINE_INFO(HbEcu, AMR_HB_ECU, AMR_HB_ECU_CYCLE_TIME_MS)
#undef AMR_CAN_DEFINE_INFO

namespace {

template <typename Msg>
Frame start_frame() {
  Frame f;
  f.id = MsgInfo<Msg>::kId;
  f.dlc = MsgInfo<Msg>::kDlc;
  return f;
}

template <typename Msg>
bool matches(const Frame& f) {
  return f.id == MsgInfo<Msg>::kId && f.dlc == MsgInfo<Msg>::kDlc;
}

uint8_t u8(bool b) {
  return b ? 1u : 0u;
}

}  // namespace

Frame encode(const EstopCmd& m, uint8_t counter) {
  Frame f = start_frame<EstopCmd>();
  amr_estop_cmd_t s{};
  s.counter = counter;
  s.estop_active = u8(m.active);
  s.reset_request = u8(m.reset_request);
  s.source = static_cast<uint8_t>(m.source);
  amr_estop_cmd_pack(f.data.data(), &s, f.data.size());
  e2e_protect(f, counter);
  return f;
}

Frame encode(const EcuFault& m, uint8_t counter) {
  Frame f = start_frame<EcuFault>();
  amr_ecu_fault_t s{};
  s.counter = counter;
  s.ecu_state = static_cast<uint8_t>(m.state);
  s.fault_code = static_cast<uint8_t>(m.code);
  s.fault_detail = m.detail;
  amr_ecu_fault_pack(f.data.data(), &s, f.data.size());
  e2e_protect(f, counter);
  return f;
}

Frame encode(const ModeReq& m, uint8_t counter) {
  Frame f = start_frame<ModeReq>();
  amr_mode_req_t s{};
  s.counter = counter;
  s.request = static_cast<uint8_t>(m.request);
  amr_mode_req_pack(f.data.data(), &s, f.data.size());
  e2e_protect(f, counter);
  return f;
}

Frame encode(const WheelCmd& m, uint8_t counter) {
  Frame f = start_frame<WheelCmd>();
  amr_wheel_cmd_t s{};
  s.counter = counter;
  s.flags = m.flags;
  s.left_vel_cmd = amr_wheel_cmd_left_vel_cmd_encode(m.left_rad_s);
  s.right_vel_cmd = amr_wheel_cmd_right_vel_cmd_encode(m.right_rad_s);
  amr_wheel_cmd_pack(f.data.data(), &s, f.data.size());
  e2e_protect(f, counter);
  return f;
}

Frame encode(const WheelFb& m, uint8_t counter) {
  Frame f = start_frame<WheelFb>();
  amr_wheel_fb_t s{};
  s.counter = counter;
  s.cmd_counter_echo = static_cast<uint8_t>(m.cmd_counter_echo & 0x0Fu);
  s.left_ticks = m.left_ticks;
  s.right_ticks = m.right_ticks;
  s.sample_time = m.sample_time_100us;
  amr_wheel_fb_pack(f.data.data(), &s, f.data.size());
  e2e_protect(f, counter);
  return f;
}

Frame encode(const EcuStatus& m, uint8_t counter) {
  Frame f = start_frame<EcuStatus>();
  amr_ecu_status_t s{};
  s.counter = counter;
  s.ecu_state = static_cast<uint8_t>(m.state);
  s.fault_code = static_cast<uint8_t>(m.fault);
  s.status_flags = m.flags;
  s.left_duty = amr_ecu_status_left_duty_encode(m.left_duty);
  s.right_duty = amr_ecu_status_right_duty_encode(m.right_duty);
  s.rx_crc_errors = m.rx_crc_errors;
  s.rx_seq_errors = m.rx_seq_errors;
  amr_ecu_status_pack(f.data.data(), &s, f.data.size());
  e2e_protect(f, counter);
  return f;
}

Frame encode(const HbHost& m, uint8_t counter) {
  Frame f = start_frame<HbHost>();
  amr_hb_host_t s{};
  s.counter = counter;
  s.host_state = static_cast<uint8_t>(m.state);
  amr_hb_host_pack(f.data.data(), &s, f.data.size());
  e2e_protect(f, counter);
  return f;
}

Frame encode(const HbEcu& m, uint8_t counter) {
  Frame f = start_frame<HbEcu>();
  amr_hb_ecu_t s{};
  s.counter = counter;
  s.ecu_state = static_cast<uint8_t>(m.state);
  amr_hb_ecu_pack(f.data.data(), &s, f.data.size());
  e2e_protect(f, counter);
  return f;
}

bool decode(const Frame& f, EstopCmd& m) {
  amr_estop_cmd_t s{};
  if (!matches<EstopCmd>(f) || amr_estop_cmd_unpack(&s, f.data.data(), f.dlc) != 0) {
    return false;
  }
  m.active = s.estop_active != 0;
  m.reset_request = s.reset_request != 0;
  m.source = static_cast<EstopSource>(s.source);
  return true;
}

bool decode(const Frame& f, EcuFault& m) {
  amr_ecu_fault_t s{};
  if (!matches<EcuFault>(f) || amr_ecu_fault_unpack(&s, f.data.data(), f.dlc) != 0) {
    return false;
  }
  m.state = static_cast<EcuState>(s.ecu_state);
  m.code = static_cast<FaultCode>(s.fault_code);
  m.detail = s.fault_detail;
  return true;
}

bool decode(const Frame& f, ModeReq& m) {
  amr_mode_req_t s{};
  if (!matches<ModeReq>(f) || amr_mode_req_unpack(&s, f.data.data(), f.dlc) != 0) {
    return false;
  }
  m.request = static_cast<ModeRequest>(s.request);
  return true;
}

bool decode(const Frame& f, WheelCmd& m) {
  amr_wheel_cmd_t s{};
  if (!matches<WheelCmd>(f) || amr_wheel_cmd_unpack(&s, f.data.data(), f.dlc) != 0) {
    return false;
  }
  m.flags = s.flags;
  m.left_rad_s = amr_wheel_cmd_left_vel_cmd_decode(s.left_vel_cmd);
  m.right_rad_s = amr_wheel_cmd_right_vel_cmd_decode(s.right_vel_cmd);
  return true;
}

bool decode(const Frame& f, WheelFb& m) {
  amr_wheel_fb_t s{};
  if (!matches<WheelFb>(f) || amr_wheel_fb_unpack(&s, f.data.data(), f.dlc) != 0) {
    return false;
  }
  m.cmd_counter_echo = s.cmd_counter_echo;
  m.left_ticks = s.left_ticks;
  m.right_ticks = s.right_ticks;
  m.sample_time_100us = s.sample_time;
  return true;
}

bool decode(const Frame& f, EcuStatus& m) {
  amr_ecu_status_t s{};
  if (!matches<EcuStatus>(f) || amr_ecu_status_unpack(&s, f.data.data(), f.dlc) != 0) {
    return false;
  }
  m.state = static_cast<EcuState>(s.ecu_state);
  m.fault = static_cast<FaultCode>(s.fault_code);
  m.flags = s.status_flags;
  m.left_duty = amr_ecu_status_left_duty_decode(s.left_duty);
  m.right_duty = amr_ecu_status_right_duty_decode(s.right_duty);
  m.rx_crc_errors = s.rx_crc_errors;
  m.rx_seq_errors = s.rx_seq_errors;
  return true;
}

bool decode(const Frame& f, HbHost& m) {
  amr_hb_host_t s{};
  if (!matches<HbHost>(f) || amr_hb_host_unpack(&s, f.data.data(), f.dlc) != 0) {
    return false;
  }
  m.state = static_cast<HostState>(s.host_state);
  return true;
}

bool decode(const Frame& f, HbEcu& m) {
  amr_hb_ecu_t s{};
  if (!matches<HbEcu>(f) || amr_hb_ecu_unpack(&s, f.data.data(), f.dlc) != 0) {
    return false;
  }
  m.state = static_cast<EcuState>(s.ecu_state);
  return true;
}

const char* to_string(EcuState s) {
  switch (s) {
    case EcuState::kBoot:
      return "BOOT";
    case EcuState::kReady:
      return "READY";
    case EcuState::kEnabled:
      return "ENABLED";
    case EcuState::kFault:
      return "FAULT";
    case EcuState::kEstop:
      return "ESTOP";
  }
  return "?";
}

const char* to_string(FaultCode f) {
  switch (f) {
    case FaultCode::kNone:
      return "NONE";
    case FaultCode::kCmdTimeout:
      return "CMD_TIMEOUT";
    case FaultCode::kHbTimeout:
      return "HB_TIMEOUT";
    case FaultCode::kEncoderPlausibility:
      return "ENCODER_PLAUSIBILITY";
    case FaultCode::kE2eErrorRate:
      return "E2E_ERROR_RATE";
    case FaultCode::kInternal:
      return "INTERNAL";
  }
  return "?";
}

}  // namespace amr::can
