// Typed view of the messages in dbc/amr.dbc. Packing and scaling come from the
// cantools-generated C code (generated/amr.{h,c}); this layer only adds the E2E
// protection and C++ types. Enum values are checked against the DBC value tables
// at compile time in messages.cpp.
#pragma once

#include <cstdint>

#include "amr_can_protocol/e2e.hpp"
#include "amr_can_protocol/frame.hpp"

namespace amr::can {

enum class EcuState : uint8_t { kBoot = 0, kReady = 1, kEnabled = 2, kFault = 3, kEstop = 4 };
enum class FaultCode : uint8_t {
  kNone = 0,
  kCmdTimeout = 1,
  kHbTimeout = 2,
  kEncoderPlausibility = 3,
  kE2eErrorRate = 4,
  kInternal = 5,
};
enum class ModeRequest : uint8_t { kNone = 0, kEnable = 1, kDisable = 2, kFaultReset = 3 };
enum class HostState : uint8_t { kInit = 0, kInactive = 1, kActive = 2, kError = 3 };
enum class EstopSource : uint8_t { kButton = 0, kSupervisor = 1, kRemote = 2, kTest = 3 };

const char* to_string(EcuState s);
const char* to_string(FaultCode f);

namespace status_flags {
constexpr uint8_t kCmdTimeout = 1u << 0;
constexpr uint8_t kHostHbOk = 1u << 1;
constexpr uint8_t kEstopLatched = 1u << 2;
constexpr uint8_t kLeftSaturated = 1u << 3;
constexpr uint8_t kRightSaturated = 1u << 4;
constexpr uint8_t kTorqueEnabled = 1u << 5;
constexpr uint8_t kStopping = 1u << 6;
}  // namespace status_flags

struct EstopCmd {
  bool active{false};
  bool reset_request{false};
  EstopSource source{EstopSource::kButton};
};
struct EcuFault {
  EcuState state{EcuState::kBoot};
  FaultCode code{FaultCode::kNone};
  uint8_t detail{0};
};
struct ModeReq {
  ModeRequest request{ModeRequest::kNone};
};
struct WheelCmd {
  float left_rad_s{0.0f};
  float right_rad_s{0.0f};
  uint8_t flags{0};
};
struct WheelFb {
  uint8_t cmd_counter_echo{0};
  uint16_t left_ticks{0};
  uint16_t right_ticks{0};
  uint16_t sample_time_100us{0};
};
struct EcuStatus {
  EcuState state{EcuState::kBoot};
  FaultCode fault{FaultCode::kNone};
  uint8_t flags{0};
  float left_duty{0.0f};
  float right_duty{0.0f};
  uint8_t rx_crc_errors{0};
  uint8_t rx_seq_errors{0};
};
struct HbHost {
  HostState state{HostState::kInit};
};
struct HbEcu {
  EcuState state{EcuState::kBoot};
};

// CAN identifier and DLC of each message, from the generated header.
template <typename Msg>
struct MsgInfo;
#define AMR_CAN_DECLARE_INFO(Type)      \
  template <>                           \
  struct MsgInfo<Type> {                \
    static const uint32_t kId;          \
    static const uint8_t kDlc;          \
    static const uint32_t kCycleTimeMs; \
  }
AMR_CAN_DECLARE_INFO(EstopCmd);
AMR_CAN_DECLARE_INFO(EcuFault);
AMR_CAN_DECLARE_INFO(ModeReq);
AMR_CAN_DECLARE_INFO(WheelCmd);
AMR_CAN_DECLARE_INFO(WheelFb);
AMR_CAN_DECLARE_INFO(EcuStatus);
AMR_CAN_DECLARE_INFO(HbHost);
AMR_CAN_DECLARE_INFO(HbEcu);
#undef AMR_CAN_DECLARE_INFO

// Encode: sets id/dlc/data and applies E2E protection with `counter`.
Frame encode(const EstopCmd& m, uint8_t counter);
Frame encode(const EcuFault& m, uint8_t counter);
Frame encode(const ModeReq& m, uint8_t counter);
Frame encode(const WheelCmd& m, uint8_t counter);
Frame encode(const WheelFb& m, uint8_t counter);
Frame encode(const EcuStatus& m, uint8_t counter);
Frame encode(const HbHost& m, uint8_t counter);
Frame encode(const HbEcu& m, uint8_t counter);

// Decode the signals only (no E2E check: run an E2EReceiver first).
// Returns false if the identifier or DLC does not match the message.
bool decode(const Frame& f, EstopCmd& m);
bool decode(const Frame& f, EcuFault& m);
bool decode(const Frame& f, ModeReq& m);
bool decode(const Frame& f, WheelCmd& m);
bool decode(const Frame& f, WheelFb& m);
bool decode(const Frame& f, EcuStatus& m);
bool decode(const Frame& f, HbHost& m);
bool decode(const Frame& f, HbEcu& m);

// Convenience: an E2E receiver configured for message type Msg.
template <typename Msg>
E2EReceiver make_receiver(uint8_t max_delta = 7) {
  return E2EReceiver(MsgInfo<Msg>::kId, MsgInfo<Msg>::kDlc, max_delta);
}

}  // namespace amr::can
