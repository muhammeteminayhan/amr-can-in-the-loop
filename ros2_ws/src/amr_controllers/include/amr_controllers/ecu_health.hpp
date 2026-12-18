// Maps the ECU gpio values exported by amr_can_hw/CanSystem to a diagnostic level.
// Pure function, no ROS: unit-tested on its own.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace amr::controllers {

// gpio "ecu" state interfaces, in the order amr_can_hw exports them.
enum EcuValue : std::size_t {
  kState = 0,
  kFaultCode,
  kStatusFlags,
  kRxCrcErrors,
  kRxSeqErrors,
  kLinkOk,
  kHostRxE2eErrors,
  kHostTxFailures,
  kFeedbackAgeMs,
  kEcuValueCount
};
inline constexpr std::array<const char*, kEcuValueCount> kEcuValueNames{
    "state",   "fault_code",         "status_flags",     "rx_crc_errors",  "rx_seq_errors",
    "link_ok", "host_rx_e2e_errors", "host_tx_failures", "feedback_age_ms"};

using EcuValues = std::array<double, kEcuValueCount>;

// diagnostic_msgs/DiagnosticStatus levels.
enum class Level : uint8_t { kOk = 0, kWarn = 1, kError = 2, kStale = 3 };

enum class Finding : uint8_t {
  kEnabled,
  kReady,
  kBooting,
  kNoLink,
  kFault,
  kEstop,
  kE2eErrors,
  kTxFailures,
  kUnknownState,
};

struct Health {
  Level level{Level::kOk};
  Finding finding{Finding::kEnabled};
};

const char* to_string(Finding f);

// `previous` holds the values of the last report: growing error counters are a warning.
Health evaluate(const EcuValues& now, const EcuValues& previous);

}  // namespace amr::controllers
