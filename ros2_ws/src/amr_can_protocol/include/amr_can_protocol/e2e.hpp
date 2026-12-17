// End-to-end protection in the style of AUTOSAR E2E profile 1:
//   byte 0        CRC-8 (SAE J1850: poly 0x1D, init 0xFF, xor-out 0xFF)
//   byte 1 [3:0]  4-bit rolling counter
// The CRC covers a 2-byte Data ID (here: the CAN identifier, little endian) that is
// not transmitted, followed by bytes 1..DLC-1. Including the Data ID means a payload
// that arrives under the wrong identifier (masquerade, ID bit flip) fails the CRC.
#pragma once

#include <cstddef>
#include <cstdint>

#include "amr_can_protocol/frame.hpp"

namespace amr::can {

uint8_t crc8_sae_j1850(const uint8_t* data, std::size_t len);

// CRC of a frame under the E2E scheme above (byte 0 is excluded).
uint8_t e2e_crc(uint32_t data_id, const uint8_t* payload, uint8_t dlc);

// Writes the counter into byte 1 [3:0] and the CRC into byte 0.
// `frame.id` and `frame.dlc` (>= 2) must be set and the other bytes filled.
void e2e_protect(Frame& frame, uint8_t counter);

inline uint8_t e2e_counter(const Frame& frame) {
  return frame.data[1] & 0x0Fu;
}

enum class E2EStatus : uint8_t {
  kOk,             // counter advanced by exactly 1
  kOkSomeLost,     // counter advanced by 2..max_delta: frames lost, data still newest
  kInitial,        // first frame after reset: accepted, establishes the reference
  kRepeated,       // same counter again: duplicate or stuck sender -> reject
  kWrongSequence,  // counter went backwards / jumped too far: reordered or stale -> reject
  kWrongCrc,       // corrupted or wrong Data ID -> reject
  kWrongLength,    // DLC does not match the message definition -> reject
};

inline bool e2e_accepted(E2EStatus s) {
  return s == E2EStatus::kOk || s == E2EStatus::kOkSomeLost || s == E2EStatus::kInitial;
}

const char* to_string(E2EStatus s);

// Receiver-side check for one message stream. With a 4-bit counter a delta of
// 1..max_delta is "newer" and max_delta+1..15 is "older"; max_delta = 7 splits the
// window in half. After a rejected sequence the receiver re-synchronises on the
// rejected counter, so the next consecutive frame is accepted again.
class E2EReceiver {
public:
  E2EReceiver(uint32_t data_id, uint8_t dlc, uint8_t max_delta = 7)
      : data_id_(data_id), dlc_(dlc), max_delta_(max_delta) {}

  E2EStatus check(const Frame& frame);
  void reset() { has_reference_ = false; }

private:
  uint32_t data_id_;
  uint8_t dlc_;
  uint8_t max_delta_;
  uint8_t last_counter_{0};
  bool has_reference_{false};
};

// Sender-side counter: next() returns 0,1,..,15,0,..
class E2ECounter {
public:
  uint8_t next() {
    const uint8_t c = value_;
    value_ = static_cast<uint8_t>((value_ + 1u) & 0x0Fu);
    return c;
  }

private:
  uint8_t value_{0};
};

// Signed difference of two free-running 16-bit counters (encoder ticks, sample
// time). Correct as long as the true difference is within [-32768, 32767].
inline int32_t wrap_delta_u16(uint16_t now, uint16_t before) {
  return static_cast<int16_t>(static_cast<uint16_t>(now - before));
}

}  // namespace amr::can
