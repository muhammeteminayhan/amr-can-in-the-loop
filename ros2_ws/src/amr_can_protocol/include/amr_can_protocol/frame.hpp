// Classic CAN frame and the transport interface shared by the ECU core, the
// ros2_control hardware interface, the fault injector and the e-stop sender.
// No OS dependency: SocketCAN, in-memory and (later) ESP32 TWAI implement it.
#pragma once

#include <array>
#include <cstdint>

namespace amr::can {

struct Frame {
  uint32_t id{0};  // 11-bit standard identifier
  uint8_t dlc{0};  // 0..8
  std::array<uint8_t, 8> data{};
  uint64_t timestamp_ns{0};  // receive time if the transport provides one, else 0
};

class CanBus {
public:
  virtual ~CanBus() = default;
  // Non-blocking. Returns false if the frame could not be queued (would block,
  // buffer full, bus error). Never waits.
  virtual bool send(const Frame& frame) = 0;
  // Non-blocking. Returns false when no frame is pending.
  virtual bool receive(Frame& frame) = 0;
};

}  // namespace amr::can
