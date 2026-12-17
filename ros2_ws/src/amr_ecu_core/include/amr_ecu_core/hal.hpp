// Hardware abstraction of the motor-driver ECU. The firmware core only talks to these
// interfaces: Linux simulation (amr_ecu_sim) and, later, ESP32 (TWAI, MCPWM, PCNT)
// implement them.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "amr_can_protocol/frame.hpp"

namespace amr::ecu {

enum Wheel : std::size_t { kLeft = 0, kRight = 1 };
constexpr std::size_t kNumWheels = 2;
using WheelArray = std::array<float, kNumWheels>;

class Clock {
public:
  virtual ~Clock() = default;
  // Monotonic microseconds (64-bit: never wraps in practice).
  virtual uint64_t now_us() = 0;
};

class MotorDriver {
public:
  virtual ~MotorDriver() = default;
  // duty in [-1, 1]. enabled == false removes torque (bridge outputs off).
  virtual void apply(const WheelArray& duty, bool enabled) = 0;
};

class EncoderReader {
public:
  virtual ~EncoderReader() = default;
  // Free-running quadrature counters. They wrap at 2^32; only differences matter.
  virtual void read(std::array<uint32_t, kNumWheels>& ticks) = 0;
};

struct Hal {
  Clock& clock;
  MotorDriver& motor;
  EncoderReader& encoder;
  can::CanBus& can;
};

}  // namespace amr::ecu
