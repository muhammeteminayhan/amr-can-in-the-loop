// The real firmware core and motor model on a simulated clock, on an in-memory bus:
// host-side code can be tested against it deterministically, without vcan or ROS.
#pragma once

#include <cstdint>

#include "amr_can_io/memory_bus.hpp"
#include "amr_ecu_core/ecu.hpp"
#include "amr_ecu_sim/linux_hal.hpp"

namespace amr::can_hw::test {

class SimClock final : public ecu::Clock {
public:
  uint64_t now_us() override { return ns / 1000u; }
  uint64_t ns{10'000'000'000ull};
};

struct SimEcu {
  explicit SimEcu(can::MemoryBus& bus, const ecu::Config& cfg = ecu::Config{})
      : drive(default_motors()),
        ep(bus.add_endpoint()),
        ecu(cfg, ecu::Hal{clock, drive, drive, ep}) {}

  static std::array<ecu_sim::MotorParams, 2> default_motors() {
    ecu_sim::MotorParams p;
    std::array<ecu_sim::MotorParams, 2> m{p, p};
    m[1].gain_scale = 0.97;
    return m;
  }

  // Advance 1 ms: plant, then firmware step (unless the ECU has "crashed").
  void step_1ms() {
    drive.advance(0.001);
    clock.ns += 1'000'000;
    if (running) {
      ecu.step();
    }
  }

  SimClock clock;
  ecu_sim::SimDrive drive;
  can::MemoryBus::Endpoint& ep;
  ecu::Ecu ecu;
  bool running{true};
};

}  // namespace amr::can_hw::test
