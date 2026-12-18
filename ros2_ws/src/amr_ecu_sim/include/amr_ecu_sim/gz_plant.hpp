// Gazebo as the plant (M6 can mode). The motor models still turn duty into wheel speed
// (lag, dead band, friction), but the wheels that move the robot are Gazebo's: each
// joint is commanded at its motor model's speed (JointController, velocity mode) and
// the encoder reads the joint angle Gazebo reports back.
//
// Time: with use_sim_time, Humble's ros2_control_node paces its update loop with /clock
// (it does not run at all before /clock starts), so the host end of the CAN link is on
// sim time. The ECU therefore runs in lockstep with /clock too (SimTime, PLAN D4
// revised in M6); a wall-clock ECU would see the command rate fall with the real-time
// factor and trip its command timeout.
//
// GzExchange is the lock-free hand-over between the ECU loop and the ROS thread that
// talks to ros_gz_bridge; nothing here touches ROS.
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <ctime>

#include "amr_ecu_sim/ecu_loop.hpp"
#include "amr_ecu_sim/linux_hal.hpp"

namespace amr::ecu_sim {

struct GzExchange {
  // Gazebo -> ECU: joint angles (rad); written by the ROS thread, then `updates` bumped.
  std::array<std::atomic<double>, 2> angle{};
  std::atomic<uint64_t> updates{0};
  // ECU -> Gazebo: joint speed commands (rad/s).
  std::array<std::atomic<double>, 2> velocity_cmd{};
  // Gazebo -> ECU: sim time (ns) from /clock (1 kHz, 1 ms steps in this world).
  std::atomic<uint64_t> sim_ns{0};

  void publish_angles(double left, double right) {
    angle[0].store(left, std::memory_order_relaxed);
    angle[1].store(right, std::memory_order_relaxed);
    updates.fetch_add(1, std::memory_order_release);
  }
};

// The simulator's clock as the ECU's clock and the loop's time base. Before /clock
// starts it reads 0 and the loop waits: the firmware boots on sim time.
class SimTime final : public LoopClock, public ecu::Clock {
public:
  explicit SimTime(const GzExchange& x, uint64_t poll_ns = 50'000) : x_(x), poll_ns_(poll_ns) {}

  uint64_t now_ns() override { return x_.sim_ns.load(std::memory_order_acquire); }
  uint64_t now_us() override { return now_ns() / 1000u; }
  void sleep_until(uint64_t t_ns, const volatile std::sig_atomic_t& stop) override {
    const timespec poll{0, static_cast<long>(poll_ns_)};
    while (now_ns() < t_ns && stop == 0) {
      nanosleep(&poll, nullptr);
    }
  }

private:
  const GzExchange& x_;
  uint64_t poll_ns_;
};

class GzPlant final : public Plant {
public:
  explicit GzPlant(GzExchange& x) : x_(x) {}

  void advance(SimDrive& drive, double dt_s) override {
    drive.advance(dt_s);
    // Until Gazebo has reported once, the encoder follows the model (wheels at rest).
    const bool have_angles = x_.updates.load(std::memory_order_acquire) > 0;
    for (std::size_t w = 0; w < 2; ++w) {
      if (have_angles) {
        drive.motor(w).set_angle(x_.angle[w].load(std::memory_order_relaxed));
      }
      x_.velocity_cmd[w].store(drive.motor(w).velocity(), std::memory_order_relaxed);
    }
  }

private:
  GzExchange& x_;
};

}  // namespace amr::ecu_sim
