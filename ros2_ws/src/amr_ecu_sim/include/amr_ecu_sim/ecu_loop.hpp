// The ECU's absolute-deadline loop, shared by the standalone simulator (ecu_sim, wheels
// in the air, CLOCK_MONOTONIC like hardware) and the Gazebo plant (ecu_sim_gz, in
// lockstep with the simulator's clock). What turns the wheels between two firmware steps
// is a Plant; where the time comes from is a LoopClock.
#pragma once

#include <csignal>
#include <cstdint>
#include <string>

#include "amr_ecu_core/ecu.hpp"
#include "amr_ecu_sim/linux_hal.hpp"

namespace amr::ecu_sim {

// Advances the wheel drives by the elapsed wall time before each firmware step. Called
// from the loop: no allocation, no blocking.
class Plant {
public:
  virtual ~Plant() = default;
  virtual void advance(SimDrive& drive, double dt_s) = 0;
};

// The motor models integrate the wheel angle themselves.
class StandalonePlant final : public Plant {
public:
  void advance(SimDrive& drive, double dt_s) override { drive.advance(dt_s); }
};

// The loop's time base. Called from the loop: no allocation.
class LoopClock {
public:
  virtual ~LoopClock() = default;
  virtual uint64_t now_ns() = 0;
  // Returns once now_ns() >= t_ns, or early when `stop` is set.
  virtual void sleep_until(uint64_t t_ns, const volatile std::sig_atomic_t& stop) = 0;
};

// CLOCK_MONOTONIC with absolute-deadline sleeps.
class MonotonicTime final : public LoopClock {
public:
  uint64_t now_ns() override { return monotonic_ns(); }
  void sleep_until(uint64_t t_ns, const volatile std::sig_atomic_t& stop) override;
};

struct LoopOptions {
  uint32_t period_us{1000};
  double duration_s{0.0};  // 0 = until stopped
  std::string trace;       // CSV of the true plant state, written after the loop
  bool quiet{false};
  const char* name{"ecu_sim"};  // prefix of the log lines
};

// The command line both simulators share:
//   --config FILE [--can IF] [--clock wall|sim] [--rt-prio N] [--cpu N] [--mlock]
//   [--duration S] [--trace FILE.csv] [--quiet]
// Parsing stops at --ros-args (appended by launch_ros). False on an error or without
// --config.
struct EcuSimArgs {
  std::string can{"vcan1"};
  std::string clock{"wall"};  // --clock wall|sim (sim: ecu_sim_gz only)
  std::string config;
  RtOptions rt;
  LoopOptions loop;
};
bool parse_ecu_sim_args(int argc, char** argv, EcuSimArgs& a);
void print_ecu_sim_usage(const char* program);

// Runs until `stop` is set (by a signal handler) or the duration has elapsed, then
// switches the drives off and prints a summary line on stderr. Returns 0, or 1 if the
// trace could not be written.
int run_ecu_loop(ecu::Ecu& ecu, SimDrive& drive, Plant& plant, LoopClock& time,
                 const LoopOptions& opt, const volatile std::sig_atomic_t& stop);

}  // namespace amr::ecu_sim
