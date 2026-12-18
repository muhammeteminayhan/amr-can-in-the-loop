// Standalone ECU simulator ("wheels in the air"): the firmware core on a 1 kHz
// absolute-deadline loop, the simulated drives, and SocketCAN. No ROS.
//
//   ecu_sim --can vcan1 --config config/ecu_sim.yaml [--rt-prio 80] [--cpu 2]
//           [--duration 10] [--trace trace.csv]
#include <csignal>
#include <cstdio>
#include <cstring>
#include <string>

#include "amr_can_io/socketcan_bus.hpp"
#include "amr_ecu_core/ecu.hpp"
#include "amr_ecu_sim/config_yaml.hpp"
#include "amr_ecu_sim/ecu_loop.hpp"
#include "amr_ecu_sim/linux_hal.hpp"

namespace {

volatile std::sig_atomic_t g_stop = 0;
void on_signal(int /*sig*/) {
  g_stop = 1;
}

}  // namespace

int main(int argc, char** argv) {
  amr::ecu_sim::EcuSimArgs args;
  if (!amr::ecu_sim::parse_ecu_sim_args(argc, argv, args) || args.clock != "wall") {
    amr::ecu_sim::print_ecu_sim_usage("ecu_sim");
    return 2;
  }

  amr::ecu_sim::SimConfig cfg;
  try {
    cfg = amr::ecu_sim::load_sim_config(args.config);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "ecu_sim: config error: %s\n", e.what());
    return 2;
  }

  amr::can::SocketCanBus bus;
  if (const int err = bus.open(args.can); err != 0) {
    std::fprintf(stderr, "ecu_sim: cannot open %s: %s (sudo bash scripts/vcan_up.sh)\n",
                 args.can.c_str(), std::strerror(err));
    return 1;
  }

  amr::ecu_sim::MonotonicClock clock;
  amr::ecu_sim::SimDrive drive(cfg.motors);
  amr::ecu::Ecu ecu(cfg.ecu, amr::ecu::Hal{clock, drive, drive, bus});

  if (const std::string err = amr::ecu_sim::apply_rt_options(args.rt); !err.empty()) {
    std::fprintf(stderr, "ecu_sim: %s\n", err.c_str());
    return 1;
  }
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  args.loop.period_us = cfg.ecu.loop_period_us;
  if (!args.loop.quiet) {
    std::fprintf(stderr, "ecu_sim: running on %s, %u us loop, rt prio %d, cpu %d\n",
                 args.can.c_str(), cfg.ecu.loop_period_us, args.rt.priority, args.rt.cpu);
  }
  amr::ecu_sim::StandalonePlant plant;
  amr::ecu_sim::MonotonicTime time;
  return amr::ecu_sim::run_ecu_loop(ecu, drive, plant, time, args.loop, g_stop);
}
