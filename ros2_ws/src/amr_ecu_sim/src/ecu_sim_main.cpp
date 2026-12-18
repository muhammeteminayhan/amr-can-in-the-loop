// Standalone ECU simulator ("wheels in the air"): the firmware core on a 1 kHz
// absolute-deadline loop, the simulated drives, and SocketCAN. No ROS.
//
//   ecu_sim --can vcan1 --config config/ecu_sim.yaml [--rt-prio 80] [--cpu 2]
//           [--duration 10] [--trace trace.csv]
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

#include "amr_can_io/socketcan_bus.hpp"
#include "amr_ecu_core/ecu.hpp"
#include "amr_ecu_sim/config_yaml.hpp"
#include "amr_ecu_sim/linux_hal.hpp"

namespace {

volatile std::sig_atomic_t g_stop = 0;
void on_signal(int /*sig*/) {
  g_stop = 1;
}

struct Args {
  std::string can{"vcan1"};
  std::string config;
  amr::ecu_sim::RtOptions rt;
  double duration_s{0.0};
  std::string trace;
  bool quiet{false};
};

void usage() {
  std::fprintf(stderr,
               "usage: ecu_sim --config FILE [--can IF] [--rt-prio N] [--cpu N] [--mlock]\n"
               "               [--duration S] [--trace FILE.csv] [--quiet]\n");
}

bool parse(int argc, char** argv, Args& a) {
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    if (k == "--ros-args") {
      break;  // appended by launch_ros; this process is not a ROS node
    }
    auto val = [&](const char* name) -> const char* {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "missing value for %s\n", name);
        return nullptr;
      }
      return argv[++i];
    };
    const char* v = nullptr;
    if (k == "--can" && (v = val("--can")) != nullptr) {
      a.can = v;
    } else if (k == "--config" && (v = val("--config")) != nullptr) {
      a.config = v;
    } else if (k == "--rt-prio" && (v = val("--rt-prio")) != nullptr) {
      a.rt.priority = std::atoi(v);
    } else if (k == "--cpu" && (v = val("--cpu")) != nullptr) {
      a.rt.cpu = std::atoi(v);
    } else if (k == "--mlock") {
      a.rt.lock_memory = true;
    } else if (k == "--duration" && (v = val("--duration")) != nullptr) {
      a.duration_s = std::atof(v);
    } else if (k == "--trace" && (v = val("--trace")) != nullptr) {
      a.trace = v;
    } else if (k == "--quiet") {
      a.quiet = true;
    } else {
      return false;
    }
  }
  return !a.config.empty();
}

// Fixed-capacity trace of the true plant state, written only after the loop ends.
struct TraceRow {
  uint64_t t_ns;
  float duty_l, duty_r, w_l, w_r, est_l, est_r, sp_l, sp_r;
  uint8_t state;
  uint8_t torque;
};

}  // namespace

int main(int argc, char** argv) {
  Args args;
  if (!parse(argc, argv, args)) {
    usage();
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

  std::vector<TraceRow> trace;
  if (!args.trace.empty()) {
    const double seconds = args.duration_s > 0.0 ? args.duration_s : 600.0;
    trace.reserve(static_cast<std::size_t>(seconds * 1e6 / cfg.ecu.loop_period_us) + 16);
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

  const uint64_t period_ns = static_cast<uint64_t>(cfg.ecu.loop_period_us) * 1000u;
  const uint64_t t_start = amr::ecu_sim::monotonic_ns();
  uint64_t next = t_start;
  uint64_t last_plant = t_start;
  uint64_t steps = 0;
  uint64_t overruns = 0;
  uint64_t max_late_ns = 0;
  amr::can::EcuState last_state = ecu.state();

  if (!args.quiet) {
    std::fprintf(stderr, "ecu_sim: running on %s, %u us loop, rt prio %d, cpu %d\n",
                 args.can.c_str(), cfg.ecu.loop_period_us, args.rt.priority, args.rt.cpu);
  }

  while (g_stop == 0) {
    next += period_ns;
    timespec ts{static_cast<time_t>(next / 1000000000ull), static_cast<long>(next % 1000000000ull)};
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR && g_stop == 0) {
    }
    const uint64_t now = amr::ecu_sim::monotonic_ns();
    const uint64_t late = now > next ? now - next : 0;
    max_late_ns = late > max_late_ns ? late : max_late_ns;
    if (late > 10 * period_ns) {
      ++overruns;
      next = now;  // do not try to catch up with a burst of steps
    }

    // The plant advances by the real elapsed time, whatever the loop jitter.
    drive.advance(static_cast<double>(now - last_plant) * 1e-9);
    last_plant = now;
    ecu.step();
    ++steps;

    if (ecu.state() != last_state && !args.quiet) {
      std::fprintf(stderr, "ecu_sim: t=%.3f %s -> %s (fault %s)\n",
                   static_cast<double>(now - t_start) * 1e-9, amr::can::to_string(last_state),
                   amr::can::to_string(ecu.state()), amr::can::to_string(ecu.fault()));
    }
    last_state = ecu.state();

    if (trace.size() < trace.capacity()) {
      const auto& v = ecu.measured_velocity();
      const auto& sp = ecu.setpoint();
      trace.push_back(TraceRow{now - t_start, drive.duty()[0], drive.duty()[1],
                               static_cast<float>(drive.motor(0).velocity()),
                               static_cast<float>(drive.motor(1).velocity()), v[0], v[1], sp[0],
                               sp[1], static_cast<uint8_t>(ecu.state()),
                               static_cast<uint8_t>(drive.enabled() ? 1 : 0)});
    }
    if (args.duration_s > 0.0 && static_cast<double>(now - t_start) * 1e-9 >= args.duration_s) {
      break;
    }
  }

  drive.apply(amr::ecu::WheelArray{}, false);
  const auto& s = ecu.stats();
  std::fprintf(stderr,
               "ecu_sim: steps=%llu overruns=%llu max_late_us=%.1f rx=%u crc_err=%u seq_err=%u "
               "repeated=%u unknown=%u rx_budget_hits=%u tx_fail=%u cmd=%u state=%s fault=%s\n",
               static_cast<unsigned long long>(steps), static_cast<unsigned long long>(overruns),
               static_cast<double>(max_late_ns) * 1e-3, s.rx_frames, s.rx_crc_errors,
               s.rx_seq_errors, s.rx_repeated, s.rx_unknown, s.rx_budget_exhausted, s.tx_failures,
               s.cmd_accepted, amr::can::to_string(ecu.state()), amr::can::to_string(ecu.fault()));

  if (!args.trace.empty()) {
    std::FILE* f = std::fopen(args.trace.c_str(), "w");
    if (f == nullptr) {
      std::fprintf(stderr, "ecu_sim: cannot write %s\n", args.trace.c_str());
      return 1;
    }
    std::fprintf(f, "t_s,duty_l,duty_r,w_true_l,w_true_r,w_est_l,w_est_r,sp_l,sp_r,state,torque\n");
    for (const auto& r : trace) {
      std::fprintf(f, "%.6f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%u,%u\n",
                   static_cast<double>(r.t_ns) * 1e-9, static_cast<double>(r.duty_l),
                   static_cast<double>(r.duty_r), static_cast<double>(r.w_l),
                   static_cast<double>(r.w_r), static_cast<double>(r.est_l),
                   static_cast<double>(r.est_r), static_cast<double>(r.sp_l),
                   static_cast<double>(r.sp_r), r.state, r.torque);
    }
    std::fclose(f);
  }
  return 0;
}
