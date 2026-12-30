#include "amr_ecu_sim/ecu_loop.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <vector>

namespace amr::ecu_sim {

namespace {

// Fixed-capacity trace of the true plant state, written only after the loop ends.
struct TraceRow {
  uint64_t t_ns;
  float duty_l, duty_r, w_l, w_r, est_l, est_r, sp_l, sp_r;
  uint8_t state;
  uint8_t torque;
};

bool write_trace(const std::string& path, const std::vector<TraceRow>& trace) {
  std::FILE* f = std::fopen(path.c_str(), "w");
  if (f == nullptr) {
    return false;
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
  return true;
}

}  // namespace

void MonotonicTime::sleep_until(uint64_t t_ns, const volatile std::sig_atomic_t& stop) {
  timespec ts{static_cast<time_t>(t_ns / 1000000000ull), static_cast<long>(t_ns % 1000000000ull)};
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR && stop == 0) {
  }
}

bool parse_ecu_sim_args(int argc, char** argv, EcuSimArgs& a) {
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    if (k == "--ros-args") {
      break;
    }
    if (k == "--mlock") {
      a.rt.lock_memory = true;
      continue;
    }
    if (k == "--quiet") {
      a.loop.quiet = true;
      continue;
    }
    if (i + 1 >= argc) {
      std::fprintf(stderr, "missing value for %s\n", k.c_str());
      return false;
    }
    const char* v = argv[++i];
    if (k == "--can") {
      a.can = v;
    } else if (k == "--clock") {
      a.clock = v;
      if (a.clock != "wall" && a.clock != "sim") {
        std::fprintf(stderr, "--clock must be wall or sim\n");
        return false;
      }
    } else if (k == "--config") {
      a.config = v;
    } else if (k == "--rt-prio") {
      a.rt.priority = std::atoi(v);
    } else if (k == "--cpu") {
      a.rt.cpu = std::atoi(v);
    } else if (k == "--duration") {
      a.loop.duration_s = std::atof(v);
    } else if (k == "--trace") {
      a.loop.trace = v;
    } else {
      return false;
    }
  }
  return !a.config.empty();
}

void print_ecu_sim_usage(const char* program) {
  std::fprintf(stderr,
               "usage: %s --config FILE [--can IF] [--clock wall|sim] [--rt-prio N] [--cpu N]\n"
               "       [--mlock] [--duration S] [--trace FILE.csv] [--quiet]\n",
               program);
}

int run_ecu_loop(ecu::Ecu& ecu, SimDrive& drive, Plant& plant, LoopClock& time,
                 const LoopOptions& opt, const volatile std::sig_atomic_t& stop) {
  std::vector<TraceRow> trace;
  if (!opt.trace.empty()) {
    const double seconds = opt.duration_s > 0.0 ? opt.duration_s : 600.0;
    trace.reserve(static_cast<std::size_t>(seconds * 1e6 / opt.period_us) + 16);
  }

  const uint64_t period_ns = static_cast<uint64_t>(opt.period_us) * 1000u;
  const uint64_t t_start = time.now_ns();
  uint64_t next = t_start;
  uint64_t last_plant = t_start;
  uint64_t steps = 0;
  uint64_t overruns = 0;
  uint64_t max_late_ns = 0;
  can::EcuState last_state = ecu.state();

  while (stop == 0) {
    next += period_ns;
    time.sleep_until(next, stop);
    const uint64_t now = time.now_ns();
    const uint64_t late = now > next ? now - next : 0;
    max_late_ns = late > max_late_ns ? late : max_late_ns;
    if (late > 10 * period_ns) {
      ++overruns;
      next = now;  // do not try to catch up with a burst of steps
    }

    // The plant advances by the real elapsed time, whatever the loop jitter.
    plant.advance(drive, static_cast<double>(now - last_plant) * 1e-9);
    last_plant = now;
    ecu.step();
    ++steps;

    if (ecu.state() != last_state && !opt.quiet) {
      std::fprintf(stderr, "%s: t=%.3f %s -> %s (fault %s)\n", opt.name,
                   static_cast<double>(now - t_start) * 1e-9, can::to_string(last_state),
                   can::to_string(ecu.state()), can::to_string(ecu.fault()));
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
    if (opt.duration_s > 0.0 && static_cast<double>(now - t_start) * 1e-9 >= opt.duration_s) {
      break;
    }
  }

  drive.apply(ecu::WheelArray{}, false);
  const auto& s = ecu.stats();
  std::fprintf(stderr,
               "%s: steps=%llu overruns=%llu max_late_us=%.1f rx=%u crc_err=%u seq_err=%u "
               "repeated=%u unknown=%u rx_budget_hits=%u tx_fail=%u cmd=%u host_restarts=%u "
               "state=%s fault=%s\n",
               opt.name, static_cast<unsigned long long>(steps),
               static_cast<unsigned long long>(overruns), static_cast<double>(max_late_ns) * 1e-3,
               s.rx_frames, s.rx_crc_errors, s.rx_seq_errors, s.rx_repeated, s.rx_unknown,
               s.rx_budget_exhausted, s.tx_failures, s.cmd_accepted, s.host_session_restarts,
               can::to_string(ecu.state()), can::to_string(ecu.fault()));

  if (!opt.trace.empty() && !write_trace(opt.trace, trace)) {
    std::fprintf(stderr, "%s: cannot write %s\n", opt.name, opt.trace.c_str());
    return 1;
  }
  return 0;
}

}  // namespace amr::ecu_sim
