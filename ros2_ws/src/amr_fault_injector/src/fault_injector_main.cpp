// fault_injector: SocketCAN bridge between the host bus and the ECU bus that applies
// a fault scenario and models the physical bus timing.
//
//   fault_injector --host vcan0 --ecu vcan1 --scenario scenarios/loss_5pct.yaml
//                  [--seed N] [--duration S] [--stats stats.json] [--rt-prio N] [--cpu N]
//                  [--quiet]
// --seed overrides the scenario's seed (one scenario file, a different seed per run).
#include <poll.h>
#include <time.h>

#include <algorithm>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>

#include "amr_can_io/socketcan_bus.hpp"
#include "amr_ecu_sim/linux_hal.hpp"
#include "amr_fault_injector/injector.hpp"
#include "amr_fault_injector/scenario.hpp"

namespace {

using amr::fault_injector::FaultType;
using amr::fault_injector::Injector;
using amr::fault_injector::Side;

volatile std::sig_atomic_t g_stop = 0;
void on_signal(int /*sig*/) {
  g_stop = 1;
}

uint64_t mono_ns() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ull + static_cast<uint64_t>(ts.tv_nsec);
}

struct Args {
  std::string host{"vcan0"};
  std::string ecu{"vcan1"};
  std::string scenario;
  std::string stats;
  double duration_s{0.0};
  long long seed{-1};  // -1: the scenario's own
  amr::ecu_sim::RtOptions rt;
  bool quiet{false};
};

bool parse(int argc, char** argv, Args& a) {
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    if (k == "--ros-args") {
      break;  // appended by launch_ros; this process is not a ROS node
    }
    if (k == "--quiet") {
      a.quiet = true;
      continue;
    }
    if (i + 1 >= argc) {
      std::fprintf(stderr, "missing value for %s\n", k.c_str());
      return false;
    }
    const char* v = argv[++i];
    if (k == "--host") {
      a.host = v;
    } else if (k == "--ecu") {
      a.ecu = v;
    } else if (k == "--scenario") {
      a.scenario = v;
    } else if (k == "--stats") {
      a.stats = v;
    } else if (k == "--seed") {
      a.seed = std::atoll(v);
    } else if (k == "--duration") {
      a.duration_s = std::atof(v);
    } else if (k == "--rt-prio") {
      a.rt.priority = std::atoi(v);
    } else if (k == "--cpu") {
      a.rt.cpu = std::atoi(v);
    } else {
      return false;
    }
  }
  return !a.scenario.empty();
}

class SocketSink final : public amr::fault_injector::FrameSink {
public:
  SocketSink(amr::can::SocketCanBus& host, amr::can::SocketCanBus& ecu) : host_(host), ecu_(ecu) {}
  void deliver(Side to, const amr::can::Frame& frame) override {
    (to == Side::kHost ? host_ : ecu_).send(frame);
  }

private:
  amr::can::SocketCanBus& host_;
  amr::can::SocketCanBus& ecu_;
};

void write_stats(const Args& args, const Injector& inj, double elapsed_s, double load,
                 const amr::can::SocketCanBus& host, const amr::can::SocketCanBus& ecu) {
  const auto& s = inj.stats();
  std::FILE* f = args.stats.empty() ? nullptr : std::fopen(args.stats.c_str(), "w");
  std::FILE* outs[2] = {args.quiet ? nullptr : stdout, f};
  for (std::FILE* out : outs) {
    if (out == nullptr) {
      continue;
    }
    std::fprintf(out, "{\n  \"scenario\": \"%s\",\n  \"seed\": %llu,\n",
                 inj.scenario().name.c_str(), static_cast<unsigned long long>(inj.scenario().seed));
    std::fprintf(out, "  \"elapsed_s\": %.3f,\n  \"bus_model\": %s,\n  \"bus_load\": %.4f,\n",
                 elapsed_s, inj.scenario().bus_model ? "true" : "false", load);
    std::fprintf(out, "  \"received\": {\"host\": %llu, \"ecu\": %llu},\n",
                 static_cast<unsigned long long>(s.received[0]),
                 static_cast<unsigned long long>(s.received[1]));
    std::fprintf(out, "  \"delivered\": {\"host\": %llu, \"ecu\": %llu},\n",
                 static_cast<unsigned long long>(s.delivered[0]),
                 static_cast<unsigned long long>(s.delivered[1]));
    std::fprintf(out, "  \"applied\": {");
    for (std::size_t t = 0; t < s.applied.size(); ++t) {
      std::fprintf(out, "%s\"%s\": %llu", t == 0 ? "" : ", ",
                   amr::fault_injector::to_string(static_cast<FaultType>(t)),
                   static_cast<unsigned long long>(s.applied[t]));
    }
    std::fprintf(out, "},\n");
    const double mean_wait = s.transmitted > 0 ? static_cast<double>(s.queue_delay_sum_ns) /
                                                     static_cast<double>(s.transmitted) * 1e-3
                                               : 0.0;
    std::fprintf(out,
                 "  \"queue_delay_us\": {\"mean\": %.1f, \"max\": %.1f},\n"
                 "  \"queue_len_max\": %zu,\n",
                 mean_wait, static_cast<double>(s.queue_delay_max_ns) * 1e-3, s.queue_len_max);
    std::fprintf(out, "  \"tx_would_block\": {\"host\": %llu, \"ecu\": %llu}\n}\n",
                 static_cast<unsigned long long>(host.stats().tx_would_block),
                 static_cast<unsigned long long>(ecu.stats().tx_would_block));
  }
  if (f != nullptr) {
    std::fclose(f);
  }
}

}  // namespace

int main(int argc, char** argv) {
  Args args;
  if (!parse(argc, argv, args)) {
    std::fprintf(
        stderr,
        "usage: fault_injector --scenario FILE.yaml [--host vcan0] [--ecu vcan1]\n"
        "                      [--seed N] [--duration S] [--stats FILE.json] [--rt-prio N] "
        "[--cpu N] [--quiet]\n");
    return 2;
  }
  amr::fault_injector::Scenario scenario;
  if (const auto err = amr::fault_injector::load_scenario(args.scenario, scenario); !err.empty()) {
    std::fprintf(stderr, "fault_injector: %s\n", err.c_str());
    return 2;
  }
  if (args.seed >= 0) {
    scenario.seed = static_cast<uint64_t>(args.seed);
  }

  amr::can::SocketCanBus host;
  amr::can::SocketCanBus ecu;
  amr::can::SocketCanOptions opt;
  opt.timestamps = false;
  for (auto* bus : {&host, &ecu}) {
    const std::string& name = bus == &host ? args.host : args.ecu;
    if (const int err = bus->open(name, opt); err != 0) {
      std::fprintf(stderr, "fault_injector: cannot open %s: %s (sudo bash scripts/vcan_up.sh)\n",
                   name.c_str(), std::strerror(err));
      return 1;
    }
  }
  if (const auto err = amr::ecu_sim::apply_rt_options(args.rt); !err.empty()) {
    std::fprintf(stderr, "fault_injector: %s\n", err.c_str());
    return 1;
  }
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  const uint64_t t0 = mono_ns();
  const uint64_t t_end = args.duration_s > 0.0 ? t0 + static_cast<uint64_t>(args.duration_s * 1e9)
                                               : std::numeric_limits<uint64_t>::max();
  Injector inj(scenario, t0);
  SocketSink sink(host, ecu);
  if (!args.quiet) {
    std::printf("fault_injector: %s <-> %s, scenario '%s' (%zu faults, seed %llu, %s)\n",
                args.host.c_str(), args.ecu.c_str(), scenario.name.c_str(), scenario.faults.size(),
                static_cast<unsigned long long>(scenario.seed),
                scenario.bus_model ? "bus model on" : "bus model off");
    std::fflush(stdout);
  }

  pollfd fds[2] = {{host.fd(), POLLIN, 0}, {ecu.fd(), POLLIN, 0}};
  amr::can::Frame f{};
  uint64_t now = t0;
  while (g_stop == 0 && now < t_end) {
    const uint64_t next = std::min(inj.next_event_ns(), t_end);
    const uint64_t wait = next > now ? std::min<uint64_t>(next - now, 100'000'000) : 0;
    const timespec ts{static_cast<time_t>(wait / 1'000'000'000ull),
                      static_cast<long>(wait % 1'000'000'000ull)};
    ppoll(fds, 2, &ts, nullptr);
    now = mono_ns();
    for (int i = 0; i < 256 && host.receive(f); ++i) {
      inj.on_rx(Side::kHost, f, now);
    }
    for (int i = 0; i < 256 && ecu.receive(f); ++i) {
      inj.on_rx(Side::kEcu, f, now);
    }
    inj.advance(now, sink);
  }
  write_stats(args, inj, static_cast<double>(now - t0) * 1e-9, inj.bus_load(now), host, ecu);
  return 0;
}
