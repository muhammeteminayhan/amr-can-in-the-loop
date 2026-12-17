#include "amr_ecu_sim/linux_hal.hpp"

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>

#include <cerrno>
#include <cstring>
#include <ctime>

namespace amr::ecu_sim {

uint64_t monotonic_ns() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

uint64_t MonotonicClock::now_us() {
  return monotonic_ns() / 1000u;
}

std::string apply_rt_options(const RtOptions& opt) {
  if (opt.lock_memory && mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    return std::string("mlockall: ") + std::strerror(errno);
  }
  if (opt.cpu >= 0) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(static_cast<std::size_t>(opt.cpu), &set);
    const int rc = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    if (rc != 0) {
      return std::string("pthread_setaffinity_np: ") + std::strerror(rc);
    }
  }
  if (opt.priority > 0) {
    sched_param sp{};
    sp.sched_priority = opt.priority;
    const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0) {
      return std::string("SCHED_FIFO ") + std::to_string(opt.priority) + ": " + std::strerror(rc) +
             " (needs an rtprio limit, see scripts/setup_host_sudo.sh)";
    }
  }
  return {};
}

}  // namespace amr::ecu_sim
