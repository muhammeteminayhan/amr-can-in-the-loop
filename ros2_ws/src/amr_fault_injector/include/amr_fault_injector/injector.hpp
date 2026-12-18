// Fault injector core: sits between the host side and the ECU side of a CAN bus,
// applies the scenario's faults to each frame and, optionally, models the physical
// bus (bit timing at the configured bitrate and arbitration by ID).
//
// Time is passed in explicitly, so the same core runs deterministically in unit tests
// (in-memory buses, simulated time) and in the Linux bridge (vcan0 <-> vcan1,
// CLOCK_MONOTONIC). Random decisions come from a seeded generator.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <queue>
#include <random>
#include <utility>
#include <vector>

#include "amr_can_protocol/frame.hpp"
#include "amr_fault_injector/scenario.hpp"

namespace amr::fault_injector {

enum class Side : uint8_t { kHost = 0, kEcu = 1 };

class FrameSink {
public:
  virtual ~FrameSink() = default;
  virtual void deliver(Side to, const can::Frame& frame) = 0;
};

struct InjectorStats {
  std::array<uint64_t, 2> received{};   // per source side
  std::array<uint64_t, 2> delivered{};  // per destination side (flood frames: both)
  std::array<uint64_t, 8> applied{};    // per FaultType: how often each fault acted
  uint64_t flood_frames{0};
  uint64_t bus_busy_ns{0};
  uint64_t queue_delay_max_ns{0};  // arrival at the bus -> start of transmission
  uint64_t queue_delay_sum_ns{0};
  uint64_t transmitted{0};
  std::size_t queue_len_max{0};
};

class Injector {
public:
  Injector(Scenario scenario, uint64_t t0_ns);

  // A frame was received from `from`.
  void on_rx(Side from, const can::Frame& frame, uint64_t now_ns);
  // Runs every event up to `now_ns` and delivers the frames that are due.
  void advance(uint64_t now_ns, FrameSink& sink);
  // Time of the next internal event (delayed release, end of a transmission, flood
  // frame), or UINT64_MAX: the bridge sleeps until then unless a frame arrives.
  uint64_t next_event_ns() const;

  const InjectorStats& stats() const { return stats_; }
  const Scenario& scenario() const { return scenario_; }
  // Fraction of time the modelled bus was busy since t0.
  double bus_load(uint64_t now_ns) const;
  uint64_t applied(FaultType t) const { return stats_.applied[static_cast<std::size_t>(t)]; }

private:
  struct Pending {
    uint64_t release_ns;
    uint64_t seq;
    Side to;  // destination; flood frames go to both sides
    bool flood;
    can::Frame frame;
  };
  struct LaterFirst {
    bool operator()(const Pending& a, const Pending& b) const {
      return a.release_ns != b.release_ns ? a.release_ns > b.release_ns : a.seq > b.seq;
    }
  };
  struct Held {
    bool valid{false};
    Pending item{};
    uint64_t since_ns{0};
  };

  double uniform();
  bool roll(double p) { return p >= 1.0 || (p > 0.0 && uniform() < p); }
  void enqueue(Side to, const can::Frame& f, uint64_t release_ns, bool flood);
  void release_to_bus(const Pending& p, FrameSink& sink);
  void start_transmission(uint64_t at_ns);
  void finish_transmission(FrameSink& sink);
  void deliver(const Pending& p, FrameSink& sink);
  uint64_t next_flood_ns() const;

  Scenario scenario_;
  uint64_t t0_ns_;
  std::mt19937_64 rng_;
  uint64_t seq_{0};
  std::priority_queue<Pending, std::vector<Pending>, LaterFirst> pending_;
  std::array<Held, 2> held_{};                               // reorder, per direction
  std::map<std::pair<uint8_t, uint32_t>, can::Frame> last_;  // stuck: last frame per ID
  std::vector<uint64_t> flood_next_ns_;                      // per rule (0 = not a flood)

  // Bus model.
  std::vector<std::pair<Pending, uint64_t>> bus_queue_;  // frame + arrival time
  bool busy_{false};
  Pending on_wire_{};
  uint64_t tx_end_ns_{0};
  uint64_t now_ns_{0};

  InjectorStats stats_;
};

}  // namespace amr::fault_injector
