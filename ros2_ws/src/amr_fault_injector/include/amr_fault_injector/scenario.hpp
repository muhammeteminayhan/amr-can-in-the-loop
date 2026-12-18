// Fault scenario: which faults the injector applies, to which frames, and when.
#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace amr::fault_injector {

enum class Direction : uint8_t { kHostToEcu, kEcuToHost, kBoth };

enum class FaultType : uint8_t {
  kDrop,       // lose the frame with `probability`
  kDelay,      // hold it for delay +- jitter (uniform)
  kCorrupt,    // flip one random payload bit (the E2E CRC must catch it)
  kDuplicate,  // deliver it twice
  kReorder,    // hold it until the next frame of the same direction has passed
  kStuck,      // a stuck sender: replay the last frame of that ID instead of new ones
  kCut,        // lose everything (connector pulled, ECU crashed or powered off)
  kFlood,      // a babbling node sends `flood_id` at `flood_rate_hz` (bus model needed)
};

constexpr uint64_t kForever = std::numeric_limits<uint64_t>::max();

struct FaultRule {
  std::string name;
  FaultType type{FaultType::kDrop};
  Direction direction{Direction::kBoth};
  std::vector<uint32_t> ids;  // empty: every ID
  double probability{1.0};
  uint64_t start_ns{0};  // relative to the injector start
  uint64_t end_ns{kForever};
  uint64_t delay_ns{0};
  uint64_t jitter_ns{0};
  uint32_t flood_id{0};
  double flood_rate_hz{0.0};
  uint8_t flood_dlc{8};

  bool matches(Direction d, uint32_t id) const;
  bool active(uint64_t t_rel_ns) const { return t_rel_ns >= start_ns && t_rel_ns < end_ns; }
};

struct Scenario {
  std::string name;
  uint64_t seed{1};
  uint32_t bitrate{500'000};
  // Serialise frames at `bitrate` with CAN arbitration (lowest ID first). vcan itself
  // has no bit timing; without the model a flood costs nothing and latency is zero.
  bool bus_model{true};
  std::vector<FaultRule> faults;
};

// Parses a scenario YAML file (strict: unknown keys are errors). Returns an empty
// string on success, otherwise the error.
std::string load_scenario(const std::string& path, Scenario& out);
std::string parse_scenario(const std::string& yaml_text, Scenario& out);

const char* to_string(FaultType t);

}  // namespace amr::fault_injector
