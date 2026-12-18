#include "amr_fault_injector/scenario.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <set>
#include <sstream>

namespace amr::fault_injector {

namespace {

template <typename... Parts>
std::string join(const Parts&... parts) {
  std::string out;
  ((out += parts), ...);
  return out;
}

const std::set<std::string> kTopKeys{"name", "seed", "bitrate", "bus_model", "faults"};
const std::set<std::string> kRuleKeys{"name",        "type",     "direction", "ids",
                                      "probability", "start_s",  "end_s",     "delay_ms",
                                      "jitter_ms",   "flood_id", "rate_hz",   "dlc"};

bool parse_type(const std::string& s, FaultType& t) {
  static const std::pair<const char*, FaultType> kTypes[] = {
      {"drop", FaultType::kDrop},       {"delay", FaultType::kDelay},
      {"corrupt", FaultType::kCorrupt}, {"duplicate", FaultType::kDuplicate},
      {"reorder", FaultType::kReorder}, {"stuck", FaultType::kStuck},
      {"cut", FaultType::kCut},         {"flood", FaultType::kFlood}};
  for (const auto& [name, type] : kTypes) {
    if (s == name) {
      t = type;
      return true;
    }
  }
  return false;
}

uint64_t seconds_to_ns(double s) {
  if (!std::isfinite(s)) {
    return kForever;
  }
  return static_cast<uint64_t>(std::llround(s * 1e9));
}

std::string parse_rule(const YAML::Node& n, std::size_t index, FaultRule& r) {
  const std::string where = join("faults[", std::to_string(index), "]");
  if (!n.IsMap()) {
    return where + ": not a map";
  }
  for (const auto& kv : n) {
    const auto key = kv.first.as<std::string>();
    if (kTopKeys.count(key) == 0 && kRuleKeys.count(key) == 0) {
      return join(where, ": unknown key '", key, "'");
    }
    if (kRuleKeys.count(key) == 0) {
      return join(where, ": key '", key, "' belongs at the top level");
    }
  }
  if (!n["type"] || !parse_type(n["type"].as<std::string>(), r.type)) {
    return where +
           ": 'type' must be one of drop, delay, corrupt, duplicate, reorder, stuck, "
           "cut, flood";
  }
  r.name = n["name"] ? n["name"].as<std::string>() : to_string(r.type);
  if (n["direction"]) {
    const auto d = n["direction"].as<std::string>();
    if (d == "host_to_ecu") {
      r.direction = Direction::kHostToEcu;
    } else if (d == "ecu_to_host") {
      r.direction = Direction::kEcuToHost;
    } else if (d == "both") {
      r.direction = Direction::kBoth;
    } else {
      return where + ": direction must be host_to_ecu, ecu_to_host or both";
    }
  }
  if (n["ids"]) {
    for (const auto& id : n["ids"]) {
      const auto v = id.as<uint32_t>();
      if (v > 0x7FF) {
        return where + ": ids must be 11-bit";
      }
      r.ids.push_back(v);
    }
  }
  r.probability = n["probability"] ? n["probability"].as<double>() : 1.0;
  if (!(r.probability >= 0.0 && r.probability <= 1.0)) {
    return where + ": probability must be in [0, 1]";
  }
  const double start_s = n["start_s"] ? n["start_s"].as<double>() : 0.0;
  const double end_s =
      n["end_s"] ? n["end_s"].as<double>() : std::numeric_limits<double>::infinity();
  if (!(start_s >= 0.0) || !(end_s > start_s)) {
    return where + ": need 0 <= start_s < end_s";
  }
  r.start_ns = seconds_to_ns(start_s);
  r.end_ns = seconds_to_ns(end_s);
  const double delay_ms = n["delay_ms"] ? n["delay_ms"].as<double>() : 0.0;
  const double jitter_ms = n["jitter_ms"] ? n["jitter_ms"].as<double>() : 0.0;
  if (!(delay_ms >= 0.0) || !(jitter_ms >= 0.0)) {
    return where + ": delay_ms and jitter_ms must be >= 0";
  }
  r.delay_ns = seconds_to_ns(delay_ms * 1e-3);
  r.jitter_ns = seconds_to_ns(jitter_ms * 1e-3);
  if (r.type == FaultType::kDelay && r.delay_ns == 0 && r.jitter_ns == 0) {
    return where + ": delay needs delay_ms or jitter_ms";
  }
  if (r.type == FaultType::kFlood) {
    if (!n["flood_id"] || !n["rate_hz"]) {
      return where + ": flood needs flood_id and rate_hz";
    }
    r.flood_id = n["flood_id"].as<uint32_t>();
    r.flood_rate_hz = n["rate_hz"].as<double>();
    const auto dlc = n["dlc"] ? n["dlc"].as<int>() : 8;
    if (r.flood_id > 0x7FF || !(r.flood_rate_hz > 0.0) || dlc < 0 || dlc > 8) {
      return where + ": flood_id 11-bit, rate_hz > 0, dlc 0..8";
    }
    r.flood_dlc = static_cast<uint8_t>(dlc);
  }
  return {};
}

}  // namespace

bool FaultRule::matches(Direction d, uint32_t id) const {
  if (direction != Direction::kBoth && direction != d) {
    return false;
  }
  return ids.empty() || std::find(ids.begin(), ids.end(), id) != ids.end();
}

const char* to_string(FaultType t) {
  switch (t) {
    case FaultType::kDrop:
      return "drop";
    case FaultType::kDelay:
      return "delay";
    case FaultType::kCorrupt:
      return "corrupt";
    case FaultType::kDuplicate:
      return "duplicate";
    case FaultType::kReorder:
      return "reorder";
    case FaultType::kStuck:
      return "stuck";
    case FaultType::kCut:
      return "cut";
    case FaultType::kFlood:
      return "flood";
  }
  return "?";
}

std::string parse_scenario(const std::string& yaml_text, Scenario& out) {
  try {
    const YAML::Node root = YAML::Load(yaml_text);
    if (!root.IsMap()) {
      return "scenario: top level must be a map";
    }
    for (const auto& kv : root) {
      const auto key = kv.first.as<std::string>();
      if (kTopKeys.count(key) == 0) {
        return join("scenario: unknown key '", key, "'");
      }
    }
    Scenario s;
    s.name = root["name"] ? root["name"].as<std::string>() : "unnamed";
    s.seed = root["seed"] ? root["seed"].as<uint64_t>() : 1;
    s.bitrate = root["bitrate"] ? root["bitrate"].as<uint32_t>() : 500'000;
    s.bus_model = root["bus_model"] ? root["bus_model"].as<bool>() : true;
    if (s.bitrate < 10'000 || s.bitrate > 1'000'000) {
      return "scenario: bitrate must be 10k..1M";
    }
    if (root["faults"]) {
      if (!root["faults"].IsSequence()) {
        return "scenario: 'faults' must be a list";
      }
      std::size_t i = 0;
      for (const auto& n : root["faults"]) {
        FaultRule r;
        if (auto err = parse_rule(n, i++, r); !err.empty()) {
          return err;
        }
        if (r.type == FaultType::kFlood && !s.bus_model) {
          return "scenario: flood needs bus_model: true";
        }
        s.faults.push_back(std::move(r));
      }
    }
    out = std::move(s);
    return {};
  } catch (const YAML::Exception& e) {
    return std::string("scenario: ") + e.what();
  }
}

std::string load_scenario(const std::string& path, Scenario& out) {
  std::ifstream in(path);
  if (!in) {
    return path + ": cannot open";
  }
  std::stringstream text;
  text << in.rdbuf();
  if (auto err = parse_scenario(text.str(), out); !err.empty()) {
    return join(path, ": ", err);
  }
  return {};
}

}  // namespace amr::fault_injector
