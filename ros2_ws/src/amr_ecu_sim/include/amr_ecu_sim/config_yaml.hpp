// YAML -> ECU and motor configuration. Unknown keys are errors, so a typo in a
// scenario file cannot silently fall back to a default.
#pragma once

#include <array>
#include <string>

#include "amr_ecu_core/config.hpp"
#include "amr_ecu_sim/motor_model.hpp"

namespace amr::ecu_sim {

struct SimConfig {
  ecu::Config ecu{};
  std::array<MotorParams, 2> motors{};  // left, right
};

// Throws std::runtime_error with the offending key on error.
SimConfig load_sim_config(const std::string& path);
SimConfig parse_sim_config(const std::string& yaml_text);

}  // namespace amr::ecu_sim
