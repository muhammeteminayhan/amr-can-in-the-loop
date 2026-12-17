#include <gtest/gtest.h>

#include <cstdlib>
#include <stdexcept>

#include "amr_ecu_sim/config_yaml.hpp"

using amr::ecu_sim::load_sim_config;
using amr::ecu_sim::parse_sim_config;

TEST(ConfigYaml, ShippedConfigLoads) {
  const auto cfg = load_sim_config(std::getenv("AMR_ECU_SIM_CONFIG"));
  EXPECT_EQ(cfg.ecu.cmd_timeout_us, 100000u);
  EXPECT_EQ(cfg.ecu.estop_stop, amr::ecu::EstopStop::kCategory1);
  EXPECT_DOUBLE_EQ(cfg.motors[1].gain_scale, 0.97);
  EXPECT_FLOAT_EQ(cfg.ecu.pi.ki, 0.8f);
}

TEST(ConfigYaml, EmptyDocumentGivesDefaults) {
  const auto cfg = parse_sim_config("{}");
  EXPECT_EQ(cfg.ecu.loop_period_us, 1000u);
}

TEST(ConfigYaml, UnknownKeyIsAnError) {
  EXPECT_THROW(parse_sim_config("ecu: {cmd_timout_us: 5}"), std::runtime_error);
  EXPECT_THROW(parse_sim_config("motor: {tau: 0.1}"), std::runtime_error);
  EXPECT_THROW(parse_sim_config("ecu: {pi: {kd: 1.0}}"), std::runtime_error);
}

TEST(ConfigYaml, InvalidValuesRejected) {
  EXPECT_THROW(parse_sim_config("ecu: {cmd_timeout_us: 500}"), std::runtime_error);
  EXPECT_THROW(parse_sim_config("ecu: {estop_stop_category: 2}"), std::runtime_error);
  EXPECT_THROW(parse_sim_config("ecu: {encoder_cpr: 4096}"), std::runtime_error)
      << "ECU and motor encoder resolution must agree";
  EXPECT_THROW(parse_sim_config("motor: {gain_scale: [1.0]}"), std::runtime_error);
}
