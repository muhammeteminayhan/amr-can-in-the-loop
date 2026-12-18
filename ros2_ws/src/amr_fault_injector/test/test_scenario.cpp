#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <string>

#include "amr_fault_injector/scenario.hpp"

using namespace amr::fault_injector;

TEST(Scenario, ShippedScenariosParse) {
  const char* dir = std::getenv("AMR_SCENARIO_DIR");
  ASSERT_NE(dir, nullptr);
  int count = 0;
  for (const auto& entry : std::filesystem::directory_iterator(dir)) {
    if (entry.path().extension() != ".yaml") {
      continue;
    }
    Scenario s;
    EXPECT_EQ(load_scenario(entry.path().string(), s), "") << entry.path();
    EXPECT_EQ(s.name, entry.path().stem().string()) << "name matches the file";
    ++count;
  }
  EXPECT_GE(count, 10);
}

TEST(Scenario, FieldsAndUnits) {
  Scenario s;
  ASSERT_EQ(parse_scenario(R"(
name: t
seed: 42
bitrate: 250000
faults:
  - {type: delay, direction: ecu_to_host, ids: [0x100, 384], delay_ms: 5, jitter_ms: 1.5,
     start_s: 1.0, end_s: 2.5, probability: 0.5}
  - {type: flood, flood_id: 0x001, rate_hz: 100}
)",
                           s),
            "");
  EXPECT_EQ(s.seed, 42u);
  EXPECT_EQ(s.bitrate, 250000u);
  ASSERT_EQ(s.faults.size(), 2u);
  const auto& d = s.faults[0];
  EXPECT_EQ(d.type, FaultType::kDelay);
  EXPECT_EQ(d.direction, Direction::kEcuToHost);
  EXPECT_EQ(d.ids, (std::vector<uint32_t>{0x100, 0x180}));
  EXPECT_EQ(d.delay_ns, 5'000'000u);
  EXPECT_EQ(d.jitter_ns, 1'500'000u);
  EXPECT_EQ(d.start_ns, 1'000'000'000u);
  EXPECT_EQ(d.end_ns, 2'500'000'000u);
  EXPECT_DOUBLE_EQ(d.probability, 0.5);
  EXPECT_TRUE(d.matches(Direction::kEcuToHost, 0x180));
  EXPECT_FALSE(d.matches(Direction::kHostToEcu, 0x180));
  EXPECT_FALSE(d.matches(Direction::kEcuToHost, 0x200));
  EXPECT_EQ(s.faults[1].flood_id, 1u);
  EXPECT_EQ(s.faults[1].end_ns, kForever);
}

TEST(Scenario, RejectsMistakes) {
  Scenario s;
  EXPECT_NE(parse_scenario("faults: [{type: drop, probabilty: 0.1}]", s), "");  // typo
  EXPECT_NE(parse_scenario("faults: [{type: vanish}]", s), "");
  EXPECT_NE(parse_scenario("faults: [{type: drop, probability: 1.5}]", s), "");
  EXPECT_NE(parse_scenario("faults: [{type: delay}]", s), "");
  EXPECT_NE(parse_scenario("faults: [{type: drop, start_s: 2, end_s: 1}]", s), "");
  EXPECT_NE(parse_scenario("faults: [{type: drop, ids: [0x800]}]", s), "");
  EXPECT_NE(parse_scenario("bus_model: false\nfaults: [{type: flood, flood_id: 1, rate_hz: 5}]", s),
            "");
  EXPECT_NE(parse_scenario("seeds: 3", s), "");
  EXPECT_NE(parse_scenario("[1, 2]", s), "");
  std::string err;
  EXPECT_NE(err = load_scenario("/nonexistent.yaml", s), "");
}
