#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "amr_controllers/loop_probe.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"

using amr::controllers::compute_period_stats;
using amr::controllers::LoopProbe;

TEST(PeriodStats, KnownSequence) {
  // Periods: 99 x 10 ms and one 20 ms outlier.
  std::vector<int64_t> t{0};
  for (int i = 0; i < 99; ++i) {
    t.push_back(t.back() + 10'000'000);
  }
  t.push_back(t.back() + 20'000'000);
  const auto s = compute_period_stats(t);
  EXPECT_EQ(s.count, 100u);
  EXPECT_NEAR(s.mean_us, 10'100.0, 1e-6);
  EXPECT_DOUBLE_EQ(s.min_us, 10'000.0);
  EXPECT_DOUBLE_EQ(s.max_us, 20'000.0);
  EXPECT_DOUBLE_EQ(s.p99_us, 10'000.0);  // nearest rank 99 of 100
  EXPECT_NEAR(s.stddev_us, std::sqrt(0.99 * 100.0 * 100.0 + 0.01 * 9900.0 * 9900.0), 1e-6);
}

TEST(PeriodStats, TooFewSamples) {
  EXPECT_EQ(compute_period_stats({}).count, 0u);
  EXPECT_EQ(compute_period_stats({5}).count, 0u);
}

class LoopProbeTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(LoopProbeTest, RecordsEveryUpdateAndWritesCsvOnDeactivate) {
  const std::string path = ::testing::TempDir() + "loop_probe_test.csv";
  std::remove(path.c_str());
  {
    LoopProbe probe;
    ASSERT_EQ(probe.init("loop_probe"), controller_interface::return_type::OK);
    EXPECT_TRUE(probe.command_interface_configuration().names.empty());
    EXPECT_TRUE(probe.state_interface_configuration().names.empty());
    probe.get_node()->set_parameter(rclcpp::Parameter("output_csv", path));
    probe.get_node()->set_parameter(rclcpp::Parameter("max_samples", int64_t{20}));
    ASSERT_EQ(probe.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(probe.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    rclcpp::Time t(5, 0, RCL_ROS_TIME);
    for (int i = 0; i < 25; ++i) {
      probe.update(t, rclcpp::Duration::from_seconds(0.002));
      t += rclcpp::Duration::from_seconds(0.002);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    EXPECT_EQ(probe.sample_count(), 20u);
    EXPECT_EQ(probe.dropped(), 5u);
    ASSERT_EQ(probe.get_node()->deactivate().id(),
              lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  }
  std::ifstream in(path);
  ASSERT_TRUE(in.good());
  std::string line;
  std::getline(in, line);
  EXPECT_NE(line.find("dropped=5"), std::string::npos) << line;
  std::getline(in, line);
  EXPECT_EQ(line, "mono_ns,cm_time_ns,period_ns");
  int rows = 0;
  int64_t prev = 0;
  while (std::getline(in, line)) {
    const int64_t mono = std::stoll(line.substr(0, line.find(',')));
    EXPECT_GT(mono, prev);
    EXPECT_NE(line.find(",2000000"), std::string::npos) << line;
    prev = mono;
    ++rows;
  }
  EXPECT_EQ(rows, 20);
  std::remove(path.c_str());
}
