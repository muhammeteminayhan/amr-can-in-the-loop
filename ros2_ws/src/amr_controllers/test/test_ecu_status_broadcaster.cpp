#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "amr_controllers/ecu_status_broadcaster.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"

using amr::controllers::EcuStatusBroadcaster;
using amr::controllers::EcuValues;
using amr::controllers::evaluate;
using amr::controllers::Finding;
using amr::controllers::Level;
namespace ac = amr::controllers;

namespace {

EcuValues healthy() {
  EcuValues v{};
  v[ac::kState] = 2.0;  // ENABLED
  v[ac::kLinkOk] = 1.0;
  return v;
}

}  // namespace

TEST(EcuHealth, EnabledAndReadyAreOk) {
  auto v = healthy();
  EXPECT_EQ(evaluate(v, v).level, Level::kOk);
  EXPECT_EQ(evaluate(v, v).finding, Finding::kEnabled);
  v[ac::kState] = 1.0;
  EXPECT_EQ(evaluate(v, v).finding, Finding::kReady);
  EXPECT_EQ(evaluate(v, v).level, Level::kOk);
}

TEST(EcuHealth, LinkLossWinsOverEverything) {
  auto v = healthy();
  v[ac::kLinkOk] = 0.0;
  v[ac::kState] = 3.0;
  EXPECT_EQ(evaluate(v, v).finding, Finding::kNoLink);
  EXPECT_EQ(evaluate(v, v).level, Level::kError);
}

TEST(EcuHealth, LatchedStatesAreErrors) {
  auto v = healthy();
  v[ac::kState] = 3.0;
  EXPECT_EQ(evaluate(v, v).finding, Finding::kFault);
  v[ac::kState] = 4.0;
  EXPECT_EQ(evaluate(v, v).finding, Finding::kEstop);
  EXPECT_EQ(evaluate(v, v).level, Level::kError);
  v[ac::kState] = 9.0;
  EXPECT_EQ(evaluate(v, v).finding, Finding::kUnknownState);
}

TEST(EcuHealth, GrowingErrorCountersWarnOnce) {
  const auto before = healthy();
  auto now = before;
  now[ac::kHostRxE2eErrors] = 3.0;
  EXPECT_EQ(evaluate(now, before).level, Level::kWarn);
  EXPECT_EQ(evaluate(now, before).finding, Finding::kE2eErrors);
  EXPECT_EQ(evaluate(now, now).level, Level::kOk) << "no new errors in the next window";
  now = before;
  now[ac::kHostTxFailures] = 1.0;
  EXPECT_EQ(evaluate(now, before).finding, Finding::kTxFailures);
}

class BroadcasterTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    values = healthy();
    for (std::size_t i = 0; i < ac::kEcuValueCount; ++i) {
      raw.emplace_back("ecu", ac::kEcuValueNames[i], &values[i]);
    }
  }

  void start(EcuStatusBroadcaster& c) {
    ASSERT_EQ(c.init("ecu_status_broadcaster"), controller_interface::return_type::OK);
    c.get_node()->set_parameter(rclcpp::Parameter("publish_rate", 50.0));
    ASSERT_EQ(c.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    std::vector<hardware_interface::LoanedStateInterface> loaned;
    for (auto& s : raw) {
      loaned.emplace_back(s);
    }
    c.assign_interfaces({}, std::move(loaned));
    ASSERT_EQ(c.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  EcuValues values{};
  std::vector<hardware_interface::StateInterface> raw;
};

TEST_F(BroadcasterTest, ClaimsAllEcuGpioInterfaces) {
  EcuStatusBroadcaster c;
  ASSERT_EQ(c.init("ecu_status_broadcaster"), controller_interface::return_type::OK);
  const auto cfg = c.state_interface_configuration();
  ASSERT_EQ(cfg.names.size(), ac::kEcuValueCount);
  EXPECT_EQ(cfg.names.front(), "ecu/state");
  EXPECT_EQ(cfg.names.back(), "ecu/feedback_age_ms");
}

TEST_F(BroadcasterTest, PublishesFaultAsErrorOnDiagnostics) {
  EcuStatusBroadcaster c;
  start(c);

  auto sub_node = std::make_shared<rclcpp::Node>("diag_listener");
  diagnostic_msgs::msg::DiagnosticArray last;
  int received = 0;
  auto sub = sub_node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10, [&](diagnostic_msgs::msg::DiagnosticArray::SharedPtr m) {
        last = *m;
        ++received;
      });

  values[ac::kState] = 3.0;      // FAULT
  values[ac::kFaultCode] = 1.0;  // CMD_TIMEOUT
  values[ac::kStatusFlags] = 0x41;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  rclcpp::Time t(1, 0, RCL_ROS_TIME);
  while (received == 0 && std::chrono::steady_clock::now() < deadline) {
    ASSERT_EQ(c.update(t, rclcpp::Duration::from_seconds(0.01)),
              controller_interface::return_type::OK);
    t += rclcpp::Duration::from_seconds(0.1);
    rclcpp::spin_some(sub_node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_GT(received, 0);
  ASSERT_EQ(last.status.size(), 1u);
  const auto& st = last.status[0];
  EXPECT_EQ(st.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(st.message, "ECU fault latched: CMD_TIMEOUT");
  EXPECT_EQ(st.hardware_id, "amr_drive");
  ASSERT_EQ(st.values.size(), ac::kEcuValueCount);
  EXPECT_EQ(st.values[ac::kState].key, "state");
  EXPECT_EQ(st.values[ac::kState].value, "FAULT");
  EXPECT_EQ(st.values[ac::kStatusFlags].value, "0x41");
  EXPECT_EQ(st.values[ac::kLinkOk].value, "1");
}
