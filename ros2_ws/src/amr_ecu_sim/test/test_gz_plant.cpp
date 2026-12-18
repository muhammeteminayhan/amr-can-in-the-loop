#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <thread>

#include "amr_can_io/memory_bus.hpp"
#include "amr_ecu_core/ecu.hpp"
#include "amr_ecu_sim/gz_plant.hpp"

namespace {

using amr::ecu_sim::GzExchange;
using amr::ecu_sim::GzPlant;
using amr::ecu_sim::MotorParams;
using amr::ecu_sim::SimDrive;
using amr::ecu_sim::SimTime;

SimDrive make_drive() {
  return SimDrive({MotorParams{}, MotorParams{}});
}

TEST(GzPlant, EncoderFollowsTheModelUntilGazeboReports) {
  GzExchange x;
  GzPlant plant(x);
  SimDrive drive = make_drive();
  drive.apply({0.5F, 0.5F}, true);
  for (int i = 0; i < 200; ++i) {
    plant.advance(drive, 0.001);
  }
  EXPECT_GT(drive.motor(0).angle(), 0.0);
  EXPECT_DOUBLE_EQ(x.velocity_cmd[0].load(), drive.motor(0).velocity());
  EXPECT_DOUBLE_EQ(x.velocity_cmd[1].load(), drive.motor(1).velocity());
}

TEST(GzPlant, EncoderReadsTheGazeboJointAngle) {
  GzExchange x;
  GzPlant plant(x);
  SimDrive drive = make_drive();
  drive.apply({0.5F, -0.5F}, true);
  x.publish_angles(1.25, -3.0);
  for (int i = 0; i < 50; ++i) {
    plant.advance(drive, 0.001);
  }
  // The model turns the wheels, but the encoder holds Gazebo's last report.
  EXPECT_DOUBLE_EQ(drive.motor(0).angle(), 1.25);
  EXPECT_DOUBLE_EQ(drive.motor(1).angle(), -3.0);
  std::array<uint32_t, 2> ticks{};
  drive.read(ticks);
  const double cpr = MotorParams{}.encoder_cpr;
  EXPECT_EQ(ticks[0], static_cast<uint32_t>(std::floor(1.25 * cpr / (2.0 * M_PI))));
  // The command still follows the model's speed (left forward, right backward).
  EXPECT_GT(x.velocity_cmd[0].load(), 0.0);
  EXPECT_LT(x.velocity_cmd[1].load(), 0.0);
}

TEST(GzPlant, TorqueOffCoastsTheCommandDown) {
  GzExchange x;
  GzPlant plant(x);
  SimDrive drive = make_drive();
  drive.apply({1.0F, 1.0F}, true);
  for (int i = 0; i < 500; ++i) {
    plant.advance(drive, 0.001);
  }
  const double moving = x.velocity_cmd[0].load();
  drive.apply({}, false);
  for (int i = 0; i < 500; ++i) {
    plant.advance(drive, 0.001);
  }
  EXPECT_GT(moving, 10.0);
  EXPECT_LT(x.velocity_cmd[0].load(), moving);
}

TEST(SimTime, SleepsUntilTheSimClockReachesTheDeadline) {
  GzExchange x;
  SimTime t(x);
  volatile std::sig_atomic_t stop = 0;
  std::thread clock([&x] {
    for (int ms = 1; ms <= 20; ++ms) {
      std::this_thread::sleep_for(std::chrono::microseconds(200));
      x.sim_ns.store(static_cast<uint64_t>(ms) * 1'000'000u);
    }
  });
  t.sleep_until(10'000'000u, stop);
  EXPECT_GE(t.now_ns(), 10'000'000u);
  EXPECT_EQ(t.now_us(), t.now_ns() / 1000u);
  clock.join();
  stop = 1;
  t.sleep_until(1'000'000'000u, stop);  // returns at once when stopped
  EXPECT_LT(t.now_ns(), 1'000'000'000u);
}

TEST(SimTime, FirmwareBootsAndStopsOnSimTimeOnly) {
  // The loop and the firmware's clock both read /clock: 300 ms of sim time take a few
  // ms of wall time here, and the 100 ms boot happens at 100 ms sim.
  GzExchange x;
  SimTime t(x, 10'000);
  amr::can::MemoryBus bus;
  SimDrive drive = make_drive();
  amr::ecu::Ecu ecu(amr::ecu::Config{}, amr::ecu::Hal{t, drive, drive, bus.add_endpoint()});
  GzPlant plant(x);
  amr::ecu_sim::LoopOptions opt;
  opt.duration_s = 0.3;
  opt.quiet = true;
  volatile std::sig_atomic_t stop = 0;
  std::atomic<bool> done{false};
  std::thread clock([&] {
    for (uint64_t ms = 1; ms <= 1000 && !done.load(); ++ms) {
      std::this_thread::sleep_for(std::chrono::microseconds(50));
      x.sim_ns.store(ms * 1'000'000u, std::memory_order_release);
    }
  });
  EXPECT_EQ(amr::ecu_sim::run_ecu_loop(ecu, drive, plant, t, opt, stop), 0);
  done = true;
  clock.join();
  EXPECT_EQ(ecu.state(), amr::can::EcuState::kReady);
  EXPECT_GE(t.now_ns(), 300'000'000u);
}

}  // namespace
