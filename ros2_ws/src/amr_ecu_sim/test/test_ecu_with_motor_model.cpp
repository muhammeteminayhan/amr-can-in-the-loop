// The firmware core against the simulator's motor model (dead band, friction, a 3 %
// gain mismatch) with the shipped configuration, on simulated time.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>

#include "amr_can_io/memory_bus.hpp"
#include "amr_ecu_core/ecu.hpp"
#include "amr_ecu_sim/config_yaml.hpp"
#include "amr_ecu_sim/linux_hal.hpp"

namespace can = amr::can;

namespace {
class SimClock final : public amr::ecu::Clock {
public:
  uint64_t now_us() override { return t; }
  uint64_t t{5'000'000};
};

struct Bench {
  Bench()
      : cfg(amr::ecu_sim::load_sim_config(std::getenv("AMR_ECU_SIM_CONFIG"))),
        drive(cfg.motors),
        ecu_ep(bus.add_endpoint()),
        host(bus.add_endpoint()),
        ecu(cfg.ecu, amr::ecu::Hal{clock, drive, drive, ecu_ep}) {}

  void tick(float l, float r) {
    if (ms % 50 == 0) {
      host.send(can::encode(can::HbHost{can::HostState::kActive}, hb.next()));
    }
    if (streaming && ms % 10 == 0) {
      host.send(can::encode(can::WheelCmd{l, r, 0}, cmd.next()));
    }
    drive.advance(0.001);
    clock.t += 1000;
    ++ms;
    ecu.step();
    can::Frame f;
    while (host.receive(f)) {
    }
  }

  amr::ecu_sim::SimConfig cfg;
  SimClock clock;
  amr::ecu_sim::SimDrive drive;
  can::MemoryBus bus;
  can::MemoryBus::Endpoint& ecu_ep;
  can::MemoryBus::Endpoint& host;
  amr::ecu::Ecu ecu;
  can::E2ECounter hb, cmd, mode;
  bool streaming{true};
  int ms{0};
};
}  // namespace

TEST(EcuWithMotorModel, TracksDespiteDeadbandFrictionAndMismatch) {
  Bench b;
  for (int i = 0; i < 200; ++i) {
    b.tick(0, 0);
  }
  b.host.send(can::encode(can::ModeReq{can::ModeRequest::kEnable}, b.mode.next()));
  for (int i = 0; i < 1000; ++i) {
    b.tick(6.0f, 6.0f);
  }
  ASSERT_EQ(b.ecu.state(), can::EcuState::kEnabled);
  EXPECT_NEAR(b.drive.motor(0).velocity(), 6.0, 0.1);
  EXPECT_NEAR(b.drive.motor(1).velocity(), 6.0, 0.1) << "integral action absorbs the mismatch";
  // Slow speed, close to the dead band.
  for (int i = 0; i < 1500; ++i) {
    b.tick(0.5f, -0.5f);
  }
  EXPECT_NEAR(b.drive.motor(0).velocity(), 0.5, 0.1);
  EXPECT_NEAR(b.drive.motor(1).velocity(), -0.5, 0.1);
}

TEST(EcuWithMotorModel, CommandLossStopsWheelsWithinBudget) {
  Bench b;
  for (int i = 0; i < 200; ++i) {
    b.tick(0, 0);
  }
  b.host.send(can::encode(can::ModeReq{can::ModeRequest::kEnable}, b.mode.next()));
  for (int i = 0; i < 1000; ++i) {
    b.tick(13.3f, 13.3f);  // ~1 m/s
  }
  b.streaming = false;
  int t_fault = -1;
  int t_stop = -1;
  for (int i = 1; i <= 2000 && t_stop < 0; ++i) {
    b.tick(0, 0);
    if (t_fault < 0 && b.ecu.state() == can::EcuState::kFault) {
      t_fault = i;
    }
    if (t_fault > 0 && std::fabs(b.drive.motor(0).velocity()) < 0.1 &&
        std::fabs(b.drive.motor(1).velocity()) < 0.1) {
      t_stop = i;
    }
  }
  ASSERT_GT(t_fault, 0);
  ASSERT_GT(t_stop, 0);
  EXPECT_LE(t_fault, 101);
  // 100 ms timeout + 13.3 / 30 = 443 ms ramp + PI lag.
  EXPECT_LT(t_stop, 700);
  ::testing::Test::RecordProperty("fault_ms", t_fault);
  ::testing::Test::RecordProperty("stop_ms", t_stop);
}
