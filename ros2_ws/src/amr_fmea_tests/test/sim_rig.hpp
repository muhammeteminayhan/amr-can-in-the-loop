// Simulated-time system rig for the FMEA tests: host DriveClient (behaving like
// amr_can_hw/CanSystem) and the e-stop sender on the host bus, the fault injector with
// the bus model in between, the real ECU firmware core + motor model on the ECU bus.
#pragma once

#include <cmath>
#include <cstdint>
#include <string>

#include "amr_can_hw/drive_client.hpp"
#include "amr_can_io/memory_bus.hpp"
#include "amr_ecu_sim/sim_ecu.hpp"
#include "amr_fault_injector/injector.hpp"
#include "amr_fault_injector/scenario.hpp"
#include "amr_safety/estop_sender.hpp"

namespace amr::fmea {

using can::EcuState;
using can::FaultCode;
using can::MemoryBus;
using can_hw::DriveClient;
using can_hw::DriveClientConfig;
using ecu_sim::SimEcu;
using fault_injector::FaultType;
using fault_injector::FrameSink;
using fault_injector::Injector;
using fault_injector::Scenario;
using fault_injector::Side;

constexpr uint64_t kMs = 1'000'000;
constexpr double kWheelRadius = 0.075;

inline Scenario scenario(const std::string& yaml) {
  Scenario s;
  const std::string err = fault_injector::parse_scenario(yaml, s);
  EXPECT_EQ(err, "");
  return s;
}

// Host side behaves like amr_can_hw/CanSystem: 100 Hz command + 20 Hz heartbeat while
// active; on link loss or when the ECU leaves ENABLED, read() returns ERROR and the
// controller manager stops writing (here: `host_alive` goes false, nothing is sent).
class Rig : public FrameSink {
public:
  explicit Rig(const std::string& yaml)
      : host_ep_(host_bus_.add_endpoint()),
        inj_host_(host_bus_.add_endpoint()),
        estop_ep_(host_bus_.add_endpoint()),
        ecu(ecu_bus_),
        inj_ecu_(ecu_bus_.add_endpoint()),
        inj(scenario(yaml), ecu.clock.ns),
        client(DriveClientConfig{}, host_ep_),
        estop(safety::EstopSenderConfig{}, estop_ep_) {
    client.reset(ecu.clock.ns);
  }

  void deliver(Side to, const amr::can::Frame& f) override {
    (to == Side::kHost ? inj_host_ : inj_ecu_).send(f);
  }

  uint64_t now() const { return ecu.clock.ns; }
  double t_s() const { return static_cast<double>(elapsed_ms) * 1e-3; }

  void step_1ms() {
    const uint64_t t = now();
    amr::can::Frame f;
    while (inj_host_.receive(f)) {
      inj.on_rx(Side::kHost, f, t);
    }
    while (inj_ecu_.receive(f)) {
      inj.on_rx(Side::kEcu, f, t);
    }
    for (uint64_t k = 0; k < 10; ++k) {
      inj.advance(t + k * 100'000, *this);
    }
    ecu.step_1ms();
    ++elapsed_ms;
    distance_m += ground_speed() * 1e-3;
    if (elapsed_ms % 10 == 0) {
      host_cycle();
      estop.tick(now());  // estop_node runs a 10 ms timer on its own socket
    }
  }

  // Robot speed from the true wheel speeds of the plant (not from the encoders).
  double ground_speed() const {
    return 0.5 * (ecu.drive.motor(0).velocity() + ecu.drive.motor(1).velocity()) * kWheelRadius;
  }

  // A host that keeps commanding through errors (hung software, broken supervision).
  void make_host_ignore_errors() { host_ignores_errors_ = true; }
  // The e-stop node's socket (to attach a second sender, e.g. after a node restart).
  can::CanBus& estop_endpoint() { return estop_ep_; }

  void host_cycle() {
    const uint64_t t = now();
    client.poll(t);
    if (!host_alive) {
      return;
    }
    if (active && host_ignores_errors_) {
      client.send_command(cmd, cmd, t);
    } else if (active) {
      if (!client.link_ok(t)) {
        host_alive = false;
        host_error = "link";
        host_error_ms = elapsed_ms;
        return;
      }
      if (client.ecu().state != EcuState::kEnabled) {
        host_alive = false;
        host_error = "ecu";
        host_error_ms = elapsed_ms;
        return;
      }
      client.send_command(cmd, cmd, t);
    } else if (enable_requested && client.ecu().state == EcuState::kEnabled) {
      active = true;
    } else if (client.link_ok(t) && client.ecu().state == EcuState::kReady &&
               elapsed_ms % 50 == 0) {
      client.send_command(0.0f, 0.0f, t);
      client.send_mode(amr::can::ModeRequest::kEnable);
      enable_requested = true;
    }
    client.send_heartbeat_if_due(
        active ? amr::can::HostState::kActive : amr::can::HostState::kInactive, t);
  }

  void run_until(double t_end_s) {
    while (t_s() < t_end_s) {
      step_1ms();
    }
  }

  // Runs until `pred()` or `max_s` seconds; returns the elapsed simulated time in ms, or
  // -1 if the predicate never held.
  template <typename Pred>
  int ms_until(Pred pred, double max_s) {
    const uint64_t start = elapsed_ms;
    while (!pred()) {
      if (static_cast<double>(elapsed_ms - start) * 1e-3 > max_s) {
        return -1;
      }
      step_1ms();
    }
    return static_cast<int>(elapsed_ms - start);
  }

  bool wheels_stopped() const {
    return std::fabs(ecu.drive.motor(0).velocity()) < 0.3 &&
           std::fabs(ecu.drive.motor(1).velocity()) < 0.3;
  }

private:
  MemoryBus host_bus_;
  MemoryBus ecu_bus_;
  MemoryBus::Endpoint& host_ep_;
  MemoryBus::Endpoint& inj_host_;
  MemoryBus::Endpoint& estop_ep_;
  bool host_ignores_errors_{false};

public:
  SimEcu ecu;

private:
  MemoryBus::Endpoint& inj_ecu_;

public:
  Injector inj;
  DriveClient client;
  safety::EstopSender estop;
  double distance_m{0.0};
  float cmd{13.33f};  // rad/s = 1.0 m/s with the 75 mm wheel
  bool active{false};
  bool enable_requested{false};
  bool host_alive{true};
  std::string host_error;
  uint64_t host_error_ms{0};
  uint64_t elapsed_ms{0};
};

}  // namespace amr::fmea
