// Deterministic test rig: simulated clock, a simple first-order wheel plant and an
// in-memory CAN bus shared by the ECU and a scripted host. Every test advances time
// in exact 1 ms steps, so results do not depend on the machine running them.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <functional>

#include "amr_can_io/memory_bus.hpp"
#include "amr_can_protocol/messages.hpp"
#include "amr_ecu_core/ecu.hpp"

namespace amr::ecu::test {

class FakeClock final : public Clock {
public:
  uint64_t now_us() override { return t_us; }
  uint64_t t_us{1'000'000};
};

// First-order wheel: dw/dt = (k * duty - w) / tau, torque off -> slow coast-down.
class TestPlant final : public MotorDriver, public EncoderReader {
public:
  void apply(const WheelArray& duty, bool enabled) override {
    duty_ = duty;
    enabled_ = enabled;
  }
  void read(std::array<uint32_t, kNumWheels>& ticks) override {
    for (std::size_t w = 0; w < kNumWheels; ++w) {
      const double counts = std::floor(angle_[w] * cpr / (2.0 * M_PI));
      ticks[w] = static_cast<uint32_t>(static_cast<int64_t>(counts)) + tick_offset;
    }
  }
  void advance(double dt) {
    for (std::size_t w = 0; w < kNumWheels; ++w) {
      if (blocked[w]) {
        speed_[w] = 0.0;
        continue;
      }
      const double target = enabled_ ? gain * static_cast<double>(duty_[w]) : 0.0;
      const double tau_eff = enabled_ ? tau : coast_tau;
      speed_[w] += (target - speed_[w]) * (1.0 - std::exp(-dt / tau_eff));
      angle_[w] += speed_[w] * dt;
    }
  }
  double speed(std::size_t w) const { return speed_[w]; }
  double angle(std::size_t w) const { return angle_[w]; }
  bool enabled() const { return enabled_; }
  const WheelArray& duty() const { return duty_; }

  double gain{25.0};      // rad/s at duty 1
  double tau{0.08};       // s
  double coast_tau{1.0};  // s, torque off
  double cpr{16384.0};
  uint32_t tick_offset{0};  // start the hardware counter anywhere (wrap tests)
  std::array<bool, kNumWheels> blocked{};

private:
  WheelArray duty_{};
  bool enabled_{false};
  std::array<double, kNumWheels> speed_{};
  std::array<double, kNumWheels> angle_{};
};

struct Rig {
  explicit Rig(const Config& c = Config{})
      : cfg(c),
        ecu_ep(bus.add_endpoint()),
        host_ep(bus.add_endpoint()),
        ecu(cfg, Hal{clock, plant, plant, ecu_ep}) {}

  // ---- scripted host ----
  bool send(can::Frame f) {
    if (tamper && !tamper(f)) {
      return false;  // dropped by the test
    }
    return host_ep.send(f);
  }
  void send_hb() { send(can::encode(can::HbHost{can::HostState::kActive}, hb_c.next())); }
  void send_cmd(float l, float r) { send(can::encode(can::WheelCmd{l, r, 0}, cmd_c.next())); }
  void send_mode(can::ModeRequest m) { send(can::encode(can::ModeReq{m}, mode_c.next())); }
  void send_estop(bool active, bool reset) {
    send(can::encode(can::EstopCmd{active, reset, can::EstopSource::kTest}, estop_c.next()));
  }

  // Advance `ms` milliseconds: host traffic, plant, ECU step, host receive.
  void run_ms(int ms) {
    for (int i = 0; i < ms; ++i) {
      if (hb_on && (t_ms % 50 == 0)) {
        send_hb();
      }
      if (stream_cmd && (t_ms % cmd_period_ms == 0)) {
        send_cmd(cmd[0], cmd[1]);
      }
      plant.advance(0.001);
      clock.t_us += 1000;
      ++t_ms;
      ecu.step();
      drain();
    }
  }

  // Run until `pred` holds or `max_ms` elapsed; returns elapsed ms or -1.
  int run_until(const std::function<bool()>& pred, int max_ms) {
    for (int i = 1; i <= max_ms; ++i) {
      run_ms(1);
      if (pred()) {
        return i;
      }
    }
    return -1;
  }

  void drain() {
    can::Frame f;
    while (host_ep.receive(f)) {
      ++host_rx;
      if (f.id == can::MsgInfo<can::WheelFb>::kId && can::decode(f, last_fb)) {
        ++fb_count;
        last_fb_frame = f;
      } else if (f.id == can::MsgInfo<can::EcuStatus>::kId) {
        can::decode(f, last_status);
      } else if (f.id == can::MsgInfo<can::EcuFault>::kId) {
        can::decode(f, last_fault);
        ++fault_frames;
      } else if (f.id == can::MsgInfo<can::HbEcu>::kId) {
        ++hb_rx;
      }
    }
  }

  // Bring the ECU to ENABLED with heartbeat and command stream running.
  void enable() {
    hb_on = true;
    run_ms(150);  // boot + first heartbeats
    send_mode(can::ModeRequest::kEnable);
    stream_cmd = true;
    run_ms(5);
  }

  Config cfg;
  FakeClock clock;
  TestPlant plant;
  can::MemoryBus bus;
  can::MemoryBus::Endpoint& ecu_ep;
  can::MemoryBus::Endpoint& host_ep;
  Ecu ecu;

  can::E2ECounter hb_c, cmd_c, mode_c, estop_c;
  std::function<bool(can::Frame&)> tamper;
  bool hb_on{false};
  bool stream_cmd{false};
  int cmd_period_ms{10};
  std::array<float, 2> cmd{0.0f, 0.0f};
  int64_t t_ms{0};

  uint64_t host_rx{0};
  uint64_t fb_count{0};
  uint64_t hb_rx{0};
  uint64_t fault_frames{0};
  can::WheelFb last_fb{};
  can::Frame last_fb_frame{};
  can::EcuStatus last_status{};
  can::EcuFault last_fault{};
};

}  // namespace amr::ecu::test
