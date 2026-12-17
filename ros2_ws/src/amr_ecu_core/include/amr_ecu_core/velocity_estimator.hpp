// Wheel speed from encoder counts: difference over a window of N samples
// (fixed-size ring buffer, no allocation). A longer window means less quantisation
// noise and more delay: at 16384 cpr and 1 kHz, one count per 10 ms is 0.038 rad/s.
#pragma once

#include <array>
#include <cstdint>

namespace amr::ecu {

class VelocityEstimator {
public:
  static constexpr uint32_t kMaxWindow = 64;

  VelocityEstimator(uint32_t cpr, uint32_t window)
      : rad_per_count_(6.28318530718f / static_cast<float>(cpr)),
        window_(window < 1 ? 1 : (window > kMaxWindow ? kMaxWindow : window)) {}

  void reset() { count_ = 0; }

  // `ticks` is a free-running counter (wraps at 2^32).
  float update(uint64_t t_us, uint32_t ticks) {
    times_[head_] = t_us;
    ticks_[head_] = ticks;
    const uint32_t newest = head_;
    head_ = (head_ + 1) % (kMaxWindow + 1);
    if (count_ < kMaxWindow + 1) {
      ++count_;
    }
    if (count_ < 2) {
      velocity_ = 0.0f;
      return velocity_;
    }
    const uint32_t span = count_ - 1 < window_ ? count_ - 1 : window_;
    const uint32_t oldest = (newest + kMaxWindow + 1 - span) % (kMaxWindow + 1);
    const auto dticks = static_cast<int32_t>(ticks - ticks_[oldest]);
    const uint64_t dt = t_us - times_[oldest];
    velocity_ = dt == 0
                    ? 0.0f
                    : static_cast<float>(dticks) * rad_per_count_ * 1e6f / static_cast<float>(dt);
    return velocity_;
  }

  float velocity() const { return velocity_; }

private:
  float rad_per_count_;
  uint32_t window_;
  std::array<uint64_t, kMaxWindow + 1> times_{};
  std::array<uint32_t, kMaxWindow + 1> ticks_{};
  uint32_t head_{0};
  uint32_t count_{0};
  float velocity_{0.0f};
};

}  // namespace amr::ecu
