// Periodic transmission from a loop that runs on its own, coarser tick: the 10 ms
// write() cycle of ros2_control, a 10 ms timer. Header-only, no heap; time in any unit.
//
// The obvious rule, "send when `period` has passed since the last send", rounds every
// interval up to a whole tick and lets the error add up. From a 10 ms loop with a
// little jitter, a 50 ms frame then goes out every 50 or 60 ms (seen on the bus in the
// recorded session, test/fixtures/README.md). This schedule keeps the due times on a
// fixed grid (previous due time + period) and sends up to `early` before a due time, so
// jitter around it does not cost a whole tick. With a tick P <= 2 * early, every
// interval is period +- P and the mean interval is exactly `period`. After a stall
// longer than one period the grid restarts at the next send: no burst of catch-up
// frames.
#pragma once

#include <cstdint>

namespace amr::can {

class TxSchedule {
public:
  // `early` must be below `period`; a larger value is cut to half a period.
  constexpr TxSchedule(uint64_t period, uint64_t early)
      : period_(period), early_(early < period ? early : period / 2u) {}

  // True if a frame is due at `now` (the first call always is): the caller sends it.
  constexpr bool due(uint64_t now) {
    if (!started_) {
      sent_at(now);
      return true;
    }
    if (now + early_ < next_) {
      return false;
    }
    next_ += period_;
    if (next_ <= now) {  // more than one period late: restart the grid
      next_ = now + period_;
    }
    return true;
  }

  // A frame went out at `now` outside the schedule (an event frame sent at once):
  // the next periodic one is due one period later.
  constexpr void sent_at(uint64_t now) {
    started_ = true;
    next_ = now + period_;
  }

  // The next due() is due at once and starts a new grid.
  constexpr void reset() { started_ = false; }

  constexpr uint64_t period() const { return period_; }

private:
  uint64_t period_;
  uint64_t early_;
  uint64_t next_{0};
  bool started_{false};
};

}  // namespace amr::can
