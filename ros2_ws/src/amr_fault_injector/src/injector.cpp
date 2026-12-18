#include "amr_fault_injector/injector.hpp"

#include <algorithm>
#include <limits>

#include "amr_fault_injector/can_timing.hpp"

namespace amr::fault_injector {

namespace {

constexpr uint64_t kNever = std::numeric_limits<uint64_t>::max();
// A held (reordered) frame is released after this long even if nothing follows it.
constexpr uint64_t kReorderHoldMaxNs = 50'000'000;

Direction direction_from(Side from) {
  return from == Side::kHost ? Direction::kHostToEcu : Direction::kEcuToHost;
}
Side other(Side s) {
  return s == Side::kHost ? Side::kEcu : Side::kHost;
}
std::size_t idx(FaultType t) {
  return static_cast<std::size_t>(t);
}

}  // namespace

Injector::Injector(Scenario scenario, uint64_t t0_ns)
    : scenario_(std::move(scenario)), t0_ns_(t0_ns), rng_(scenario_.seed), now_ns_(t0_ns) {
  flood_next_ns_.assign(scenario_.faults.size(), kNever);
  for (std::size_t i = 0; i < scenario_.faults.size(); ++i) {
    const auto& r = scenario_.faults[i];
    if (r.type == FaultType::kFlood) {
      flood_next_ns_[i] = t0_ns_ + r.start_ns;
    }
  }
  bus_queue_.reserve(256);
}

double Injector::uniform() {
  return static_cast<double>(rng_() >> 11) * 0x1.0p-53;
}

void Injector::on_rx(Side from, const can::Frame& frame_in, uint64_t now_ns) {
  ++stats_.received[static_cast<std::size_t>(from)];
  const Direction d = direction_from(from);
  const Side to = other(from);
  const uint64_t t_rel = now_ns >= t0_ns_ ? now_ns - t0_ns_ : 0;
  const uint32_t id = frame_in.id & 0x7FFu;
  auto applies = [&](const FaultRule& r, FaultType t) {
    return r.type == t && r.active(t_rel) && r.matches(d, id);
  };

  for (const auto& r : scenario_.faults) {
    if (applies(r, FaultType::kCut) && roll(r.probability)) {
      ++stats_.applied[idx(FaultType::kCut)];
      return;
    }
  }

  can::Frame frame = frame_in;
  const auto key = std::make_pair(static_cast<uint8_t>(d), id);
  bool replayed = false;
  bool remember = false;
  for (const auto& r : scenario_.faults) {
    if (r.type != FaultType::kStuck || !r.matches(d, id)) {
      continue;
    }
    remember = true;
    if (!replayed && r.active(t_rel)) {
      if (auto it = last_.find(key); it != last_.end()) {
        frame = it->second;  // the sender repeats its old frame (stale data, same counter)
        frame.timestamp_ns = frame_in.timestamp_ns;
        replayed = true;
        ++stats_.applied[idx(FaultType::kStuck)];
      }
    }
  }
  if (remember && !replayed) {
    last_[key] = frame_in;
  }

  for (const auto& r : scenario_.faults) {
    if (applies(r, FaultType::kDrop) && roll(r.probability)) {
      ++stats_.applied[idx(FaultType::kDrop)];
      return;
    }
  }
  for (const auto& r : scenario_.faults) {
    if (applies(r, FaultType::kCorrupt) && frame.dlc > 0 && roll(r.probability)) {
      const auto bit = static_cast<uint32_t>(rng_() % (uint64_t{8} * frame.dlc));
      frame.data[bit / 8u] = static_cast<uint8_t>(frame.data[bit / 8u] ^ (1u << (bit % 8u)));
      ++stats_.applied[idx(FaultType::kCorrupt)];
    }
  }
  uint64_t release = now_ns;
  for (const auto& r : scenario_.faults) {
    if (applies(r, FaultType::kDelay) && roll(r.probability)) {
      const double jitter = (2.0 * uniform() - 1.0) * static_cast<double>(r.jitter_ns);
      const double delay = std::max(0.0, static_cast<double>(r.delay_ns) + jitter);
      release += static_cast<uint64_t>(delay);
      ++stats_.applied[idx(FaultType::kDelay)];
    }
  }
  int copies = 1;
  for (const auto& r : scenario_.faults) {
    if (applies(r, FaultType::kDuplicate) && roll(r.probability)) {
      copies = 2;
      ++stats_.applied[idx(FaultType::kDuplicate)];
    }
  }
  Held& held = held_[static_cast<std::size_t>(d == Direction::kHostToEcu ? 0 : 1)];
  if (!held.valid) {
    for (const auto& r : scenario_.faults) {
      if (applies(r, FaultType::kReorder) && roll(r.probability)) {
        held.valid = true;
        held.item = Pending{release, 0, to, false, frame};
        held.since_ns = now_ns;
        ++stats_.applied[idx(FaultType::kReorder)];
        return;  // goes out after the next frame of this direction
      }
    }
  }
  for (int c = 0; c < copies; ++c) {
    enqueue(to, frame, release, false);
  }
  if (held.valid) {
    held.valid = false;
    enqueue(held.item.to, held.item.frame, std::max(held.item.release_ns, release), false);
  }
}

void Injector::enqueue(Side to, const can::Frame& f, uint64_t release_ns, bool flood) {
  pending_.push(Pending{release_ns, seq_++, to, flood, f});
}

uint64_t Injector::next_flood_ns() const {
  uint64_t t = kNever;
  for (uint64_t n : flood_next_ns_) {
    t = std::min(t, n);
  }
  return t;
}

uint64_t Injector::next_event_ns() const {
  uint64_t t = pending_.empty() ? kNever : pending_.top().release_ns;
  t = std::min(t, next_flood_ns());
  if (busy_) {
    t = std::min(t, tx_end_ns_);
  }
  for (const auto& h : held_) {
    if (h.valid) {
      t = std::min(t, h.since_ns + kReorderHoldMaxNs);
    }
  }
  return t;
}

void Injector::deliver(const Pending& p, FrameSink& sink) {
  if (p.flood) {
    sink.deliver(Side::kHost, p.frame);
    sink.deliver(Side::kEcu, p.frame);
    ++stats_.delivered[0];
    ++stats_.delivered[1];
  } else {
    sink.deliver(p.to, p.frame);
    ++stats_.delivered[static_cast<std::size_t>(p.to)];
  }
}

void Injector::release_to_bus(const Pending& p, FrameSink& sink) {
  if (!scenario_.bus_model) {
    deliver(p, sink);
    return;
  }
  bus_queue_.emplace_back(p, now_ns_);
  stats_.queue_len_max = std::max(stats_.queue_len_max, bus_queue_.size());
}

void Injector::start_transmission(uint64_t at_ns) {
  // Arbitration: the lowest identifier wins; equal IDs in arrival order.
  auto best = bus_queue_.begin();
  for (auto it = bus_queue_.begin(); it != bus_queue_.end(); ++it) {
    const auto& a = it->first;
    const auto& b = best->first;
    if ((a.frame.id & 0x7FFu) < (b.frame.id & 0x7FFu) ||
        ((a.frame.id & 0x7FFu) == (b.frame.id & 0x7FFu) && a.seq < b.seq)) {
      best = it;
    }
  }
  on_wire_ = best->first;
  const uint64_t waited = at_ns - best->second;
  *best = bus_queue_.back();
  bus_queue_.pop_back();

  const uint64_t duration =
      static_cast<uint64_t>(frame_bits(on_wire_.frame)) * 1'000'000'000ull / scenario_.bitrate;
  busy_ = true;
  tx_end_ns_ = at_ns + duration;
  stats_.bus_busy_ns += duration;
  stats_.queue_delay_max_ns = std::max(stats_.queue_delay_max_ns, waited);
  stats_.queue_delay_sum_ns += waited;
  ++stats_.transmitted;
}

void Injector::finish_transmission(FrameSink& sink) {
  busy_ = false;
  deliver(on_wire_, sink);
}

void Injector::advance(uint64_t now_ns, FrameSink& sink) {
  for (auto& h : held_) {
    if (h.valid && now_ns >= h.since_ns + kReorderHoldMaxNs) {
      h.valid = false;
      enqueue(h.item.to, h.item.frame, std::max(h.item.release_ns, h.since_ns), false);
    }
  }
  while (true) {
    const uint64_t t_pending = pending_.empty() ? kNever : pending_.top().release_ns;
    const uint64_t t_flood = next_flood_ns();
    const uint64_t t_done = busy_ ? tx_end_ns_ : kNever;
    const uint64_t t = std::min({t_pending, t_flood, t_done});
    // Everything that arrived up to now_ns_ is queued: the idle bus starts the winner.
    if (!busy_ && !bus_queue_.empty() && t > now_ns_) {
      start_transmission(now_ns_);
      continue;
    }
    if (t > now_ns) {
      break;
    }
    now_ns_ = std::max(now_ns_, t);
    if (t == t_done) {
      finish_transmission(sink);
    } else if (t == t_pending) {
      Pending p = pending_.top();
      pending_.pop();
      release_to_bus(p, sink);
    } else {
      for (std::size_t i = 0; i < flood_next_ns_.size(); ++i) {
        if (flood_next_ns_[i] != t) {
          continue;
        }
        const auto& r = scenario_.faults[i];
        can::Frame f{};
        f.id = r.flood_id;
        f.dlc = r.flood_dlc;
        ++stats_.flood_frames;
        ++stats_.applied[idx(FaultType::kFlood)];
        release_to_bus(Pending{t, seq_++, Side::kHost, true, f}, sink);
        const auto period = static_cast<uint64_t>(1e9 / r.flood_rate_hz);
        const uint64_t next = t + std::max<uint64_t>(period, 1);
        flood_next_ns_[i] = (r.end_ns == kForever || next < t0_ns_ + r.end_ns) ? next : kNever;
      }
    }
  }
  now_ns_ = std::max(now_ns_, now_ns);
}

double Injector::bus_load(uint64_t now_ns) const {
  if (now_ns <= t0_ns_) {
    return 0.0;
  }
  return static_cast<double>(stats_.bus_busy_ns) / static_cast<double>(now_ns - t0_ns_);
}

}  // namespace amr::fault_injector
