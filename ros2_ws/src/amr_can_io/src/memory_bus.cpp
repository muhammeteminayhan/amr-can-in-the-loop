#include "amr_can_io/memory_bus.hpp"

#include <cstdlib>

namespace amr::can {

MemoryBus::Endpoint& MemoryBus::add_endpoint() {
  if (used_ >= kMaxEndpoints) {
    std::abort();
  }
  Endpoint& ep = endpoints_[used_++];
  ep.bus_ = this;
  return ep;
}

void MemoryBus::broadcast(const Endpoint& from, const Frame& frame) {
  ++total_frames_;
  for (std::size_t i = 0; i < used_; ++i) {
    Endpoint& ep = endpoints_[i];
    if (&ep != &from && ep.connected_) {
      ep.push(frame);
    }
  }
}

bool MemoryBus::Endpoint::push(const Frame& frame) {
  if (count_ == kQueueCapacity) {
    ++dropped_;
    return false;
  }
  queue_[(head_ + count_) % kQueueCapacity] = frame;
  ++count_;
  return true;
}

bool MemoryBus::Endpoint::send(const Frame& frame) {
  if (bus_ == nullptr || !connected_) {
    return false;
  }
  ++sent_;
  bus_->broadcast(*this, frame);
  return true;
}

bool MemoryBus::Endpoint::receive(Frame& frame) {
  if (count_ == 0) {
    return false;
  }
  frame = queue_[head_];
  head_ = (head_ + 1) % kQueueCapacity;
  --count_;
  return true;
}

}  // namespace amr::can
