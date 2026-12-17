// In-memory CAN bus for deterministic unit tests: every frame sent by one endpoint is
// delivered to all other endpoints (multi-drop, like a real bus), in order. Fixed-size
// queues, no allocation after construction, single-threaded.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "amr_can_protocol/frame.hpp"

namespace amr::can {

class MemoryBus {
public:
  static constexpr std::size_t kMaxEndpoints = 8;
  static constexpr std::size_t kQueueCapacity = 512;

  class Endpoint final : public CanBus {
  public:
    bool send(const Frame& frame) override;
    bool receive(Frame& frame) override;

    // A disconnected endpoint neither sends nor receives (cable pulled).
    void set_connected(bool connected) { connected_ = connected; }
    std::size_t pending() const { return count_; }
    uint64_t dropped() const { return dropped_; }
    uint64_t sent() const { return sent_; }

  private:
    friend class MemoryBus;
    bool push(const Frame& frame);

    MemoryBus* bus_{nullptr};
    std::array<Frame, kQueueCapacity> queue_{};
    std::size_t head_{0};
    std::size_t count_{0};
    uint64_t dropped_{0};
    uint64_t sent_{0};
    bool connected_{true};
  };

  MemoryBus() = default;
  MemoryBus(const MemoryBus&) = delete;
  MemoryBus& operator=(const MemoryBus&) = delete;

  // Returns the next free endpoint; aborts the test program if all are taken.
  Endpoint& add_endpoint();

  // Frames seen on the bus so far (for tests that count traffic).
  uint64_t total_frames() const { return total_frames_; }

private:
  void broadcast(const Endpoint& from, const Frame& frame);

  std::array<Endpoint, kMaxEndpoints> endpoints_{};
  std::size_t used_{0};
  uint64_t total_frames_{0};
};

}  // namespace amr::can
