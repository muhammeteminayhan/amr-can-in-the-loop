// Linux SocketCAN (CAN_RAW) transport. The socket is non-blocking: send() and
// receive() never wait, so they can be called from a real-time loop. Receive
// timestamps come from the kernel (SO_TIMESTAMPNS, CLOCK_REALTIME).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

#include "amr_can_protocol/frame.hpp"

namespace amr::can {

// Linux encodes "extended frame" in bit 31 of can_id; Frame::id uses the same bit.
constexpr uint32_t kExtendedIdFlag = 0x80000000u;

struct SocketCanFilter {
  uint32_t id;
  uint32_t mask;
};

struct SocketCanOptions {
  bool receive_own_messages{false};
  bool timestamps{true};
  int rcvbuf_bytes{0};  // 0 = kernel default
  int sndbuf_bytes{0};
  // Up to 8 acceptance filters; empty = receive everything.
  std::array<SocketCanFilter, 8> filters{};
  std::size_t num_filters{0};
};

struct SocketCanStats {
  uint64_t tx_ok{0};
  uint64_t tx_would_block{0};  // EAGAIN / ENOBUFS: queue full, frame not sent
  uint64_t tx_error{0};
  uint64_t rx_ok{0};
  uint64_t rx_error_frames{0};
  int last_errno{0};
};

class SocketCanBus final : public CanBus {
public:
  SocketCanBus() = default;
  ~SocketCanBus() override;
  SocketCanBus(const SocketCanBus&) = delete;
  SocketCanBus& operator=(const SocketCanBus&) = delete;

  // Opens and binds the interface. Returns 0 or an errno value (ENODEV if the
  // interface does not exist). Not real-time safe: call during configuration.
  int open(const std::string& ifname, const SocketCanOptions& options = {});
  void close();
  bool is_open() const { return fd_ >= 0; }
  int fd() const { return fd_; }
  const std::string& ifname() const { return ifname_; }

  bool send(const Frame& frame) override;
  bool receive(Frame& frame) override;

  const SocketCanStats& stats() const { return stats_; }

private:
  int fd_{-1};
  bool timestamps_{false};
  std::string ifname_;
  SocketCanStats stats_{};
};

// True if the network interface exists and is up (e.g. "vcan0").
bool can_interface_up(const std::string& ifname);

}  // namespace amr::can
