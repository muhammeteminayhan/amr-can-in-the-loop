#include "amr_can_io/socketcan_bus.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <ctime>

namespace amr::can {

SocketCanBus::~SocketCanBus() {
  close();
}

int SocketCanBus::open(const std::string& ifname, const SocketCanOptions& options) {
  close();
  if (ifname.empty() || ifname.size() >= IFNAMSIZ) {
    return EINVAL;
  }
  const int fd = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (fd < 0) {
    return errno;
  }
  auto fail = [fd](int err) {
    ::close(fd);
    return err;
  };

  const int own = options.receive_own_messages ? 1 : 0;
  if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &own, sizeof(own)) != 0) {
    return fail(errno);
  }
  // Error frames (bus-off, controller problems) are counted, not delivered as data.
  const can_err_mask_t err_mask = CAN_ERR_MASK;
  if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &err_mask, sizeof(err_mask)) != 0) {
    return fail(errno);
  }
  if (options.num_filters > 0) {
    std::array<can_filter, 8> f{};
    const std::size_t n = options.num_filters < f.size() ? options.num_filters : f.size();
    for (std::size_t i = 0; i < n; ++i) {
      f[i].can_id = options.filters[i].id;
      f[i].can_mask = options.filters[i].mask;
    }
    if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, f.data(),
                     static_cast<socklen_t>(n * sizeof(can_filter))) != 0) {
      return fail(errno);
    }
  }
  if (options.rcvbuf_bytes > 0 &&
      ::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &options.rcvbuf_bytes, sizeof(int)) != 0) {
    return fail(errno);
  }
  if (options.sndbuf_bytes > 0 &&
      ::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &options.sndbuf_bytes, sizeof(int)) != 0) {
    return fail(errno);
  }
  if (options.timestamps) {
    const int on = 1;
    if (::setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof(on)) != 0) {
      return fail(errno);
    }
  }

  ifreq ifr{};
  std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
  if (::ioctl(fd, SIOCGIFINDEX, &ifr) != 0) {
    return fail(errno);
  }
  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
    return fail(errno);
  }

  fd_ = fd;
  timestamps_ = options.timestamps;
  ifname_ = ifname;
  stats_ = SocketCanStats{};
  return 0;
}

void SocketCanBus::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SocketCanBus::send(const Frame& frame) {
  if (fd_ < 0 || frame.dlc > CAN_MAX_DLEN) {
    ++stats_.tx_error;
    return false;
  }
  can_frame cf{};
  cf.can_id = frame.id;  // includes CAN_EFF_FLAG for extended ids
  cf.can_dlc = frame.dlc;
  std::memcpy(cf.data, frame.data.data(), frame.dlc);
  const ssize_t n = ::send(fd_, &cf, sizeof(cf), MSG_DONTWAIT);
  if (n == static_cast<ssize_t>(sizeof(cf))) {
    ++stats_.tx_ok;
    return true;
  }
  stats_.last_errno = errno;
  if (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS) {
    ++stats_.tx_would_block;
  } else {
    ++stats_.tx_error;
  }
  return false;
}

bool SocketCanBus::receive(Frame& frame) {
  if (fd_ < 0) {
    return false;
  }
  // Bounded: skip at most a few error frames per call so the call stays O(1).
  for (int attempt = 0; attempt < 4; ++attempt) {
    can_frame cf{};
    iovec iov{&cf, sizeof(cf)};
    alignas(cmsghdr) std::array<char, CMSG_SPACE(sizeof(timespec))> ctrl{};
    msghdr msg{};
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = timestamps_ ? ctrl.data() : nullptr;
    msg.msg_controllen = timestamps_ ? ctrl.size() : 0;

    const ssize_t n = ::recvmsg(fd_, &msg, MSG_DONTWAIT);
    if (n < 0) {
      if (errno != EAGAIN && errno != EWOULDBLOCK) {
        stats_.last_errno = errno;
      }
      return false;
    }
    if (n != static_cast<ssize_t>(sizeof(cf))) {
      continue;  // CAN FD or truncated: not part of this protocol
    }
    if ((cf.can_id & CAN_ERR_FLAG) != 0) {
      ++stats_.rx_error_frames;
      continue;
    }
    frame.id = cf.can_id & (CAN_EFF_FLAG | CAN_EFF_MASK);
    if ((cf.can_id & CAN_EFF_FLAG) == 0) {
      frame.id &= CAN_SFF_MASK;
    }
    frame.dlc = cf.can_dlc > CAN_MAX_DLEN ? CAN_MAX_DLEN : cf.can_dlc;
    frame.data = {};
    std::memcpy(frame.data.data(), cf.data, frame.dlc);
    frame.timestamp_ns = 0;
    if (timestamps_) {
      for (cmsghdr* c = CMSG_FIRSTHDR(&msg); c != nullptr; c = CMSG_NXTHDR(&msg, c)) {
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS) {
          timespec ts{};
          std::memcpy(&ts, CMSG_DATA(c), sizeof(ts));
          frame.timestamp_ns =
              static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
        }
      }
    }
    ++stats_.rx_ok;
    return true;
  }
  return false;
}

bool can_interface_up(const std::string& ifname) {
  if (ifname.empty() || ifname.size() >= IFNAMSIZ) {
    return false;
  }
  const int fd = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
  if (fd < 0) {
    return false;
  }
  ifreq ifr{};
  std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
  const bool ok = ::ioctl(fd, SIOCGIFFLAGS, &ifr) == 0 && (ifr.ifr_flags & IFF_UP) != 0;
  ::close(fd);
  return ok;
}

}  // namespace amr::can
