// Needs vcan0 (sudo bash scripts/vcan_up.sh). Skips otherwise, unless AMR_REQUIRE_VCAN=1.
#include <gtest/gtest.h>

#include <cerrno>
#include <chrono>
#include <thread>

#include "amr_can_io/socketcan_bus.hpp"
#include "amr_can_io/vcan_test_util.hpp"
#include "amr_can_protocol/messages.hpp"

using amr::can::Frame;
using amr::can::SocketCanBus;

namespace {
bool receive_within(SocketCanBus& bus, Frame& f, std::chrono::milliseconds timeout) {
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    if (bus.receive(f)) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  return false;
}
}  // namespace

TEST(SocketCan, MissingInterfaceReportsEnodev) {
  SocketCanBus bus;
  EXPECT_EQ(bus.open("amrnope0"), ENODEV);
  EXPECT_FALSE(bus.is_open());
  Frame f;
  EXPECT_FALSE(bus.send(f));
  EXPECT_FALSE(bus.receive(f));
}

TEST(SocketCan, FrameTravelsBetweenSocketsWithTimestamp) {
  AMR_REQUIRE_VCAN_OR_SKIP("vcan0");
  SocketCanBus tx;
  SocketCanBus rx;
  ASSERT_EQ(tx.open("vcan0"), 0);
  ASSERT_EQ(rx.open("vcan0"), 0);
  const Frame sent = amr::can::encode(amr::can::WheelCmd{0.5f, -0.5f, 0}, 3);
  ASSERT_TRUE(tx.send(sent));
  Frame got;
  ASSERT_TRUE(receive_within(rx, got, std::chrono::milliseconds(200)));
  EXPECT_EQ(got.id, sent.id);
  EXPECT_EQ(got.dlc, sent.dlc);
  EXPECT_EQ(got.data, sent.data);
  EXPECT_GT(got.timestamp_ns, 0u);
  Frame own;
  EXPECT_FALSE(tx.receive(own)) << "own frames are not received by default";
}

TEST(SocketCan, ReceiveOnEmptySocketReturnsImmediately) {
  AMR_REQUIRE_VCAN_OR_SKIP("vcan0");
  SocketCanBus rx;
  ASSERT_EQ(rx.open("vcan0"), 0);
  Frame f;
  while (rx.receive(f)) {
  }
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < 1000; ++i) {
    rx.receive(f);
  }
  const auto dt = std::chrono::steady_clock::now() - t0;
  // 1000 empty non-blocking polls: microseconds each, never a blocking wait.
  EXPECT_LT(std::chrono::duration_cast<std::chrono::milliseconds>(dt).count(), 50);
}

TEST(SocketCan, FilterDropsOtherIds) {
  AMR_REQUIRE_VCAN_OR_SKIP("vcan0");
  amr::can::SocketCanOptions opt;
  opt.filters[0] = {0x180, 0x7FF};
  opt.num_filters = 1;
  SocketCanBus rx;
  ASSERT_EQ(rx.open("vcan0", opt), 0);
  SocketCanBus tx;
  ASSERT_EQ(tx.open("vcan0"), 0);
  ASSERT_TRUE(tx.send(amr::can::encode(amr::can::WheelCmd{}, 0)));  // 0x100, filtered
  ASSERT_TRUE(tx.send(amr::can::encode(amr::can::WheelFb{}, 0)));   // 0x180, passes
  Frame got;
  ASSERT_TRUE(receive_within(rx, got, std::chrono::milliseconds(200)));
  EXPECT_EQ(got.id, 0x180u);
}
