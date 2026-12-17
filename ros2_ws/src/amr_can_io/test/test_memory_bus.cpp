#include <gtest/gtest.h>

#include "amr_can_io/memory_bus.hpp"

using amr::can::Frame;
using amr::can::MemoryBus;

namespace {
Frame frame(uint32_t id, uint8_t b0) {
  Frame f;
  f.id = id;
  f.dlc = 1;
  f.data[0] = b0;
  return f;
}
}  // namespace

TEST(MemoryBus, BroadcastsToAllOtherEndpointsInOrder) {
  MemoryBus bus;
  auto& a = bus.add_endpoint();
  auto& b = bus.add_endpoint();
  auto& c = bus.add_endpoint();
  ASSERT_TRUE(a.send(frame(0x100, 1)));
  ASSERT_TRUE(a.send(frame(0x101, 2)));
  Frame f;
  EXPECT_FALSE(a.receive(f)) << "sender must not see its own frame";
  for (auto* ep : {&b, &c}) {
    ASSERT_TRUE(ep->receive(f));
    EXPECT_EQ(f.id, 0x100u);
    ASSERT_TRUE(ep->receive(f));
    EXPECT_EQ(f.id, 0x101u);
    EXPECT_FALSE(ep->receive(f));
  }
  EXPECT_EQ(bus.total_frames(), 2u);
}

TEST(MemoryBus, OverflowDropsAndCounts) {
  MemoryBus bus;
  auto& a = bus.add_endpoint();
  auto& b = bus.add_endpoint();
  for (std::size_t i = 0; i < MemoryBus::kQueueCapacity + 10; ++i) {
    a.send(frame(0x200, static_cast<uint8_t>(i)));
  }
  EXPECT_EQ(b.pending(), MemoryBus::kQueueCapacity);
  EXPECT_EQ(b.dropped(), 10u);
  Frame f;
  ASSERT_TRUE(b.receive(f));
  EXPECT_EQ(f.data[0], 0) << "oldest frames are kept, newest dropped (like a full socket buffer)";
}

TEST(MemoryBus, DisconnectedEndpointIsSilentBothWays) {
  MemoryBus bus;
  auto& a = bus.add_endpoint();
  auto& b = bus.add_endpoint();
  b.set_connected(false);
  EXPECT_TRUE(a.send(frame(0x1, 0)));
  EXPECT_FALSE(b.send(frame(0x2, 0)));
  Frame f;
  EXPECT_FALSE(b.receive(f));
  EXPECT_FALSE(a.receive(f));
}
