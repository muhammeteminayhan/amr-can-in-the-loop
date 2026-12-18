#include "amr_fault_injector/can_timing.hpp"

#include <array>

namespace amr::fault_injector {

uint16_t can_crc15(const uint8_t* bits, uint32_t count) {
  uint32_t crc = 0;
  for (uint32_t i = 0; i < count; ++i) {
    const bool next = ((crc >> 14u) & 1u) != static_cast<uint32_t>(bits[i]);
    crc = (crc << 1u) & 0x7FFFu;
    if (next) {
      crc ^= 0x4599u;
    }
  }
  return static_cast<uint16_t>(crc);
}

uint32_t frame_bits(const can::Frame& frame) {
  const uint8_t dlc = frame.dlc > 8 ? 8 : frame.dlc;
  // SOF(1) ID(11) RTR(1) IDE(1) r0(1) DLC(4) DATA(8n) CRC(15): at most 98 bits.
  std::array<uint8_t, 98> bits{};
  uint32_t n = 0;
  auto put = [&](uint32_t value, uint32_t width) {
    for (uint32_t b = width; b-- > 0;) {
      bits[n++] = static_cast<uint8_t>((value >> b) & 1u);
    }
  };
  put(0, 1);                   // SOF (dominant)
  put(frame.id & 0x7FFu, 11);  // identifier
  put(0, 1);                   // RTR: data frame
  put(0, 1);                   // IDE: standard
  put(0, 1);                   // r0
  put(dlc, 4);
  for (uint8_t i = 0; i < dlc; ++i) {
    put(frame.data[i], 8);
  }
  put(can_crc15(bits.data(), n), 15);

  // A stuff bit follows every run of 5 equal bits; it counts as the start of the next
  // run (it is the opposite level).
  uint32_t stuff = 0;
  uint32_t run = 1;
  uint8_t level = bits[0];
  for (uint32_t i = 1; i < n; ++i) {
    if (bits[i] == level) {
      if (++run == 5) {
        ++stuff;
        level = static_cast<uint8_t>(level ^ 1u);  // the stuff bit
        run = 1;
      }
    } else {
      level = bits[i];
      run = 1;
    }
  }
  return n + stuff + 13u;  // CRC delimiter, ACK slot, ACK delimiter, EOF(7), IFS(3)
}

}  // namespace amr::fault_injector
