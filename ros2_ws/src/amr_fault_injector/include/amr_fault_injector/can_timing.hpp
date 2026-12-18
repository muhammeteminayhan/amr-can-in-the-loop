// Bit-level length of classic CAN 2.0A data frames, including bit stuffing.
#pragma once

#include <cstdint>

#include "amr_can_protocol/frame.hpp"

namespace amr::fault_injector {

// CRC-15/CAN (poly 0x4599) over the unstuffed bits SOF..data.
uint16_t can_crc15(const uint8_t* bits, uint32_t count);

// Exact number of bits on the wire for this frame (11-bit ID, data frame): SOF..CRC
// with stuff bits, then CRC delimiter, ACK slot + delimiter, EOF (7) and the 3-bit
// intermission. 47 + 8*dlc + stuff bits.
uint32_t frame_bits(const can::Frame& frame);

// Bounds used for bus-load tables (Davis et al. 2007): 47 + 8n (+ worst-case stuffing).
constexpr uint32_t frame_bits_best(uint8_t dlc) {
  return 47u + 8u * dlc;
}
constexpr uint32_t frame_bits_worst(uint8_t dlc) {
  return 47u + 8u * dlc + (34u + 8u * dlc - 1u) / 4u;
}

}  // namespace amr::fault_injector
