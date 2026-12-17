#include "amr_can_protocol/e2e.hpp"

#include <array>

namespace amr::can {
namespace {

constexpr uint8_t kPoly = 0x1D;

constexpr std::array<uint8_t, 256> make_table() {
  std::array<uint8_t, 256> table{};
  for (unsigned i = 0; i < 256; ++i) {
    auto crc = static_cast<uint8_t>(i);
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80u) != 0 ? static_cast<uint8_t>((crc << 1) ^ kPoly)
                               : static_cast<uint8_t>(crc << 1);
    }
    table[i] = crc;
  }
  return table;
}

constexpr std::array<uint8_t, 256> kTable = make_table();

uint8_t crc8_update(uint8_t crc, const uint8_t* data, std::size_t len) {
  for (std::size_t i = 0; i < len; ++i) {
    crc = kTable[static_cast<uint8_t>(crc ^ data[i])];
  }
  return crc;
}

}  // namespace

uint8_t crc8_sae_j1850(const uint8_t* data, std::size_t len) {
  return static_cast<uint8_t>(crc8_update(0xFF, data, len) ^ 0xFFu);
}

uint8_t e2e_crc(uint32_t data_id, const uint8_t* payload, uint8_t dlc) {
  const std::array<uint8_t, 2> id{static_cast<uint8_t>(data_id & 0xFFu),
                                  static_cast<uint8_t>((data_id >> 8) & 0xFFu)};
  uint8_t crc = crc8_update(0xFF, id.data(), id.size());
  if (dlc > 1) {
    crc = crc8_update(crc, payload + 1, static_cast<std::size_t>(dlc - 1));
  }
  return static_cast<uint8_t>(crc ^ 0xFFu);
}

void e2e_protect(Frame& frame, uint8_t counter) {
  frame.data[1] = static_cast<uint8_t>((frame.data[1] & 0xF0u) | (counter & 0x0Fu));
  frame.data[0] = e2e_crc(frame.id, frame.data.data(), frame.dlc);
}

E2EStatus E2EReceiver::check(const Frame& frame) {
  if (frame.dlc != dlc_) {
    return E2EStatus::kWrongLength;
  }
  if (e2e_crc(data_id_, frame.data.data(), frame.dlc) != frame.data[0]) {
    return E2EStatus::kWrongCrc;
  }
  const uint8_t counter = e2e_counter(frame);
  if (!has_reference_) {
    has_reference_ = true;
    last_counter_ = counter;
    return E2EStatus::kInitial;
  }
  const auto delta = static_cast<uint8_t>((counter - last_counter_) & 0x0Fu);
  if (delta == 0) {
    return E2EStatus::kRepeated;  // keep the reference: a stuck sender stays rejected
  }
  last_counter_ = counter;
  if (delta == 1) {
    return E2EStatus::kOk;
  }
  if (delta <= max_delta_) {
    return E2EStatus::kOkSomeLost;
  }
  return E2EStatus::kWrongSequence;
}

const char* to_string(E2EStatus s) {
  switch (s) {
    case E2EStatus::kOk:
      return "OK";
    case E2EStatus::kOkSomeLost:
      return "OK_SOME_LOST";
    case E2EStatus::kInitial:
      return "INITIAL";
    case E2EStatus::kRepeated:
      return "REPEATED";
    case E2EStatus::kWrongSequence:
      return "WRONG_SEQUENCE";
    case E2EStatus::kWrongCrc:
      return "WRONG_CRC";
    case E2EStatus::kWrongLength:
      return "WRONG_LENGTH";
  }
  return "?";
}

}  // namespace amr::can
