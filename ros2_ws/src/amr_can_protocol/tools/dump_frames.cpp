// Encodes a fixed set of messages with the C++/generated-C codec and prints them in
// `candump -L` format. test/test_dbc.py decodes the output with cantools and checks
// every signal, which cross-checks the generated C code against the DBC.
#include <cstdio>

#include "amr_can_protocol/messages.hpp"

namespace {

void print(const amr::can::Frame& f, double t) {
  std::printf("(%.6f) vcan0 %03X#", t, static_cast<unsigned>(f.id));
  for (unsigned i = 0; i < f.dlc; ++i) {
    std::printf("%02X", static_cast<unsigned>(f.data[i]));
  }
  std::printf("\n");
}

}  // namespace

int main() {
  using namespace amr::can;  // NOLINT(google-build-using-namespace)
  double t = 1.0;
  print(encode(EstopCmd{true, false, EstopSource::kSupervisor}, 3), t += 0.01);
  print(encode(EcuFault{EcuState::kFault, FaultCode::kCmdTimeout, 7}, 4), t += 0.01);
  print(encode(ModeReq{ModeRequest::kEnable}, 5), t += 0.01);
  print(encode(WheelCmd{1.234f, -5.678f, 0}, 6), t += 0.01);
  print(encode(WheelFb{9, 65530, 12, 40000}, 7), t += 0.01);
  print(encode(EcuStatus{EcuState::kEnabled, FaultCode::kNone, 0x22, 0.5f, -0.25f, 1, 2}, 8),
        t += 0.01);
  print(encode(HbHost{HostState::kActive}, 9), t += 0.01);
  print(encode(HbEcu{EcuState::kReady}, 10), t += 0.01);
  return 0;
}
