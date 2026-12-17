// gtest helper: tests that need a vcan interface skip when it is missing, unless
// AMR_REQUIRE_VCAN=1 (set by `make test-vcan` and the CI vcan job) turns the skip
// into a failure.
#pragma once

#include <gtest/gtest.h>

#include <cstdlib>
#include <cstring>

#include "amr_can_io/socketcan_bus.hpp"

#define AMR_REQUIRE_VCAN_OR_SKIP(ifname)                                           \
  do {                                                                             \
    if (!amr::can::can_interface_up(ifname)) {                                     \
      const char* req = std::getenv("AMR_REQUIRE_VCAN");                           \
      if (req != nullptr && std::strcmp(req, "1") == 0) {                          \
        FAIL() << (ifname) << " is not up (AMR_REQUIRE_VCAN=1)";                   \
      }                                                                            \
      GTEST_SKIP() << (ifname) << " is not up; run: sudo bash scripts/vcan_up.sh"; \
    }                                                                              \
  } while (0)
