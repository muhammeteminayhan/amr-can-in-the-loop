# Every ROS command runs through scripts/ws_exec.sh: a clean shell that sources
# only /opt/ros/humble (+ this workspace), with ROS_DOMAIN_ID=42.
SHELL := /bin/bash
.SHELLFLAGS := -e -o pipefail -c
REPO := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
WS   := $(REPO)/ros2_ws
X    := $(REPO)/scripts/ws_exec.sh
JOBS ?= $(shell nproc)
BUILD_TYPE ?= RelWithDebInfo
PKGS ?=
SKIP_PKGS ?=
SKIP_SEL := $(if $(SKIP_PKGS),--packages-skip $(SKIP_PKGS),)
PKG_SEL := $(if $(PKGS),--packages-up-to $(PKGS),) $(SKIP_SEL)
TEST_SEL := $(if $(PKGS),--packages-select $(PKGS),) $(SKIP_SEL)

CPP_DIRS := $(WS)/src
PY_DIRS  := $(WS)/src scripts

.PHONY: help ascii build test test-vcan lint format tidy codegen deps-check sim sim-can bench clean distclean du bench-m4 bench-cyclictest

help:
	@echo "make build | test | test-vcan | lint | format | codegen | deps-check | sim | sim-can | bench | clean | du"
	@echo "  PKGS='a b' limits build/test to packages; BUILD_TYPE=$(BUILD_TYPE)"

ascii:
	@$(REPO)/scripts/check_ascii_path.sh $(REPO)

build: ascii
	cd $(WS) && AMR_NO_OVERLAY=1 $(X) colcon build --symlink-install \
	  --parallel-workers $(JOBS) $(PKG_SEL) \
	  --cmake-args -DCMAKE_BUILD_TYPE=$(BUILD_TYPE) -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

# Unit + integration tests. Tests that need vcan skip themselves when vcan0/vcan1
# are missing; set AMR_REQUIRE_VCAN=1 to turn those skips into failures.
test:
	cd $(WS) && $(X) colcon test --parallel-workers 1 $(TEST_SEL) --event-handlers console_direct- console_cohesion+
	cd $(WS) && $(X) colcon test-result --verbose

test-vcan:
	cd $(WS) && AMR_REQUIRE_VCAN=1 $(X) colcon test --parallel-workers 1 $(TEST_SEL) --event-handlers console_direct- console_cohesion+
	cd $(WS) && $(X) colcon test-result --verbose

lint:
	@$(REPO)/scripts/lint.sh check

format:
	@$(REPO)/scripts/lint.sh fix

tidy:
	@$(REPO)/scripts/lint.sh tidy

# Regenerate the C encoder/decoder from the DBC (needs cantools, pinned in requirements-dev.txt).
codegen:
	@$(REPO)/scripts/codegen.sh

deps-check:
	$(X) rosdep check --from-paths $(WS)/src --ignore-src --rosdistro humble

sim:
	$(X) ros2 launch amr_gazebo sim_gz.launch.py $(ARGS)

sim-can:
	$(X) ros2 launch amr_navigation sim_nav.launch.py drive:=can $(ARGS)

bench:
	$(X) python3 -m amr_bench.run_all $(ARGS)

# M4 timing matrix, e.g. make bench-m4 ARGS='--hw can --capture --out results/m4_can'
bench-m4:
	$(X) python3 -m amr_bench.run_m4 $(ARGS)

# M4 cyclictest baseline (needs a shell with an rtprio limit >= 80), e.g.
# make bench-cyclictest ARGS='--out results/m4_cyclictest'
bench-cyclictest:
	$(X) python3 -m amr_bench.cyclictest $(ARGS)

clean:
	rm -rf $(WS)/build $(WS)/install $(WS)/log

distclean: clean
	rm -rf $(REPO)/recordings

du:
	@du -sh $(WS)/build $(WS)/install $(WS)/log $(REPO)/results $(REPO)/recordings 2>/dev/null || true
