# Progress

Resume here in a new session. Newest entry first.

## Status

| Milestone | State |
|---|---|
| M0 Environment | done locally (Makefile, scripts, lint/tidy, CI file); CI not run yet: repo not pushed (needs `gh`) |
| M1 Robot + gz mode | partial: URDF + mock-mode control done; Gazebo part blocked (Fortress not installed) |
| M2 Protocol + ECU | done except the candump fixture (needs `can-utils` + vcan) |
| M3 Hardware interface | partial: plugin + lifecycle tests done (in-memory bus); vcan e2e launch test pending |
| M4 Timing | not started (needs vcan, `stress-ng`, `rt-tests`; FIFO needs re-login) |
| M5 Safety + fault injection | not started |
| M6 Navigation, CAN in the loop | not started |
| M7 Packaging | not started |

## Blockers (need the user)

- `sudo bash scripts/setup_host_sudo.sh` not run yet (checked 03:05): no Fortress, `ros_gz`,
  `gz_ros2_control`, `twist_mux`, `can-utils`, `stress-ng`, `rt-tests`, `gh`, vcan interfaces.
  `vcan.ko` exists but is not loaded; it cannot be loaded without root.
- `gh auth login` (after `gh` is installed), then repo creation + push (approved).
- Re-login after the limits.d entry, for SCHED_FIFO (`ulimit -r` must show 90).

## What works now

- `make build test lint tidy` clean (121 tests, 1 skipped: candump fixture).
- Protocol: `amr_can_protocol/dbc/amr.dbc` → committed C codegen; E2E (CRC-8 SAE J1850 +
  4-bit counter, data ID = CAN ID); typed encode/decode; rationale in docs/protocol.md.
- ECU core (ROS/OS-free, no heap) with Linux sim (`amr_ecu_sim`, motor model, YAML config,
  absolute-deadline loop, optional FIFO/affinity/mlock, trace CSV).
- `amr_can_hw/CanSystem`: lifecycle-tested against the real ECU core on simulated time.
- `amr_bringup control.launch.py hw:=mock`: launch test drives the mock robot, checks odom + TF.
- Theoretical bus load table: results/busload.md.

## Next steps

1. `amr_controllers`: `ecu_status_broadcaster`, `loop_probe`.
2. `control.launch.py hw:=can` + ECU sim launch; vcan e2e launch test (skips without vcan).
3. M5 vcan-free parts: fault-injector core (tested on MemoryBus), safety supervisor,
   e-stop node, FMEA draft.
4. After the sudo step: Gazebo (M1), candump fixture, vcan tests, push + CI, M4 runs.

## Log

### 2026-12-18 — session 1 (overnight, autonomous)
- Host checked (see docs/PLAN.md §1). Plan approved, including the overnight scope
  (continue through milestones; M4 SCHED_FIFO runs need a re-login for the rtprio limit).
- Approved: `sudo bash scripts/setup_host_sudo.sh` (run by the user), public GitHub repo
  `muhammeteminayhan/amr-can-in-the-loop` with pushes to main.
- Commits: bootstrap, protocol, can_io, ecu_core, ecu_sim, protocol docs + bus load,
  description, bringup, can_hw.
- PLAN D6 revised: the stock Humble `ros2_control_node` already tries SCHED_FIFO; no custom
  control node. A `loop_probe` controller will measure the loop instead.
- Bugs found by the lifecycle tests and fixed: activation acted on a cached (stale) ECU state
  after an e-stop release; ENABLE / FAULT_RESET sent once were silently dropped by the ECU
  while the wheels were still stopping (now repeated every 50 ms while waiting).
- Dev tools without sudo: `uv pip --prefix ~/.local` (cantools, ruff), clang-format and
  clang-tidy 14.0.6 through `uvx` wrappers on PATH.
