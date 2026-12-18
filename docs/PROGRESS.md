# Progress

Resume here in a new session. Newest entry first.

## Status

| Milestone | State |
|---|---|
| M0 Environment | done; repo public at github.com/muhammeteminayhan/amr-can-in-the-loop, CI green (build/test/lint/tidy job) |
| M1 Robot + gz mode | done: `amr_gazebo` (Fortress ward world, gz_ros2_control, LiDAR, IMU), headless launch test, docs/m1_sim.md (TF tree, `ros2 control` lists) |
| M2 Protocol + ECU | done except the recorded candump fixture (can-utils + vcan now available) |
| M3 Hardware interface | done: lifecycle tests on simulated time + vcan e2e launch test (cmd ↔ odom) passing |
| M4 Timing | tooling done (`make bench-m4`); mock run validated the pipeline; full matrix not run yet (see Blockers) |
| M5 Safety + fault injection | done on simulated time: docs/FMEA.md, `amr_fmea_tests` (F0–F10, E1–E6), results/fmea_sim.md; vcan false-trip run pending |
| M6 Navigation, CAN in the loop | not started |
| M7 Packaging | not started |

## Blockers (need the user)

- SCHED_FIFO: `ulimit -r` is still 0 in this session (limits.d entry exists; needs a new
  login session, or `sudo prlimit --pid <shell pid> --rtprio=90:90` on a shell that then
  runs `make bench-m4`).
- M4 measurements need an idle machine (~15–20 min for the non-FIFO matrix, about as much
  again for FIFO): agree a time with the user first.

## What works now

- `make build test lint tidy` clean; `make test-vcan` clean (vcan0/vcan1 up).
- `make sim ARGS='headless:=true'`: Gazebo Fortress ward world, robot drives, /scan /imu.
- `ros2 launch amr_bringup can.launch.py`: ECU sim on vcan + CanSystem + controllers +
  ecu_status_broadcaster (/diagnostics).
- Fault injector (`amr_fault_injector`), e-stop node + safety supervisor (`amr_safety`).
- Bench: `amr_bench` loop_jitter, bus_timing, cmd_latency, gtest_report, run_m4 (tables,
  histograms, metadata).

## Next steps

1. M4: run `make bench-m4 ARGS='--hw mock --out results/m4_loop_mock'` and
   `ARGS='--hw can --capture --out results/m4_can'` on an idle machine (FIFO off), then the
   FIFO cells after the rtprio limit applies; cyclictest baseline (`rt-tests` installed).
2. M2: record a candump fixture from the ECU sim on vcan (`amr_can_protocol/test/fixtures`).
3. M5: false trips per hour on vcan with the fault injector (loss 1 % / 5 %), long run.
4. M6: twist_mux + Collision Monitor + safety_supervisor chain, Nav2 in the ward world,
   gz / can / can + 5 % loss.
5. M7: README.

## Log

### 2026-12-18 — session 1, morning (user present)
- Sudo step done by the user (all packages, vcan0/vcan1, limits.d). `gh auth login` done.
- Repo created public and pushed (user chose to keep the commit author e-mail as is).
- First vcan test run found two bugs, fixed: (1) `ecu_status_broadcaster` was never spawned
  in can mode (launch's OnProcessExit copies its action list at construction; the spawner
  was appended afterwards); (2) the mock test expected the leaked controller update_rate.
- First M4 run found a bug, fixed: the `update_rate` launch argument never reached the
  controller manager (rclcpp applies `/**` launch dict parameters before node-specific YAML
  entries); 250 / 500 Hz cells had run at 100 Hz. Overrides now go to a node-specific
  parameter file; run_m4 fails a cell whose median period is off by > 10 %.
- M1 Gazebo package; spawner `-t` is `--controller-type` in Humble (crashed Gazebo with
  type "60"); use `--controller-manager-timeout`.
- CI skips `amr_gazebo` (no Gazebo in CI, D7) through `SKIP_PKGS`.

### 2026-12-18 — session 1 (overnight, autonomous)
- Host checked (see docs/PLAN.md §1). Plan approved, including the overnight scope.
- Approved: `sudo bash scripts/setup_host_sudo.sh` (run by the user), public GitHub repo
  `muhammeteminayhan/amr-can-in-the-loop` with pushes to main.
- Commits: bootstrap, protocol, can_io, ecu_core, ecu_sim, protocol docs + bus load,
  description, bringup, can_hw, controllers, can mode, fault injector, safety, FMEA tests,
  FMEA doc, bench tools.
- PLAN D6 revised: the stock Humble `ros2_control_node` already tries SCHED_FIFO; no custom
  control node; a `loop_probe` controller measures the loop.
- Bugs found by tests and fixed: activation acted on a stale cached ECU state after an
  e-stop release; one-shot ENABLE / FAULT_RESET dropped while stopping (now repeated);
  a restarted e-stop sender's first frame was rejected as out of sequence (+50 ms) — the
  ECU now honours an e-stop with a valid CRC regardless of the counter.
- Dev tools without sudo: `uv pip --prefix ~/.local` (cantools, ruff), clang-format and
  clang-tidy 14.0.6 through `uvx` wrappers (system 14.0.0 now installed; both pass lint).
