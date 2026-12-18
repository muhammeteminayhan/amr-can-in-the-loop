# Progress

Resume here in a new session. Newest entry first.

## Status

| Milestone | State |
|---|---|
| M0 Environment | done; repo public at github.com/muhammeteminayhan/amr-can-in-the-loop, CI green (build/test/lint/tidy job) |
| M1 Robot + gz mode | done: `amr_gazebo` (Fortress ward world, gz_ros2_control, LiDAR, IMU), headless launch test, docs/m1_sim.md (TF tree, `ros2 control` lists) |
| M2 Protocol + ECU | done except the recorded candump fixture (can-utils + vcan now available) |
| M3 Hardware interface | done: lifecycle tests on simulated time + vcan e2e launch test (cmd ↔ odom) passing |
| M4 Timing | done: results/m4_loop_mock.md, results/m4_can.md (3 rates × FIFO × stress, 60 s cells), results/m4_cyclictest.md (OS baseline), figures + metadata |
| M5 Safety + fault injection | done on simulated time: docs/FMEA.md, `amr_fmea_tests` (F0–F10, E1–E6), results/fmea_sim.md; vcan false-trip run pending |
| M6 Navigation, CAN in the loop | in progress: everything built and tested; can-mode fixes committed (455e1da, 9f30bc8); final measurement on the fixed commit pending (see Next steps) |
| M7 Packaging | not started |

## Blockers (need the user)

- After a reboot vcan is gone: the user runs `sudo bash scripts/vcan_up.sh` (can mode,
  `make test-vcan`). Check with `ip -br link show type vcan`.
- SCHED_FIFO: since the re-login on 2026-12-18 Claude's shell has `ulimit -r` 90 (limits.d
  entry). If `ulimit -r` prints 0, the user runs `sudo prlimit --pid $$ --rtprio=90:90`
  in a terminal and starts the FIFO runs there.
- Long measurements need an idle machine: agree a time with the user first.

## What works now

- `make build test lint tidy` clean; `make test-vcan` clean (vcan0/vcan1 up).
- `make sim ARGS='headless:=true'`: Gazebo Fortress ward world, robot drives, /scan /imu.
- `ros2 launch amr_bringup can.launch.py`: ECU sim on vcan + CanSystem + controllers +
  ecu_status_broadcaster (/diagnostics).
- Fault injector (`amr_fault_injector`), e-stop node + safety supervisor (`amr_safety`).
- Bench: `amr_bench` loop_jitter, bus_timing, cmd_latency, gtest_report, run_m4 (tables,
  histograms, metadata).

## Next steps

1. M2: record a candump fixture from the ECU sim on vcan (`amr_can_protocol/test/fixtures`).
2. M5: false trips per hour on vcan with the fault injector (loss 1 % / 5 %), long run. M4
   showed a non-RT ECU sim can stall 104 ms under stress-ng and trip the 100 ms link
   timeout: run with the ECU sim at FIFO, and report the SCHED_OTHER case separately.
3. M6 (resume here; tell the user first: ~80 min measurement + ~15 min step bench):
   a. vcan up (see Blockers). Verify the can-mode fixes: `results/raw/m6_tools/repro.sh
      <out> 10 60` with `NOSTOP=1`, then `python3 results/raw/m6_tools/summary.py <out>`:
      expect ENABLED in every try, no FAULT, WHEEL_CMD/HB_HOST = 5.00 after enable
      (before the fix: 3.89–6.22, 1 HB_TIMEOUT, 3 never enabled: results/raw/m6_hb_repro).
   b. Move results/raw/m6/{gz,can} to results/raw/m6/at_6b5a972/ (kept as the "before the
      fix" evidence: gz 30/30 legs; can 24/30, run 1 HB_TIMEOUT 3.5 s after enable).
   c. Final measurement on the fixed commit, all three conditions, same seed:
      `results/raw/m6_tools/m6_final.sh` (gz, can loss 0, can loss 0.05; 5 runs each).
   d. Step bench: `python3 -m amr_bench.drive_step --drive gz|can [--loss 0.05] --out
      results/raw/m6_step/{gz,can,can5}`, then `amr_bench.drive_step_report ... --out
      results/m6_step`.
   e. `amr_bench.nav_report results/raw/m6/{gz,can,can5} --out results/m6_nav`; write the
      answer to the M6 question (what the realistic drive chain changed and why) and the
      RTF / use_sim_time / /clock-delivery findings; interview-notes M6 section (Turkish).
4. M7: README.

## Log

### 2026-12-18 — session 1, afternoon/evening (user present, then autonomous)
- M6 built: ward map (slam_toolbox, ≤0.095 m from the SDF), locked test goals
  (`nav_goals_test.yaml` + .lock; tuning goals separate), Nav2 MPPI + Collision Monitor
  (stop / slow polygons) + speed filter (50 % rooms, 60 % cabinet narrowing), twist_mux →
  Collision Monitor → safety_supervisor chain, EKF, ground truth from Gazebo.
  `amr_bench.nav_scenario` (runs, ground-truth metrics, RTF, stamp ages, use_sim_time of
  every node, relaunch on start-up stalls) and `nav_report`.
- can mode in Gazebo: `ecu_sim_gz` (motor models drive Gazebo joints, encoders read them).
  With use_sim_time Humble's ros2_control_node paces its loop with /clock, so the ECU now
  runs in lockstep with /clock (PLAN D4 revised; a wall-clock ECU tripped CMD_TIMEOUT).
- Final measurement at 6b5a972 (kept as "before the fix"): gz 30/30 legs, 0 contacts, one
  Nav2 start-up stall (Fast DDS lost the controller_server change_state response; Humble's
  lifecycle manager waits forever: relaunched and recorded). can 24/30: run 1 ECU
  HB_TIMEOUT 3.5 s after enable, robot never moved. can + 5 % not run (cancelled to fix
  first). Provisional: when runs succeed, gz and can navigation are nearly identical
  (mission median 183.6 vs 177.8 s; min clearance 0.13 vs 0.15 m); RTF median 0.77 / 0.69.
- Root cause (candump + /clock log, results/raw/m6_hb_repro): /clock stalls 0.3–1 s, then
  bursts (398 ms of sim in 100 ms of wall); the steady-clock host heartbeat sent one frame
  while the ECU's sim time ran 251 ms. Fixed with CanSystem `time_base: ros` (455e1da).
  Second bug: drive_enable gave up when the controller manager did not answer before
  /clock (3 of 10 launches never enabled), fixed in 9f30bc8. Unit tests reproduce both
  clock cases. The post-fix repro was interrupted after 3 tries (shutdown): rerun it.
- New bench tools (3cb2369): `clock_probe` (per-run /clock gaps and bursts),
  `drive_step` + `drive_step_report` (step response through the command chain).

### 2026-12-18 — session 1, early afternoon (user present)
- cyclictest baseline (`amr_bench.cyclictest`, run by the user from the rtprio shell at
  e52d806): SCHED_OTHER / FIFO 80 × stress on CPUs 4 and 6, 60 s each. The runner first
  failed every cell: with `--quiet` and a histogram cyclictest 2.2 prints no per-thread
  summary, which the policy check read (the stand-in in the test had printed one). Fixed;
  the policy now comes from /proc while it runs, else from cyclictest's JSON (command line
  + exit code; it aborts when a thread cannot get its priority). Tables recomputed.
- Findings: SCHED_OTHER's median wake-up latency is 52–57 µs whatever the load: the
  kernel's default 50 µs timer slack (`/proc/self/timerslack_ns` = 50000; RT threads get
  none). Idle-state exit latencies on CPU 4 are C2 127 µs and C3 1,048 µs, where the
  stress-off tails sit; under stress the core never idles. Consistent with the M4
  "stress-on is tighter" observation; not a controlled test (needs root).
- Percentile rank fixed to exact arithmetic (99.9 / 100 * 2000 overshot in floating point);
  the M4 tables are unchanged by it.

### 2026-12-18 — session 1, midday (user present)
- M4 matrices run by the user from the rtprio shell (`make bench-m4`, 2 × 12 cells × 60 s,
  commit 7c86147). All 24 cells ok; FIFO granted in every FIFO cell (checked in /proc).
- Command-latency probe fixed before the run: a fixed 0.5 s step period phase-locked to the
  10 ms loop (every step ~1 ms); steps before DDS discovery measured the start of motion;
  SIGINT invalidated the rclpy context before steps.csv was written.
- Analysis fixed after the run, tables recomputed from the raw files (`run_m4 --reanalyze`,
  the metadata keeps the measuring run): the bus statistics included start-up and shutdown
  (11–19 ms WHEEL_CMD "periods" from the enable sequence).
- Finding: can_250hz_fifo-off_stress-on tripped. The ECU sim (SCHED_OTHER) stalled 104 ms
  under stress-ng; the host's 100 ms link timeout fired, the hardware interface went to its
  error state and stopped transmitting (designed fail-safe, no automatic recovery). Now
  detected from the launch log and reported in the tables.
- Unexplained, not tested: with FIFO, stress-on cells have lower jitter than stress-off
  ones (hypothesis: powersave governor / idle states; changing them needs root).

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
