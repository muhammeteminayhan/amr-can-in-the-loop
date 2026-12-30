# Progress

Resume here in a new session. Newest entry first.

## Status

| Milestone | State |
|---|---|
| M0 Environment | done; repo public at github.com/muhammeteminayhan/amr-can-in-the-loop, CI green again since 27b77e1 (it was red from the first M6 commit on: rosdep could not resolve amr_gazebo) |
| M1 Robot + gz mode | done: `amr_gazebo` (Fortress ward world, gz_ros2_control, LiDAR, IMU), headless launch test, docs/m1_sim.md (TF tree, `ros2 control` lists) |
| M2 Protocol + ECU | done: the recorded candump session (test/fixtures/ecu_session.log, `amr_bench.can_fixture`) is decoded by cantools in test_dbc.py and checked against the protocol |
| M3 Hardware interface | done: lifecycle tests on simulated time + vcan e2e launch test (cmd ↔ odom) passing |
| M4 Timing | done: results/m4_loop_mock.md, results/m4_can.md (3 rates × FIFO × stress, 60 s cells), results/m4_cyclictest.md (OS baseline), figures + metadata |
| M5 Safety + fault injection | done on simulated time: docs/FMEA.md, `amr_fmea_tests` (F0–F10, E1–E6), results/fmea_sim.md; vcan false-trip run pending |
| M6 Navigation, CAN in the loop | done: results/m6_nav.md (gz, can, can + 5 %: 30/30 legs each), results/m6_step.md (step response), answer in README and interview notes |
| M7 Packaging | README with headline numbers, mermaid, tables, demo GIF (docs/demo.gif, `amr_bench.nav_replay`), limitations, Jazzy notes, Turkish summary; CI green. Open: the user's review, license choice |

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
- Navigation: `ros2 launch amr_navigation sim_nav.launch.py drive:=gz|can [loss:=0.05]`;
  `amr_bench.nav_scenario` (locked goals, ground-truth metrics, relaunch on start-up
  failures), `nav_report`, `drive_step` + `drive_step_report`, `nav_replay` (demo GIF).

## Next steps

1. User review of the README (headline numbers, limitations, Jazzy notes) and a license
   (none in the repo yet: the user's choice).
2. M5: false trips per hour on vcan with the fault injector (loss 1 % / 5 %), long run:
   announce it first. M4 showed that a non-RT ECU sim can stall 104 ms under stress-ng and
   trip the 100 ms link timeout. Run with the ECU sim at FIFO and report the SCHED_OTHER
   case separately. Then fill in the README's "Not measured yet".
3. Optional, only after asking the user: O1–O3 from the brief; CycloneDDS
   (`sudo apt install ros-humble-rmw-cyclonedds-cpp`) to compare the start-up failures and
   the stall (PLAN D4).
4. Long runs (M5 false trips): the laptop firmware caps the package at ~10 W under
   sustained load, and every core then runs at 400 MHz for tens of seconds
   (results/m6_nav.md notes). Whether the vendor power mode avoids it is the user's
   decision, since it is a host setting. The cap is now recorded: per run by clock_probe,
   and at collection time in the host metadata.

M6 raw data (gitignored, on this machine): `results/raw/m6/{gz,can,can5}` (final),
`m6/at_*`, `m6/aborted_*` (earlier attempts), `m6_step/`, `m6_rtf_check/`, `m6_cmd_repro/`
(the start-up stall), tools in `results/raw/m6_tools/`. Reports:
`python3 -m amr_bench.nav_report results/raw/m6/{gz,can,can5} --out results/m6_nav --notes
results/m6_nav.notes.md --repo .` and `python3 -m amr_bench.drive_step_report
results/raw/m6_step/{gz,can,can5} --out results/m6_step --repo .`.

## Log

### 2026-12-30 — session 3, afternoon (user present)
- The machine had rebooted again; the user brought vcan back up.
- M2 closed: `amr_bench.can_fixture` (d439435) records one scripted session on vcan0
  (boot, enable, drive 0.5 m/s, e-stop, controlled stop, release, enable again, disable)
  with the host stack, the ECU sim and the e-stop node. The fixture
  `amr_can_protocol/test/fixtures/ecu_session.log` (2060 frames, 10.5 s, 91 kB) has
  metadata and a timeline (fixtures/README.md). test_dbc.py checks counters, the state
  sequence and the cause of each transition, the ECU_FAULT event, the command echo, speed
  tracking and the stop; a corrupted copy (one frame or the release dropped) fails.
- Two findings from that log, fixed at the user's request in 1846182: (a) a host drive
  configured again starts its counters at 0, and the ECU counted 3 sequence errors and
  rejected the first ENABLE. The ECU now starts a new host session when the host was
  silent longer than the heartbeat timeout (`host_session_restarts`). (b) HB_HOST and
  the ESTOP_CMD repeat went out every 50 or 60 ms from their 10 ms loops; now they use
  `TxSchedule` (fixed grid, up to a tenth of a period early). Unit tests for both.
  `make test-vcan` and tidy are clean.
- Fixture recorded again at 1846182 (2220 frames, 11.5 s): 0 sequence errors, one
  ENABLE per enable, 130 of 134 heartbeat intervals at 50 ± 1 ms. Three new fixture
  tests (no ECU errors, ENABLE accepted at once, periods) fail on the first recording.
- results/fmea_sim.md regenerated: only E4 changed, worst e-stop latch under 5 % loss
  60 → 52 ms (the old 60 was the same rounding: a lost first frame was repeated after
  60 ms). README and FMEA.md updated.

### 2026-12-30 — session 3, night (user away until ~10:00)
- The machine rebooted at ~03:06 (kernel 6.8.0-149 → 163) and the can measurement at
  5eba1c9 stopped at 21 of 30 legs. The user brought vcan back up. Re-run whole at 59ebcf7:
  can 30/30, can + 5 % 30/30 (one start-up failure: Nav2's bt_navigator stayed inactive,
  relaunched); step bench gz, can, can + 5 % (2 runs each).
- Real-time factor after the reboot 0.72–0.80 in can mode; a gz check run on the same boot
  ran at 0.70, so it is the machine, not the drive (gz final at 1.00 was on the old boot).
  Cause not found (no thermal throttling counted, NVIDIA driver loaded). In the report notes.
- CI had been red since the first M6 commit: amr_navigation exec-depends on amr_gazebo,
  which CI leaves out, so rosdep stopped in both jobs. 27b77e1 leaves both simulation
  packages out; CI green.
- RTF cause found (hint from the other session on this machine, confirmed by a gz run with
  a 1 s sampler, results/raw/m6_power_check): under load the firmware's RAPL limit over MMIO
  falls from 140 W to 10 W, all cores run at 400 MHz for 40–50 s, and the RTF is ~0.25 in
  those windows. c7400cf records the limit and the clock (clock_probe, host metadata).
- M6 reports (results/m6_nav.md, results/m6_step.md), `nav_report --notes`, M6 interview
  notes; M7: README rewritten, demo GIF from the recorded can + 5 % run 0
  (`amr_bench.nav_replay`, a replay of ground truth on the SLAM map).

### 2026-12-29 — session 3 (user present, then away)
- The can + 5 % CMD_TIMEOUT at b53d4f5 was not frame loss. A/B launches (alternating
  0 % / 5 % loss) faulted at 0 % too. A /proc thread sampler showed a ~0.34 s stall of
  every /clock-woken thread in the controller manager, with CPU 4 mostly idle. It came at
  start-up, while Nav2 activated its servers and the spawners joined as new DDS
  participants. Old order: 5 of 42 launches stalled after ENABLED, and every stall ended in
  CMD_TIMEOUT. The root cause inside Fast DDS was not found.
- Fix: the drive is enabled last. 621ad2c configures the hardware first, spawns all
  controllers with one spawner, then enables the drive once both Nav2 lifecycle managers
  report `is_active`. 5eba1c9: drive_enable exits quietly on launch shutdown. Check: 30
  launches, no stall or fault in the 28 that enabled; Nav2 hung at start-up in the other 2,
  and the drive stayed off. Fisher p = 0.08 against 5/42; the mechanism is the stronger
  argument. PLAN D4 third revision, FMEA H1/H9 (59ebcf7).
- Final gz at 5eba1c9: 30/30, RTF 1.00. An overlapping Gazebo from another session during
  run 0 had no visible effect (results/raw/m6/NOTES.md).

### 2026-12-19 — session 2 (user present, then away)
- Repro after 455e1da: no HB_TIMEOUT, but every activation ended in a host link timeout
  (ECU toggling ENABLED/READY). Cause: ros2_control's loop waits on the lifecycle lock,
  then calls read() with a stale time and write() with a fresh one; the callback's span
  was counted twice. Fixed in 05b32e5 (rx timers restart at the first loop-time step
  after a callback). Repro: 10/10 enabled once, WHEEL_CMD/HB_HOST = 5.00 in every try.
- First final measurement (05b32e5) stopped: gz run 4 never moved because DDS never
  connected safety_supervisor's /cmd_vel_cm subscription (node missing from the graph).
  b53d4f5: the runner (and drive_step) checks the command chain end to end before
  measuring; a failure is a start-up failure (relaunched, recorded).
- Final measurement at b53d4f5 (seed 1, 5 runs x 6 legs): gz 30/30, can 30/30,
  can + 5 % 24/30 (run 2: CMD_TIMEOUT, see Next steps 3b). Start-up failures (Fast DDS:
  lost lifecycle service responses, missing action server): gz 4, can 0, can + 5 % 0.
  Successful legs nearly identical: mission median 183.0 / 182.9 / 184.2 s, per-goal
  medians within 0.6 s; recoveries gz 0, can 6 (one room_a leg), can + 5 % 5 (one
  room_b_corner leg; the same event happened in gz at 6b5a972).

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
