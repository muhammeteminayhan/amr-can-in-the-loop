# Plan — amr-can-in-the-loop

Status: approved 2026-12-18 (overnight scope: continue through M4). Host findings are from 2026-12-18.
Changes after approval are marked *(revised)*.

## 1. Host findings

| Item | State |
|---|---|
| OS / kernel | Ubuntu 22.04.5, 6.8.0-149-generic, `PREEMPT_DYNAMIC` (not RT, `/sys/kernel/realtime` absent) |
| CPU / RAM | i7-13650HX (6P+8E cores, 20 threads), governor `powersave`; 31 GiB RAM |
| Disk | `/` 77 GB free, `/home` 116 GB free |
| GPU | NVIDIA RTX 5060 Laptop, driver 595.112 works (`nvidia-smi` OK); hybrid with Intel iGPU |
| ROS 2 Humble | installed (`desktop`, ros2_control 2.54, ros2_controllers, Nav2 1.1.20 incl. MPPI + Collision Monitor, slam_toolbox, launch_testing) |
| Missing ROS pkgs | `ros_gz`, `gz_ros2_control`, `twist_mux`, `robot_localization`, `diagnostic_aggregator` |
| Gazebo | only Gazebo Classic 11 present; **Fortress missing** (`ignition-fortress` available from packages.ros.org) |
| Tools missing | `can-utils`, `stress-ng`, `rt-tests` (cyclictest), `clang-format`, `clang-tidy`, `pip`, `ruff`, `gh`, `ffmpeg`; Python `cantools`, `python-can` |
| vcan | kernel module present (`vcan.ko`, also `can-gw.ko`), no interfaces yet |
| RT limits | `ulimit -r` = 0 -> SCHED_FIFO impossible without a limits.d entry |
| Shell env | `~/.bashrc` sets `ROS_DOMAIN_ID=13` and sources `~/Desktop/tosso/ros2_ws` overlay |
| GitHub | no `gh`, no SSH key -> push needs `gh auth login` by you |

Consequences:
- This project uses `ROS_DOMAIN_ID=42` and `ROS_LOCALHOST_ONLY=1`.
- The Makefile runs every ROS command in a clean environment (`env -i ... bash --norc`) that sources only `/opt/ros/humble`, so the tosso overlay from `~/.bashrc` can never shadow our packages.
- Humble `diff_drive_controller` 2.54 confirmed: `use_stamped_vel = true` by default (header in `/opt/ros/humble/include`).
- *(revised)* Stock Humble `ros2_control_node` (2.54) **does** try SCHED_FIFO on any kernel (`thread_priority`, default 50) and only logs a warning when it fails; it also has `cpu_affinity` and `lock_memory` (default: only on an RT kernel). The original finding was wrong (checked in the 2.54 source and binary). See D6.

## 2. Repository layout

```
amr-can-in-the-loop/
  CLAUDE.md  Makefile  README.md  .clang-format  .clang-tidy  ruff.toml
  .github/workflows/ci.yml
  scripts/   setup_host.sh  setup_host_sudo.sh  vcan_up.sh  check_ascii_path.sh  env.sh
  docs/      PLAN.md PROGRESS.md protocol.md FMEA.md interview-notes.md  (view_frames output, figures)
  results/   (committed tables + histograms + metadata: command, commit SHA, config, seed)
  ros2_ws/src/
    amr_description  amr_gazebo  amr_can_protocol  amr_can_io  amr_ecu_core
    amr_ecu_sim  amr_can_hw  amr_fault_injector  amr_safety  amr_bringup
    amr_navigation  amr_bench
```

## 3. Packages (changes vs. the brief are marked NEW / CHANGED)

| Package | Lang | Content |
|---|---|---|
| `amr_description` | xacro | URDF, 2D LiDAR, IMU, TF `base_footprint -> base_link -> {laser, imu, wheels}`; xacro arg `hw:=gz\|can\|mock`. Gazebo-free. |
| **NEW** `amr_gazebo` | SDF/xacro/YAML | All Fortress-specific files: worlds (corridor + rooms from boxes), gz `<plugin>` xacro (gz_ros2_control, sensors, JointController velocity mode, JointStatePublisher), `ros_gz_bridge` configs. Jazzy port = replace this package only. |
| `amr_can_protocol` | DBC + C + C++ | `amr.dbc` (single source of truth), `cantools generate_c_source` output **committed** (build does not need cantools; CI fails if regeneration differs), portable E2E helpers (CRC8 + 4-bit rolling counter), `docs/protocol.md`. No ROS deps. |
| **NEW** `amr_can_io` | C++17 | `CanBus` interface + `SocketCanBus` (non-blocking, raw `AF_CAN`) + `MemoryBus` (in-memory multi-drop bus, deterministic). Used by hw interface, ECU sim, fault injector, e-stop sender. Unit tests never need vcan; vcan tests are separately labelled. |
| `amr_ecu_core` | C++17 | ROS/OS-free firmware core: state machine BOOT→READY→ENABLED, latched FAULT/ESTOP, E2E check, command timeout, heartbeat, anti-windup PI, e-stop latch, HAL interface (`Clock`, `CanPort`, `MotorDriver`, `Encoder`). No heap in the loop. Plain CMake + ament when present (ESP-IDF ready). |
| `amr_ecu_sim` | C++17 | Linux HAL: SocketCAN + motor model (1st order, dead band, saturation, Coulomb+viscous friction, encoder quantisation; YAML params). Plant backends: `standalone` (wheels in the air) and `gz` (drives Gazebo wheel joints and reads joint positions as encoder via ros_gz_bridge; the core never sees ROS). |
| `amr_can_hw` | C++17 | `hardware_interface::SystemInterface` plugin. Non-blocking SocketCAN, no allocation / blocking in `read()`/`write()`, heartbeat timeout → `ERROR`, extra state interfaces (ECU state, fault code, rx/tx error counters) + diagnostics. Pure logic (codec, encoder unwrap, timeout) unit-tested with `MemoryBus` against the real ECU core. |
| `amr_fault_injector` | **CHANGED: C++** | vcan0↔vcan1 bridge with scenario YAML: drop, delay, corrupt CRC, duplicate, reorder, stuck counter, ECU crash, bus cut, high-priority flood. Seeded RNG. C++ (not Python) so the bridge itself adds microseconds, not milliseconds, to the latency we measure. |
| `amr_safety` | C++ | Lifecycle safety supervisor (final cmd_vel gate + watchdog), twist_mux config (teleop > nav), e-stop node with **its own CAN socket** (independent of the ros2_control path; explicit reset service), diagnostics aggregator config. |
| `amr_bringup` | launch | Launch files for `mock`, `gz` and `can` modes, controller YAMLs. *(revised)* No custom control node: the stock `ros2_control_node` already offers FIFO / affinity / mlock (D6). |
| **NEW** `amr_controllers` | C++ | `ecu_status_broadcaster` (ECU gpio state interfaces → `/diagnostics`) and `loop_probe` (a controller that timestamps every update for the M4 loop-jitter measurement). |
| `amr_navigation` | YAML/launch | slam_toolbox mapping, AMCL, robot_localization (wheel odom + IMU), Nav2 MPPI, Collision Monitor (slowdown + stop polygons), speed filter mask. |
| `amr_bench` | Python | nav2_simple_commander scenario runner, measurement + report scripts (pytest-tested), results metadata (command, commit, config, seed). |

## 4. Key design decisions (details + alternatives go to docs/interview-notes.md)

- **D1 Velocity messages:** Humble uses plain `geometry_msgs/Twist` everywhere (teleop_twist_keyboard, twist_mux 4.3, Nav2 1.1, Collision Monitor 1.1). So `diff_drive_controller.use_stamped_vel: false`; the controller listens on `~/cmd_vel_unstamped` (verified in source before use). Jazzy notes cover the TwistStamped switch.
- **D2 Command chain:** `teleop | nav2(velocity_smoother)` → `twist_mux` → `collision_monitor` → `safety_supervisor` (e-stop gate + stale-command watchdog) → `diff_drive_controller` → `amr_can_hw` → CAN → ECU. Collision Monitor sits after the mux so teleop cannot bypass the protective field (ISO 3691-4 idea).
- **D3 E-stop diversity:** e-stop frame sent by a separate node with its own socket and lowest CAN ID; ECU latches ESTOP, needs RESET frame + ENABLE. On a real robot this is a hardwired STO circuit; the README says so.
- **D4 Time base:** ECU sim runs on the wall clock (like hardware), Gazebo on sim time. Requires RTF ≈ 1; RTF and `use_sim_time` consistency are measured in M6.
  *(revised in M6)* With `use_sim_time`, Humble's `ros2_control_node` (2.54.4) paces its update loop with /clock and does nothing before /clock starts (measured: with mock hardware and no /clock, not even `load_controller` answers). The host end of the CAN link is therefore on sim time, and a wall-clock ECU tripped CMD_TIMEOUT 144 ms after enable. In the Gazebo plant the ECU now runs in lockstep with /clock (`ecu_sim_gz --clock sim`; Gazebo publishes /clock at 1 kHz in 1 ms steps). The standalone `ecu_sim` (M3–M5 timing) stays on CLOCK_MONOTONIC. `--clock wall` is kept to reproduce the failure.
  *(second revision, M6)* The host end follows: `CanSystem` hardware parameter `time_base` (`steady` on hardware, `ros` in simulation, set by `control.launch.py` when `use_sim_time`) runs the heartbeat period and the link timeout on the time ros2_control passes to `read()`/`write()`; lifecycle callbacks, which get no ROS time, keep the steady clock (one monotonic host clock, so no timestamp mixes the two). Measured reason: /clock reaches the nodes with stalls of 0.3–1 s followed by bursts (up to 398 ms of sim time in 100 ms of wall time); a 50 ms steady-clock heartbeat then sent one frame while the ECU's sim time ran 251 ms (ECU_FAULT detail) → `HB_TIMEOUT`, in 1 of 5 can runs at 6b5a972 and 1 of 10 repro launches (candump + /clock log). The same stall without the fix can also give a false host link timeout (unit tests for both). Second finding (repro after the first fix): ros2_control's loop waits on the resource manager's lock during a lifecycle callback and may then call `read()` with a time taken before it waited and `write()` with a fresh one; the callback's span is then counted on the steady clock and again as one loop-time step, so the frames received in the callback looked 140–193 ms old and every activation ended in a host link timeout. At the first loop-time step after a callback the rx timers now restart (a silent ECU is still detected, at most one link timeout later; unit test reproduces the stale-time sequence).
  *(third revision, M6)* The same coupling has a second consequence: the host loop only advances while /clock reaches the controller manager process. During start-up (Nav2's lifecycle activation, with the controller spawners joining as new DDS participants) Fast DDS, Humble's default middleware, held all incoming data back from single processes for ~0.34 s of wall time while Gazebo and the other subscribers carried on (thread sampling: every /clock-woken thread of the controller manager went quiet, its CPU mostly idle; `results/raw/m6_tools/stall_threads.py`). In 5 of 42 can-mode launches this hit the controller manager after the ECU was enabled: no CAN frames for 336–345 ms, and the ECU faulted with CMD_TIMEOUT, as it should (one can + 5 % navigation run lost all six legs to it). Not specific to frame loss (1 of 20 launches at 0 %, 4 of 22 at 5 %; with loss a 73 ms stall plus dropped frames also sufficed), and not reproduced in steady state by new processes calling the controller manager's services. Fix: torque comes last. `drive_enable --target inactive` configures the hardware (interfaces exist, heartbeats flow, the ECU stays READY with no command timeout armed), one spawner starts all controllers, then `drive_enable` activates the hardware once every std_srvs/Trigger service in `enable_after` answers success (simulation: both Nav2 lifecycle managers' `is_active`). Check at 621ad2c (`results/raw/m6_tools/ab_repro.sh`, 15 launches at 0 % and 15 at 5 % alternating, seeds 11–25): no stall and no fault in the 28 launches that reached ENABLED; the other 2 never enabled because Nav2 itself hung at start-up (a lost lifecycle `change_state` response, the known Fast DDS start-up failure), so the drive rightly stayed off. Against 5 of 42 before: Fisher exact two-sided p = 0.08, consistent with removing the trigger, not proof at this sample size. The DDS stall itself is not fixed (root cause inside Fast DDS not identified; CycloneDDS needs an apt install and is untested): a discovery burst while the drive is enabled can still trip the ECU in simulation. On hardware the host loop runs on the steady clock and does not depend on /clock.
- **D5 Protocol sketch** (final in M2 `docs/protocol.md`): CAN 2.0A, 500 kbit/s; IDs in priority order: ESTOP (0x010) < ECU_FAULT (0x020) < MODE_REQ/RESET (0x050) < WHEEL_CMD (0x100) < WHEEL_FB/encoder (0x180) < ECU_STATUS (0x200) < HB_HOST (0x700) < HB_ECU (0x701). Every safety-relevant frame: 4-bit rolling counter + CRC8 (SAE J1850 polynomial 0x1D, data-ID seeded like AUTOSAR E2E P01). Encoder ticks are uint16 and unwrapped with modular difference.
- **D6 Real time** *(revised)*: stock `ros2_control_node` with `thread_priority`, `cpu_affinity` and `lock_memory` parameters; a `loop_probe` controller records the update period inside the real loop. Measurements pin to P-cores and record governor (`powersave`), kernel and limits in the results metadata. The ECU sim has its own absolute-deadline loop (`clock_nanosleep(TIMER_ABSTIME)`), optional FIFO / affinity / mlock.
- **D7 CI:** job 1 in `ros:humble-ros-base` container: build, gtest, pytest, clang-format, clang-tidy, ruff, ASCII path check, DBC codegen drift check. Job 2 on the bare `ubuntu-22.04` runner: `linux-modules-extra-$(uname -r)` + `modprobe vcan`, then vcan-labelled tests; if modprobe fails they are skipped and the README says so. No Gazebo / Nav2 in CI.

## 5. Milestones (acceptance as in the brief)

- **M0 Environment:** scripts, rosdep, Makefile (`build test sim bench lint clean`), CLAUDE.md, PROGRESS.md, CI skeleton, ASCII path check. Accept: `make build test` clean, CI green.
- **M1 Robot + gz mode:** URDF/xacro, Fortress world, gz_ros2_control + diff_drive + JSB, teleop. Accept: teleop drives the robot, `view_frames` in docs/, `ros2 control` interface checks.
- **M2 Protocol + ECU:** DBC, generated C, ECU core, Linux HAL + motor model. Accept: gtests (state machine, CRC, counter, timeout, PI), candump log decoded by cantools in pytest.
- **M3 Hardware interface:** wheels-in-the-air chain diff_drive → CAN → ECU → encoder → odom. Accept: launch_testing e2e, cmd↔odom consistency measured, lifecycle transitions tested.
- **M4 Timing:** latency p50/p99/max, loop jitter at 100/250/500 Hz × FIFO on/off × stress-ng on/off, bus load %, cyclictest baseline; tables + histograms with command and SHA.
- **M5 Safety + fault injection:** FMEA.md with test IDs, one automated test per row, stop time, stopping distance at 0.5 / 1.0 m/s, false trips per hour.
- **M6 Navigation with CAN in the loop:** locked test goals, 3 conditions (gz / can / can+5 % loss), metrics, RTF, main question; plan B as in the brief.
- **M7 Packaging:** README with 3 headline numbers, mermaid, tables, headless GIF, limitations, Jazzy notes, Turkish summary, final CI.

## 6. Overnight scope (approved)

Work through the milestones without stopping (M4 included), one conventional commit per logical step, PROGRESS.md + interview-notes.md updated at every milestone. M4 SCHED_FIFO runs need a re-login for the rtprio limit; stress-ng runs need `stress-ng` from the sudo script.
