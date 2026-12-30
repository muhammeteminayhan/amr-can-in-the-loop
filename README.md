# amr-can-in-the-loop

[![CI](https://github.com/muhammeteminayhan/amr-can-in-the-loop/actions/workflows/ci.yml/badge.svg)](https://github.com/muhammeteminayhan/amr-can-in-the-loop/actions/workflows/ci.yml)

Drive and safety layer for a small differential-drive indoor AMR (hospital delivery class),
built to be carried over to a real robot: a C++ `ros2_control` hardware interface talks to a
motor-driver ECU over SocketCAN, the ECU firmware core is hardware-independent C++, the
safety layers are tested by fault injection, and Nav2 drives the robot in Gazebo **through**
the CAN link, so the navigation results include the drive chain.

> **Simulation and virtual CAN only.** Nothing here has run on physical hardware. The ECU is
> a simulated motor driver on `vcan`; the safety layer is a software design that is **not
> certified** (see [Limitations](#limitations)). Every number below comes from a recorded run
> whose page names the command, commit, configuration hashes and seed.

Stack: ROS 2 Humble, Gazebo Fortress (headless), ros2_control 2.54, Nav2 1.1 (MPPI,
Collision Monitor, speed filter), slam_toolbox, robot_localization, SocketCAN, cantools,
GitHub Actions.

## Headline numbers

| Question | Result | Conditions | Source |
|---|---|---|---|
| Commands stop arriving: how long until the wheels stand still? | **543 ms** from the cut to standstill at 1.0 m/s: the ECU faults 92 ms after the cut (100 ms command timeout), then a controlled stop takes 451 ms | Bus cut by the fault injector, simulated time (deterministic rig) | [results/fmea_sim.md](results/fmea_sim.md) (F2) |
| How steady is the control loop under load? | **27.2 µs** p99 \|jitter\| at 100 Hz with SCHED_FIFO (max 559 µs); 112 µs (max 2,836 µs) without | can mode on vcan, `stress-ng` on, stock Ubuntu kernel (not PREEMPT_RT), laptop | [results/m4_can.md](results/m4_can.md) |
| Does 5 % CAN frame loss change navigation? | **No change**: 30 / 30 legs succeeded at 5 % loss, as at 0 % loss and with the ideal drive; mission time median 181.1 s vs 183.6 s (CAN, no loss) and 182.2 s (ideal drive) | Nav2 MPPI in Gazebo, 6 locked goals × 5 runs per condition; the fault injector dropped 4.95 % of the frames (seeded) | [results/m6_nav.md](results/m6_nav.md) |

## Demo

![Nav2 driving the locked test goals through the CAN link](docs/demo.gif)

A replay of recorded data, not a screen capture (Gazebo runs headless in every
measurement): the ground-truth track of run 0 at 5 % frame loss, drawn on the SLAM map by
`amr_bench.nav_replay` at 12× speed. The numbered circles are the locked test goals in
mission order.

## Architecture

```mermaid
flowchart TB
  subgraph host["Host: ROS 2 Humble, use_sim_time"]
    loc["slam_toolbox / AMCL / robot_localization"] --> nav["Nav2: MPPI + velocity smoother"]
    nav --> mux[twist_mux]
    teleop[teleop] --> mux
    mux --> colmon["Collision Monitor: slow-down + stop polygons"]
    colmon --> sup["safety_supervisor: e-stop gate + stale-command watchdog"]
    sup --> ddc[diff_drive_controller]
    ddc --> hw["amr_can_hw::CanSystem (ros2_control hardware interface)"]
  end
  hw <-->|"vcan0: WHEEL_CMD 100 Hz, HB_HOST"| fi["amr_fault_injector: loss, delay, CRC, cut, flood"]
  estop["e-stop sender, own CAN socket"] -.->|"ESTOP 0x010"| fi
  fi <-->|"vcan1: WHEEL_FB, ECU_STATUS, HB_ECU"| ecu["amr_ecu_sim: amr_ecu_core + motor model"]
  ecu <-->|"wheel speed / joint angles"| gz["Gazebo Fortress, headless"]
  gz -->|"/scan /imu /clock"| loc
```

The drive can be swapped without touching the rest:

| Mode | What turns the wheels | Used for |
|---|---|---|
| `mock` | ros2_control mock hardware | loop timing without a bus (M4) |
| `gz` | `gz_ros2_control` sets the wheel joint velocities directly: the ideal drive | navigation reference (M1, M6) |
| `can` | `CanSystem` → CAN → fault injector → simulated ECU → motor model → Gazebo wheel joints, encoder counts back | everything with CAN in the loop (M3–M6) |

Every frame carries a 4-bit rolling counter and a CRC8 (AUTOSAR E2E P01 style); the DBC file
is the single source of truth and CI fails if the committed generated code differs from it
([docs/protocol.md](docs/protocol.md)). The ECU runs BOOT → READY → ENABLED with latched
FAULT and ESTOP states, a 100 ms command timeout and a 250 ms host-heartbeat timeout; the
host leaves ACTIVE after 100 ms without a valid ECU frame ([docs/FMEA.md](docs/FMEA.md)).

## Packages

| Package | Content |
|---|---|
| `amr_ecu_core` | ROS- and OS-free C++17 firmware core: state machine, E2E checks, timeouts, anti-windup PI, e-stop latch, behind a small HAL. No heap in the loop. |
| `amr_ecu_sim` | Linux HAL for the core: SocketCAN, motor model (first order, dead band, saturation, friction, encoder quantisation), standalone or Gazebo plant, own absolute-deadline loop. |
| `amr_can_hw` | `hardware_interface::SystemInterface` on SocketCAN: non-blocking, no allocation in `read()`/`write()`, link timeout, ECU state and error counters as state interfaces. |
| `amr_can_protocol` | `amr.dbc`, committed cantools C code, CRC8 / rolling counter helpers. |
| `amr_can_io` | `CanBus` interface with a SocketCAN and a deterministic in-memory implementation. |
| `amr_fault_injector` | vcan0 ↔ vcan1 bridge in C++ with seeded scenarios: drop, delay, corrupt, duplicate, reorder, stuck counter, ECU crash, bus cut, flood; 500 kbit/s arbitration model. |
| `amr_safety` | Lifecycle safety supervisor (final command gate + watchdog), e-stop sender with its own socket, twist_mux config. |
| `amr_controllers` | `ecu_status_broadcaster` (ECU state → `/diagnostics`) and `loop_probe` (timestamps every controller-manager cycle). |
| `amr_bringup` | Launch files for the three modes; enables the CAN drive last, after the stack is up. |
| `amr_description`, `amr_gazebo` | URDF; all Fortress-specific files (world, plugins, bridge) in one package. |
| `amr_navigation` | SLAM map, AMCL, EKF, Nav2 MPPI, Collision Monitor, speed zones. |
| `amr_fmea_tests` | One automated test per FMEA row (F0–F10, E1–E6) on simulated time. |
| `amr_bench` | Measurement and report tools (loop jitter, bus timing, command latency, scenario runner, step response), all with run metadata; pytest-tested. |

## Results

### Timing (M4)

Controller-manager loop in can mode, 60 s per cell, |jitter| in µs (p99 / p99.9 / max).
All 12 cells (100/250/500 Hz) and the bus side (command latency, ECU response, bus load) are
in [results/m4_can.md](results/m4_can.md); the OS baseline is [results/m4_cyclictest.md](results/m4_cyclictest.md).

| Loop rate | No RT, idle | No RT, stress | FIFO 80, idle | FIFO 80, stress |
|---|---|---|---|---|
| 100 Hz | 84.6 / 2,646 / 3,616 | 112 / 1,840 / 2,836 | 61.5 / 74.6 / 91.3 | 27.2 / 40.9 / 559 |
| 250 Hz | 68.0 / 163 / 2,415 | 131 / 2,108 / 3,157 | 61.0 / 88.9 / 171 | 13.8 / 25.1 / 139 |
| 500 Hz | 26.8 / 96.9 / 1,757 | 64.1 / 1,890 / 2,957 | 20.0 / 30.7 / 207 | 12.0 / 17.7 / 103 |

Under stress the FIFO loop is steadier than when idle, and cyclictest shows the same. The
hypothesis is the powersave governor and CPU idle states (busy cores stay clocked up and
awake); testing it needs root, so it is consistent with the data, not proven.
No cell with FIFO overran a period; without FIFO, one 250 Hz cell under stress lost the ECU
link once (the ECU simulator, also without RT priority, ran 104 ms late).

### Faults and e-stop (M5)

[docs/FMEA.md](docs/FMEA.md) lists every failure mode with its detection, reaction and test;
[results/fmea_sim.md](results/fmea_sim.md) has the recorded values (simulated time, 18 tests pass).

| Case | Result |
|---|---|
| E-stop at 0.5 m/s | latched in 1 ms, standstill after 236 ms and 64 mm |
| E-stop at 1.0 m/s | latched in 1 ms, standstill after 453 ms and 228 mm |
| E-stop under 5 % frame loss | 40 presses: 38 latched within 2 ms, worst 60 ms (repeat every 50 ms) |
| Silent ECU | host detects it after 110 ms |
| 30 % of host frames corrupted | E2E error-rate monitor trips after 921 ms (no single 100 ms gap) |
| 5 % loss, duplicates, reordering, 50 % flood, gateway delay | no trip |

### Navigation with CAN in the loop (M6)

Six test goals were locked before any tuning (the runner refuses a changed goal file); 5 runs
per condition, every run in a fresh simulation; metrics from Gazebo's ground truth. Full
report with the simulation checks (use_sim_time of every node, /clock delivery, real-time
factor): [results/m6_nav.md](results/m6_nav.md); step response:
[results/m6_step.md](results/m6_step.md).

| Condition | Legs succeeded | Mission time, median (s) | Path, median (m) | Min clearance (m) | Contacts | Recoveries |
|---|---|---|---|---|---|---|
| gz (ideal drive) | 30 / 30 | 182.2 | 60.64 | 0.15 | 0 | 0 |
| can | 30 / 30 | 183.6 | 60.61 | 0.14 | 0 | 0 |
| can + 5 % loss | 30 / 30 | 181.1 | 60.53 | 0.15 | 0 | 0 |

Speed steps through the whole command chain, time to 50 % of the step in ms (from the
controller's input; the controller's acceleration limit alone takes 150 / 75 / 100 / 100 ms):

| Step | gz | can | can + 5 % loss |
|---|---|---|---|
| forward start, 0 → 0.3 m/s | 150 | 174 | 176 |
| forward stop, 0.3 → 0 m/s | 76 | 101 | 104 |
| turn start, 0 → 0.8 rad/s | 109 | 149 | 150 |
| turn stop, 0.8 → 0 rad/s | 111 | 127 | 129 |

**How much did modelling the drive chain change navigation, and why?**

- *When the chain works, hardly at all.* The CAN drive adds 16–40 ms at 50 % of a step (a
  bus period, the ECU's PI loop, the motor lag) and overshoots a start by 11 %. Nav2 does not
  notice: MPPI runs at 20 Hz, and the velocity smoother limits acceleration to 0.8 m/s². The
  commands that reach the drive are already ramps, and the extra lag is shorter than one
  controller period.
- *5 % frame loss adds 2–3 ms.* A lost WHEEL_CMD is replaced 10 ms later. That is far
  inside the ECU's 100 ms command timeout, and no run faulted.
- *What did change navigation were integration faults*, and only the full chain in the loop
  exposed them:
  - a mixed time base (host heartbeat on the wall clock, ECU on sim time) tripped
    HB_TIMEOUT;
  - a lifecycle callback counted twice tripped the host link timeout;
  - a 0.34 s start-up stall inside Fast DDS stopped the sim-time host loop and tripped
    CMD_TIMEOUT.

  Until each fix, these faults stopped whole runs: can lost 6 of 30 legs at 6b5a972, and
  can + 5 % lost 6 of 30 at b53d4f5 ([docs/PLAN.md](docs/PLAN.md) D4).
- The real-time factor was lower in the can conditions (0.74 and 0.80; gz 1.00), but the
  drive was not the cause. Under sustained load the laptop firmware lowered the package
  power limit to 10 W, and every core then ran at 400 MHz for tens of seconds. A gz run on
  the same boot was just as slow (0.70). Every node runs on sim time, and an earlier can
  measurement at RTF 1.00 gave the same result (the report's notes).

## Quick start

```bash
scripts/setup_host.sh check            # what is missing
sudo bash scripts/setup_host_sudo.sh   # root steps (apt, vcan, rtprio limit), run by you
scripts/setup_host.sh user             # pip --user tools, rosdep update
make build test                        # warnings are errors
```

```bash
sudo bash scripts/vcan_up.sh           # vcan0 + vcan1, after every reboot
make test-vcan                         # vcan tests fail instead of skipping
scripts/ws_exec.sh ros2 launch amr_navigation sim_nav.launch.py drive:=can loss:=0.05 seed:=3
```

The project uses `ROS_DOMAIN_ID=42` and runs every ROS command in a clean shell
(`scripts/ws_exec.sh`), so other workspaces sourced in `~/.bashrc` do not interfere.
`make lint` (clang-format + ruff) and `make tidy` (clang-tidy) run in CI as well.

## Limitations

- **No hardware.** The ECU, motor and bus are simulated; vcan has no bit timing, so bus
  arbitration and load come from the fault injector's model. Timing numbers are from one
  laptop with a stock kernel and the powersave governor.
- **Not a safety function.** The FMEA is an engineering analysis of the software, not an
  ISO 13849 / IEC 61508 assessment. A real robot needs a hardwired e-stop with safe torque
  off, a safety-rated laser scanner for the protective fields and a hardware watchdog on the
  ECU; here these are software stand-ins.
- **Simulated time couples the host loop to /clock.** On Humble, `ros2_control_node` with
  `use_sim_time` only advances while `/clock` arrives. A ~0.34 s start-up stall inside Fast
  DDS (cause not found) therefore once tripped the ECU command timeout in 5 of 42 launches.
  Enabling the drive last fixed it in the measurements (0 of 28), but the stall itself is
  not explained; CycloneDDS was not tried ([docs/PLAN.md](docs/PLAN.md), D4).
- **Laptop power capping.** Under sustained load the firmware lowers the package power
  limit to ~10 W, and every core then runs at 400 MHz for tens of seconds. Thermal counters
  do not show it. In M6 this lowered Gazebo's real-time factor; the sim-time results are
  unaffected. The M4 timing cells ran before this was known and did not record the limit,
  so their stress cells may include capped periods. The benches record it now.
- **Small navigation sample.** M6 uses 6 locked goals × 5 runs per condition in one world;
  small differences in success rate are within noise.
- **Not measured yet:** false trips per hour in a long vcan run, and a recorded candump
  fixture for the protocol test.

## Porting to Jazzy

Not tried. Where the work would be:

- **Gazebo Harmonic:** only `amr_gazebo` holds Fortress names (`ignition-gazebo-*-system`
  plugins, `ignition.msgs.*` bridge types); they become `gz-sim-*-system` and `gz.msgs.*`.
- **Stamped velocities:** the Humble chain is plain `Twist` end to end (PLAN D1), chosen
  after reading each node's source. Later distributions move the chain toward
  `TwistStamped`, so each node's message type and options have to be checked again in its
  Jazzy source.
- **ros2_control 4.x:** follow its migration notes for the hardware and controller
  interfaces in `amr_can_hw` and `amr_controllers`. The pure logic (codec, timeouts, unwrap) and
  `amr_ecu_core` have no ROS dependency and stay as they are.
- **Re-measure the Humble-specific findings:** the `use_sim_time` pacing of the controller
  manager and the Fast DDS start-up stall were measured on Humble's versions; keep the
  enable-last order and repeat the M6 launch check.
- **Environment:** `ROS_LOCALHOST_ONLY` (used by `scripts/env.sh`) is deprecated in favour of
  `ROS_AUTOMATIC_DISCOVERY_RANGE`; on Ubuntu 24.04 `pip install --user` is blocked
  (PEP 668), so the user tools need a venv or pipx.

## Documents

[docs/PLAN.md](docs/PLAN.md) (design decisions D1–D7) · [docs/protocol.md](docs/protocol.md) ·
[docs/FMEA.md](docs/FMEA.md) · [docs/m1_sim.md](docs/m1_sim.md) · [docs/PROGRESS.md](docs/PROGRESS.md) ·
[docs/interview-notes.md](docs/interview-notes.md) (Turkish)

## Türkçe özet

Küçük bir diferansiyel sürüşlü kapalı alan AMR'si için sürüş ve güvenlik katmanı. Bir C++
`ros2_control` donanım arayüzü SocketCAN üzerinden simüle bir motor sürücü ECU'suyla
konuşur. ECU yazılım çekirdeği donanımdan bağımsız C++17'dir. Güvenlik katmanları hata
enjeksiyonuyla test edilir. Nav2, robotu Gazebo'da CAN bağlantısının içinden sürer.
Her şey simülasyonda ve sanal CAN'de (vcan) çalışır; gerçek donanımda denenmedi, güvenlik
katmanı sertifikalı değildir.

- Komutlar kesilince tekerlekler 1,0 m/s'den 543 ms'de durur (92 ms'de ECU zaman aşımı,
  ardından 451 ms kontrollü duruş; simüle zaman).
- Yük altında 100 Hz kontrol döngüsünün p99 jitter'ı SCHED_FIFO ile 27,2 µs, onsuz 112 µs
  (RT olmayan çekirdek, dizüstü).
- %5 CAN çerçeve kaybı navigasyonu değiştirmedi. Üç koşulda da (ideal sürüş, CAN, CAN + %5
  kayıp) 30 bacağın 30'u başarılı oldu; görev süresi medyanı 182,2 / 183,6 / 181,1 s. CAN
  zinciri adım yanıtına 16–40 ms ekliyor, ama Nav2'nin rampalı komutları bunu
  hissettirmiyor. Navigasyonu değiştiren, kayıp değil entegrasyon hatalarıydı (karışık
  zaman tabanı, başlangıçta DDS duraksaması); düzeltilene kadar koşu kaybettirdiler.
