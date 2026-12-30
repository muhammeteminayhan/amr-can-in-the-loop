# M6: navigation with CAN in the loop

Same locked test goals (`amr_bench/config/nav_goals_test.yaml`, SHA-256 `cc094338a9c4…`) under each condition; every run starts a fresh simulation with the robot at the origin and drives the legs in order. Ground truth is the Gazebo model pose; obstacles are the world's SDF boxes. A leg **succeeds** when Nav2 reports SUCCEEDED, the true final position is within 0.35 m of the goal and the footprint never touched an obstacle (fixed before the first test run).

| Condition | Runs | Legs succeeded | Nav2 SUCCEEDED | Mission time, median (sim s) | Mission path, median (m) | Min clearance (m) | Contacts | Recoveries | Collision Monitor stop / slow (s) | RTF median (worst 5 s) |
|---|---|---|---|---|---|---|---|---|---|---|
| gz (ideal drive) | 5 | 30 / 30 | 30 / 30 | 182.2 | 60.64 | 0.15 | 0 | 0 | 0.0 / 78.9 | 1.00 (0.45) |
| can | 5 | 30 / 30 | 30 / 30 | 183.6 | 60.61 | 0.14 | 0 | 0 | 0.0 / 78.9 | 0.74 (0.15) |
| can + 5 % loss | 5 | 30 / 30 | 30 / 30 | 181.1 | 60.53 | 0.15 | 0 | 0 | 0.0 / 74.9 | 0.80 (0.23) |

- gz (ideal drive): 2 launch(es) stalled before Nav2 was ready and were relaunched (start-up failures, not navigation results; logs kept).
- can + 5 % loss: 1 launch(es) stalled before Nav2 was ready and were relaunched (start-up failures, not navigation results; logs kept).

Mission time and path: sum over the legs of a run, median over the runs in which every leg succeeded. Min clearance: smallest footprint-to-box distance over all legs.

## Per goal

Successes, median time (sim s) and path (m) of the successful legs, and the smallest clearance (m) over all legs.

| Goal | gz (ideal drive) | can | can + 5 % loss |
|---|---|---|---|
| room_a | 5/5 · 19.2 s · 6.89 m · 0.18 m | 5/5 · 19.4 s · 6.90 m · 0.18 m | 5/5 · 19.5 s · 6.90 m · 0.18 m |
| room_b | 5/5 · 39.5 s · 10.87 m · 0.15 m | 5/5 · 39.1 s · 10.86 m · 0.14 m | 5/5 · 39.4 s · 10.86 m · 0.15 m |
| room_b_corner | 5/5 · 22.7 s · 5.66 m · 0.21 m | 5/5 · 22.8 s · 5.67 m · 0.21 m | 5/5 · 22.8 s · 5.67 m · 0.19 m |
| side_corridor | 5/5 · 44.5 s · 14.67 m · 0.15 m | 5/5 · 44.8 s · 14.65 m · 0.15 m | 5/5 · 44.4 s · 14.64 m · 0.16 m |
| corridor_east | 5/5 · 23.9 s · 9.40 m · 0.36 m | 5/5 · 24.6 s · 9.42 m · 0.31 m | 5/5 · 23.8 s · 9.38 m · 0.35 m |
| home | 5/5 · 31.9 s · 13.11 m · 0.49 m | 5/5 · 32.4 s · 13.13 m · 0.21 m | 5/5 · 32.4 s · 13.11 m · 0.23 m |

## Simulation checks

| Condition | Nodes checked | use_sim_time not true | Unexplained | Max abs(stamp − /clock) per topic (s) | /clock: longest gap (ms) | gaps > 100 ms | most sim time in 100 ms wall (ms) | Firmware power limit: min (W), s at ≤ 15 W | Mean CPU clock, min (MHz) |
|---|---|---|---|---|---|---|---|---|---|
| gz (ideal drive) | 28 | /amr_clock_probe, /bt_navigator_navigate_through_poses_rclcpp_node, /bt_navigator_navigate_to_pose_rclcpp_node, /gz_ros2_control | none | /diff_drive_controller/odom 0.089, /ground_truth/odom 0.090, /imu 0.040, /odometry/filtered 0.100, /scan 0.494 | 2741 | 5 | 105 | not recorded | not recorded |
| can | 29 | /amr_clock_probe, /bt_navigator_navigate_through_poses_rclcpp_node, /bt_navigator_navigate_to_pose_rclcpp_node | none | /diff_drive_controller/odom 0.269, /ground_truth/odom 0.089, /imu 0.040, /odometry/filtered 0.347, /scan 0.500 | 2760 | 23 | 353 | not recorded | not recorded |
| can + 5 % loss | 29 | /amr_clock_probe, /bt_navigator_navigate_through_poses_rclcpp_node, /bt_navigator_navigate_to_pose_rclcpp_node | none | /diff_drive_controller/odom 0.100, /ground_truth/odom 0.089, /imu 0.040, /odometry/filtered 0.099, /scan 0.494 | 2772 | 17 | 106 | not recorded | not recorded |

Expected exceptions (recorded per node in the run files): `gz_ros2_control` only fetches the robot description; the two `bt_navigator_*_rclcpp_node` helpers are spun only while a behaviour tree runs, so they do not answer; `spawner_*` are short-lived CLI nodes; `amr_clock_probe` measures /clock against the wall clock.

/clock columns: `amr_bench.clock_probe`, a process of its own subscribed to /clock, timing each message against CLOCK_MONOTONIC (worst over the runs). A long gap followed by a lot of sim time in a short wall time is a stall and a burst: every sim-time node stands still, then races to catch up.

Power columns (sampled once a second by the same probe): the package power limit the laptop firmware sets (Intel RAPL over MMIO) and the mean clock of all CPUs. When the firmware lowers the limit to ~10 W, every core drops to ~400 MHz and Gazebo falls behind real time.

## CAN side

| Condition | Frames through the injector | Dropped | ECU loop overruns | ECU max lateness (µs) | ECU CRC / sequence errors |
|---|---|---|---|---|---|
| can | 248,412 | 0 (0.00 %) | 4 | 126000.0 | 0 / 0 |
| can + 5 % loss | 247,259 | 12,237 (4.95 %) | 0 | 10000.0 | 0 / 0 |

ECU state per run (times on the ECU clock, sim s):

- can: enabled in 5 of 5 runs (median at 3.304 s); no faults
- can + 5 % loss: enabled in 5 of 5 runs (median at 3.405 s); no faults

## Process health

No process died while the robot was driving.
At shutdown (after the runner's SIGINT), 6 abnormal exits: collision_monitor. They happen after the measurement and do not affect it.

## Notes

- **Commits.** gz was measured at 5eba1c9 (2026-12-29), can and can + 5 % at 59ebcf7
  (2026-12-30, after a reboot). The only change between the two commits is docs/FMEA.md.
  A first can measurement at 5eba1c9 stopped at 21 of 30 legs when the machine rebooted;
  it was re-run whole and the partial data is not used.
- **Real-time factor.** gz ran at RTF 1.00 on the first boot; can and can + 5 % ran at
  0.72–0.80 on the second, after the reboot. A gz check run on the second boot ran at 0.70
  (6 of 6 legs; not in the tables). So the drive was not the cause.
  - *The cause is the laptop firmware.* Under sustained load it lowers the package power
    limit (Intel RAPL over MMIO; the MSR limit stays at 115 W) from 140 W to 10–22 W. While
    the limit is at 10 W, every core runs at 400 MHz for 40–50 s.
  - *Evidence.* A second gz run with a 1 s sampler (`results/raw/m6_power_check`, overall
    RTF 0.73) had RTF 0.25–0.28 in exactly those windows and 1.00 elsewhere. Thermal
    throttle counters stayed at 0.
  - *Earlier measurements* show the same pattern on some days: at 6b5a972 every run was at
    0.65–0.85, and at b53d4f5 can + 5 % fell from 1.00 to 0.64–0.71 between runs. The limit
    was not recorded then. Since c7400cf the /clock probe records it in every run.
  - *Effect on the comparison.* Every node runs on /clock, and the ECU runs in lockstep with
    it. A lower RTF therefore slows the whole simulation evenly, and the sim-time metrics
    above stay comparable. The earlier can measurement at b53d4f5 ran at RTF 1.00 with the
    same outcome (30 / 30 legs, mission median 182.9 s). The longer and more frequent /clock
    gaps of the can conditions come from the same power capping.
- **ECU overruns** (can: 4, worst 126 ms) are /clock jumps of more than 10 ECU periods, in
  sim time. The lockstep loop skips them with a single step. None was followed by a fault.
- **Start-up failures.** In these launches Nav2 never came up: either bt_navigator stayed
  inactive (can + 5 %) or its navigate_to_pose action server was never discovered (gz,
  twice). They happen before any goal is sent and, in can mode, before the drive is enabled.
  Each one was relaunched and is counted above. Earlier launches with logs traced the same
  symptom to lost lifecycle service responses in Fast DDS.

![Ground-truth paths](m6_nav_paths.png)

*Ground-truth paths of every run, one panel per condition, on the SLAM map; goals numbered in mission order.*

Generated by `python3 -m amr_bench.nav_report results/raw/m6/gz results/raw/m6/can results/raw/m6/can5 --out results/m6_nav --notes results/m6_nav.notes.md --repo .` at commit `57dd9cea5536` on 2026-12-30T02:22:43+00:00 (kernel 6.8.0-163-generic, governor powersave, seed None).
