# FMEA: drive and safety layer

A failure mode and effects analysis of the software drive chain: velocity command →
`safety_supervisor` → `diff_drive_controller` → `amr_can_hw` → CAN → ECU firmware → motor,
plus the e-stop over CAN. **Every row has at least one automated test.** The timing figures
come from the simulated-time runs in [results/fmea_sim.md](../results/fmea_sim.md): the real
ECU firmware core and motor model, the real host-side client and e-stop sender, and the
fault injector with a 500 kbit/s bit-timing and arbitration model, all on a simulated clock.
They are deterministic and are not hardware measurements.

**Scope and limits.** This is an engineering FMEA of the software design. It is not a
safety assessment to ISO 13849 / IEC 61508, and nothing here is certified. The layer models
ideas from ISO 3691-4 (protective stop, stop categories, no automatic restart) in software.
On a real robot the protective functions must be built on safety-rated hardware: a
hardwired e-stop circuit with safe torque off (STO) on the motor driver, a safety laser
scanner with protective fields, and a hardware watchdog on the ECU. Rows that rely on
something only that hardware can provide say so under *Residual risk*.

Test IDs: `F*`/`E*` are in `amr_fmea_tests`. The others are named `Suite.Test` in their
package: `StateMachine`, `EcuIo` and `Pi` are in `amr_ecu_core`, `CanSystem*` in
`amr_can_hw`, `CommandGate` and the node test in `amr_safety`.

## Detection and reaction budget

| Mechanism | Where | Threshold | Reaction |
|---|---|---|---|
| Command timeout | ECU | no valid WHEEL_CMD for 100 ms (10 periods) | FAULT `CMD_TIMEOUT`, controlled stop |
| Host heartbeat timeout | ECU | no HB_HOST for 250 ms | FAULT `HB_TIMEOUT`, controlled stop |
| E2E error rate | ECU | leaky bucket +8 / −1, threshold 256 (> ~11 % sustained) | FAULT `E2E_ERROR_RATE`, controlled stop |
| Encoder plausibility | ECU | duty > 0.6 and speed < 0.5 rad/s for 300 ms | FAULT `ENCODER_PLAUSIBILITY`, stop |
| Link timeout | host (`amr_can_hw`) | no valid ECU frame for 100 ms | `read()` ERROR → component leaves ACTIVE, no more commands |
| ECU not ENABLED | host (`amr_can_hw`) | ECU state ≠ ENABLED while active | `read()` ERROR (as above) |
| Stale velocity command | `safety_supervisor` | input older than 200 ms | zero output |
| Stale velocity command | `diff_drive_controller` | `cmd_vel_timeout` 0.5 s | zero wheel commands |
| E-stop | ECU via own CAN socket | ESTOP_CMD(active), repeated every 50 ms | latched ESTOP, category 1 stop, release only at standstill |

Controlled stop (category 1, as in IEC 60204-1): deceleration at 30 rad/s² (2.25 m/s² at the
wheel), torque off after 30 ms below 0.3 rad/s, at most 1.5 s. Category 0 (torque off at
once) is a configuration option.

## Communication faults

| ID | Failure mode | Effect if unmitigated | Detection | Reaction | Tests | Result (simulated) | Residual risk |
|---|---|---|---|---|---|---|---|
| F1 | Random frame loss, 5 % both ways | jerky motion, spurious stops | E2E counter (lost frames visible as gaps) | none needed: 10 consecutive losses required for a stop | F1 | 60 s at 1 m/s: no trip | correlated bursts ≥ 100 ms stop the robot (by design) |
| F2 | Cable or connector cut | robot keeps the last command | ECU command timeout; host link timeout | ECU: FAULT + controlled stop; host: `read()` ERROR | F2, `CanSystemTest.CableCutLatchesEcuFaultAndReactivationResetsIt` | FAULT 92 ms after the cut, wheels stopped 451 ms later (from 1 m/s) | stopping distance grows with speed (see E1) |
| F3 | Sustained partial corruption (EMI), 30 % of host frames | wrong wheel speeds | CRC-8 with data ID rejects the frames; error-rate monitor | FAULT `E2E_ERROR_RATE`, stop | F3, `EcuIo.SustainedCorruptionTripsErrorRate` | tripped after 921 ms; no 100 ms command gap ever occurred | undetected corruption: CRC-8 misses ~1/256 of random multi-bit errors that also pass CAN's CRC-15 |
| F4 | Total corruption burst | wrong wheel speeds | CRC-8; no valid command | FAULT `CMD_TIMEOUT` (fires before the error-rate threshold) | F4, `EcuIo.CorruptedCommandsDoNotRefreshTheTimeout` | FAULT 92 ms after burst start | — |
| F5 | Stuck sender: host software hangs, the CAN controller repeats the last WHEEL_CMD | robot keeps driving on stale data | E2E: repeated counter is not a fresh command | FAULT `CMD_TIMEOUT` | F5, `EcuIo.StuckCounterDetectedByTimeout` | FAULT 92 ms after the hang | — |
| F6 | ECU transmitter dead (still receives) | host blind: odometry frozen, ECU health unknown | host link timeout | host stops commanding; ECU times out | F6, `DriveClient.LinkTimeoutWhenEcuStops` | host detection 110 ms, ECU FAULT 202 ms | — |
| F7 | Babbling node with high priority saturates the bus | commands never arrive | ECU command timeout | FAULT, stop | F7 | FAULT 92 ms after the flood starts | bus unusable until the node is removed; CAN has no bus guardian |
| F8 | Heavy bus load (~50 % flood) | higher latency | — | none needed | F8 | no trip; queueing delay below 1 ms | — |
| F9 | Gateway delay 5 ± 2 ms | higher latency, jitter, reordering | E2E counter | none needed | F9 | no trip; round trip 10–30 ms | delays approaching 100 ms trip the command timeout (by design) |
| F10 | Duplicated and reordered frames (2 % each) | applying an old command | E2E: repeated / out-of-sequence counters rejected | stale command not applied | F10, `EcuIo.ReorderedStaleCommandIsNotApplied` | no trip | — |
| F11 | ECU receive flood (many frames per step) | control loop overrun | bounded rx per step (16) | excess frames wait for the next step | `EcuIo.FloodIsBoundedPerStep` | loop period kept | — |

## E-stop

| ID | Failure mode / requirement | Effect if unmitigated | Detection | Reaction | Tests | Result (simulated) | Residual risk |
|---|---|---|---|---|---|---|---|
| E1 | Stopping performance | — | — | latch, controlled stop, torque off | E1 (0.5 and 1.0 m/s), `StateMachine.ControlledStopTimeMatchesDecelLimit` | 0.5 m/s: latch 1 ms, stopped 236 ms, **64 mm**; 1.0 m/s: latch 1 ms, stopped 453 ms, **228 mm** | the plant model has no wheel slip or load; real distances are longer |
| E2 | Release while moving; automatic restart after release | robot restarts unexpectedly | ECU accepts the release only at standstill; release leads to READY, never ENABLED | drive must be re-enabled on purpose | E2, `StateMachine.EstopLatchesAndNeedsReleaseWithReset` | release ignored while stopping; stays READY | — |
| E3 | Control path hung but still commanding | commands override the stop | e-stop has its own socket; ECU ignores commands while latched | stop | E3 | latch 1 ms, stopped despite 1 m/s commands | the host could still send a release: needs a hardwired reset on a real robot |
| E4 | E-stop frame lost | stop delayed | — | ESTOP_CMD repeated every 50 ms while engaged | E4 (40 seeded trials, 5 % loss) | worst latch 52 ms (60 ms before the repeat ran on a fixed grid, 1846182); 2 of 40 trials above 2 ms | two consecutive losses add another 50 ms |
| E5 | Babbling node **above** e-stop priority (ID < 0x010) | e-stop frame never arrives | none for the e-stop itself | the ECU's command timeout stops the robot anyway | E5 | stopped 523 ms after the press, by FAULT `CMD_TIMEOUT` | **known limitation**: e-stop over CAN shares the bus's failure modes; a real robot needs a hardwired e-stop with STO |
| E6 | E-stop sender restarts (counter back to 0) | first e-stop rejected as out of sequence (+50 ms) | — | ECU honours an e-stop with a valid CRC regardless of the counter (fail-safe acceptance); a release still needs the full E2E check | E6, `StateMachine.EstopIsHonouredOutOfSequenceButReleaseIsNot` | latch ≤ 2 ms | a replayed old e-stop frame causes a stop (safe direction) |
| E7 | Activation while the e-stop is latched | — | `on_activate` checks the ECU state | activation refused; only the e-stop path releases it | `CanSystemTest.LatchedEstopBlocksActivation` | refused | — |

## Host and ECU faults

| ID | Failure mode | Effect if unmitigated | Detection | Reaction | Tests | Result | Residual risk |
|---|---|---|---|---|---|---|---|
| H1 | Controller manager stalls (no `write()` for 150 ms) | last command stays applied | ECU command timeout | FAULT, stop; host `read()` ERROR on the ECU state | `CanSystemTest.EcuFaultWhileActiveGivesReadError`, `StateMachine.CommandTimeoutLatchesFault`; observed in M6 (Gazebo, can mode): a start-up DDS delivery stall held the loop for 0.34 s | FAULT `CMD_TIMEOUT` (5 of 42 launches before the enable-last order, 0 of 28 after) | simulation only: under `use_sim_time` the loop waits for /clock, so a DDS stall towards the controller manager while the drive is enabled still trips the ECU (PLAN D4) |
| H2 | ECU firmware hangs | motors keep the last PWM | host link timeout | host error state | `CanSystemTest.SilentEcuGivesReadErrorWithinLinkTimeout` | detected within 120 ms | **a hung ECU cannot stop its own motors**: a real ECU needs a hardware watchdog that removes PWM / enables STO |
| H3 | Host heartbeat lost (host alive but its heartbeat path is not) | ECU cannot tell the host is gone | heartbeat timeout 250 ms | FAULT `HB_TIMEOUT`; enable refused without heartbeat | `StateMachine.HeartbeatTimeoutFaults`, `StateMachine.EnableRefusedWithoutHostHeartbeat` | FAULT | — |
| H4 | Blocked wheel or encoder disconnected | motor drives at full duty, overheats | plausibility check (high duty, no speed, 300 ms) | FAULT `ENCODER_PLAUSIBILITY`, stop | `StateMachine.EncoderPlausibilityDetectsBlockedWheel` | FAULT | slow encoder drift is not detected |
| H5 | NaN / inf velocity command | undefined wheel commands | `isfinite` checks in the supervisor, the plugin and the ECU | zero | `CommandGate.NonFiniteIsZero`, `CanSystemTest.NonFiniteCommandIsSentAsZero` | zero sent | — |
| H6 | Upstream command stream stops (navigation crashed) | robot keeps the last twist | supervisor 200 ms watchdog; controller 0.5 s timeout | zero output | `CommandGate.PassesFreshCommandsAndGoesStale`, `amr_safety/test_supervisor_node` | zero after 200 ms | — |
| H7 | Excessive command | over-speed | clamp in the supervisor, the controller limits and the ECU `max_wheel_speed` | clamped | `CommandGate.ClampsToTheEnvelope`, `Pi.OutputIsSaturated` | clamped | — |
| H8 | Integrator windup while saturated or blocked | overshoot when released | clamping anti-windup | bounded integrator | `Pi.AntiWindupKeepsIntegratorBoundedAndRecoversFast` | peak < 1.4× and ≥ 4× faster settling than a naive PI | — |
| H9 | CAN interface missing at start-up | Humble's controller manager aborts: the whole control stack dies | `on_configure` fails cleanly | hardware starts unconfigured; `drive_enable` retries; torque comes last (configure, controllers, then enable once `enable_after` reports the stack up) | `test_drive_enable.py`, `CanSystemSocket.ConfigureFailsCleanlyWithoutInterface`; manual launch check (2026-12-18) | controller manager stays up | — |
| H10 | Drive re-enabled while the wheels are still stopping | ECU refuses ENABLE silently | — | plugin repeats the request every 50 ms until it is taken | `CanSystemTest.ReactivationRightAfterDeactivationWaitsForTheStop` | enabled after the stop | — |

## Not covered yet

- False trips per hour, measured: the simulated runs above show none in 60 s at 5 % loss.
  docs/protocol.md has the analytic estimate. A long vcan run with the fault injector is
  planned for M5 (needs vcan).
- Nav2 Collision Monitor (protective field from the laser): M6.
- Wall-clock behaviour (scheduling jitter, socket queues) of the same faults on vcan: the
  `fault_injector` bridge exists; the vcan launch tests run once vcan is available.
