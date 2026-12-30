# CAN protocol

Single source of truth: [`ros2_ws/src/amr_can_protocol/dbc/amr.dbc`](../ros2_ws/src/amr_can_protocol/dbc/amr.dbc).
The C encoder/decoder in `amr_can_protocol/generated/` is produced from it with
`make codegen` (cantools 45.4.0, `--use-float --use-round`) and committed; CI regenerates
it and fails if the result differs.

## Physical layer and framing

- CAN 2.0A, 11-bit identifiers, classic frames (DLC ≤ 8).
- Nominal bit rate 500 kbit/s. It is used for the bus-load budget. On `vcan` there is no
  bit timing, so arbitration and bandwidth are modelled by the fault injector.
- Multi-byte signals are little endian (Intel byte order, `@1` in the DBC).

## Messages

| ID | Name | Sender → receiver | DLC | Timing | Content |
|---:|---|---|---:|---|---|
| 0x010 | `ESTOP_CMD` | SAFETY → ECU | 2 | on change, then every 50 ms while active | `EstopActive`, `ResetRequest`, `Source` |
| 0x020 | `ECU_FAULT` | ECU → HOST | 4 | once on every entry into FAULT/ESTOP | state, fault code, detail |
| 0x050 | `MODE_REQ` | HOST → ECU | 2 | event | 1 enable, 2 disable, 3 fault reset |
| 0x100 | `WHEEL_CMD` | HOST → ECU | 6 | every controller cycle (100–500 Hz) | left/right wheel speed, int16 × 0.001 rad/s |
| 0x180 | `WHEEL_FB` | ECU → HOST | 8 | after each accepted command, and at least every 10 ms | 16-bit tick counters, ECU sample time, command-counter echo |
| 0x200 | `ECU_STATUS` | ECU → HOST | 8 | 50 ms | state, fault, flags, duties, rx error counters |
| 0x700 | `HB_HOST` | HOST → ECU | 2 | 50 ms | host state |
| 0x701 | `HB_ECU` | ECU → HOST | 2 | 50 ms | ECU state |

### Why these identifiers

On CAN the lowest identifier wins arbitration, so the ID order is the priority order:

1. **E-stop first (0x010).** It has to win against everything, including a babbling
   node sending wheel commands. IDs below 0x010 stay free, e.g. for a future
   network-management frame, as CANopen does with 0x000.
2. **Fault and mode change next.** They are rare, and the host should learn about a
   FAULT before the next feedback frame.
3. **Command before feedback.** Within a control cycle the command is the
   latency-critical frame.
4. **Status and heartbeats last.** If the bus is overloaded they are the first frames to
   be delayed. That is acceptable, because the heartbeat timeout is 5 periods long.
   The 0x700 range follows the CANopen heartbeat convention.

A flood on an identifier below 0x010 still blocks the e-stop. This is the
"babbling idiot" failure, and no identifier choice can prevent it. It is tested in M5:
the command timeout stops the wheels because commands cannot get through either. A real
robot needs a hardwired e-stop circuit (STO), which this protocol cannot replace.

## End-to-end protection (E2E)

Every frame carries:

- **byte 0: CRC-8 SAE J1850.** Polynomial 0x1D, init 0xFF, xor-out 0xFF, the CRC of
  AUTOSAR E2E profile 1. It is computed over a 2-byte **Data ID** followed by bytes
  1..DLC-1. The Data ID is the CAN identifier and is not transmitted.
- **byte 1 [3:0]: 4-bit rolling counter**, +1 per transmission of that message.

The receiver (`E2EReceiver`) classifies each frame:

| Result | Condition | Action |
|---|---|---|
| `OK` | counter +1 | accept |
| `OK_SOME_LOST` | counter +2..+7 | accept: frames were lost, but this is the newest data |
| `REPEATED` | same counter | reject. Catches duplicates and a stuck sender |
| `WRONG_SEQUENCE` | counter +8..+15 (older) | reject. Catches reordered or stale frames; the receiver re-synchronises on it |
| `WRONG_CRC` | CRC mismatch | reject. Catches corruption and a payload under the wrong ID |
| `WRONG_LENGTH` | DLC differs | reject |

What each mechanism catches:

- **CAN's own 15-bit CRC** already detects bit errors on the wire. The E2E CRC adds
  protection against errors *outside* the wire, which the CAN controller never sees:
  corruption in a gateway, buffer or driver, and a frame placed under the wrong ID.
- **Data ID in the CRC:** a 6-byte payload that arrives as another 6-byte message fails
  the check (masquerading).
- **Counter:** detects lost, repeated, stuck and reordered frames. The CRC cannot see
  these, because each of those frames is valid on its own.
- **Timeouts:** detect silence. The other mechanisms only judge frames that do arrive.

With a 4-bit counter, a window of 7 splits "newer" from "older" exactly in half. A gap
longer than 7 frames looks like an old frame, is rejected once, and re-synchronises.
At 100 Hz a gap of 7 frames is 70 ms, still inside the 100 ms command timeout.

**New host session.** A sender that restarts (a host process restart, or the host's drive
going to error and being configured again with a new socket) starts its counters
anywhere. If nothing valid came from the host for longer than the host heartbeat
timeout (250 ms), the ECU resets its references for `HB_HOST`, `WHEEL_CMD` and
`MODE_REQ`, so the new sender's first frames are `INITIAL`, not sequence errors.
Without this, the recorded session (amr_can_protocol/test/fixtures) showed 3 sequence
errors after the e-stop and a rejected first ENABLE. It is safe: after that silence the
ECU is not ENABLED (command timeout), and ENABLE needs a heartbeat accepted within the
timeout, so one stale or replayed frame accepted this way cannot move the wheels.
`ESTOP_CMD` comes from a separate node and keeps its own reference; an active e-stop is
honoured even when out of sequence.

### Error-rate fault

Rejected frames feed a leaky bucket: +8 per error and −1 per accepted frame, with
FAULT at 256. This follows the CAN controller's own error confinement (TEC +8/−1).
Sporadic errors never trip it. A sustained error ratio above 1/9 does. If *every*
command is corrupted, the 100 ms command timeout fires first.

### Periodic frames from a coarser loop

The host sends `HB_HOST` from the ros2_control `write()` cycle (10 ms at 100 Hz), and the
e-stop node repeats `ESTOP_CMD` from a 10 ms timer. Neither sends on "period elapsed
since the last send": with a little jitter that rounds half the intervals up to the next
tick, so in the recorded session the 50 ms frames went out every 50 or 60 ms.
`TxSchedule` (`amr_can_protocol/tx_schedule.hpp`) keeps the due times on a fixed grid
and sends up to a tenth of a period early. From a 10 ms loop each interval is then
50 ms ± the loop's jitter. From a faster loop an interval may move by one tick, and the
mean stays exactly 50 ms.

## Timeouts and states

| Mechanism | Where | Value | Reaction |
|---|---|---|---|
| Command timeout | ECU | 100 ms without a valid `WHEEL_CMD` while ENABLED | FAULT `CMD_TIMEOUT`, controlled stop |
| Host heartbeat timeout | ECU | 250 ms without a valid `HB_HOST` | FAULT `HB_TIMEOUT` when ENABLED; ENABLE refused otherwise |
| ECU heartbeat / feedback timeout | host (`amr_can_hw`) | configurable, default 100 ms | `read()` returns `ERROR` |
| E2E error rate | ECU | bucket ≥ 256 | FAULT `E2E_ERROR_RATE` |
| Encoder plausibility | ECU | \|duty\| > 0.6 and \|speed\| < 0.5 rad/s for 300 ms | FAULT `ENCODER_PLAUSIBILITY` |

**Choosing the command timeout.** It trades false trips against stopping distance:

- **False trips:** with independent frame loss *p* at 100 Hz, a false trip needs 10
  consecutive losses. The rate per hour is about 360 000 · (1−*p*) · *p*¹⁰. That is
  ~4·10⁻¹⁵ at 1 %, ~3·10⁻⁸ at 5 % and ~0.03 at 20 %.
- **Stopping distance:** the robot travels *v* · *t*<sub>timeout</sub> before it starts
  to brake, 0.10 m at 1 m/s.

M5 measures both: false trips per hour, and stop time and distance.

ECU states (see `amr_ecu_core/ecu.hpp`):

```
BOOT --boot time--> READY --ENABLE (host heartbeat ok)--> ENABLED
ENABLED --DISABLE--> READY                     (controlled stop, then torque off)
ENABLED --timeout / E2E rate / plausibility--> FAULT        (latched)
any --ESTOP_CMD(active)--> ESTOP                            (latched)
FAULT --FAULT_RESET at standstill--> READY
ESTOP --ESTOP_CMD(inactive, reset) at standstill--> READY
```

FAULT and ESTOP never lead straight back to ENABLED: getting out takes an explicit reset
followed by a new ENABLE. On e-stop the ECU performs a stop category 1 (controlled
deceleration at 30 rad/s², then torque off) or, by configuration, category 0 (torque off
immediately). Both are modelled in software only.

## Encoder feedback and wraparound

`WHEEL_FB` carries the lower 16 bits of free-running wheel tick counters (16384
counts/rev) and the ECU sample time in units of 100 µs (also 16 bits). The host unwraps
both with a signed modular difference:

```cpp
int32_t delta = static_cast<int16_t>(static_cast<uint16_t>(now - before));
```

This is exact as long as the true difference is below half the range:

- **Ticks:** 32768 counts = 2 wheel revolutions. At the 20 rad/s maximum that takes
  0.63 s.
- **Time:** 3.28 s.

The host's feedback timeout (100 ms) declares the link dead long before either limit,
so an ambiguous unwrap cannot happen in an operational state.

The host computes wheel speed as Δticks / Δsample-time, with the timestamps the ECU
took when it sampled the counters. Host-side scheduling jitter therefore does not enter
the speed estimate.

`CmdCounterEcho` repeats the counter of the last accepted `WHEEL_CMD`, which lets the
benchmark match each feedback frame to the command it answers (M4 latency).

## Bus load

See [`results/busload.md`](../results/busload.md), generated from the DBC by
`python3 -m amr_bench.busload`. At a 500 Hz controller rate, the worst case including
stuff bits is about 26 % of 500 kbit/s.
