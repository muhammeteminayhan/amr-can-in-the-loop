# Recorded CAN session

`ecu_session.log` is a `candump -L` capture of vcan0. On the bus: the host stack
(`can.launch.py`: ros2_control with `amr_can_hw`), the ECU simulator (firmware core and
motor model) and the e-stop node on its own socket. It runs on the wall clock, without
Gazebo. `amr_bench.can_fixture` recorded it at commit d439435. The command, the config
hashes and the script's step times are in `ecu_session.meta.json`. `test_dbc.py` checks
the log against the DBC and the protocol (docs/protocol.md).

| t (s) | On the bus |
|---:|---|
| 0.00 | ECU boots, then READY at 0.10 (ECU_STATUS, HB_ECU every 50 ms) |
| 0.79 | host drive configured: HB_HOST `INACTIVE` |
| 1.61 | MODE_REQ ENABLE, ECU ENABLED at 1.66, HB_HOST `ACTIVE`, WHEEL_CMD every 10 ms |
| 2.46 | WHEEL_CMD 6.667 rad/s on both wheels (0.5 m/s) |
| 4.45 | ESTOP_CMD active (then every 50 ms). ECU_FAULT(ESTOP) 0.6 ms later. The host's drive goes to error and sends MODE_REQ DISABLE; its last WHEEL_CMD is a zero |
| 4.70 | both wheels below 0.3 rad/s (controlled stop, category 1) |
| 6.93 | ESTOP_CMD release (reset request) at standstill: ECU READY at 6.94 |
| 8.10 | host drive configured again: its counters start at 0 |
| 8.15 | MODE_REQ ENABLE with counter 0 is rejected as a sequence error, the retry at 8.20 is accepted: ENABLED at 8.25 |
| 9.47 | MODE_REQ DISABLE (drive set inactive): READY at 9.51 |
| 10.48 | end |

Two findings from this log, kept in the record (see docs/PROGRESS.md):

- When its drive is configured again, the host starts its counters at 0. The ECU still
  holds the old reference, so it counts the jump as a sequence error: `RxSeqErrors` goes
  0 → 3 (HB_HOST, WHEEL_CMD, MODE_REQ). The first ENABLE is rejected, and the host's retry
  53 ms later is accepted.
- The host heartbeat runs at 50 or 60 ms (about half each), not at a steady 50 ms. It is
  sent from the 10 ms write() cycle when "50 ms since the last one" is reached, and a
  cycle that runs a little early has to wait for the next one.

Record it again (vcan0 up, workspace built):

    scripts/ws_exec.sh python3 -m amr_bench.can_fixture \
        --out ros2_ws/src/amr_can_protocol/test/fixtures/ecu_session.log
