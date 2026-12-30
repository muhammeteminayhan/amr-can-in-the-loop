# Recorded CAN session

`ecu_session.log` is a `candump -L` capture of vcan0. On the bus: the host stack
(`can.launch.py`: ros2_control with `amr_can_hw`), the ECU simulator (firmware core and
motor model) and the e-stop node on its own socket. It runs on the wall clock, without
Gazebo. `amr_bench.can_fixture` recorded it at commit 1846182. The command, the config
hashes and the script's step times are in `ecu_session.meta.json`. `test_dbc.py` checks
the log against the DBC and the protocol (docs/protocol.md).

| t (s) | On the bus |
|---:|---|
| 0.00 | ECU boots, then READY at 0.10 (ECU_STATUS, HB_ECU every 50 ms) |
| 0.78 | host drive configured: HB_HOST `INACTIVE` every 50 ms |
| 2.27 | MODE_REQ ENABLE, ECU ENABLED at 2.32, HB_HOST `ACTIVE`, WHEEL_CMD every 10 ms |
| 3.46 | WHEEL_CMD 6.667 rad/s on both wheels (0.5 m/s) |
| 5.46 | ESTOP_CMD active (then every 50 ms). ECU_FAULT(ESTOP) 0.2 ms later. The host's drive goes to error and sends MODE_REQ DISABLE; its last WHEEL_CMD is a zero |
| 5.71 | both wheels below 0.3 rad/s (controlled stop, category 1) |
| 7.95 | ESTOP_CMD release (reset request) at standstill: ECU READY |
| 9.41 | host drive configured again: new socket, its counters start at 0. The ECU takes it as a new host session (no sequence error) |
| 9.46 | MODE_REQ ENABLE accepted at once: ENABLED at 9.51 |
| 10.46 | MODE_REQ DISABLE (drive set inactive): READY |
| 11.47 | end |

## Two findings, fixed

The first recording (d439435, in git history) showed two protocol problems. Commit
1846182 fixed both, and this log was then recorded again.

- **Counter restart.** When its drive is configured again, the host starts its counters
  at 0. The ECU used to keep the old reference, so it counted 3 sequence errors (HB_HOST,
  WHEEL_CMD, MODE_REQ), rejected the first ENABLE and accepted the retry 53 ms later. Now
  a host that sent nothing valid for longer than the heartbeat timeout starts a new
  session: `RxSeqErrors` stays 0 and one ENABLE is enough.
- **Heartbeat period.** HB_HOST and the ESTOP_CMD repeat went out every 50 or 60 ms
  (about half each). They were sent from a 10 ms loop on "50 ms since the last one",
  and a cycle that ran a little early had to wait for the next one. Now they run on a
  fixed grid (`TxSchedule`): 130 of the 134 heartbeat intervals are 50 ± 1 ms, and the
  mean is 49.99 ms. The other four are 45–55 ms, next to an activation, whose lifecycle
  callback sends the heartbeat outside the write() cycle.

Record it again (vcan0 up, workspace built at a clean commit):

    scripts/ws_exec.sh python3 -m amr_bench.can_fixture \
        --out ros2_ws/src/amr_can_protocol/test/fixtures/ecu_session.log
