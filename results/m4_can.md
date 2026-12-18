# M4: controller-manager loop timing

Columns in microseconds. Period: time between consecutive `update()` calls. |Jitter|: |period − nominal|. Lateness: against the controller manager's fixed grid, relative to the earliest cycle (a lower bound of the wake-up latency). Overruns: periods longer than 1.5 nominal periods. Nearest-rank percentiles.

| Cell | Status | Cycles | Period p50 / p99 / max | \|Jitter\| p99 / p99.9 / max | Lateness p99 / max | Overruns | RT threads (cm) |
|---|---|---|---|---|---|---|---|
| can_100hz_fifo-off_stress-off | ok | 5,846 | 10,000 / 10,074 / 13,616 | 84.6 / 2,646 / 3,616 | 146 / 3,685 | 0 | none |
| can_100hz_fifo-off_stress-on | ok | 5,833 | 9,999 / 10,104 / 12,806 | 112 / 1,840 / 2,836 | 150 / 2,881 | 0 | none |
| can_100hz_fifo-on_stress-off | ok | 5,849 | 10,000 / 10,055 / 10,077 | 61.5 / 74.6 / 91.3 | 121 / 148 | 0 | FIFO 80 |
| can_100hz_fifo-on_stress-on | ok | 5,816 | 10,000 / 10,023 / 10,559 | 27.2 / 40.9 / 559 | 67.6 / 581 | 0 | FIFO 80 |
| can_250hz_fifo-off_stress-off | ok | 14,567 | 4,000 / 4,061 / 6,374 | 68.0 / 163 / 2,415 | 157 / 2,463 | 1 | none |
| can_250hz_fifo-off_stress-on | ok, host trip at 6.9 s (notes) | 14,579 | 4,000 / 4,092 / 7,147 | 131 / 2,108 / 3,157 | 155 / 3,191 | 7 | none |
| can_250hz_fifo-on_stress-off | ok | 14,600 | 4,001 / 4,055 / 4,153 | 61.0 / 88.9 / 171 | 132 / 242 | 0 | FIFO 80 |
| can_250hz_fifo-on_stress-on | ok | 14,537 | 4,000 / 4,010 / 4,134 | 13.8 / 25.1 / 139 | 22.7 / 148 | 0 | FIFO 80 |
| can_500hz_fifo-off_stress-off | ok | 29,008 | 2,000 / 2,025 / 3,757 | 26.8 / 96.9 / 1,757 | 66.9 / 1,810 | 4 | none |
| can_500hz_fifo-off_stress-on | ok | 29,147 | 2,000 / 2,055 / 4,957 | 64.1 / 1,890 / 2,957 | 112 / 3,016 | 17 | none |
| can_500hz_fifo-on_stress-off | ok | 29,167 | 2,000 / 2,017 / 2,207 | 20.0 / 30.7 / 207 | 34.3 / 231 | 0 | FIFO 80 |
| can_500hz_fifo-on_stress-on | ok | 29,010 | 2,000 / 2,010 / 2,103 | 12.0 / 17.7 / 103 | 25.6 / 111 | 0 | FIFO 80 |

## Bus side (can mode, candump on the host interface)

Frames inside each cell's measured interval only (start-up and shutdown excluded). Command latency: velocity command published → first changed WHEEL_CMD on the bus (steps at random phases, seeded). ECU response: WHEEL_CMD → the ECU's WHEEL_FB echoing its counter; the ECU steps at 1 kHz on its own grid, so within a run the response mostly reflects the phase between the two loops (p50 differs from cell to cell for that reason); p99 and max show the scheduling hiccups.

| Cell | Command latency p50 / p99 / max (µs), steps | ECU response p50 / p99 / max (µs) | WHEEL_CMD period p99 / max (µs) | Bus load mean / max (%) | E2E failures | Sequence gaps | ECU sim overruns / max late (µs), whole run |
|---|---|---|---|---|---|---|---|
| can_100hz_fifo-off_stress-off | 4,955 / 10,261 / 10,287, 106 | 86.8 / 164 / 2,045 | 10,075 / 13,612 | 5.3 / 5.6 | 0 | 0 | 0 / 3,512 |
| can_100hz_fifo-off_stress-on | 4,288 / 9,910 / 10,092, 108 | 851 / 873 / 3,791 | 10,127 / 12,804 | 5.3 / 5.4 | 0 | 0 | 0 / 2,988 |
| can_100hz_fifo-on_stress-off | 5,598 / 9,780 / 10,052, 108 | 439 / 466 / 532 | 10,064 / 10,092 | 5.3 / 5.4 | 0 | 0 | 0 / 1,424 |
| can_100hz_fifo-on_stress-on | 6,288 / 10,062 / 10,197, 107 | 596 / 615 / 622 | 10,025 / 10,560 | 5.3 / 5.4 | 0 | 0 | 0 / 930 |
| can_250hz_fifo-off_stress-off | 2,396 / 4,181 / 4,239, 107 | 649 / 742 / 3,282 | 4,062 / 6,372 | 11.8 / 12.0 | 0 | 0 | 0 / 2,708 |
| can_250hz_fifo-off_stress-on | 1,042 / 3,426 / 3,426, 13 | 415 / 430 / 434 | 4,070 / 7,138 | 11.8 / 11.8 | 0 | 0 | 1 / 103,705 |
| can_250hz_fifo-on_stress-off | 2,584 / 4,354 / 4,436, 108 | 462 / 548 / 571 | 4,057 / 4,158 | 11.8 / 12.0 | 0 | 0 | 0 / 51.6 |
| can_250hz_fifo-on_stress-on | 1,849 / 4,034 / 4,118, 104 | 749 / 761 / 769 | 4,011 / 4,134 | 11.8 / 12.0 | 0 | 0 | 0 / 1,657 |
| can_500hz_fifo-off_stress-off | 1,169 / 2,064 / 2,083, 107 | 279 / 367 / 1,281 | 2,028 / 3,761 | 22.6 / 23.0 | 0 | 0 | 0 / 3,060 |
| can_500hz_fifo-off_stress-on | 1,113 / 2,109 / 4,248, 105 | 946 / 963 / 2,003 | 2,057 / 4,964 | 22.5 / 23.0 | 0 | 0 | 0 / 5,989 |
| can_500hz_fifo-on_stress-off | 1,159 / 2,162 / 2,172, 108 | 328 / 347 / 375 | 2,019 / 2,206 | 22.6 / 22.9 | 0 | 0 | 0 / 294 |
| can_500hz_fifo-on_stress-on | 1,066 / 2,128 / 2,201, 107 | 587 / 598 / 627 | 2,016 / 2,152 | 22.6 / 22.9 | 0 | 0 | 0 / 264 |

Notes:

- can_250hz_fifo-off_stress-on: ECU link timeout 6.9 s into the measured interval. The ECU simulator ran 104 ms late (1 overrun in the run); it has no RT priority in FIFO-off cells. The host's 100 ms link timeout caught the silence; the hardware interface went to its error state and stopped transmitting (the designed fail-safe; it does not recover by itself). Bus statistics cover the interval up to the trip; the loop statistics cover the whole interval, after the trip without CAN I/O.

Setup: 60.0 s per cell, the first 2.0 s discarded; controller manager on CPU 4, ECU simulator on CPU 6; FIFO priority 80; stress: `stress-ng --cpu 0 --vm 2 --vm-bytes 256M --switch 4`; kernel 6.8.0-149-generic (not PREEMPT_RT), governor powersave.

![Period histograms](m4_can_period_hist.png)

Measured by `python3 -m amr_bench.run_m4 --hw can --capture --out results/m4_can` at commit `7c86147643ce` on 2026-12-18T09:33:32+00:00; the tables were recomputed from those raw files:

Generated by `python3 -m amr_bench.run_m4 --reanalyze --out results/m4_can --repo .` at commit `7238fd182be0` on 2026-12-18T09:41:23+00:00 (kernel 6.8.0-149-generic, governor powersave, seed 1).
