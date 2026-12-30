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
