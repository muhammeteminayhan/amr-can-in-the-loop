- **Commits.** gz was measured at 5eba1c9 (2026-12-29), can and can + 5 % at 59ebcf7
  (2026-12-30, after a reboot). The only change between the two commits is docs/FMEA.md.
  A first can measurement at 5eba1c9 stopped at 21 of 30 legs when the machine rebooted;
  it was re-run whole and the partial data is not used.
- **Real-time factor.** gz ran at RTF 1.00 on kernel 6.8.0-149; can and can + 5 % ran at
  0.72–0.80 on 6.8.0-163, after the reboot. One extra gz run on the new boot (not in the
  tables; `results/raw/m6_rtf_check`) ran at 0.70 and succeeded on 6 of 6 legs. So the lower
  RTF comes from the machine after the reboot, not from the CAN drive. The cause was not
  found: no thermal throttling was recorded, and the NVIDIA driver was loaded. An earlier can
  measurement at b53d4f5 ran at RTF 1.00 with the same outcome (30 / 30 legs, mission median
  182.9 s). Every node runs on /clock, and the ECU runs in lockstep with it. A lower RTF
  therefore slows the whole simulation evenly, and the sim-time metrics above stay
  comparable. The longer and more frequent /clock gaps of the can conditions are part of
  the same machine state.
- **ECU overruns** (can: 4, worst 126 ms) are /clock jumps of more than 10 ECU periods, in
  sim time. The lockstep loop skips them with a single step. None was followed by a fault.
- **Start-up failures.** In these launches Nav2 never came up: either bt_navigator stayed
  inactive (can + 5 %) or its navigate_to_pose action server was never discovered (gz,
  twice). They happen before any goal is sent and, in can mode, before the drive is enabled.
  Each one was relaunched and is counted above. Earlier launches with logs traced the same
  symptom to lost lifecycle service responses in Fast DDS.
