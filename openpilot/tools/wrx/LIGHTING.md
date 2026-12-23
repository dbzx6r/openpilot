# WRX hazard previews

On a comma four with a saved WRX fingerprint and ignition off, open **Settings → Subaru lighting**. Tap a pattern for three seconds of animation. Tap it again to replay. The amber button shows the selection stored in `WrxHazardPreview`. Factory is the default. Opening the screen does not start an animation.

All six choices affect pixels only. The preview has no vehicle inputs apart from the UI's existing identification and offroad checks. It does not listen to the hazard switch or write to the car. Factory turn signals, hazards, warnings and courtesy flashes remain under vehicle control with any choice, including when the device is off. The preview does not depend on the WRX MADS switch. The alternative timings are illustrative choices for stationary shows on private property where permitted.

## Reproduce the observations offline

In an openpilot development environment with the matching parameter library built, run the following commands from the repository root. Pass consecutive full rlogs from one stationary test in segment order.

```sh
python -m unittest openpilot.tools.wrx.test_lighting
python -m openpilot.tools.wrx.lighting_log --preview "Wig-Wag" 0/rlog.zst 1/rlog.zst
```

The tool reads the two reports from bus 0 only. It checks message lengths, checksums, counters and continuity, then compares observed lamp pulses with the sustained state. The 250 ms gap check is an offline data quality check for these roughly 100 ms reports. It never affects the car. Only recorded both-side intervals receive simulated counts from the selected pattern. Each count starts at the first observed dashboard illumination and ends at the final falling edge. No command or vehicle feedback is simulated.

| Sequence | First dashboard light (s) | Last light off (s) | Flashes | Observed state lead (ms) |
|---|---:|---:|---:|---:|
| Left | 10.070 | 17.000 | 11 | 30.53 |
| Right | 24.330 | 31.819 | 12 | 50.42 |
| Hazards | 39.140 | 53.320 | 22 | 40.31 |
| Left courtesy | 61.160 | 62.810 | 3 | 39.51 |
| Right courtesy | 68.299 | 69.950 | 3 | 29.74 |
| Hazards | 75.639 | 82.569 | 11 | 39.99 |

Times are relative to the first recorded event in the two-segment test. The dashboard indication had a median 329.98 ms on and 330.04 ms off. These timestamps measure when the host received the messages. They cannot establish physical lamp timing or which module can control the lamps.

- The [Subaru DBC](https://github.com/dbzx6r/opendbc/blob/817ff321b923b06f3fffccdf499910e440fea67a/opendbc/dbc/generator/subaru/_subaru_global.dbc) identifies the individual dashboard indicators on `0x390`. The [upstream Subaru parser](https://github.com/commaai/opendbc/blob/master/opendbc/car/subaru/carstate.py) derives continuous blinker state from them. This change leaves that logic alone.
- In this recording, the high nibble of zero-based byte 3 in `0x3AE` tracked off, left, right or both across each blink cycle. On the two courtesy taps the low nibble cleared early. Bit 19 briefly rose on both activation and cancellation of each hazard sequence. The source of the signal and any command role remain unverified. Neither address appeared in host send requests.
- The [WRX angle safety configuration](https://github.com/dbzx6r/opendbc/blob/817ff321b923b06f3fffccdf499910e440fea67a/opendbc/safety/modes/subaru.h) does not allow sending either address. No Panda, safety, controller or bus changes are part of this feature.

## Limits of the existing harness

[SmartTap for the 2015–21 WRX](https://www.diodedynamics.com/smarttap-led-flasher-for-2015-2021-subaru-wrx.html) replaces a flasher relay. The [2022–25 Tail as Turn module](https://www.diodedynamics.com/products/2022-2025-subaru-wrx-tail-as-turn-backup-module-usdm) uses separate rear lamp hardware. Neither establishes a software interface on the VB WRX.

The [2024 WRX owner's manual](https://techinfo.subaru.com/stis/doc/ownerManual/MSA5M2405A_STIS-opt.pdf) describes hazards, three-flash signaling and other uses of the lamps. Both sides flashing alone cannot identify driver intent. [Adjacent-year service wiring](https://jdmfsm.info/Auto/Japan/Subaru/WRX/VB%20WRX%20%282022-2025%29/2024%20WRX%20VB%20Service%20Manual%20USDM/02%20Body%20and%20Electrical%20Wiring%20System%20-%20other.pdf#page=709) shows the body integrated unit, switch wiring and separate left and right output observations. The document header says 23MY despite the 2024 folder name.

The [Subaru D harness drawing](https://github.com/commaai/hardware/blob/master/harness/v3/Subaru_D_Harness.pdf) shows no dedicated lamp output. The [camera bridge](https://github.com/commaai/hardware/blob/master/harness/README.md#harness-box) provides observation of network traffic. No supported exterior pattern interface through that connection has been verified.

Before considering output, obtain the correct model year, trim and market wiring from [Subaru STIS](https://techinfo.subaru.com/stis/) and documented support for independent lamp operation through the installed connection. Verify factory priority and behavior on interruption, restart and loss of power. More recordings of the same switch movements cannot establish those capabilities.
