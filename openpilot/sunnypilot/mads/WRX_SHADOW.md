# 2024 WRX 6MT shadow logging

This experiment observes cruise-main standby in dashcam mode. The driver remains responsible for steering, acceleration and braking. It does not enable driving assistance. The shadow runs automatically on the passive 2024 profile with configured Panda safety mode `noOutput`. No MADS setting, SSH connection or OBD adapter is needed.

## Capture one route

1. Verify the installed branch is `sunnypilot-wrx-clean`. Expect the dashcam indication. Let the camera calibrate. Leave factory LKAS off and start with cruise main off.
2. When safe on a controlled course, drive normally in a forward gear with the clutch fully released. While traveling steadily on a straight section, turn cruise main on once. Leave ACC in standby without SET or RES. Keep both hands on the wheel and continue steering normally.
3. Allow 10–15 seconds in standby if conditions permit. Turn main off. This is the most useful portion of the capture.
4. For a brake sample, start another main-only interval when ready. Brake normally as needed and leave main unchanged for several seconds after release. For a gear sample, use another fresh main-on interval before a normal shift. Do not delay a necessary steering, brake or shift input to complete a sample.
5. Stop safely before reviewing anything. Save the entire route as full `rlog.zst` segments, including segment zero. Quick logs omit many short transitions. No camera uploads are needed.

A parked switch press is still logged. It cannot initiate a moving session later. No deliberate hands-off test, steering challenge or factory LKAS engagement is needed.

## Interpretation

`card` adds an optional `carStateSP.wrxShadow` record to the existing full-rate message. Absent records indicate that the observer was unavailable or skipped. Check the fingerprint, transmission, safety configuration and startup log. A recorded rejection is useful even if no session started.

| Fields | Meaning |
|---|---|
| `version`, `canMonoTime`, `modelMonoTime`, `paramsMonoTime` | Schema version and input timestamps in nanoseconds |
| `switchEvent`, `pending`, `pairedRelease` | Counter-matched switch outcome, including the paired cancel pulse that accompanies main-on |
| `main`, `acc`, `brake`, `cameraSelected`, `cameraRequest`, `driverInput` | Decoded observations. Read the adjacent `carState` and raw CAN for clutch, gear, driver torque and fault details |
| `candidate`, `reason` | Hypothetical standby session before Panda authorization, or the current reason for waiting or stopping |
| `modelValid`, `calibrated`, `monitoringValid`, `monitoringLockout` | Freshness and readiness checks for the projected trajectory |
| `measuredDeg`, `targetDeg` | Measured wheel angle and projected standard-model target. Idle targets track the measured wheel |
| `angleSample`, `projectedDeg`, `maxAngleDeg`, `maxDeltaDeg`, `limitsOk`, `conflictSinceStart` | Read the projected angle and numerical limits only when `angleSample` is true, nominally at 50 Hz |
| `pandaFresh`, `pandaMonoTime`, `pandaMode`, `pandaNoOutput`, `pandaLateralAllowed` | Actual first Panda report, independent of the candidate. A passive device can report diagnostic mode |

The observer waits for an off-to-on transition and the matching release while ACC remains off. Main already on at boot, cancel, ACC-to-standby, brake release, clearing a fault or finishing a shift cannot initiate a session. Either EyeSight selection or a continuing camera angle request vetoes the session. Brake and loss of forward gear end this experiment. Driver torque can veto entry. During a session it is logged separately from explicit disengagement.

The projection uses `modelV2.action.desiredCurvature`, vehicle parameters, the standard curvature limiter and the WRX angle replay. Each tick follows the recorded driver's trajectory. It cannot predict the closed-loop trajectory of an assisted vehicle. It does not run the live MADS state machine, synthesize a lateral heartbeat, transmit a steering request or establish EPS acceptance. `limitsOk` compares numerical bounds only. Real Panda authorization, packet timing, command forwarding and physical handoff require separate verification.
