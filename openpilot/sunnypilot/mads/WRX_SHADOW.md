# 2024 WRX 6MT shadow logging

This observer compares cruise selection, the paired main switch pulse and a numerical steering projection in dashcam mode. The driver remains responsible for steering, acceleration and braking. The observer runs automatically on the passive 2024 profile with configured Panda safety mode `noOutput`. It cannot engage driving assistance.

## Cruise selection in versions 2 and 3

| Vehicle state | `requestedMode` | Assistance being modeled |
|---|---|---|
| Main unavailable or off | `off` | None |
| Main ready, ACC off | `standby` | Steering only |
| ACC set | `combined` | Steering plus factory EyeSight speed control |
| Set speed canceled, main still on | `standby` | Return to steering only |

Read `requestedMode` as the decoded selection, independent of any grant. The ACC flag describes factory speed control. The observer never commands throttle or braking. A brake press, clutch operation or camera request can interrupt the angle calculation while main stays selected. Always check input validity and the projection veto before interpreting a transition.

## Comparing a request with permission

The WRX has separate cruise-main and ACC messages. The main switch also produces two cancel indications. After a confirmed main-on transition the car interface emits one `mainCruise` release event if the inputs remain valid through the paired clear. The next clean vehicle update checks for a new Panda report. A report received just before the release was published cannot enable the system. A new report must arrive within the original request window. An ACC cancellation alone never emits this button event.

On the device, Python timestamps `carState` using the monotonic clock. The C++ publisher timestamps `pandaStates` using the boot clock, which includes suspend time on Linux. The WRX comparison converts the original car-state timestamp to the boot clock and checks report age at both publication and delivery. A queued report cannot become current by arriving late. Replay retains the recorded timestamps.

Four different results matter when reviewing a replay.

1. The ordinary WRX interface reports the switch and the shadow computes a proposed trajectory. The passive profile cannot engage. Stock openpilot logs reserve the field used for sunnypilot's lateral permission, so its value in a stock log cannot establish a grant or a denial.
2. The host tests in `opendbc/safety/tests/test_wrx.py` feed decoded inputs into an isolated copy of the PCM and MADS state machines. The angle check requires a real grant in that copy. Brake, takeover, invalid reception, angle and rate limits still apply. A passing fixture does not imply a packet was transmitted.
3. The standard WRX profile checks incoming messages and leaves the factory camera path intact. Normal identification still selects dashcam operation. The controller produces no WRX commands and the effective brake setting remains Disengage.
4. The separate 2024 manual host candidate feeds packed CAN through the actual Subaru controller and the C safety hooks compiled into `libsafety`. Its active profile exists only in the test harness. Neither those frames nor a successful TX hook establish what a physical Panda, harness, EyeSight or steering rack would do.

## Testing the host candidate

Run `python3 -m unittest -v openpilot.sunnypilot.mads.tests.test_wrx_candidate` from a configured sunnypilot checkout with the paired opendbc revision and a host C compiler. The delayed-report fault test injects health data. The integrated tests obtain grants from the C RX hooks, sample the comma four health flags at 10 Hz, run both engagement machines and the lateral intent selector at 100 Hz, and submit controller proposals to both C safety copies for staging. The normal TX hook must reject immediate steering. The fixtures supply a fixed angle target and synthetic CAN. They do not run perception, physical driver monitoring or a vehicle network.

The candidate uses normal PCM engagement when MADS is off. With MADS enabled, `MadsMainCruiseAllowed` permits the paired main release to request steering, and `MadsUnifiedEngagementMode` permits an accepted SET to start steering. A confirmed ACC fall can retain an existing MADS session while main stays on. An ambiguous cancel, early unmatched pulse, main off, steering takeover or fault ends the session. Clearing those inputs cannot initiate a new request.

SET and a transfer to standby use the first new health report within the existing 150 ms WRX input timeout. An unchanged pre-transition report can keep the request pending. During that wait steering is inactive. Entry into combined mode requires a base grant. Independent operation requires lateral permission with both base and longitudinal flags clear because comma four reports the union of base and independent lateral permissions. A denial, invalid report or timeout consumes the request.

The candidate honors the native Disengage, Pause and Remain Active settings. Remain Active can retain continuous independently permitted steering through braking. If an ACC transfer interrupts output, it cannot start again during the brake hold. An eligible pause requires a fresh grant on brake release. A bounded manual shift retains the session with no steering frames until forward gear is confirmed again. Driver input above the existing Subaru steering-pressed threshold is a conservative takeover veto in these tests. The threshold still needs physical validation.

## Host camera arbitration

The paired branches include PC-only Panda transport tests. The main firmware excludes the replacement path. The controller still emits no WRX packets in the normal vehicle profile. The application active flag describes steering intent. The health report describes permission. Neither reports an EPS acknowledgment.

1. During the first 10 ms of the 50 Hz camera cycle the controller records local intent only. A second eligible update in the same cycle at age 10 to under 20 ms needs a new control publication, unchanged ACC state and fresh monitoring without lockout. A missing confirmation leaves the factory slot alone. The C checks enforce the staging window on their own clock and expire a proposal older than one 10 ms control period. Staging leaves the last selected angle and rate window unchanged.
2. The normal forwarding hook retains the factory route. At the actual camera arrival, checked RX runs on the original payload. An unexpected factory request revokes host steering before packet selection. Without an eligible replacement the original frame follows the normal path. A gap of two camera periods expires the pending proposal.
3. Only a valid idle slot with a matching counter, current permission and available transport capacity can select the host packet. The two safety copies recheck the angle and rate limits and must agree on all eight payload bytes. The transport chooses one packet for the destination ring. No message is replayed to catch up.
4. An ACC transition invalidates the staged command even when MADS retains its session. If application intent disappears after confirmation and before the next camera sample, the controller sends a matching zero-body withdrawal to the host transport. The transport consumes it locally. A late notice cannot recall an earlier selection. The periods come from nominal update rates. They give no guarantee of SPI delivery or bounded response.

In the candidate only, card checks the latest driver monitoring sample immediately before applying controls. Missing, stale or invalid monitoring and any of lockout, alwaysOnLockout or noResponseForceDecel latch a veto. The veto is echoed through the published carState so that a short monitoring failure seen only by card also terminates the application session. After clearance, recovery requires a fresh disabled base state and a matching disabled MADS publication. A temporary shift or blinker pause cannot rearm steering. A new activation is still required. A veto at the second decision discards the local intent with no transport transaction.

The cruise-main button is the explicit cancellation control. The first valid main OFF message revokes base and independent steering permission and discards a staged angle, including under Remain Active. An ACC drop while main stays ON can instead transfer to standby.

The PC router associates each valid camera observation with a 64-bit serial before queuing. A proposal or withdrawal carries that observation's serial in a host-only envelope. The original four-bit counter alone repeats at 16 camera periods. A late command matching the counter after a full cycle cannot reuse a prior serial. The router also abandons host substitution when a partial input is present at camera reception or communications reset during staging. An input that has yet to reach the router cannot affect a past choice.

The serial is confined to the test process and survives mode and connection resets within that process. The test interface returns it with each observed camera frame. A real transport would need to carry that same observation identity through the application, handle process or board restarts and verify its delivery end to end. No serial is transmitted to the vehicle. The H7 firmware and production messaging path have no such protocol.

Run the paired Panda PC test library and the USB protocol tests in a Linux checkout with the matching opendbc. Tests exercise split transfers, unsolicited requests, idle substitution, withdrawals, busy hardware, queue overflow and mode changes. They stop at the software ring. No hardware timing or rack acceptance is inferred. A full ring can lose factory traffic even when host substitution has been aborted.

## Reproducing the main-only comparison

The bundled MetaDrive bridge models a Honda Civic, supplies the three permission flags and reads the steering angle from `carControl`. See [simulated_car.py](../../tools/sim/lib/simulated_car.py) and [the bridge](../../tools/sim/bridge/common.py). Steering motion in that simulation does not exercise WRX CAN output.

Run these host tests from their respective configured repositories. They require no car, device or private route.

| Repository | Test command |
|---|---|
| sunnypilot | `python3 -m unittest openpilot.sunnypilot.mads.tests.test_wrx_lateral.TestWrxLateral.test_standby_policy_intent_and_controller_output` |
| opendbc | `python3 -m unittest opendbc.safety.tests.test_wrx.TestWrxObservations.test_standby_brake_modes_and_angle_path` |

The application test needs a host C compiler and the matching opendbc checkout. It feeds the same packed switch frames to the Python car interface and the C switch monitor. An isolated copy of sunnypilot's MADS logic supplies lateral permission at 10 Hz. ACC and `CarControl.enabled` remain off. Releasing a simulated takeover that was held during the main request must leave steering disabled. The input here is a logical takeover. The WRX torque sensor's `steeringPressed` indication alone does not establish an explicit takeover.

The C test evaluates all three brake settings on isolated copies. Remain Active can retain an existing generic MADS session. Both the WRX intent selector and the angle check veto steering during the brake hold. A first request while braking must stay disabled after release. These tests deliberately verify that the passive profile emits no commands.

## Passive checks on a comma four

Start with a parked recording only if the installed software and WRX profile are verified passive. The stock control fork and the host candidate are outside this procedure. Secure the vehicle in neutral with the parking brake set. Leave factory lane steering off. Check for the dashcam indication, normal factory displays and no faults. With the car stationary, an ordinary cruise-main on/off cycle, brake press and clutch press can give useful input samples. Skip any unavailable switch action. Do not set or resume ACC. A parked switch press cannot establish moving eligibility.

Review the full log while parked. Keep every rlog segment starting at zero. Verify the manual WRX fingerprint, passive and dashcam-only flags, configured noOutput, actual Panda mode, permissions, fault counters, outgoing traffic and observer samples. Diagnostic mode can send discovery queries. Investigate unexplained traffic, health errors, missing evidence or unexpected control indications before continuing. Dashcam mode does not turn off factory systems.

Only after a clean review, ordinary manual journeys can add moving input and observer timing evidence. No dedicated drive, induced lockout, hands-off test or takeover challenge is needed. Keep attention on the road and leave the device alone until parked. These observations cannot establish active command delivery or cancellation, relay behavior, rack response or safe driver takeover.

## Interpretation

`card` adds an optional `carStateSP.wrxShadow` record to the existing full-rate message. Absent records indicate that the observer was unavailable or skipped. Check the fingerprint, transmission, safety configuration and startup log. A recorded rejection is useful even if no session started.

| Fields | Meaning |
|---|---|
| `version`, `canMonoTime`, `modelMonoTime`, `paramsMonoTime` | Schema version and input timestamps in nanoseconds |
| `monitoringMonoTime`, `observedMonoTime`, `observedBootTime` | Version 3 records the monitoring publication consumed and two sequential observer clock readings. Compare monitoring with MONOTONIC and CAN with BOOTTIME. These are observer samples, with no bus deadline implied |
| `cameraBatchTime`, `probeBatchTime` | Optional version 3 timing pair. Both identify the same CAN batch by its `logMonoTime` in BOOTTIME nanoseconds. A zero field indicates no sample on this row, including in older logs |
| `switchEvent`, `pending`, `pairedRelease` | Counter-matched switch outcome, including the paired cancel pulse that accompanies main-on |
| `main`, `acc`, `brake`, `cameraSelected`, `cameraRequest`, `driverInput` | Decoded observations. Read the adjacent `carState` and raw CAN for clutch, gear, driver torque and fault details |
| `candidate`, `reason` | Strict paired-edge comparison retained from version 1 |
| `requestedMode`, `projecting`, `projectionVeto` | Version 2 selection, whether the numerical model is tracking, and why it paused |
| `modelValid`, `calibrated`, `monitoringValid`, `monitoringLockout` | Freshness and readiness checks for the projected trajectory |
| `measuredDeg`, `targetDeg` | Measured wheel angle and projected standard-model target. Idle targets track the measured wheel |
| `angleSample`, `projectedDeg`, `maxAngleDeg`, `maxDeltaDeg`, `limitsOk`, `conflictSinceStart` | Read the projected angle and numerical limits only when `angleSample` is true, nominally at 50 Hz |
| `pandaFresh`, `pandaMonoTime`, `pandaMode`, `pandaNoOutput`, `pandaLateralAllowed` | Actual first Panda report, independent of the candidate. A passive device can report diagnostic mode |

Timing can be measured while parked with cruise off. On a manual WRX, `cameraBatchTime` identifies the batch containing a single idle bus 2 `0x124` frame, even if `card` drains newer batches at the same time. The frame must follow a checksummed idle frame with the next counter in under 40 ms. Its age at `observedBootTime` must be under 10 ms. Only the next update can repeat that timestamp in `probeBatchTime`, at an age of at least 10 ms and under 20 ms, with no intervening camera frame. Invalid input or factory steering selection cancels the sample. These timestamps contain no steering command and confer no permission.

With the matching comma four firmware, pandad can open a passive timing session. Each tagged observation has a serial that stays between pandad and the board. The private RX representation is converted back to the original eight bytes on bus 2 before publication. The SPI request carries the batch-relative decision time in whole microseconds. A busy transport skips the measurement. Session transitions, invalid reports and transfer errors can end observation.

`PandaState.wrxObservation` contains cumulative counters. `fresh` measures receipt at the board while the observation is still current. A later reply reports an earlier sample's outcome at its next camera frame. `slotInTime` counts consecutive idle frames within one 10 ms control interval of the inferred decision. `slotExpired` counts later arrivals and `slotInvalid` counts discontinuities and factory steering requests. One final slot may go unreported. The calculation assumes comparable clock rates, places the host batch at board reception, and includes any publication delay in the estimated age. It cannot prove the host clock, the age of the original model input or the physical output. No command fields or vehicle-control permissions are carried by these requests.

The interval check uses a distinct request kind. Its reply includes the previous eligible camera interval measured between two firmware receive-handler timestamps. Invalid or absent completions have no interval. `minCameraIntervalUs` and `maxCameraIntervalUs` summarize valid intervals. `maxDecisionAgeUs` includes transport time up to the following camera and uses the frozen offset for the **previous** decision. `maxReceiptDelayUs` covers only fresh claims. It includes CAN publication and host scheduling as well as SPI, so it cannot isolate the bus transfer duration. The board rejects a sample across a software queue drop or clear, detected RX loss, bus-off or a CAN core reset. A loss cannot be cleared by draining the queue.

The strict comparison requires a confirmed off-to-on transition and its matching release while ACC remains off. A late dashboard confirmation, main already on at boot, an ACC cancellation or a brake release cannot create a fresh switch press. This explains why a log can show `standby` with `candidate` false.

Version 1 computed angles only for the strict candidate. Version 2 also computes angles in combined mode and subsequent standby intervals. The model pauses for braking, missing forward gear, factory LKAS selection or camera requests, invalid inputs and other vetoes. Driver input can veto entry. During projection, driver input is recorded separately from explicit disengagement. The inactive model follows measured wheel angle so it does not keep advancing an old target across a brake press. Returning to projection issues no enable event.

The projection uses `modelV2.action.desiredCurvature`, vehicle parameters, the standard curvature limiter and the WRX angle replay. Each tick follows the recorded driver's trajectory. It cannot predict the closed-loop trajectory of an assisted vehicle. It does not run the live MADS state machine, synthesize a lateral heartbeat, transmit a steering request or establish EPS acceptance. `limitsOk` compares numerical bounds only. Real Panda authorization, packet timing, command forwarding and physical handoff require separate verification.
