# MADS on the manual WRX

This branch started from openpilot `d1f8aec` and opendbc `86f3731`. It keeps
the stock angle sender, manual ACC shift logic, driver monitoring and
`sendcan`. The matching Panda and opendbc revisions are pinned by this
repository. It has been driven on one 2024 WRX. It has never run on a 2026.

## Build and selection

Every source build includes MADS, whether it comes from the launcher, the
updater or `scons`. There is no build switch and no setting local to the
checkout. The application version ends in `-C5-DEBUG-WRX-MADS`. A Panda
image signed with `RELEASE=1` leaves MADS out, and the host then keeps the
stock ACC steering. The body application and bootstubs are unchanged. The
Panda application reserves two TX slots and sets up the timer even when
the switch is off.

The host selects the shift policy that matches the firmware. C2 used a
16 mph shift threshold. C3 lowered it to 10 mph during clutch-down. C4 added
delayed gear reports and a short neutral pause during a double clutch. C5
added the brief touch below. Only C5 is built from this revision.

On a comma four, Driving settings shows **WRX MADS** while offroad. The
persistent switch defaults off. A saved `Mads` setting from a different
fork has no effect. The selection takes effect when `card` starts next time.
It requires ordinary openpilot to be enabled and an exact, non-passive 2024
or 2026 WRX manual firmware match. Steering can remain active under braking
in mode 0. The UI treats a paused or overridden lateral session as engaged
for restart protection.

The version and application are build identifiers. The usual `pandad`
signature check, Panda configuration and live permission checks remain in
force. The UI cannot grant permission. With the switch off, the Subaru
parameter stays at 9 and no MADS heartbeat bit is sent. A preselected
independent profile is rejected at startup.

### 2026 WRX tS

The 2026 uses the same Panda profiles as the 2024. `wrx_driveline_decoded`
selects the 2024 decoding of clutch, neutral, gear, direction and the cruise
switch once the independent profile is active. With the switch off, the 2026
keeps its ordinary cruise steering, which reports a forward gear.

**The 2026 signals are an assumption.** The donor work supplies firmware
versions and ordinary steering. It has no decoding of the clutch, gear,
direction or cruise switch. The tests confirm that missing signals and unknown
values never start steering. They cannot detect a 2026 signal that uses the
same values with a different meaning. The Panda receive checks also apply
to ACC steering in this profile. A missing message stops both.

Before driving a 2026, record a stationary session with the engine running
and MADS on. Check `Clutch_Depressed`, `Neutral`, `WRX_Gear_Indicator`,
`WRX_Reverse` and the main switch pulse against what the driver did. Check
`WRX_Direction` and the first gear reports at walking speed before any
steering above 10 mph.

## MADS heartbeat and permission reporting

At 10 Hz, `pandad` sends the ordinary engagement bit in the first parameter
of Panda request `0xf3`. The second parameter carries sunnypilot's
`selfdriveStateSP.mads.enabled`, including a paused session. It stays false
offroad, without ignition or without valid, live state messages. Panda
clears both inputs on heartbeat loss. A heartbeat cannot grant permission.

Panda reports independent lateral permission in bit 10 of the health
flags. Both safety copies must have a grant and a MADS heartbeat, and
the redundancy fault must be clear. This keeps the angle controller at
the measured angle until the first heartbeat reaches Panda.
`pandaStates.controlsAllowedMads` reports that bit alone.
`controlsAllowedLateral` combines ordinary and independent permission, as
in sunnypilot. `controlsAllowedLongitudinal` and the stock `controlsAllowed`
report only ordinary permission. Individual commands still pass through
the TX checks.

On the 2024 manual WRX and on the 2026 with MADS on, `selfdrived`
publishes `selfdriveStateSP` at 100 Hz. The [state machine](../../selfdrive/selfdrived/mads/) is adapted
from [sunnypilot 5e47de5](https://github.com/sunnypilot/sunnypilot/tree/5e47de5df2bbd8496a3307b6b43061a626716208/openpilot/sunnypilot/mads).
It keeps its events and timer separate from stock alerts. A hard disable
wins over a simultaneous pause. A brake held at entry respects the selected
pause or disengage mode from the first tick.

The publisher reads `WrxMads`, `MadsMainCruiseAllowed`,
`MadsUnifiedEngagementMode` and `MadsSteeringMode` at startup. Both the
publisher and controls require a matching profile and brake policy.

Native mismatch handling uses `pandaStates.controlsAllowedLateral`.
While MADS is active and ordinary openpilot is disabled, a denial increments
the mismatch count each control tick. At 200 ticks the session disengages.
Inactive MADS or enabled ordinary openpilot resets the count. This timing
governs session reporting only. An invalid input, lost heartbeat or
incompatible Panda state clears the reported session without waiting for
that count. A positive report alone cannot engage MADS.

The `test_wrx_mads` module in `selfdrive/selfdrived/tests` exercises this
publisher's state transitions and Panda feedback.

The native `test_pandad_canprotocol` test covers the optional message,
expiry, paused state and all four permission combinations without hardware.

## Independent lateral control in offline integration

With the exact manual WRX profile and a matching independent brake policy,
`controlsd` consumes the MADS state from the same publication cycle as
`selfdriveState`. It requires the independent Panda grant, a qualified main
switch, fresh inputs, driver monitoring and the enabled lateral state. The
stock angle control law computes the target. Ordinary `enabled`, cruise
commands and `longActive` keep their existing sources. Driver monitoring
uses `wrxMadsEngaged` to maintain supervision across a brief steering
override or pause. This field conveys no steering permission.

`carControl.wrxMadsMonoTime` carries the original state timestamp on
independent commands. Ordinary commands have a zero timestamp. After
processing the latest CAN batch, `card` rechecks the session and Panda
permission. The WRX controller rejects repeated or expired requests,
rechecks the current gear, override and factory inputs and uses the existing
periodic 0x124 sender. An ACC transition cannot turn a tagged standby angle
into an ACC request. The sender keeps its original angle and rate limits.

### EyeSight Ready at low speed

An EyeSight Ready indication on camera 0x322 immediately blocks steering
and Panda's reported independent permission. Only an already authorized
session with no active request can wait for clearance. The WRX must stay
in forward drive, moving below 16 mph, with main on, ACC off, a live
heartbeat, fresh inputs and no braking, clutch, override or fault.

Panda requires Off on 0x322 followed by a new inactive camera 0x124.
Repeated Ready reports cannot extend the two-second window. An active
camera request, an active or conflicting display, or loss of a required
condition ends the wait and revokes authorization. A fresh main cycle
is then required for independent steering. Dashboard status cannot
distinguish a deliberate brief factory selection from a transient.
Cruise main off always ends the session.

The host's 200-tick mismatch limit still applies across repeated denials
while active. A restored permission report cannot restart a disabled
session. A fresh entry on C2 through C5 requires at least 10 mph and all usual
controller and Panda checks.

## Manual stop and restart checklist

MADS can stay enabled while steering is unavailable. Keep control of the
wheel during shifts. The checked items below cover software tests.

- [x] Preserve an existing session through repeated clutch releases at rest
  in confirmed neutral. With mixed wheel directions, Panda requires zero
  speed on every wheel, no gear indicated, and either the clutch down or the
  neutral switch asserted. A zero gear indication alone is insufficient.
- [x] Preserve the stopped session if Panda cancels a repeated inactive
  command after its controller confirmed the preceding inactive transmission
  at this stop. A first withdrawal has no such exemption. Pending withdrawal
  still blocks every active command until a fresh inactive update succeeds.
  The H7 test `stopped_repeat` covers both harness orientations and rollback.
- [x] Block steering at standstill and in clutch-up neutral. Revoke on
  movement with ambiguous direction, reverse, lost authorization or a
  hard fault. Initial independent entry requires 10 mph. Continuous
  in-gear steering can remain active down to 3 mph. After an interruption
  such as a rolling dip below 3 mph without a qualifying stop, ordinary
  entry again requires 10 mph. An ACC command or a lost heartbeat cannot
  supply independent hold history. Stock ACC retains 20/16 mph.
- [x] Check the first independent request against both the previous command
  and the current wheel angle. Panda enforces the WRX sender's 190° range
  and 5° step. If the wheel moved too far or the rate and acceleration
  limits conflict at restart, the sender follows the wheel with the request
  bit clear and checks again on the next fresh control update.
- [x] Verify session retention through ordinary and double-clutch shifts.
  The three-second wrong-gear timeout at speed still applies.
- [x] Compare the stock shift timer with recorded gear changes and stops.
  Exercise the ordinary and double-clutch sequences with the controller
  and compiled Panda hooks in `test_moving_shift_and_first_confirmed_gear`.
- [x] Exercise clutch-down continuation offline with the stock shift
  timer, controlsd, WRX controller and independent Panda checks.
- [ ] Validate shift delivery, measured steering response and withdrawal in the WRX.
- [x] Exercise the 3 mph in-gear floor and qualified restart offline.
  The device interface and both Panda safety copies now track restart
  history independently. The host observes an emitted steering request.
  Panda observes an accepted request. Each requires a subsequent moving
  wheel sample in the same independent session before the stop.
  After any roll, each new stop must independently show zero wheel speeds
  with no indicated gear and the clutch depressed or neutral selected.
  Both sides use the gear and clutch reports available at each wheel sample,
  even when several frames arrive in one host update. A withdrawn heartbeat
  clears both Panda copies. A driver override pending before the first
  moving sample invalidates the earlier request.
  `CREEP` means rolling below 3 mph after a qualified stop. `LAUNCH`
  means the raw speed has reached 3 mph and is still below 10 mph.
  Neither state grants steering. LAUNCH allows restarting at 3 mph
  with verified forward drive, clutch released and fresh independent
  permission. The host checks both raw and filtered speed. Full driver
  monitoring applies during an eligible restart. ACC uses its own policy.
  A speed or gear interruption breaks the prior steering request even
  if the inactive command is missing. Panda checks the wheel and brake
  again at handback. An unconfirmed controller reset requires a fresh
  inactive submission.
- [ ] Verify repeated stops and restarts on the matched hardware. Confirm
  withdrawal and physical steering response separately from logged requests.

### Reproduce safety coverage

Run the device configuration and four comparison profiles separately. Each invocation
of the opendbc test script runs the full suite with undefined behavior checks,
then measures coverage in a fresh build. These switches select the PC test
library. Release checks always build with both replay options off.

```sh
SAFETY_WRX_CONTINUITY=1 bash opendbc_repo/opendbc/safety/tests/test.sh || exit 1
for restart in 0 1; do
  for shift in 0 1; do
    SAFETY_WRX_RESTART_REPLAY=$restart SAFETY_WRX_SHIFT_REPLAY=$shift bash opendbc_repo/opendbc/safety/tests/test.sh || exit 1
  done
done
```

Run `python -m openpilot.tools.wrx.check_restart` with the native test
environment described below to exercise the device and replay interfaces.
The WRX tests cover cruise decoding, profile setup, state transitions,
receive faults and steering permission on both safety copies. The host tests
in `check_mads.py` and `check_restart.py` also exercise the controller with
compiled safety hooks. Coverage measures which software paths ran. Vehicle
acceptance and steering response require separate evidence.

### Independent shift replay

Run `python -m openpilot.tools.wrx.check_shift` in the native test
environment. The combined test uses the same `WrxContinuityInterface`
as card on the matched C5 development build. Panda compiles the
corresponding checks into both safety copies. Replay-only link symbols
are absent from the device build.

The candidate requires an active independent request in confirmed forward
drive followed by a moving wheel sample before clutch-in. A request must
remain fresh within 100 ms. The app and Panda each track the clutch edge.
On C3 through C5, continuing a request through clutch-in uses the 10 mph independent
entry threshold and the three-second ACC shift timer. The app checks the
wheel speed at clutch-in in CAN arrival order, then requires both raw and
filtered speeds to stay above or at the threshold. Panda separately checks
each wheel speed report. Falling below 10 mph ends continuation for that
clutch press, even if the speed recovers before the next request.
The timer starts at clutch-in, even if an earlier gear report arrived
in the same host update. Wheel speed has to qualify the session before
that edge. A brake release without a fresh request cannot arm a shift.
The combined restart and shift tests run both policies in the same
session. The in-gear restart policy alone cannot allow clutch-down steering.
The shift threshold applies independently of the lower in-gear hold limit.
The actual clutch and gear readings remain visible. Driver monitoring
continues throughout. Panda also caps the deadline of a pending request
at shift expiry, even if the host stops sending.

Braking at clutch-in, override, lost permission or a rejected request
ends continuation. On C3, clutch release also ends continuation. C4
recognizes two sequences within the original three-second timer.

- If neutral was observed with the clutch down and gear zero, then
  cleared before release, an active request may continue for up to
  250 ms while the gear indication catches up. A positive gear report
  returns to the ordinary in-gear checks. Neutral or expiry ends the wait.
- With the clutch up in neutral, steering requests remain inactive.
  A single second press in neutral with gear zero can qualify within
  150 ms if Panda accepted an inactive submission during the pause.
  Resuming requires a fresh control source after the second press and
  the usual first-request angle checks. The second press cannot extend
  the original timer.

A clutch press while coasting toward a stop can initially look like
a shift. The timer cannot resolve intent.

### Compare manual shifts offline

Run this on a PC with the pinned opendbc and consecutive full rlog
segments from one BSM-equipped 2024 WRX manual route in numeric order.

```sh
python -m openpilot.tools.wrx.shift_log 0/rlog.zst 1/rlog.zst
```

Each interval starts at clutch press from a moving forward gear. It ends
at the next positive gear indication with the clutch up and neutral clear,
or when all wheels stop. Reverse, bad inputs and incomplete windows are
excluded. The outcome is known only at the end.

- `timerClutchDownMs` counts clutch-down time covered by the stock ACC
  shift timer. `rawMotionClutchDownMs` also requires forward direction,
  raw wheel speed of at least 16 mph and no brake from the preceding
  sample onward. This compares against stock ACC timing, which retains
  its own 16 mph threshold on C3 through C5. Actual ACC also requires
  active cruise, filtered speed and the other vehicle and controller checks.
- `neutralClutchUpMs` measures time with the clutch released in neutral.
  `gearWaitMs` measures the delay from final release to the gear indication.
- `previousRequest` identifies the last host frame within 150 ms before
  clutch press. An inactive frame can coexist with an enabled session.
  `firstMadsAfterGearMs` measures the delay to the first tagged MADS request
  within 150 ms of the indicated gear, for shifts preceded by such a request.
  Neither measurement confirms steering response at the wheels.

In 18 recorded shifts preceded by a tagged MADS request, all 1,705
host frames during the intervals were inactive. Gear indication lagged
final release by 150–209 ms. One stop matched the timer and raw motion
checks for 610 ms. Its preceding host request was inactive.

Four full route replays used recorded CAN, model inputs, events and
feedback. The experiment recomputed MADS state during eligible shifts,
then ran controlsd, the angle sender and both C safety copies. Requests
continued into 13 shifts. Two entries were blocked by recent braking and
three by recorded rejections. Of 792 shift requests accepted by the C
hooks, seven followed the last logged camera packet by at least 20 ms.
The maximum difference from the recorded wheel angle was 28.24° before
a driver override. The recorded wheel never received these new targets.
Neither the timing estimate nor this difference measures physical delivery
or tracking error. These observations came from offline tests.

## Cuatro H7 firmware validation

The host and Panda use the existing alternative-experience and safety-mode
requests. In the validation build, a non-car mode must precede a fresh
alternative-experience selection. The next mode change consumes it once.
Only Cuatro with the matching Subaru angle profile can configure independent
permission. The test profiles distinguish the BSD input set (`0x109`) and
the version without BSD (`0x209`). Both safety copies must agree before
configuration. Existing MADS brake policies, heartbeat, input validation
and per-command checks still apply. A Panda image built without
MADS falls back to SILENT on either marked profile. Stock WRX discovery keeps parameter 9.

The validation target reserves two dedicated transmit buffers, one per
steering source. It removes two elements from the receive FIFO to fit in
the same message RAM. A valid active EyeSight 0x124 takes priority, including
its first inactive release. Host angles use the current inactive camera
counter and a recomputed checksum. Both safety copies check the resulting
payload. At most one host submission can use that camera interval. Steering
never waits in the ordinary transmit ring in this profile.

A new camera frame or a loss of authorization requests cancellation of
pending host steering. TIM2 enforces the earlier of the source deadline
and the 20 ms camera deadline even without further inputs.

After a cancellation Panda can require an inactive angle even while the
MADS session remains authorized. If Panda rejects a bus 0 steering frame
(`0x124` on source `0xC0`), the WRX MADS interface sends the measured
angle with the request bit clear on each normal steering tick. It keeps
doing so until a checksum-valid inactive submission returns on source
`0x80`. This applies to both independent and cruise steering in the
MADS profile. The echo indicates submission only. Panda still enforces
withdrawal if the controller subsequently cancels that frame. The
ordinary cruise-only profile is unchanged.

After a rejection, an inactive echo cannot release the hold while the
last host request is still active. On the first eligible independent
or ACC steering tick after recovery in the WRX MADS profile, if the camera frame
arrived on the previous 100 Hz tick, the host waits one tick and resumes
its 50 Hz cadence on the opposite tick. This gives a 30 ms interval
after the inactive request. The next tick rechecks the current control
and permissions. No angle is queued. Inactive withdrawals and their retries
keep their scheduled ticks. An ACC transition keeps the current cadence
and clears any pending timing adjustment. The rejection latch still
requires an inactive submission echo across a handoff. Ordinary openpilot
with MADS disabled retains its stock sender.

In Remain Active mode, uninterrupted steering can continue through
braking. If steering is withdrawn while braking, the WRX interface
reports the restart block to controls until pedal release. The MADS
session can stay enabled. Inactive frames continue on schedule while
the brake is held. A pending timing adjustment survives a brake-only
wait and is discarded on a shift, driver override, main off or fault.
Restart still needs fresh control, Panda permission, confirmed forward
drive and either 10 mph for normal entry or 3 mph for a qualified restart.
Pause and Disengage retain their own brake policies.

The dashboard waits for an active request before showing green. It can
still clear immediately on a veto. The indicator does not confirm
transmission. The timing change targets repeated rejections at the camera
boundary. It cannot prevent an initial rejection or guarantee delivery.

If the previous EyeSight transmission is still completing or cancelling,
Panda retains only the current valid camera frame, including a release.
The buffer 0 completion interrupt and the existing pending checks can
submit it once within its original 20 ms interval. A duplicate cannot
extend that interval. A newer counter supersedes it. Invalid or
conflicting data, a changed harness mapping, a controller reset or
expiry invalidate the waiting frame. A discarded waiting frame increments
the overflow counter. Host steering stays blocked until a fresh release
has been submitted and a new inactive camera interval arrives. A reset
during an unconfirmed release requires another fresh release.

A transmission already underway can still complete during cancellation.
The H7 tests exercise both outcomes with modeled interrupts. A blocked
bus can still prevent delivery. Neither a submission echo nor a successful
internal loopback establishes delivery to the WRX steering rack.

To exercise the compiled firmware from the repository root, use the Panda
build dependencies, ARM embedded toolchain, Unicorn 2 and pyelftools.
Use a PC with the pinned submodules and no release environment variables.

```sh
export PYTHONPATH="$PWD/opendbc_repo:$PWD${PYTHONPATH:+:$PYTHONPATH}"
(cd panda && scons -j3 board/obj/wrx_mads_h7/main.elf)
python panda/tests/wrx_mads/validate_h7.py panda/board/obj/wrx_mads_h7/main.elf
```

This explicit target builds an unsigned application ELF only. The tests
execute the firmware handlers with simulated CAN registers and SPI DMA.
They supply timer ticks, invoke the compare handler and model both outcomes
of a cancellation race. They cannot establish interrupt latency, bus
ordering under load, steering continuity or physical vehicle acceptance.

### Reading steering transmission outcomes

The dedicated ELF and matched development app expose a read-only SPI request `0xa9`. The H7 test
uses `tx_stats(p, mask)` with mask 1 for EyeSight and 2 for the host.
Index is zero. Each 36-byte response contains nine little-endian uint32
fields in the order below. Existing health packets and submission echoes
are unchanged. The ordinary and release targets omit this request.

| Field | Meaning |
| --- | --- |
| submitted | Buffer submissions since firmware start |
| cancel_requests | Submissions for which firmware requested cancellation at least once |
| sent | Successful transmission without a cancellation request |
| cancelled | Cancellation finished and no successful transmission occurred |
| sent_despite_cancel | Both transmission and cancellation flags set |
| sent_without_cancel_flag | Firmware requested cancellation and only transmission was confirmed |
| unknown | The buffer was reused or reset before the outcome could be established |
| pending | One submission awaits a result if this field is 1 |
| last_cancel_observation_us | Time from the first cancel write to observation of the latest resolved cancellation attempt, including polling delay |

Panda reads TXBTO and TXBCF after TXBRP clears on the original controller.
Both flags together mean the frame was sent. The cancellation may have
arrived during transmission or just after it finished. The flags cannot
distinguish those two orderings. See the [Bosch M_CAN manual](https://www.bosch-semiconductors.com/media/ip_modules/pdf_2/m_can/mcan_users_manual_v331.pdf#page=52),
sections 2.3.41–42 and 3.5.7.

The five final outcomes and the pending count sum to the submissions
modulo 2^32. Repeated reads do not clear the counts. The last observation
interval starts at zero and may also be zero for immediate completion.
It cannot establish physical withdrawal latency or steering rack response.

On the Cuatro Subaru profiles 0x109 and 0x209, `pandad` samples these
counters at 2 Hz in the existing `peripheralState` log. The two optional
fields are `wrxHostTx` and `wrxFactoryTx`. Each has its own
`readStartMonoTime` and `readEndMonoTime` in nanoseconds on the host.
These bracket the read, not the transmission. They may follow the event
timestamp. The samples are independent. A busy SPI mutex, failed read,
short response or inconsistent total leaves the affected field absent.
Check presence before reading it. An all-zero sample can be valid.
Diagnostic reads use a 1 ms SPI retry deadline. Lock and kernel I/O time
can exceed that deadline. Ordinary Subaru profile 9 skips these reads.

Compare samples within the same Panda boot. Count completed transmissions
using the change in `sent + sentDespiteCancel + sentWithoutCancelFlag`.
Report the two cancellation races separately. A pending or unknown result
is unresolved. Never count a returned CAN echo as a completion.

The host counter includes inactive frames and ordinary ACC steering.
To investigate an independent request, check the full rlog for the
independent grant, ACC state, `sendcan`, camera 0x124, returned and
rejected frames, and both counter snapshots. Compare the measured 0x11A
angle with the requested angle alongside driver torque, EPS output and
faults on 0x119. Mixed intervals cannot attribute a cancellation to a
particular request. The counters do not show which ECU accepted a frame.

### Separating MADS, cruise and EyeSight

Pass full WRX rlog segments from a single drive in chronological order.
Quick logs skip most steering messages.

```sh
python -m openpilot.tools.wrx.steering_log /path/to/0/rlog.zst /path/to/1/rlog.zst
python -m unittest openpilot.tools.wrx.test_steering_log
```

| Record | Interpretation |
| --- | --- |
| Active bus 0 `sendcan` 0x124 with `wrxMadsRequest` | The WRX controller requested independent steering with ACC disengaged. |
| Active bus 0 `sendcan` 0x124 with `wrxCruiseRequest` | The controller requested steering during ordinary cruise. |
| Neither tag or both on an active request | Unclassified. Older builds have no tags. |
| Bus 2 `can` 0x124 | Camera input. In the independent profile, the factory buffer also handles the first inactive release. |
| Bus 128 or 192 `can` 0x124 | Submission echo or rejection. Either source can produce a submission echo. |
| Primary `pandaStates` flags | Sampled ordinary, independent and combined lateral permissions, grouped by safety profile. |
| `peripheralState` counter pairs | Host and factory outcomes between the first and last valid reads of each buffer. |

The two flags use spare Cap'n Proto bits. They describe the control consumed
by `card`, even if the next `carControl` is already in the log. On the
independent profile, `Event.wrxControlAgeUsPlusOne` also records the time
since the MADS source or consumed ACC control, rounded up to microseconds
plus one. Zero selects ordinary transport. Invalid or expired sources
carry 100001 and cannot start a new 100 ms window.

`requestAge` reports age at publication for active requests from each source.
The maximum excludes untimed, expired and invalid samples. `pandaPermissionSamples`
counts raw flags on valid primary Panda reports. The ordinary and independent
counts overlap when both are set. The unhealthy count flags heartbeat loss,
invalid receive checks or reported faults. These sampled flags cannot establish
whether Panda admitted any individual request.

Request and echo counts span the input files. `bufferDeltas` covers only
the reported read windows. A drop in primary Panda uptime or a decreasing
counter suppresses deltas. `lastCancelObservationUs` is the last recorded
observation at the end of that window and may predate the first sample.
`reportsWithoutCounters` includes ordinary profiles, legacy software and
samples where both reads failed. A missing pair cannot prove zero transmissions.

### Command age and cruise changes

Only the independent profile uses SPI endpoint `0x83` for
active host angles, including during ACC. Inactive requests, ordinary
profile 9 and other messages keep their existing path. An active untagged
angle is refused by the independent profile. The vehicle CAN format and
angle limits are unchanged.

Panda and pandad use the existing `0x81` CAN read as a common reference.
Panda records its transaction ID and timer before the host receives the
reply. The host measures source age at receipt with CLOCK_MONOTONIC.
If the source was produced later, it counts from the read anyway. This
can expire a command early. No extra clock request or confirmation is sent.

The SPI payload is little-endian `<IIB8s` with the read ID, age in µs,
owner (1 independent, 2 ACC) and original angle bytes. Retries retain the
same payload. A newer read supersedes the old one. An angle decision
consumes its reference. Both safety copies must agree on ACC and the
source must postdate the last ACC transition. Panda checks the 100 ms
limit before admission and again after staging the frame. A busy or
superseded slot can result in a dropped command. No missed angles are replayed.

#### Validation results with Panda `947543d3` and opendbc `85de9fe7`

An ARM64 replay with the emulated H7 identified 92 independent and 162
cruise requests. The ordinary profile and the development build with MADS
off each produced 162 cruise requests and no independent requests. Injecting
16 active camera frames produced 17 factory submissions including release.
The cancellation test produced the same echoes as the baseline and one
fewer completed transmission. The CAN payloads matched the pre-tagging
build in all six runs, including a run with invalid counter reads.

In fault injection, pandad discarded an original independent event held
for 179.569 ms. A separate fresh command survived five simulated NACKs
and produced one submission. The H7 rejected an independent event delayed
10.549 ms across ACC engagement in the same camera slot, cancelled a
queued request on transition and admitted a new ACC request. These runs
exercise simulated timing. They do not measure physical steering or
communication latency on a vehicle.

## Cruise switch

`WrxCruiseSwitch` observes bus 1 separately from the stock CAN parsers.
The shared switch produces a cancel pulse even when turning main on. The
decoder pairs 0x22C, 0x222 and 0x221 by counter across CAN batches. Only
a completed main-on pulse in standby raises `main_available`. Raw main off
clears it immediately. The first sample after reconnect cannot arm it.

`card` carries the qualified edge in `cruiseState.wrxMainQualified`.
The MADS state machine uses this for `MadsMainCruiseAllowed`. The separate
`wrxStandbyDrive` flag confirms a forward gear in standby using the existing
WRX checks. Only MADS can use this flag to interpret an unknown gear.
On the stock path, `gearShifter`, dashboard `cruiseState.available` and actual ACC
`cruiseState.enabled` (0x222) retain their original meanings. An older
CarState recording omits the new fields, so replay the CAN inputs through
the updated interface to reconstruct them.

## Offline checks

From the repository root with the pinned submodules and Python dependencies
installed, supply one complete local stock route in the original file naming
format. The command reads local files and never opens a CAN connection.

```sh
python -m openpilot.tools.wrx.replay /path/to/route-prefix--*--rlog.zst
python -m unittest openpilot.selfdrive.car.tests.test_wrx_startup openpilot.selfdrive.controls.tests.test_wrx_lateral openpilot.selfdrive.selfdrived.tests.test_wrx_mads
(cd opendbc_repo && python -m unittest discover -s opendbc/car/subaru/tests -t .)
(cd opendbc_repo && python -m unittest opendbc.safety.tests.test_subaru.TestSubaruGen2AngleStockLongitudinalSafety.test_wrx_2024_acc_authority)
```

The host tests supply synthetic state and permission reports to the actual
controls and sender code. The separate compiled policy tests below exercise
real safety decisions from CAN inputs.

The replay compares every generated CAN list against recorded `sendcan`,
including the counter, payload, bus, order and empty ticks. It reports active
steering rejection echoes separately. The safety test uses CAN inputs to
engage and drop ACC and checks the actual C hooks against the sender.
Neither result establishes hardware delivery, EyeSight handoff or independent
steering authorization. The stock angle profile blocks camera 0x124 forwarding.

## Independent lateral integration test

Use a separate clean sunnypilot checkout at `5e47de5` with its opendbc
submodule at `4cae2ae` and the Python dependencies of both projects.
From this stock repository with its own pinned opendbc on the import path,
run the following in a PC environment.

```sh
SP=/path/to/clean/sunnypilot
export WRX_NATIVE_PYTHONPATH="$SP/opendbc_repo:$SP"
python -m openpilot.tools.wrx.check_mads -v
```

The native interpreter runs sunnypilot CarEvents, MADS and the lateral
selector. Its standard input and output isolate the two incompatible
Cap'n Proto schemas during the test. The selector consumes the compiled
safety state. The WRX interface checks the raw independent grant, the host
intent and the current car inputs before calling the stock angle sender.
The C hooks independently check each resulting request, including the
vehicle-model limits. This PC test uses the same policy setup as the H7
validation target. It leaves the on-device vehicle profile unchanged.

The tests use synthetic CAN, a one-degree target, in-memory settings and
explicit heartbeat states. The baseline interface inhibits shifts.
The combined development tests cover eligible clutch-down continuation.

## Gentler start

The steering rack answers a new request about 80 ms late. The stock start
let the command move well ahead of the wheel in that time. The rack then
moved the wheel sharply. In 5 of 14 overrides on two recorded 2024 drives,
the wheel's own inertia read as a driver override and stopped the start that
had caused it.

An independent start or resume now moves the command by at most 0.1° for each of
the first five steering commands. The allowed step then grows by 0.05°
for each command until the usual limits apply. The first command starts
from the measured wheel angle. While the wheel is still turning, for example
after the driver lets go in a corner, the command may follow it at any speed
the usual limits allow. ACC steering keeps the stock start. The Panda limits are unchanged. The step sizes are engineering choices
based on 46 recorded starts on one 2024 WRX. They have been checked in
software only.

## Driver override in the PC test

The WRX uses the stock `steeringPressed` threshold (absolute sensor torque
above 80). Native sunnypilot enters `overriding` and keeps the existing
session active. The independent WRX controller suppresses angle requests during the
override. The controller and C safety checks both require an inactive
0x124 after an override interrupts active steering, even if the torque
has already dropped by the next steering tick. This uses the existing
periodic message. It does not confirm delivery to the steering rack.

On C5 a brief touch does not interrupt steering. Active steering in a
confirmed gear continues for less than 100 ms while torque stays at or
below 150, with ACC or without it. Repeated pushes share that deadline
until torque has stayed at or below 80 for 100 ms. A harder push or the
deadline withdraws as before. The host stops at 90 ms and Panda enforces
100 ms on its own. Entry, shifts and resumption keep the first-sample
withdrawal. The time and torque are engineering choices, not comma or
Subaru requirements. The steering rack's response to an active request
against the driver has only been recorded at small angles. A lane change
nudge must also outlast the touch or exceed its torque limit.

After an override, independent steering stays withdrawn until driver torque
has been at or below 40 for 150 ms. Torque from 41 to 80 cannot start an
override but does show the driver is still turning. This wait only delays a
request. Ordinary ACC steering keeps its own behavior.

Releasing the wheel can resume an existing session only if ordinary
steering checks pass. It cannot grant independent permission by itself.
A main-on release while overriding cannot start a new independent session.
After a withdrawal the usual entry speed applies and a held brake blocks
a new request. Main off, steering faults, factory steering requests and stale inputs
still revoke independent permission. After a hard withdrawal the host waits
for a fresh, complete cruise cycle before resuming ordinary ACC steering.
The test injects a separate native
`steeringDisengage` event because the Subaru parser supplies no such
driver-torque signal.

These PC policy tests do not run the model, driver monitoring process,
Panda transport or physical steering. The separate H7 validation tests
above cover simulated withdrawal and factory handoff.
