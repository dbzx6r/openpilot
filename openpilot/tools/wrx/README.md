# WRX stock steering reference

This development branch starts at openpilot `d1f8aec` and opendbc `86f3731`.
It keeps the stock angle sender, manual ACC shift logic, driver monitoring
and `sendcan`. The matching Panda and opendbc revisions are pinned by this
repository. Normal builds keep the ACC requirement. The hardware behavior of
the independent policy is unverified. There is no live MADS release.

## Comma four development build

The local development build uses the standard `panda_h7` application, bootstub,
signing step and updater. Only an explicit build with `WRX_MADS_BUILD=1`
selects the independent policy. The release build rejects that option.
The application version ends in `-DEBUG-WRX-MADS`. The body application
and bootstubs retain their normal configuration. The development app
reserves two TX slots and sets up the timer even when the switch is off.

On a comma four with that build, Driving settings exposes **WRX MADS**
while offroad. The persistent switch defaults off. A saved `Mads` setting
from a different fork has no effect. The selection takes effect when
`card` starts next time. It requires ordinary openpilot to be enabled and
an exact, non-passive 2024 WRX manual firmware match. Steering can remain
active under braking in mode 0. The UI treats a paused or overridden
lateral session as engaged for restart protection.

The local version and application are build identifiers. The usual
`pandad` signature check, Panda configuration and live permission checks
remain in force. The UI cannot grant permission. A normal build or an
off switch leaves the stock Subaru parameter at 9 and sends no MADS
heartbeat bit. A preselected independent profile is rejected at startup.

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

On the 2024 manual WRX, `selfdrived` now publishes `selfdriveStateSP`
at 100 Hz. The [state machine](../../selfdrive/selfdrived/mads/) is adapted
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

## Cuatro H7 firmware validation

The host and Panda use the existing alternative-experience and safety-mode
requests. In the validation build, a non-car mode must precede a fresh
alternative-experience selection. The next mode change consumes it once.
Only Cuatro with the matching Subaru angle profile can configure independent
permission. The test profiles distinguish the BSD input set (`0x109`) and
the version without BSD (`0x209`). Both safety copies must agree before
configuration. Existing MADS brake policies, heartbeat, input validation
and per-command checks still apply. Ordinary Panda builds fall back to
SILENT on either marked profile. Stock WRX discovery keeps parameter 9.

The validation target reserves two dedicated transmit buffers, one per
steering source. It removes two elements from the receive FIFO to fit in
the same message RAM. A valid active EyeSight 0x124 takes priority, including
its first inactive release. Host angles use the current inactive camera
counter and a recomputed checksum. Both safety copies check the resulting
payload. At most one host submission can use that camera interval. Steering
never waits in the ordinary transmit ring in this profile.

A new camera frame or a loss of authorization requests cancellation of
pending host steering. TIM2 limits pending frames to the 20 ms camera
interval even without further inputs. If a pending factory frame prevents
submission of its release, Panda counts the overflow and waits for a fresh
release. It never replays a missed request. A transmission already in
progress may finish despite cancellation. Submission echoes cannot tell
which frame reached the steering rack.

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
explicit heartbeat states. Standby steering is inhibited during shifts.

## Driver override in the PC test

The WRX uses the stock `steeringPressed` threshold (absolute sensor torque
above 80). Native sunnypilot enters `overriding` and keeps the existing
session active. The independent WRX controller suppresses angle requests during the
override. The controller and C safety checks both require an inactive
0x124 after an override interrupts active steering, even if the torque
has already dropped by the next steering tick. This uses the existing
periodic message. It does not confirm delivery to the steering rack.

Releasing the wheel can resume an existing session only if ordinary
steering checks pass. It cannot grant independent permission by itself.
A main-on release while overriding cannot start a new independent session.
After a withdrawal the usual entry speed applies and a held brake blocks
a new request. Main off, steering faults, factory LKAS and stale inputs
still revoke independent permission. After a hard withdrawal the host waits
for a fresh, complete cruise cycle before resuming ordinary ACC steering.
The test injects a separate native
`steeringDisengage` event because the Subaru parser supplies no such
driver-torque signal.

These PC policy tests do not run the model, driver monitoring process,
Panda transport or physical steering. The separate H7 validation tests
above cover simulated withdrawal and factory handoff.
