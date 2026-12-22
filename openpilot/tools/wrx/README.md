# WRX stock steering reference

This development branch starts at openpilot `d1f8aec` and opendbc `86f3731`.
It keeps the stock angle sender, manual ACC shift logic, driver monitoring
and `sendcan`. The matching Panda and opendbc revisions are pinned by this
repository. The stock ACC requirement remains in force on a vehicle.
Only the PC fixture selects the independent WRX safety policy.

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

The publisher reads `Mads` (default off), `MadsMainCruiseAllowed`,
`MadsUnifiedEngagementMode` and `MadsSteeringMode` at startup. An existing
stored setting can carry across branch changes. The device profile still
selects ordinary ACC only. There is no live MADS switch.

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

The development firmware has no device selector for the independent
policy. The positive test uses the compiled two-copy policy from the
safety test library. Its approval still precedes the actual vehicle bus.
Do not infer physical delivery, withdrawal or factory handoff from it.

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
python -m unittest openpilot.selfdrive.controls.tests.test_wrx_lateral openpilot.selfdrive.selfdrived.tests.test_wrx_mads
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
vehicle-model limits. Only the test library configures this policy.
The vehicle transport and command format are unchanged.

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

These tests do not run the model, driver monitoring process, Panda
transport or physical steering. They do not establish silent-host
timeout, queue withdrawal or factory handoff.
