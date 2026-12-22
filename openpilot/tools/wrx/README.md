# WRX stock steering reference

This development branch starts at openpilot `d1f8aec` and opendbc `86f3731`.
It keeps the stock angle controller, manual shift logic, driver monitoring,
`sendcan`, Subaru safety hooks and Panda `2ac5253`. The vehicle still requires
factory ACC for steering. There is no live MADS switch in this branch.

## Cruise switch

`WrxCruiseSwitch` observes bus 1 independently of the stock CarInterface.
The shared switch produces a cancel pulse even when turning main on. The
decoder pairs 0x22C, 0x222 and 0x221 by counter across CAN batches. Only
a completed main-on pulse in standby raises `main_available`. Raw main off
clears it immediately. The first sample after reconnect cannot arm it.

In sunnypilot, the intended input to `MadsMainCruiseAllowed` is the rising
edge of `cruiseState.available`. Keep `cruiseState.enabled` tied to actual
ACC (0x222). Do not synthesize a second LKAS button press on release.
The replay observes this distinction without changing either recorded field.
A main switch event supplies no Panda steering authority.

## Offline checks

From the repository root with the pinned submodules and Python dependencies
installed, supply one complete local stock route in the original file naming
format. The command reads local files and never opens a CAN connection.

```sh
python -m openpilot.tools.wrx.replay /path/to/route-prefix--*--rlog.zst
(cd opendbc_repo && python -m unittest discover -s opendbc/car/subaru/tests -t .)
(cd opendbc_repo && python -m unittest opendbc.safety.tests.test_subaru.TestSubaruGen2AngleStockLongitudinalSafety.test_wrx_2024_acc_authority)
```

The replay compares every generated CAN list against recorded `sendcan`,
including the counter, payload, bus, order and empty ticks. It reports active
steering rejection echoes separately. The safety test uses CAN inputs to
engage and drop ACC and checks the actual C hooks against the sender.
Neither result establishes hardware delivery, EyeSight handoff or independent
steering authorization. The stock angle profile blocks camera 0x124 forwarding.
