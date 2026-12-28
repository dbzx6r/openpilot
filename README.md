# wrxPilot

openpilot for the 6-speed manual Subaru WRX, on the comma four.

wrxPilot starts from comma's openpilot v1.0. It adds sunnypilot's always-on steering (MADS), a set of sunnypilot features, a choice of driving models, and navigation made for this fork. The car's EyeSight system still controls speed.

**Want the stock experience?** Use the [`stock`](https://github.com/dbzx6r/openpilot/tree/stock) branch. It is comma's openpilot with only the WRX port added: it steers while EyeSight cruise is set, with no MADS and no extra menus or features. Install it from `installer.comma.ai/dbzx6r/stock`. It passes the software checks on recorded drives but has not been driven yet.

> [!WARNING]
> This is experimental software. Keep your hands on the wheel, watch the road and be ready to take over. It is not affiliated with comma, sunnypilot or Subaru.

## Features

**Made by** says where each feature came from. "Adapted" means the idea and original code are sunnypilot's, changed here to fit the manual WRX or the comma four.

### Steering

| Feature | What it does | Made by |
| --- | --- | --- |
| Manual WRX support | Steers with EyeSight cruise on the 6-speed WRX. | TPNxl, extended by wrxPilot |
| Steering through shifts | Keeps an engagement through a clutch press, neutral and double-clutch downshifts. | wrxPilot |
| MADS | Keeps steering without cruise set, while you brake and through shifts. | sunnypilot, adapted |
| Rolling forward counts as Drive | MADS ignores the clutch, neutral and gears 1 to 6 while the car rolls forward, like sunnypilot on its manual cars. | sunnypilot's approach, built by wrxPilot |
| Steering from a stop | Starts, holds and restarts from 0.7 mph, as soon as all four wheels report rolling forward. | sunnypilot, adapted |
| LKAS button for MADS | The car's own LKAS button turns MADS on and off while cruise main is on. | sunnypilot, adapted |
| LKAS off for plain cruise | With MADS on in the menu, switching the car's LKAS off also stops openpilot while EyeSight cruise is set. Cruise carries on without steering. | wrxPilot |
| No EyeSight nudge | With the car's LKAS on, hides EyeSight's keep-hands-on-wheel warning and its beep. openpilot's own driver monitoring stays on. | openpilot's filter, extended by wrxPilot |
| Brief touch hold | A light touch shorter than 0.1 seconds does not drop steering. | wrxPilot |
| Gentle start | MADS picks up from where the wheel is and turns it slowly at first. See the comparison below. | wrxPilot |
| Cruise reminder | Tells you to cancel cruise yourself when steering is off but EyeSight cruise is still on. | wrxPilot |
| Pause when signaling | Releases the wheel while one turn signal is on below 10, 15 or 20 mph. Hazard lights do not count. | sunnypilot, adapted |
| Road edge check | Blocks an assisted lane change when the camera sees a road edge instead of a lane. | sunnypilot, adapted |

### How the steering differs from stock openpilot

"Stock" here means comma's openpilot with only the WRX port added, which is our [`stock`](https://github.com/dbzx6r/openpilot/tree/stock) branch. comma's own release does not steer this car yet.

**The same as stock:** the driving model, the steering calculation, the low speed smoothing and the steering limits enforced by the Panda (190° of wheel angle, plus comma's limits on cornering force and how fast it builds). Our tuning can only ask for less than those limits allow.

| | Stock | wrxPilot |
| --- | --- | --- |
| When it steers | With EyeSight cruise set | Also without cruise, if MADS is on |
| Start with cruise | Straight to the normal limits | Same as stock |
| **Start with MADS (tuned)** | No MADS | The first commands move at most 5° per second and speed up from there. If the wheel is within 12° of straight, it stays at 15° per second or less for the first 0.6 seconds, unless the wheel is already turning faster. If the wheel is turned further than that and you are below 25 mph, it builds up twice as fast, up to 60° per second. |
| After you turn the wheel | Keeps asking to steer while you turn the wheel | MADS lets go, then waits until you have eased off for 0.15 seconds. With cruise set, same as stock. |
| Turn signal at low speed | Keeps steering | Can let go of the wheel, if you turn that on |
| Assisted lane change | You nudge the wheel | Same, but a road edge can block it, if you turn that on |
| Command timing | Fixed | Moves by 0.01 seconds when needed to stay clear of the EyeSight camera's own messages |
| EyeSight's own lane centering | Always blocked | Blocked while the car's LKAS is on |

The tuned values are engineering choices based on recordings from one 2024 WRX, not limits published by comma or Subaru.

### Driving screen and alerts

| Feature | What it does | Made by |
| --- | --- | --- |
| Lead car speed | Shows the speed of the car ahead with a pointer to it. The WRX estimates it from the camera. | sunnypilot, adapted |
| Seconds behind | Shows how many seconds you are behind the car ahead. Works alone or next to its speed. | sunnypilot, adapted |
| Blind spot display | Shows the car's own blind spot detections. | sunnypilot, adapted |
| Rear cross traffic | While you reverse, both blind spot icons flash together when the car's rear radar reports traffic coming from either side. It is in the wrxPilot menu, works with the blind spot display on or off, and is display only. | wrxPilot |
| Green light alert | Chimes when you are stopped with no car ahead and the camera model expects to go. It is a guess, not a light detector. | sunnypilot, adapted |
| Lead car alert | Chimes when you are stopped and the car ahead drives away. | sunnypilot, adapted |
| Quiet mode | Mutes the engage, disengage and can't engage sounds. Every warning still plays. | sunnypilot, adapted |

### Driving model

**wrxPilot > driving model** lets you pick the model that reads the road. comma's own model stays the default.

| Model | Made by | Time per frame on a comma four |
| --- | --- | --- |
| Crumbly Cheddar (default) | comma, December 2026 | 31 ms |
| Chronos 1.1 | sunnypilot, December 2026 | 39 ms |
| Sharp Cheddar | comma, November 2026 | 31 ms |

- Tap a model while parked. The comma downloads the original model file, checks it against a checksum stored in this repository, and builds it with openpilot's own tools. That takes 3 to 5 minutes and about 200 MB. It is used from your next drive.
- The list is fixed in the code, so nothing online can change what runs in the car.
- The comma goes back to comma's model by itself if the picked model is not built, does not load, crashes, gives a bad answer or takes longer than 45 ms. If that happens during a drive, the model pauses for about half a second and openpilot may show a warning.
- After a software update that changes the build tools, the picked model is built again the next time you park. Until then comma's model drives.
- **Chronos uses almost all of the comma four's graphics time.** In a 4 minute test while parked no frame was missed, but driver monitoring ran much slower than usual. A hot day may be enough to trigger the fallback above.
- On this car a model only changes steering. EyeSight controls the speed. The first Chronos is not listed because it steers exactly like Chronos 1.1.
- Replayed on 10 recorded clips that were steered by hand (27 to 89 mph), all three asked for nearly the same steering as the driver. Chronos 1.1 was the steadiest on straight road, but asked for about 15% less steering than the driver in curves. Crumbly Cheddar was the closest in curves. A replay cannot show how the car answers, so this is not a road test.
- The idea comes from sunnypilot's model selector. This one is written for this fork and does not use sunnypilot's second model runner.

### Your WRX on screen

These are options in the **wrxPilot** menu. They are visual only and nothing is drawn while the screen is off.

| Feature | What it does | Made by |
| --- | --- | --- |
| wrxPilot home | Replaces the home screen with a drawn 2022+ WRX on an animated road. The sun, moon and stars follow the real sky where you last drove. Turn it on in the "home screen" submenu. | wrxPilot |
| Home screen effects | A switch each for the moving road, stars, clouds and car motion, in the same submenu. They may cause some lag or use slightly more power while the screen is on. | wrxPilot |
| Car color | Picks one of eight Subaru colors for the drawn car. White is the default. | wrxPilot |
| After-drive card | For up to a minute after you park, shows a smoothness score, your speed and your route as a line of light. Tap the car on the home screen to see it again. The score is about comfort, not safety. It saves the route's shape without a map or location. | wrxPilot |
| Time zone | Sets the clock for the greeting and arrival times. | wrxPilot |

### Enhanced hazards

An option in the **wrxPilot** menu, off by default. Stock openpilot never touches the car's lights, so this is a wrxPilot addition.

- While the hazards are on, the high beams flash once in every second gap where the turn signals are dark, starting with the first. It works moving or stopped.
- It follows the car's own hazards. Both turn signals lit at once means hazards. A left or right signal alone does nothing.
- High beams are never switched off. If auto high beams already has them on, they stay on.
- **How it is limited:** the comma replaces EyeSight's auto high beam message only while the car reports both turn signals blinking. The Panda refuses it at any other time and passes EyeSight's own message through, so auto high beams work as normal without the hazards. This rule is ours and is not part of comma's safety model.
- The flash is 0.25 s, timed from a recorded hazard test (0.33 s on, 0.33 s off).
- At night the flashes can glare at oncoming drivers, and flashing high beams on the road is restricted in some places. Check your local rules.

### Navigation

Navigation gives directions only. It never steers or changes lanes.

| Feature | What it does | Made by |
| --- | --- | --- |
| Navigate button | Starts a trip to home, work or any address from the left side of the driving screen, where the speedometer icon is. | wrxPilot |
| Cruise icon | The speedometer icon turns green while EyeSight cruise is set. The navigate button replaces it when navigation is on. | wrxPilot |
| Arrival and turn bubble | Shows when you will arrive and grows as a turn or roundabout gets close. "eta only" hides the turns. | wrxPilot |
| Address search | Finds places with OpenStreetMap. A passenger can type while the car moves. A steering or attention warning closes it. | wrxPilot, with OpenStreetMap data |
| Resume trip | Offers an unfinished trip for 30 seconds at the next start. | wrxPilot |
| Routes and traffic | Plans the route. Needs comma prime and a connection. | comma |

Everything else, including the default driving model, lane changes and driver monitoring, comes from [comma's openpilot](https://github.com/commaai/openpilot).

### Bug fixes to official openpilot

Bugs we found in comma's own code and fixed here. Our own features are not listed.

| Bug in official openpilot | Fix here |
|---|---|
| At a roundabout, navigation points the way you enter, not the way you leave. That is usually a right turn. | Uses your exit. The turn bubble draws a roundabout with your way through it, or a plain roundabout when the exit is unknown. Shown on one navigated drive. |

### What has been tested

The software checks pass. On the road:

- **Driven on a 2024 WRX, over many drives:** MADS with and without EyeSight cruise, steering through shifts and while braking, the LKAS button for MADS, switching LKAS off while cruise is set, the hidden EyeSight nudge, the gentle start with the wheel near straight, and the steering timing fix.
- **Switched on during those drives:** lead car speed, blind spot display, pause when signaling, the wrxPilot home screen and the after-drive card.
- **Used on the road:** navigation, including the smaller bubble and a roundabout instruction on one 32 mile drive.
- **Enhanced hazards, tried on the car:** parked and moving up to about 40 mph, with the low beams on. The car's own high beam flag confirmed 40 of 42 flashes, each within 0.03 seconds. The headlights click with each flash. That test flashed on every blink; the every-other-blink timing has only been tested on recordings. Not tried in daylight or with the headlights off.
- **Driven twice:** the faster start in a slow turn, both at about 20 mph with the wheel over 20 degrees. The wheel followed the request with no fault and the driver reported both as smooth.
- **Installed but not confirmed yet:** rear cross traffic, the "EyeSight Is Off" alerts, and every driving model except the default. Rear cross traffic has been switched on for six drives with over a minute in reverse, but nothing crossed behind the car, so its signal is still not confirmed. The models were built and timed on a parked comma four and replayed on recorded drives.
- **Not confirmed on the road yet:** seconds behind, green light alert, lead car alert, quiet mode, the road edge check and resume trip.
- **Driven for only a few seconds:** steering below 3 mph.
- **2026 WRX tS:** recognized and driven on [TPNxl's fork](https://github.com/TPNxl/openpilot), which is stock openpilot with the WRX port and is what this fork is partly built on. MADS and the other additions here have not been driven on a 2026. Everything else in this list is from one 2024.

## Supported cars

| Car | Recognized | MADS | Driven |
| --- | --- | --- | --- |
| 2024 WRX 6MT | yes | yes | yes |
| 2026 WRX tS 6MT | yes | yes | yes, with EyeSight cruise on TPNxl's fork. MADS not yet |

- The camera and ABS firmware must exactly match a known car. If the engine computer replies, it must match too. Other firmware and automatic cars stay in dashcam mode.
- The 2026 tS has been recognized and driven with EyeSight cruise on TPNxl's fork. For MADS it uses the clutch, neutral, gear, direction and cruise signals recorded on a 2024, and we have not reviewed a 2026 recording ourselves. If a signal is missing or reads as an unknown value, MADS does not steer. On a first drive, park with the engine running and check that the gear and clutch are read correctly.
- With MADS off, the 2026 keeps [TPNxl's original behavior](https://github.com/TPNxl/opendbc/commit/8177c7bd35e26954af35752d9642f1ef734124f6), which assumes a forward gear while EyeSight cruise is active.

## Install

1. On the comma four, install custom software from `installer.comma.ai/dbzx6r/<branch>`, using a branch below. The first boot builds the software and updates the comma's built-in Panda.
2. Park, turn the ignition off and open **Settings > Driving**. The **sunnypilot** and **wrxPilot** menus hold the optional features. They all start off. The home screen effects start on, but only show once wrxPilot home is on.
3. For MADS, turn it on in the **sunnypilot** menu. It takes effect at the next ignition.
4. Turn on cruise main, with your foot off the brake, to start a MADS session. Turn cruise main off to end it.
5. While cruise main is on, the car's LKAS button also works. LKAS on means MADS on, and LKAS off means MADS off. The car remembers its LKAS setting between drives, and it only shows while cruise main is on. If LKAS was left on, the first press turns both off. If it was left off, cruise main still starts MADS, the first press turns LKAS on and keeps MADS, and the second turns both off.

| Branch | Purpose |
| --- | --- |
| `wrx-mads-dev` | Newest changes. Passes the software checks but may not have been driven. |
| `wrx-mads` | Staging. Currently older than both, with MADS but without the menus and navigation. |
| `master` | Release. Older than `wrx-mads-dev`: it does not have the tuned slow start with MADS, the driving model menu, enhanced hazards, rear cross traffic, the roundabout icon or the "EyeSight Is Off" alerts yet. |
| `stock` | comma's openpilot from December 9, 2026 plus the WRX port, and nothing else. No MADS, so skip steps 2 to 5. Not driven yet. |

## Limits

- **MADS** steers from about 0.7 mph (0.3 m/s), the same as sunnypilot, while all four wheels report rolling forward. Steering below 3 mph has only been driven for a few seconds.
- **Without MADS**, steering needs EyeSight cruise. It starts at 20 mph and drops out below 16 mph. MADS does not have this limit.
- After you switch LKAS off, openpilot does not steer with EyeSight cruise either, even if you set cruise again. Switch LKAS on to get it back. With cruise set this needs 20 mph and a forward gear, the same as setting cruise. If LKAS was already off when you started the car, openpilot steers with cruise as usual, until you use the button.
- The LKAS button rule, EyeSight cruise with LKAS on, and the nudge filter have been driven on many drives. Switching LKAS off while cruise is set has been driven too, but that drive's recording has not been reviewed.
- The gentle start with the wheel near straight has been driven. The faster build-up for starts in a turn has been driven twice.
- MADS waits while you turn the wheel, also right after you switch it on. Ease off and it steers shortly after. It does not need lane lines to start.
- Steering stops in reverse, when any wheel does not report forward, and when you turn the wheel. If it stopped, it does not come back while you are still braking.
- If the EyeSight camera cannot see, for example in snow, it turns cruise, lane keeping and pre-collision braking off. The comma shows "EyeSight Is Off". It can come back by itself during the drive.
- openpilot cannot cancel EyeSight cruise on a manual WRX. Cancel it with the brake or the cruise switch.
- Lane changes need 20 mph.
- Enhanced hazards needs the ignition on. The 2024 WRX Limited's headlights click with each flash, so they use a moving shutter for high beam. Each flash moves it once, which is why it flashes on every other blink (about 45 times a minute). Extended use can increase wear on the high beam flap. Keep it for emergencies.
- wrxPilot navigation and comma's navigation (alpha) share the screen, so turning one on turns the other off.

## Privacy

- Address search sends what you type, and the car's position rounded to a whole degree, to [OpenStreetMap's Nominatim](https://operations.osmfoundation.org/policies/nominatim/).
- Home, work and an unfinished trip stay on the device and out of drive logs. Drive logs do include your position and the current destination.
- As in openpilot, drives upload to comma by default. See [comma's privacy policy](https://comma.ai/privacy).

## More

- [How MADS works on the WRX and how to test it](openpilot/tools/wrx/README.md)
- [Fault investigation](openpilot/tools/wrx/FAULT_INVESTIGATION.md)
- [openpilot safety](docs/SAFETY.md)
- The matching car code and Panda firmware are in [opendbc](https://github.com/dbzx6r/opendbc) and [panda](https://github.com/dbzx6r/panda), pinned here as submodules.

## Credits and license

- [comma](https://github.com/commaai/openpilot/tree/8773a6b3f7a92479638e2e97829a10d067f61e27): openpilot v1.0 and AGNOS 20.8.
- [sunnypilot](https://github.com/sunnypilot/sunnypilot/tree/5e47de5df2bbd8496a3307b6b43061a626716208): MADS and the features marked above. The Chronos driving models and the code that prepares their extra camera input are also sunnypilot's.
- [TPNxl](https://github.com/TPNxl/openpilot): the original manual WRX work.
- © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright): address data.

This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.
This software is licensed under a custom license requiring permission for use. [sunnypilot license](openpilot/selfdrive/selfdrived/mads/LICENSE.md)

openpilot itself is released under the [MIT license](LICENSE). Any user of this software shall indemnify and hold harmless Comma.ai, Inc. and its directors, officers, employees, agents, stockholders, affiliates, subcontractors and customers from and against all allegations, claims, actions, suits, demands, damages, liabilities, obligations, losses, settlements, judgments, costs and expenses (including without limitation attorneys’ fees and costs) which arise out of, relate to or result from any use of this software by user.

**THIS IS ALPHA QUALITY SOFTWARE FOR RESEARCH PURPOSES ONLY. THIS IS NOT A PRODUCT.
YOU ARE RESPONSIBLE FOR COMPLYING WITH LOCAL LAWS AND REGULATIONS.
NO WARRANTY EXPRESSED OR IMPLIED.**
