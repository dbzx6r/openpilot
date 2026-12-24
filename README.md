## openpilot with MADS for the manual Subaru WRX (comma four)

This fork adds sunnypilot's Modular Assistive Driving System (MADS) to openpilot v1.0 for the 6-speed manual WRX. With MADS on, openpilot can keep steering without adaptive cruise set, while you brake and through clutch presses, shifts and neutral. The factory EyeSight system still controls speed. This is experimental software and is not affiliated with comma or sunnypilot. Keep your hands on the wheel and be ready to take over.

### Supported cars

| Car | Recognized by firmware | MADS software | Driven on the car |
| --- | --- | --- | --- |
| 2024 WRX 6MT | yes | yes | yes, on earlier revisions of this branch |
| 2026 WRX tS 6MT | yes | yes | **no, never tested on a 2026** |

- The camera and ABS firmware must exactly match a known car. If the engine computer replies, it must match too. Other firmware and automatic cars stay in dashcam mode.
- The 2026 uses the clutch, neutral, gear, direction and cruise switch signals recorded on a 2024. No 2026 recording confirms them. If a signal is missing or reads as an unknown value, MADS does not steer. A signal that means something different on the 2026 would not be caught that way. Try it first with the car parked and the engine running, and check that the gear and clutch are read correctly before driving.
- With MADS off, the 2026 keeps [TPNxl's original behavior](https://github.com/TPNxl/opendbc/commit/8177c7bd35e26954af35752d9642f1ef734124f6), which assumes a forward gear while EyeSight cruise is active.

### Install and turn on

MADS is part of every build of this fork. There is no separate build or setup command. The first boot compiles the software and updates the Panda firmware inside the comma four.

1. On the comma four, install custom software from `installer.comma.ai/dbzx6r/<branch>`, using a branch below.
2. Park the car, turn the ignition off and open **Settings > Driving > sunnypilot**.
3. Turn on **MADS**. It starts off and takes effect at the next ignition.
4. Turn on cruise main to start a MADS session. Turn cruise main off to end it.

| Branch | Purpose |
| --- | --- |
| `wrx-mads-dev` | Newest changes. Passes the software checks. May not have been driven. |
| `wrx-mads` | Staging. Changes that are being driven on the 2024. |

### Driving menus

**Settings > Driving** has two menus. **sunnypilot** holds features adapted from sunnypilot. **wrxPilot** holds features made for this fork. Everything in the sunnypilot menu starts off.

| sunnypilot setting | What it does |
| --- | --- |
| MADS | Steering that stays on without set cruise and while braking. |
| Pause when signaling | Releases the wheel while one turn signal is on below 10, 15 or 20 mph. Hazard lights do not count. |
| Green light alert | Chimes when you are stopped with no car ahead and the camera model expects to go. It is a guess, not a light detector. |
| Lead car alert | Chimes when you are stopped and the car ahead drives away. |
| Road edge check | Blocks an assisted lane change when the camera sees a road edge instead of a lane. |
| Lead car speed | Shows the speed of the car ahead, with a pointer to it on the driving screen. On the WRX this is estimated from the camera. |
| Blind spot display | Shows the car's own blind spot detections on the driving screen. |
| Quiet mode | Mutes the engage, disengage and can't engage sounds. Every warning still plays. |

**wrxPilot > navigation** adds a navigate button to the driving screen. Pick home, work or any address. The button stretches to show when you will arrive and grows as a turn gets close. "eta only" hides the turns. A passenger can type an address while the car is moving, and a steering or attention warning closes the picker. If you turn the car off before you arrive, the next start offers to resume the trip for 30 seconds. It gives directions only and never steers or changes lanes.

- Routes and traffic come from comma's navigation service, so it needs comma prime and a connection.
- Addresses are searched with [OpenStreetMap's Nominatim](https://operations.osmfoundation.org/policies/nominatim/). It receives what you type and the car's position rounded to a whole degree. © OpenStreetMap contributors.
- Home, work and an unfinished trip stay on the device and are left out of drive logs. Drive logs do include your position and the current destination.
- comma's own navigation (alpha) uses the same screen space, so turning one on turns the other off.

These settings work together. Lane changes need 20 mph, so a signal pause cannot start during one. After a pause, MADS follows its normal rules, so while rolling it needs 10 mph to steer again.

### Limits

- MADS starts at 10 mph or faster. It can hold steering down to 3 mph. After a stop, or after slowing below 3 mph, it can start again at 3 mph. Steering with adaptive cruise starts at 20 mph and drops out below 16 mph.
- Like sunnypilot on its manual cars, MADS treats rolling forward as Drive. The clutch, neutral and gear 1 to 6 do not matter. Steering stops in reverse, when any wheel does not report forward, and when you turn the wheel. A light touch shorter than 0.1 seconds does not interrupt it.
- Steering that stopped does not come back while you are still braking.
- openpilot cannot cancel EyeSight cruise on a manual WRX. Cancel it yourself with the brake or the cruise switch.

[How it works and how to test it](openpilot/tools/wrx/README.md) · [Fault investigation](WRX_VALIDATION.md)

### Sources and license

Based on [openpilot v1.0](https://github.com/commaai/openpilot/tree/8773a6b3f7a92479638e2e97829a10d067f61e27) with AGNOS 20.8, on TPNxl's manual WRX work and on [sunnypilot's MADS](https://github.com/sunnypilot/sunnypilot/tree/5e47de5df2bbd8496a3307b6b43061a626716208/openpilot/sunnypilot/mads). The matching [Panda](https://github.com/dbzx6r/panda) and [opendbc](https://github.com/dbzx6r/opendbc) revisions are pinned as submodules.

This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.
This software is licensed under a custom license requiring permission for use. [License](openpilot/selfdrive/selfdrived/mads/LICENSE.md)

<div align="center" style="text-align: center;">

<h1>openpilot</h1>

<p>
  <b>openpilot is an operating system for robotics.</b>
  <br>
  Currently, it upgrades the driver assistance system in 325+ supported cars.
</p>

<h3>
  <a href="https://docs.comma.ai">Docs</a>
  <span> · </span>
  <a href="https://docs.comma.ai/contributing/roadmap/">Roadmap</a>
  <span> · </span>
  <a href="https://github.com/commaai/openpilot/blob/master/docs/CONTRIBUTING.md">Contribute</a>
  <span> · </span>
  <a href="https://discord.comma.ai">Community</a>
  <span> · </span>
  <a href="https://comma.ai/shop">Try it on a comma four</a>
</h3>

Quick start: `bash <(curl -fsSL openpilot.comma.ai)`

[![openpilot tests](https://github.com/commaai/openpilot/actions/workflows/tests.yaml/badge.svg)](https://github.com/commaai/openpilot/actions/workflows/tests.yaml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![X Follow](https://img.shields.io/twitter/follow/comma_ai)](https://x.com/comma_ai)
[![Discord](https://img.shields.io/discord/469524606043160576)](https://discord.comma.ai)

</div>

<table>
  <tr>
    <td><a href="https://youtu.be/NmBfgOanCyk" title="Video By Greer Viau"><img src="https://github.com/commaai/openpilot/assets/8762862/2f7112ae-f748-4f39-b617-fabd689c3772"></a></td>
    <td><a href="https://youtu.be/VHKyqZ7t8Gw" title="Video By Logan LeGrand"><img src="https://github.com/commaai/openpilot/assets/8762862/92351544-2833-40d7-9e0b-7ef7ae37ec4c"></a></td>
    <td><a href="https://youtu.be/SUIZYzxtMQs" title="A drive to Taco Bell"><img src="https://github.com/commaai/openpilot/assets/8762862/05ceefc5-2628-439c-a9b2-89ce77dc6f63"></a></td>
  </tr>
</table>


## Using openpilot in a car

To use openpilot in a car, you need four things:
1. **Supported Device:** a comma four, available at [comma.ai/shop/comma-four](https://comma.ai/shop/comma-four).
2. **Software:** The setup procedure for the comma four allows users to enter a URL for custom software. Use the URL `openpilot.comma.ai` to install the release version.
3. **Supported Car:** Ensure that you have one of [the 325+ supported cars](docs/CARS.md).
4. **Car Harness:** You will also need a [car harness](https://comma.ai/shop/car-harness) to connect your comma four to your car.

We have detailed instructions for [how to install the harness and device in a car](https://comma.ai/setup). Note that it's possible to run openpilot on [other hardware](https://blog.comma.ai/self-driving-car-for-free/), although it's not plug-and-play.


### Branches

Running `master` and other branches directly is supported, but it's recommended to run one of the following prebuilt branches:

| comma four branch      | comma 3X branch        | URL                                    | description                                                                         |
|------------------------|------------------------|----------------------------------------|-------------------------------------------------------------------------------------|
| `release-mici`         | `release-tizi`         | openpilot.comma.ai                     | This is openpilot's release branch.                                                 |
| `release-mici-staging` | `release-tizi-staging` | openpilot-test.comma.ai                | This is the staging branch for releases. Use it to get new releases slightly early. |
| `nightly`              | `nightly`              | openpilot-nightly.comma.ai             | This is the bleeding edge development branch. Do not expect this to be stable.      |
| `nightly-dev`          | `nightly-dev`          | installer.comma.ai/commaai/nightly-dev | Same as nightly, but includes experimental development features for some cars.      |

For [chestnut](https://comma.ai/shop/chestnut), use the following installer URLs:

| branch                       | URL                                                        | description                                                                         |
|------------------------------|------------------------------------------------------------|-------------------------------------------------------------------------------------|
| `nightly-chestnut`           | installer.comma.ai/commaai/nightly-chestnut                | This is the bleeding edge development branch. Do not expect this to be stable.      |
| `nightly-chestnut-dev`       | installer.comma.ai/commaai/nightly-chestnut-dev            | Same as nightly, but includes experimental development features for some cars.      |

## To start developing openpilot

openpilot is developed by [comma](https://comma.ai/) and by users like you. We welcome both pull requests and issues on [GitHub](https://github.com/commaai/openpilot).

* Join the [community Discord](https://discord.comma.ai)
* Check out [the contributing docs](docs/CONTRIBUTING.md)
* Check out the [openpilot tools](tools/)
* Code documentation lives at [docs.comma.ai](https://docs.comma.ai)
* Information about running openpilot lives on the [community wiki](https://github.com/commaai/openpilot/wiki)

Want to get paid to work on openpilot? [comma is hiring](https://comma.ai/jobs#open-positions) and offers lots of [bounties](https://comma.ai/bounties) for external contributors.

## Safety and Testing

* openpilot observes [ISO26262](https://en.wikipedia.org/wiki/ISO_26262) guidelines, see [SAFETY.md](docs/SAFETY.md) for more details.
* openpilot has software-in-the-loop [tests](.github/workflows/tests.yaml) that run on every commit.
* The code enforcing the safety model is written in C, see [opendbc](https://github.com/commaai/opendbc#code-rigor) and [panda](https://github.com/commaai/panda#code-rigor) code rigor for more details.
* opendbc has software-in-the-loop [safety tests](https://github.com/commaai/opendbc/tree/master/opendbc/safety/tests) for every supported car.
* Internally, we have a hardware-in-the-loop [test suite](alfred.toml) that builds and tests openpilot on device.
* panda has additional hardware-in-the-loop [tests](https://github.com/commaai/panda/tree/master/tests/hitl).
* We run the latest openpilot in a testing closet containing 10 comma devices continuously replaying routes.

<details>
<summary>MIT Licensed</summary>

openpilot is released under the MIT license. Some parts of the software are released under other licenses as specified.

Any user of this software shall indemnify and hold harmless Comma.ai, Inc. and its directors, officers, employees, agents, stockholders, affiliates, subcontractors and customers from and against all allegations, claims, actions, suits, demands, damages, liabilities, obligations, losses, settlements, judgments, costs and expenses (including without limitation attorneys’ fees and costs) which arise out of, relate to or result from any use of this software by user.

**THIS IS ALPHA QUALITY SOFTWARE FOR RESEARCH PURPOSES ONLY. THIS IS NOT A PRODUCT.
YOU ARE RESPONSIBLE FOR COMPLYING WITH LOCAL LAWS AND REGULATIONS.
NO WARRANTY EXPRESSED OR IMPLIED.**
</details>

<details>
<summary>User Data and comma Account</summary>

By default, openpilot uploads driving data to our servers. You can also access your data through [comma connect](https://connect.comma.ai/). We use your data to train better models and improve openpilot for everyone.

openpilot is open source software, and users can disable data collection if they wish.

openpilot logs the road-facing cameras, CAN, GPS, IMU, magnetometer, thermal sensors, crashes, and operating system logs.
The driver-facing camera and microphone are only logged if you explicitly opt-in in settings.

By using openpilot, you agree to [our Privacy Policy](https://comma.ai/privacy). You understand that use of this software or its related services will generate certain types of user data, which may be logged and stored at the sole discretion of comma. By accepting this agreement, you grant an irrevocable, perpetual, worldwide right to comma for the use of this data.
</details>
