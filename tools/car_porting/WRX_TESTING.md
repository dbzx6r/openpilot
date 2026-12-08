# WRX testing on comma 4

**Active MADS steering is unavailable on this branch.** The installed WRX configuration selects Panda's `noOutput` mode. Enabling MADS or crossing 5 mph leaves steering with the driver and the factory systems. If your session requires sunnypilot to move the steering wheel, postpone that session.

## What a tester can establish now

One labeled recording can show which firmware your car reports and how its observed signals change when you operate the controls. The donor firmware came from a 2026 WRX tS six-speed manual. Leave vehicle detection on automatic and record the model year, trim, transmission, and identification shown by the device. An unrecognized car can still produce a useful log.

1. Record an ignition session with your usual comma logging setup. Include the start of the session so the firmware query is captured. An existing full recording works too.
2. Note approximate elapsed times for **independently observed** events. While parked, useful observations are the actual selected gear, clutch position and parking brake. During ordinary use of factory EyeSight, useful observations are cruise main on, ACC set or canceled, a physical lane-control button press, and the dashboard indicator before and after. A passenger can make notes, or you can record them afterward. Include only events you actually observed.
3. After parking, open the route in comma Connect and select **Files → Upload all log files**. Download the full `rlog.zst` segments covering startup and your observations. Keep the segment numbers with the notes. A `qlog` samples CAN too sparsely for this comparison. [Comma's route capture guide](https://www.comma.ai/support/how-to-capture-a-route)

## Share the useful data

Send the maintainer the observations and the relevant full log segments privately, or run the local report tool from a development checkout of this branch and share its output and your notes. Full route logs can contain VIN, location and thumbnails. The report reads saved files and outputs selected vehicle signals and Subaru ECU firmware.

```sh
python -m tools.car_porting.wrx_evidence /path/to/rlog.zst
```

For adjacent segments, pass their paths in chronological order. Times in the report are seconds since the first supplied segment began. Tell the maintainer which segment and approximate time each of your notes refers to.

The dash showing READY, a physical button press, and ACC actively controlling speed are distinct observations. The report lets the maintainer compare each against recorded signals. It cannot certify driver intent, direction of travel, or steering response from those signals alone.
