# Manual WRX fault investigation

Three comma 4 sessions on stock-based 548445f covered 14 full log segments. Times below are relative to each ignition session. No raw drive data is included.

## Shift while EyeSight cruise remained active

The first session showed a clutch transition at 380.104 s near 25 mph. Lateral control dropped at 380.107 s. The manual gearbox passed through neutral. EyeSight continued to report active cruise on bus 1 (ES_Status). From 380.114 to 386.354 s the controller requested 625 ES_Distance cancels on bus 1, sharing identifier 0x221 with EyeSight. The CAN controller reported bit errors, error-passive operation and three additional core resets. CAN became invalid at 385.755 s. ACC reported a fault at 386.305 s and the steering error bit rose at 386.465 s. There was no increase in the Panda transmit rejection count during this episode.

This sequence implicates competing transmissions. It cannot establish the electrical cause or rule out wiring issues. The final session included three lateral engagements with no injected cancels, no further increase in bus 1 errors after identification and no equivalent steering fault. Panda blocked two angle frames at disengagement. Keep the permission checks. A received ES_Distance cancel rose about 59 ms before the first of those ACC drops and in the same packet batch as the second. Treat this as an early inhibit on the 2024, never as a button press or authority to engage.

## Restart

The short middle session had the recorded camera and ABS responses but no engine version. The older matcher selected MOCK. Both updated matchers require matching camera and ABS versions. A missing engine response is allowed. A contradictory engine version or transmission evidence cannot authorize manual control.

All three startups had a stored interruptRateCan2 fault and rising bus 1 error counts during diagnostic routing. Checksummed traffic satisfied the direct query layout in the first half second in each capture. That layout only selects the query path. It cannot select a vehicle. Verify the first minute after a cold startup on hardware, including a fresh fault history, exact firmware identification and stable bus error counters.

## Control behavior under review

Manual WRXs leave ES_Distance to EyeSight. Panda rejects the packet in angle mode. The driver must cancel factory cruise manually. **Cruise can remain active and resume acceleration after a shift even though steering assist has stopped.** The app warns when it is disabled while EyeSight reports active cruise. The 2024 profile preserves an existing engagement for a clutch interval shorter than three seconds with continuous ACC, positive forward evidence, valid messages and no brake or fault. The recorded shift lasted 1.65 s, including 0.15 s in neutral. Three seconds is an engineering cutoff for testing. The 2026 retains its donor gear logic unless WRX MADS is on. With MADS on it uses the same rules as the 2024.

## Double-clutch downshifts on the 2024 manual

On stock revision `98780e9`, two fifth-to-fourth downshifts briefly cleared the clutch switch in neutral for 100.75 and 49.81 ms. In both cases the gearbox was already in neutral with the clutch down. The first release ended the shift exception. The interface then latched `blockPcmEnable` until the next ACC cycle. The throttle blip began before that release. The recorded setting for disengagement on accelerator was off.

The interface now tolerates one clutch-up interval strictly under 150 ms during an established shift. The 150 ms cutoff is a test bound chosen to cover the observations. Both presses share the original three-second budget. The second press must be observed before the return to gear. Entry in neutral, a second gap, a timeout, missing forward evidence, brake, cancel and faults still inhibit engagement. The accelerator preference is unchanged.

The neutral and clutch observations remain visible. **Steering requests pause during the clutch-up neutral interval.** The steering indicator follows the outgoing request at its usual display rate. The session stays enabled and the controller can resume requests when the second press is observed with the original permissions intact. The shift does not create a new enable event or send a cruise cancel.

An offline replay of 36 consecutive segments compared 215,100 valid vehicle states. Engagement blocking differed only in the two recorded interrupted shifts. Both lasted less than two seconds. Nine ACC starts and nine stops remained in the event replay. A separate controller and host Panda test used the measured angle as a synthetic target where the recorded controller had already stopped. All seven steering frames in the two gaps were inactive. No simulated continuation command was rejected. This exercise cannot predict the actual model target, rack response or driver input after a change in assistance.

Before any driving evaluation use a bench with EyeSight, EPS and the harness. Confirm no 0x221 injection, verify the warning on denied engagement and disengagement, confirm physical brake and cancel behavior, and verify fault handling with stale or missing messages. Check the 2026 separately. These observations cover only one 2024 manual. No 2026 recording has been examined.
