# Hardware audit

Before the first order, the five boards of RK1 and their connections were checked once more. This page lists every finding, the verdict, the change and what is still open.

**All of this is calculation and reading. Nothing was measured.** No board has been built. Data sheets could mostly not be opened, so many part values come from search excerpts or from memory. A closed finding means that the files are corrected. It does not mean that the board works.

## What was audited and how

The audit covered the schematics, board files, order files and parts lists of RK-CAR, RK-NET, RK-PWR, RK-CAM4 and RK-NAV, plus the cables between them. RK-CAB is paused and was not audited.

1. Reading: circuits against the parts data that could be found.
2. Four test scripts on the board files, see [electronics/tests](../electronics/tests/README.md): wiring between boards, order files, fast signals, supply copper.
3. Circuit simulation of the supplies with ngspice. The models follow the design equations, not the silicon.
4. A second check of each finding with a separate calculation. It gave the verdict.
5. Corrections, then all scripts again on the new files.

The result is 50 findings: 47 confirmed, 2 refuted, 1 unclear. Some describe the same fault from two sides. Then they share a line.

Weight: a blocker stops the order. Major can destroy parts or stop a function. Minor costs time or margin.

## The two refuted findings

- **CAR-2, missing paste under J18 of RK-CAR and J1 of RK-NET.** Not true. Both paste files have all 560 openings. They are drawn as circles and not as standard pad shapes, and the first count looked only for those. More openings would have doubled the paste.
- **CAR-5, the carrier input falls to 16.0 V in the worst case.** Out of date. The number belonged to an older version of RK-PWR. The present simulation gives 18.2 to 19.1 V in the worst corners, so the converters of RK-CAR stay on. The margin at 18.2 V is small. The bench test stays, with 19 V as pass limit.

## The unclear finding

- **PWR-2, RK-PWR may push the charge of its output back into its input after a short interruption.** Sources contradict each other. The input could rise to 44 V or more at light load (calculated for the case that it happens). A clamp diode, D113, was added as insurance. The restart test decides.

## RK-CAR

| Finding | Weight | Verdict | What was changed | What is left |
|---|---|---|---|---|
| CAR-1, FAB-1: 3285 holes of 0.10 mm in a 1.7 mm board, open in 968 solder pads | blocker | confirmed | Holes are 0.20 mm in the board and drill file, filled and capped. No copper moved | The maker confirms 0.17 mm from hole to inner copper |
| CAR-2: paste under J18 | none | **refuted** | nothing | X-ray |
| CAR-3: converter U11 gets too hot, 133 to 185 °C calculated without a pad on top | major | confirmed | Gap pads on both sides of U11, module limit 100 W | Measure the loss. More vias need a new layout |
| CAR-4: off level of the main enable line was 0.56 V, too high for U11, Q6, Q7 and Q20 | major | confirmed | R24 from 10 kΩ to 2.2 kΩ, 0.14 V calculated | Below 0.3 V, also at 60 °C |
| CAR-5: 16.0 V at the input | minor | **refuted** | Text only | Load step |
| CAR-6: the module expects an ID memory that the board does not have | minor | confirmed | Two flash settings, [DESIGN.md](../electronics/rk-car/DESIGN.md) section 11 | Try the first flash early |
| CAR-7: parts for 70 and 85 °C near hot converters | minor | confirmed | U3 in H grade, most capacitors in X6S and X7R | 38 small parts for 85 °C stay, see [DESIGN.md](../electronics/rk-car/DESIGN.md) section 12. At 75 °C air the warmest reaches 88 °C (calculated). A known limit of revision A |
| CAR-8: 24 capacitors for 25 V on a 23.5 V bus | minor | confirmed | 10 µF, 35 V, X6S | Compare with the bias curve |
| CAR-9: the SFP+ supply has no filter of its own | minor | confirmed | nothing, the reference board is the same | Watch the error counters |
| CAR-10, FAB-8: wrong value text of C30, 134 test points in the placement file, gaps in the address list | minor | confirmed | All corrected | - |
| SYS-6: wrong table of chip selects | minor | confirmed | Table follows [spec.yaml](../spec/spec.yaml) | - |
| SYS-8, CAR-J18: J18 was a tin-lead part, everything else is lead-free | minor | confirmed | ASP-184330-01, same pads | Mate one pair by hand |

## RK-NET

| Finding | Weight | Verdict | What was changed | What is left |
|---|---|---|---|---|
| FAB-2: one paste opening of 103 mm² under the switch U2 | major | confirmed | 25 windows of 1.6 mm, 62 % | X-ray |
| NET-1: the switch needs corrected register values at start, and a power saving mode off | major | confirmed | Start program `rk1-switch` writes 21 values | It never ran on a chip |
| NET-2: the flash U7 comes empty | minor | confirmed | Ordered programmed, second way in the bring-up | Image and MAC addresses |
| NET-3: J6, J7, RK-NAV J1 and RK-PWR J8 took the same plug, up to 23.5 V on data lines | major | confirmed | J7 and RK-NAV J1 are the natural coloured type 105310-2210 with gold contacts | Compare the maker drawing with the footprint |
| NET-4: the link U1 to U2 without a cable has never been tried | minor | confirmed | nothing on the board | Test on the first board, then order the others |
| NET-5: 37 parts lines without order code | minor | confirmed | All fitted lines have a code | Stock |

A point found in the second check: 118 vias open into solder pads. All 1104 vias are now ordered filled and capped.

## RK-PWR

Revision B holds these changes. Revision A was never ordered.

| Finding | Weight | Verdict | What was changed | What is left |
|---|---|---|---|---|
| SYS-1: the lidar plug fitted the camera output, and the radar plug fitted RK-NET and RK-NAV | major | confirmed | J5 to J7 have 2 x 2 contacts, J8 has 2 x 6. The plug check passes with the colours | Drawing of 105314-1112 |
| SYS-2: no room in front of J8 | major | confirmed | RK-PWR stands 8 mm further to the right in the pod, so 10.8 mm are free. spec.yaml and the CAD have this place | Try a real plug before the housing is made |
| SYS-3: the bring-up text said "release" CAR_OFF, which keeps the carrier off | minor | confirmed | Text: drive it low | - |
| SYS-10: with JP1 closed the carrier can restart by itself | minor | confirmed | Rule: nothing on J2 while JP1 is used | - |
| PWR-1: a long cable loop makes the converter oscillate at low battery | major | confirmed | Limit 4 µH for the loop. Plus and minus run in one bundle to the battery, 6.0 m at most | Cable test. A car with the battery in the engine bay may need a longer way. That is open |
| PWR-2: restart into a charged bus | major | **unclear** | D113 added | Restart test |
| PWR-3: weak pull-up at the start input | minor | confirmed | R162 47 kΩ, R160 15 kΩ | Level at 70 °C |
| PWR-4: a broken program needs an open pod | minor | confirmed | Boot loader with two images in [firmware/rk-pwr](../firmware/rk-pwr/README.md) | Broken image and power cut on a real chip |
| PWR-5: if both minus contacts open, the current runs through signal wires | minor | confirmed | Rule: keep two minus contacts | Resistance at each service |
| PWR-6, FAB-4: 107 parts lines without order code here, 76 to 347 parts on three boards | minor | confirmed | All five parts lists are complete | Many codes follow a rule and were not seen in a shop |
| PWR-7: three different wire and fuse sizes in the documents | minor | confirmed | Two 8 AWG wires per pole. Fuse 40 A (T4000) or 50 A (T5000) within 0.2 m of the battery | Same numbers in all documents |
| FAB-5: 0.16 mm tracks in 70 µm copper | minor | confirmed | Order note | The maker confirms |
| PI-1: the current reading at R201 was 4 % high | minor | confirmed | Taps moved. It now acts as 0.752 mΩ | Calibrate at 20 A |
| PI-2: 2.1 W of copper loss are missing in the heat report of the pod | minor | confirmed | Named in [power_integrity.md](../electronics/tests/power_integrity.md) | Named in [board-temperatures.md](../mechanical/pod/board-temperatures.md). Calculate the temperatures again with it |
| PI-3: sensor outputs on single vias, the same at U5 of RK-NET | minor | confirmed | A second via beside each on both boards | - |
| PI-4: the text named the wrong spot as the tightest copper | minor | confirmed | Text and [check_copper.py](../electronics/rk-pwr/check_copper.py) | - |

Two points from the second check:

- The enable line could reach 5.6 V at parts rated 5.5 V. D114 holds it down.
- **T5000 only:** with three tolerances at their bad end, the 1 ms peak needs a battery of 12 V or more. Below that the bus collapses and the computer restarts (simulated). Step 14 of both boards must show the real peak before a T5000 gets more than 100 W.

## RK-CAM4

| Finding | Weight | Verdict | What was changed | What is left |
|---|---|---|---|---|
| SYS-4: the board can drive the camera lines into a module without power | major | confirmed | Rule in the firmware of RK-PWR: camera boards off first, on last | Scope on both supplies at shutdown |
| SYS-9: gold contacts met tin at J1 | minor | confirmed | J1 is 105430-1102, tin | - |
| SYS-11: the control bus feeds chips whose supply is off | minor | confirmed | Rule for the driver: the 3.3 V of the camera cable is on before the first access and stays on | Bus levels |
| CAM-1: three coils with incomplete codes | minor | confirmed | Full codes | - |
| FAB-7: no fiducials here, none at the bottom of RK-NET and RK-PWR | minor | confirmed | Panel frame with fiducials | Agree the frame |

## RK-NAV

| Finding | Weight | Verdict | What was changed | What is left |
|---|---|---|---|---|
| FAB-3: 93 open vias in solder pads, three under the motion sensor | major | confirmed | All 366 vias filled and capped | The maker confirms |
| SI-1: the antenna tracks have 46 ohm, not 50.7. The camera pairs of RK-CAR have 83 ohm, not 90 | minor | confirmed | Text corrected. Both go into the impedance order | Impedance report |

## All boards, cables and documents

| Finding | Weight | Verdict | What was changed | What is left |
|---|---|---|---|---|
| FAB-6: finish, impedance and copper weight wrong in the job files | minor | confirmed | Corrected on all five boards. In6 of RK-CAR has 18 µm | - |
| SYS-5: older guides describe another kit | minor | confirmed | All guides in this folder are written for the pod | - |
| SYS-7: the housing is connected to battery minus. Reversed wires could short through the car body | major | confirmed | Decision: insulate the housing from the car. The CAD has plastic at eleven places, [strength.md](../mechanical/pod/strength.md) lists them | Two checks with a meter, see below |
| SYS-12: seven small contradictions between documents | minor | confirmed | Corrected in the board documents, in spec.yaml and in the system design | - |
| SYS-13: which board to start first | none | confirmed | The order is in [ordering.md](../electronics/ordering.md) | - |

## Points from the last check before the order

A second reader went through the corrected files once more.

| Point | Board | What was changed | What is left |
|---|---|---|---|
| CHECK-1: 32 open holes of 0.35 mm in the solder pads of U7, J6, U9, J1 and U4, and no order notes | RK-CAM4 | All 376 vias are marked and ordered as filled and capped. Order notes are in the zip | The maker confirms |
| CHECK-2: bottom parts stand 0.4 mm from through-hole pins | RK-PWR | Order note: solder these pins by hand or with a selective machine, no wave | - |
| CHECK-3: three capacitor codes with doubtful stock | RK-PWR, RK-CAR, RK-CAM4 | Second sources and the rule for the reel letter are in [ordering.md](../electronics/ordering.md) | Look up the stock on the day of the order |
| CHECK-4: the build tools had a fixed path for temporary files | tools | The path comes from a variable or from the system | - |
| J8, J4 and J20 were in the parts list although they stay empty | RK-CAR | J8 is marked as not fitted. J4 and J20 are bare pads and are out of both lists | - |

No track, via, pad, hole, net or part position changed in this step. A script compared the old and the new board files and gerber files. The filled areas of RK-PWR were calculated again and differ by 0.12 mm² in total. All other copper is the same.

One new point came up in the last run of the wiring test: the free connectors J16 and J17 of RK-CAR take the plugs of the cables W12 and W13. The worst case is 3.3 V against ground behind a current limit. Close both with a cap or tape.

## What the scripts say about the corrected files

| Test | Result |
|---|---|
| Wiring between boards | 1915 checks right, 0 faults, 8 warnings, explained in [electronics/tests](../electronics/tests/README.md). Fourteen faults put in on purpose were all found |
| Order files | All five zip files match their boards and a fresh plot. No feature is outside what makers list. No fitted part lacks an order code |
| Fast signals | All interfaces in use are inside the assumed limits. Three service or free nets of RK-CAR are just outside |
| Supply copper | Highest loss 2.1 W on RK-PWR, at most 10 K above the air. No neck or via is overloaded |
| KiCad rule checks | No new errors on the five boards. On RK-CAR five known errors at the mounting holes and the SFP+ cage are excluded in the project |

"Special" values that a maker must accept: 0.17 mm hole to copper and depth 8.5 to 1 on RK-CAR, 0.16 mm tracks and 0.10 mm rings on RK-PWR.

## What stays open, and the test that closes it

| Open point | Board | Test | Passed when |
|---|---|---|---|
| Loss of U11 | RK-CAR | [Bring-up](../electronics/rk-car/DESIGN.md) step 7: load 5.7 A, then 8.2 A, pads and metal plate fitted, 20 minutes | Below 3 W at 5.7 A and below 110 °C. Else the limit of 100 W stays or goes down |
| Off level | RK-CAR | Step 9, at room temperature and 60 °C | Below 0.3 V |
| First flash without ID memory | RK-CAR | Step 11 | The module boots |
| Noise on the uplink | RK-CAR | Step 12: full traffic while the drive writes | No new errors in 10 minutes |
| Link between U1 and U2 | RK-NET | [Bring-up](../electronics/rk-net/DESIGN.md) step 8 | 1000 Mbit/s, 24 h without errors, 100 cold starts |
| Start input | RK-PWR | [Bring-up](../electronics/rk-pwr/DESIGN.md) step 5 at 70 °C | Above 2.6 V with J11 open |
| Restart into a charged bus (PWR-2) | RK-PWR | Step 9: 13 V, 5 W load, pull EN_UVLO low for 2 ms. No module connected | Input below 45 V |
| Cable loop (PWR-1) | RK-PWR | Step 13: 5 µH and 20 mΩ in series, 9.5 V, 263 W | Input does not swing. The test has no reserve |
| Peak of the module | RK-PWR, RK-CAR | Step 14 of RK-PWR with an electronic load, then step 14 of RK-CAR at 9.5, 10.5, 12 and 13.5 V battery | RK-PWR alone: bus above 18 V. With RK-CAR: 19 V or more at its J2 |
| Current reading | RK-PWR | One point at 20 A for each board | Factor stored |
| Load dump and short pulses | RK-PWR | Step 19 on a pulse generator | No damage. U36 cuts: TP7 goes low when the battery passes 36.5 to 39.6 V |
| Camera supply order | RK-CAM4 | [Bring-up](../electronics/rk-cam4/DESIGN.md) step 11 | Camera boards go off before the carrier |
| Housing against the car | kit | Meter: polarity at the plug, at the first plug on each car and after work on the cable. Resistance from housing to car at each fitting, with the cable unplugged | Right polarity, no connection |

Until these tests are done, the module stays at 100 W or less, and no kit goes into a car.

**They do not lift the 100 W limit of the T5000 alone.** U11 must also pass at 130 W on a [plate at 75 °C](manufacturing-and-test.md#heat-test). Then it takes new firmware for RK-PWR (`POWER_T5000`) and a new value in `host.conf`.

## Limits of the audit

- Most data sheets were not opened. Every board document has a list of values to compare before the order.
- Nobody outside the project has reviewed the circuits.
- EMC, water, vibration and life were not part of it.
- The files that take over the results are [spec.yaml](../spec/spec.yaml), the [cable list](../mechanical/cable/README.md), the pod model and the [installation guide](installation-guide.md). The wiring test compares the plugs of the cable list. Nothing compares the guide.
