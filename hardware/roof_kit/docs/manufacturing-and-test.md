# Manufacturing and test plan

How parts become a tested roof pod. **Status: plan on paper. No board, pod or fixture has been built, and no limit below was reached in a measurement.**

Marks: (C) calculated. (E) from a search excerpt. (P) proposal, no source yet. (T) design target. The limits of the boards are calculated in their design documents. Replace them with measured ones after the first five units.

## 1. Stages and gates

The lists in [bom](../bom/README.md) follow these stages.

| Stage | What is built | Gate to the next stage |
|---|---|---|
| A | Bench with bought carrier, module and one sensor of each kind | Sensors give data. The connector pair between RK-CAR and RK-NET mates at 10 mm |
| B | Own boards, one kind after the other | Board tests of section 4 passed. All tests under "What stays open" in the [hardware audit](hardware-audit.md) closed |
| C1 | Printed model, all plugs and cables | Everything fits |
| C2 | Working pod with metal base, lid and rails | Heat, water and vibration checks passed |
| D | Pod for the road with milled housing and formed dome | Sections 6 to 9 passed, calibration stored, records complete |

**Until the audit tests are closed the module runs at 100 W or less, and no kit goes into a car.**

## 2. Flow for one pod

1. Incoming checks
2. Board tests, programming, serial numbers
3. Bench test of the board set with all sensors and the real inside cables
4. Assembly up to the lid and the well caps, with the gel gap measured, leak test 1
5. Fans, radars, antennas, lidar, dome
6. Insulation test, first start in the pod
7. Heat test at full load, burn-in
8. Short vibration check, leak test 2, water check
9. Calibration with the pod warm
10. End of line test, records, foam cradle

Calibration comes late, so that all parts have settled before.

## 3. Incoming checks

### Bare and assembled boards

Fabrication after IPC-6012 class 2, plating in the holes of RK-PWR class 3. Assembly after IPC-A-610 class 2. All other data are in the [order guide](../electronics/ordering.md).

| Check | Pass | If not |
|---|---|---|
| Revision on the print | RK-PWR must be revision B | Do not power the board |
| Papers of the maker | Impedance within 10 % and a cut through a filled via, both not for RK-PWR. Copper thickness of RK-PWR. Electrical test of each board | Ask before assembly |
| X-ray, first lot | Parts listed in the order guide, above all J1 and J18 of RK-CAR | Back to the assembler |
| Look | Pin 1, polarity, empty places | Correct before power |
| RK-CAR values | R24 2.2 kΩ, R41 499 kΩ, R251 4.99 kΩ, R288 100 kΩ, R308 10 kΩ, R165 and R174 10 kΩ and fitted. SW2, R307, U65, U33 and BT1 empty | Correct before power |
| RK-CAM4, J1 | Label 105430-1102, tin | Replace. Gold on tin corrodes |
| RK-NAV, receiver U4 | Moisture bag was closed until soldering. No washing, no coating | Open too long: bake 6 h at 125 °C before soldering |

### Milled and formed parts

The [drawings](../mechanical/drawings/README.md) have 33 sheets with all sizes. **They are not released.** Fits and threads are also in the [mechanical document](../mechanical/README.md). Measure on each part:

| Part | Measure | Pass |
|---|---|---|
| Housing | Land for the lid | Flat within 0.1 mm, Ra 1.6, no step of the coating |
| Housing | Raised floors for the gap pads. Window seats | ±0.1 mm to the board bosses. Flat within 0.05 mm |
| Housing | Threads in the floor and from the wet side, four M8 in the side walls | Depth as drawn, flat hole bottom in the floor. 2 mm of metal or more left to the other side |
| Housing | Ten drains of 6 mm in the floor, six slots 16 x 4.5 mm in the side walls | Open, no burr |
| Lid | Groove. Pedestal to seal face | 3.6 ±0.05 x 2.3 ±0.05 mm. ±0.1 mm |
| Dome | Wall, ultrasonic gauge. Trim edge | 3 mm, at the corners 2.5 mm or more. ±0.5 mm |
| Dome, first sample | Wall in the eight dimples of the screws | No limit yet. A hand formula gives about 1.2 mm |
| Hooks | Channel with plastic liners. Lugs of the pod | 26.4 mm, no crack. Left 26 mm, right 24 mm |
| Setting gauge RK1-224 | Width of the plate. Outside of its two ends, inside between them | 191.1 to 191.2 mm. 190.1 to 190.2 mm, 137.8 to 137.9 mm |
| All | Threads by gauge, earth and seal faces bare | No chips, no coating |

### Cables

A cable shop makes the crimps and pull tests of samples. Test every wire, also for shorts to its neighbours and the screen. The contact lists are in the [cable design](../mechanical/cable/README.md).

- **W7, W8 and W11, lid harness:** they come without their lower plugs. The plugs do not pass the glands of the lid, see section 6.
- **W7, lidar supply:** contact 1 is ground, contact 2 is +23.5 V. Measure the polarity at the lidar end before the lidar is plugged in.
- **W5, computer supply:** four wires, contacts 2 and 5 stay empty.
- **W11, RK-NAV:** gold contacts on both ends.
- **Radar branches:** 120 Ω at each radar end. The end of the sheath behind the gland is closed tight, or water runs through the cable into the box.
- **Antenna cables:** angled SMA plugs at RK-NAV, 13 mm high at most. Straight ones have no room (C).
- **Car cable:** first piece of each kind on an LCR meter at 10 kHz, lugs shorted, fuse in place, measured at the plug. Pass at 3.4 µH or less (C).

### Sensors and module

Note serial number and firmware. Run each sensor on the bench: lidar full circle, camera sharp to the corners, radar target list on CAN FD, receiver with heading. Two sources disagree on the order code of this receiver, see G10 in the [source register](source-register.csv).

First camera of each lens: barrel 15.2 mm or less at the front, entrance pupil at most 5 mm behind the front of the lens and 0.5 mm off its axis. The front face and the underside of the module must bear 15 N from the clamp spring.

## 4. Board tests

### Order

1. RK-CAR without a module, steps 1 to 9
2. RK-NET alone, steps 1 to 5
3. RK-CAR with a module, first flash, steps 10 to 12
4. RK-NET on RK-CAR. **Its step 8 is the gate: before it has passed, order no more RK-NET and no other board.** If the wait costs too much time, only RK-PWR may come earlier, see the [order guide](../electronics/ordering.md). Do step 10 and the set-up of the switch before step 8
5. RK-PWR, revision B
6. RK-CAM4, then RK-NAV
7. All boards together on RK-PWR

Only one new board enters the chain at a time. Use a laboratory supply with a current limit. **Stop at the first value that does not fit** and look for the cause. Never raise the current limit to get further.

The tables give the main limits. "All" means every board, "first" the first boards of a revision (P). The full steps are in the section "Bring-up" of each board document.

### RK-CAR

Full list: [RK-CAR](../electronics/rk-car/DESIGN.md), section 14. Steps 1 to 9 run without a module.

| Test | Pass | If not | Boards |
|---|---|---|---|
| 23.5 V, limit 0.5 A | +5V_AON 4.99 V, +3V3_AON 3.33 V, input below 50 mA (assumed), all other rails 0 V | Short or wrong part at the converter of this rail | all |
| Start chain | PWR_BTN low about 3 s after power-on, for 0.07 to 0.19 s, again after each interruption | Timer parts of the start circuit | all |
| Supplies with help wires, limit 8 A, the start takes about 6 A for a moment (C) | SYS_VIN_HV 15.9 V, then all other rails | R41, R251, then the converter | all |
| Load step on SYS_VIN_HV, limit 10 A for T4000, 16 A for T5000 | T4000: 5.7 A, then 12.6 A for 1 ms, above 15.5 V. T5000: 8.2 A, then 20.8 A, above 14.5 V | Loop parts of U11, no module on this board | all |
| **Loss of U11** with pads P1 and P14 on metal, 20 minutes | Below 3 W at 5.7 A, case below 110 °C | The limit of 100 W stays or goes down. A pass alone does not lift it, see the [heat test](#heat-test) | first |
| Over-voltage switch | Off at 24.5 to 26.5 V, back at 23.3 to 25.5 V. Never above 26.5 V | Divider of the switch | all |
| Off state | VIN_PWR_ON below 0.3 V, also at 60 °C. SYS_VIN_HV below 100 mV after 5 s | R24, discharge transistor | all, 60 °C first |
| Module start, limit 8 A | TP85 above 2.0 V, console text at 115200 baud | Compare the timing with the design guide of the module | all |
| Interfaces | Drive x4, I210 x1, uplink 10 Gbit/s, all I2C addresses | Solder joints at J1, J13, J18 | all |
| **Peak of the T5000 with RK-PWR in front,** step 14 | At 9.5, 10.5, 12 and 13.5 V: 19 V or more at J2, no restart | More bus capacitance on RK-PWR, or a limit for the module | first |
| Uplink noise | 10 minutes of traffic while the drive writes, no new errors | Compare without drive traffic | first |
| Restart | 50 times at -20, 25 and 60 °C, and gaps of 5 ms to 5 s | Rule of RK-PWR: 10 s off | first |

### RK-NET

Full list: [RK-NET](../electronics/rk-net/DESIGN.md), section 11.

| Test | Pass | If not | Boards |
|---|---|---|---|
| 12.0 V, limit 0.3 A, after a check for shorts | 0.05 to 0.25 A | Stop | all |
| Rails | +3V3 3.22 to 3.44, +5V 4.81 to 5.16, +1V2 1.17 to 1.23, +2V5 2.45 to 2.55 V. +1V2 after +2V5 | Wrong order: stop | all |
| I210 | `lspci -nn` shows 8086:1533, address as on the label | 8086:1531 means an empty flash. Write it in place, else replace U7 | all |
| **Link U1 to U2** | 1000 Mbit/s, 24 h without an error, 100 cold starts | Joints of T5 and its capacitors. If the fault stays: new layout | first |
| The same, short | 1 h without an error, 5 starts (P) | The same | all |
| CAN, five channels | 121 Ω without and 60 Ω with adapter. No error at 500 kbit/s and 2 Mbit/s | Transceiver of this channel | all |
| PPS and FSYNC | Edges within 100 ns, 30 Hz | Cable to RK-NAV, buffers | all |
| 2 h at 65 °C air with traffic | Case of U2 below 105 °C, no lost link | Pad P6 | first |

### RK-PWR, revision B

Full list: [RK-PWR](../electronics/rk-pwr/DESIGN.md), section 11. **No computer module is connected before the restart test has passed. No carrier at J2 while JP1 is closed.** Only the electronic load of step 14 may be there.

| Test | Pass | If not | Boards |
|---|---|---|---|
| J1 to J101 | Above 50 kΩ | Short in the front end | all |
| 12 V, limit 0.1 A | VPROT 11.9 V, +5VSB 4.9 to 5.1, +3V3 3.25 to 3.35, below 10 mA | Front end or standby converter | all |
| -12 V, limit 0.1 A | Below 10 mA, VPROT 0 V | Transistors of the front end | all |
| Start input PB9 | 3.1 to 3.2 V. At 70 °C above 2.6 V | Leaking diode at J11 pin 7 | all, 70 °C first |
| Main bus, 12 V from a supply that can give 8 A, limit 8 A, scope on VIN_PWR and bus | The bus starts **once**, VIN_PWR stays below 45 V. 23.0 to 23.9 V, +12V 11.8 to 12.2 V | Stop, see the restart test below | all |
| Load 2, 5, 10, 12.8 A at 12 and 9.5 V | Phases within 0.3 A of each other | Current sensing of one phase | all |
| **Restart into a charged bus** | 13 V, 5 W, EN_UVLO low for 2 ms, then with 60 W: VIN_PWR below 45 V | Stop. A change of the circuit is needed | first |
| Over-voltage | OVP between 24.1 and 25.3 V. Battery raised slowly: runs at 34 V, stops at 34.9 to 37.7 V (C), VPROT 38 V at most. This tests U1, not U36 | Divider of the comparator, or U1 | all |
| **Battery cable** | 5 µH and 20 mΩ in series, 9.5 V, 263 W: input does not swing. There is no reserve | Lower the 4 µH rule for the car cable | first |
| Computer output J2, RK-PWR alone with an electronic load, step 14 | 11 A. T5000: 7 A, then 16.3 A for 1 ms at 9.5 and 10.5 V, **bus above 18 V**, no restart. The test with RK-CAR behind it is stricter, see RK-CAR | T5000 stays at 100 W | all at 11 A, peak first |
| Other outputs | Limits: lidar 2.14 A, radar 1.09 A, cameras 2.64 A, fan 1.09 A. Each fault flag works | Switch of this output | all |
| Stop loop | J14 opens within 10 ms | Relay circuit. It is no safety function | all |
| Off current | About 1.1 mA, 5 mA at most | Firmware not in stop mode, then parts one by one | all |
| Calibration | One point at 20 A for the battery reading, one point for each output. Factors stored | Factor outside 0.8 to 1.25: board is faulty | all |
| **Load dump, ISO 7637-2** | No damage. TP7 goes low when the battery passes 36.5 to 39.6 V. Only this test shows U36. Laboratory with a pulse generator | New front end | first |

Coat the battery side of the board after the test. It has gaps of 0.5 mm at up to 101 V.

### RK-CAM4

Full list: [RK-CAM4](../electronics/rk-cam4/DESIGN.md), section 13. **The computer board is on first and off last.** The 12 V of the cameras follows.

| Test | Pass | If not | Boards |
|---|---|---|---|
| 12 V, limit 0.2 A | 1.79 V at TP13, 1.20 V at TP14, both within 3 % | Converter | all |
| I2C | 0x27 and 0x28 answer. Low level below 0.36 V | Flat cable, 1.8 V, pull-up values | all |
| Camera outputs, limit 0.6 A on J1 | Below 200 mA with a camera. Shorted: 333 to 391 mA, only this channel | Camera, coax, U9 | all |
| Link and picture, limit 1.2 A | 3 Gbit/s, 10 minutes, no error on all fitted ports | Rate, second coax, 12 V at the camera | all |
| Shut-down | 12 V of the cameras goes off before the supply of the computer board | Firmware of RK-PWR | first |

### RK-NAV

Full list: [RK-NAV](../electronics/rk-nav/DESIGN.md), section 11. Finish the test and the programming before the metal cover goes on.

| Test | Pass | If not | Boards |
|---|---|---|---|
| 12.0 V, limit 0.15 A, after a check for shorts | TP1 11.4 to 11.8, TP2 3.91 to 4.12, TP3 3.23 to 3.37, TP4 3.24 to 3.41 V | **TP4 outside 3.135 to 3.465 V: stop.** The receiver can be damaged | all |
| Crystal | 170.000 kHz ±10 ppm at FSYNC with the test program | Load capacitors | all |
| Receiver | Answers, fix in about one minute under open sky | Antenna supply | all |
| Heading | Antennas 236 mm apart. About 0.64° rms (scaled from another distance) | 180° off: J2 and J3 swapped. J2 is the rear antenna | first |
| IMU | 9.81 m/s² within 1 %, signs of all axes | Replace, or look for bending at the screws | all |
| PPS, FSYNC, link | First edge within 100 ns. No missing pulse without antennas. 1 h without a CRC error | Firmware, crystal, cable | all |
| Heat | 2 h at 75 °C air with cover | Pad P13 | first |
| Signal in the closed pod | Compare with the antennas 1 m away. No limit set yet | Spectrum of the receiver | first |

## 5. Programming and numbers

| Step | When | What |
|---|---|---|
| Keys | Before the first unit | Make your own signing keys for RK-PWR and RK-NAV with the [firmware tools](../firmware/README.md). Keep the key files away from the source. **The development keys are public.** `RELEASE=1` refuses them. With your own key `make images` does not write `rk-pwr-factory.bin`: make it with `tools/image.py factory`. For RK-NAV use `make factory PUBKEY=... RELEASE=1`. All commands are in [software-integration.md](software-integration.md), section 12 |
| RK-NET, flash U7 | **Before soldering**, by the programming house | Image of the chip maker and one MAC address for each board, also on its label. Writing in place is only for repair |
| RK-PWR | Board test, step 4 | First the bring-up program. After the test check option bit DBANK, then write `rk-pwr-factory.bin` (boot loader and program) to 0x08000000 through **J13**. Protect pages 0 to 15 of bank 1. The console is on J12 |
| RK-NAV | Board test, before the cover | `rk-nav-factory.bin` to 0x08000000 through J4 |
| Both | First boards | Send a damaged file, one with a wrong signature and an older one with a valid signature: all three are refused. The older one goes in only with service mode open on the same link. So far this was tested on a computer only. No program in this repository sends updates yet, only the tests do, so this step is open until then. Cut the supply during an update: the board starts again |
| RK-CAR, U29 | Board test | Firmware of the USB power chip through J4. The file is an open item |
| Module | On RK-CAR with a laboratory supply | First flash over J3, with a laboratory supply at J2 of RK-CAR and **without RK-PWR**, with the two settings for the missing ID memory. Then the [start software](../software/linux/README.md). RK-PWR switches a computer off and on that is silent for 180 s. In the pod flash only with the message SERVICE_HOLD of the [protocol](../firmware/protocol/PROTOCOL.md), which keeps the computer on for two hours at most. That was tested in simulation only. J3 is not led out of the pod, so the lid must be off |
| Parameters | End of line | Current factors, delays, fan limits |

**Numbers.** One serial number for each pod, on the housing and in the memory U54 of RK-CAR. The record links it to the numbers of all boards, the two microcontrollers (message INFO), the MAC addresses, module, drive, lidar, receiver, and each radar and camera with its place.

## 6. Assembly

Work at an ESD-safe place, with the pod in a cradle that carries the body and not the lugs. The numbers in brackets are screws, RK1-501 to RK1-534, with size, torque and thread lock in [parts.csv](../mechanical/pod/parts.csv). Step numbers are those of the [mechanical document](../mechanical/README.md).

| Step | Work | Check |
|---:|---|---|
| Bench | Lead the lidar cable (W7, W8) and the RK-NAV cable (W11) through the loose glands of the lid. Then fit their lower plugs | Contact 1 of W7 is ground |
| 1 | Windows, connector (525, 0.8 Nm), glands, membrane, inserts, shoes, stud RK1-336 for RK-NET, bases for cable ties (508, 0.6 Nm), plug screws RK1-337 (5 Nm, our choice) in the threads of the grips | Glue gap 0.3 ±0.1 mm, full hardening time |
| 2 | Lid beside the housing, on the left. RK-PWR with P10 to P12, slid 27 mm to the rear below the land. Seven screws (501, 0.8 Nm) and the hexagon spacer RK1-334 at the covered corner. Battery lugs 2.2 Nm | **All its plugs go in now, also J5 for the lidar.** Ohms from housing to J101: connected |
| 3 | RK-NET with P6 to P8 on its spacer and its stud, **three screws loose**. Plugs J2 (lidar) and J7 (RK-NAV) from the lid | |
| 4 | Pads P1 to P3, drive with the pad below and the foam on its back. **Both flat cables into the underside of RK-CAR.** RK-CAR without the module straight down on RK-NET, tighten it (503 at 0.25 Nm, 504 at 0.45 Nm). Then the three screws of RK-NET (502, 0.45 Nm) | No bending while pressing. Nothing below C405 to C407. **No screw in H1 and H13.** Measure the room between the post of RK-CAR and plug J2 of RK-PWR, 0.4 mm in the CAD |
| 5 | Module | Even force, screws crosswise |
| 6, 7 | Camera shelves (505, 0.8 Nm), inside fan (506, 1 Nm), RK-CAM4 with P9 (507, 0.8 Nm) | |
| 8 | Flat cables on the camera boards, wires, coax | Bend radius of a coax 30 mm or more. Cap or tape on the free plugs J16 and J17 of RK-CAR |
| 9 | Each camera into its holder with the clamp spring RK1-148 (510, 0.2 Nm). Holders into their wells from above (509, 0.45 Nm) | No force on the lens. The spring screws must not stand out towards the camera, 0.2 mm remain. Holder forward against the pin, then tighten |
| | **Power test with open lid**, laboratory supply, temporary cooler on the module, rear fans plugged in (P) | On RK-PWR D21 to D26 light, red D27 stays dark. Six pictures |
| 10 | **Measure the gel gap first, see below.** New cord seal. Gel in 8 to 10 thin beads. P4, P5, P14. Lid down, pull its three cables up through the loose glands. 22 screws (511, 2 Nm, no thread lock) crosswise over 5 minutes. Then the gland nuts from above | The module takes 10 N at most (C). 150 mm of extra cable lie as a flat loop above the lid |
| | Put the six caps with their seals RK1-141 on the camera wells (24 screws 517, 0.9 Nm). They stay on. Without them the dry space is open at the wells | No cable below a cap |
| | After 24 h tighten the lid screws again to 2 Nm. Then **leak test 1** | Section 7 |
| 11 | Shroud (512, 1 Nm), fans and grille (513 and 514, 0.8 Nm), from behind | Fans turn, air goes to the rear |
| 12 | Spacers (518, 1 Nm, strong thread lock), cover sheet, lidar posts | Seats of the posts clean and dry, no paste |
| 13, 14 | Radars on carriers, from outside (515 and 516, 1.5 Nm). The caps of the camera wells are already on | Rubber pad below each radar, 1 mm gap around it, at R0 3 mm at the ends |
| 15 | Dome posts, mesh (520, 0.6 Nm), antennas (519, 0.8 Nm), RK-NAV with cup on the lidar plate (521 and 522, 0.8 Nm) | J1, J2, J3 plugged before the board is screwed on. J2 is the rear antenna. Angled SMA plugs |
| 16 | Lidar on its plate, plate on the posts (523, 3.5 Nm) | Polarity of W7 measured at its open end before |
| 17 | Dome, 8 screws with 12 mm washer (524, 0.5 Nm), caps | Ten drains and six slots open. 1.5 mm or more to every part inside (C) |
| 0, 18 | Rails (526 to 532) set up on test bars as in the [installation guide](installation-guide.md#4-prepare-the-car-once). Pod on, levers, catch, sling | Gap behind both rear lugs 0.5 ±0.1 mm. Force of both levers, see below |

**Gel gap, in every unit.** Nominal 1.0 mm between module plate and pedestal, up to 0.8 mm more or less (assumed tolerances).

1. Put three small balls of soft putty on the module plate. Lay on the lid without the cord, tighten four screws, take it off and measure the putty.
2. Above 1.5 mm: glue the shim plate RK1-150 (0.5 mm) to the pedestal with the same gel.
3. 0.4 to 1.5 mm: go on.
4. Below 0.4 mm: **do not close the lid.** Mill the pedestal or find the wrong part.

**Force of the levers.** 1,200 N down for each lever, measured once with a load cell of 5 kN on a block that stands in for the toe. At the same time read with a spring scale the pull at the end of the arm when it passes its highest point. Set the same pull on the pod with the shims RK1-149 of 0.05, 0.1 and 0.2 mm below the shoe. 0.05 mm changes the force by about 250 N (C, from an assumed stiffness).

The gap pads must be very soft (0.06 MPa or less). Harder ones bend the boards too far (C). Put a strain gauge on the first RK-CAR, beside module connector and drive: limit 500 µm/m, calculated 480.

## 7. Pod tests

### Leak test

1. Take the membrane out and screw a test adapter M12 x 1.5 into its hole. It sits in the wall behind radar R3. For leak test 2 the dome and radar R3 must come off. Close the pod connector with its sealed cap.
2. Raise the inside to 20 kPa above the room (T). The lid was calculated for 44 kPa.
3. Wait until pressure and temperature are stable. 1 K of change gives 0.4 kPa (C), so keep hands, sun and draught away.
4. Close the valve and record the loss for 5 minutes (P).

**There is no limit yet.** Find it with the first pods: leak test, immersion in a laboratory, leak test again. For orientation: 1 Pa/s is about 3.6 cm³ of air per minute at 6.0 l of free space (C). If a pod leaks, search with leak spray at lid, windows, glands, caps and connector. On the first housings look also at the steps of the floor, which has four heights (z 46, 60, 74 and 85), and at the blind threads from the wet side. Then put the membrane back.

The cup around RK-NAV is a second closed space. It has no test hole yet (open).

### Water check

First pods (P). Rain gets below the dome and into the radar pockets by design. It leaves through ten drains of 6 mm in the floor and six slots at lid level in the side walls.

1. Finished pod level on the test rails. Spray it from above and from all sides.
2. Let it run dry. Take the dome off, soak up the water that stays and weigh it.
3. Repeat with the pod tilted by 5 degrees to the front, to the rear and to each side.

| Position | Calculated | Pass |
|---|---:|---:|
| Level | 9.7 ml | 25 ml |
| Tilted by 5 degrees | 11.3 to 14.7 ml | 40 ml |

The limits are those of [check.py](../mechanical/pod/check.py). With more water look for a closed drain. No fog may show behind the windows, and the leak rate must be the same as before.

### Insulation test

The housing is battery minus and must stay insulated from the car. The barrier lies at eleven places, the [strength document](../mechanical/pod/strength.md) lists them. Put the pod on the test rails, let the rear catch snap, then close both levers. Leave the cable off.

| Measure | Pass |
|---|---|
| Housing to rails, dry | No connection. 1 MΩ or more on a multimeter (P) |
| The same after water spray on hooks and levers | Record it. No limit yet |
| Housing to L3 and L4 | Connected |
| L1 and L2 to housing | No short |

If the first value is low, look at the liners of hooks and stops, the laminate below the steel caps, the catch and the pads. Rubber with carbon black can conduct. Use no high voltage between battery plus and housing. On the car the first measurement is repeated at each lift, see the [installation guide](installation-guide.md#5-put-the-pod-on).

### Heat test

First pods only, before a road test. The first two rows need no complete pod.

| Test | Pass |
|---|---|
| Lid with cover sheet and fans on a heater of 98 x 84 mm, 90 and 130 W, with two fans and with one | Pedestal as in [cooling.md](../mechanical/pod/cooling.md) within its error of 4 K |
| RK-CAR with drive and pads P1 to P5 and P14 on a plate at 75 °C, U11 loaded with 100 W, then 130 W | U11 below 125 °C with reserve |
| Pod in a chamber at 45 °C, full load, until stable, with 1,000 W/m² of light if possible | Plate below 75 °C (T4000) or 80 °C (T5000), calculated 65 and 71 °C. Inside air 70 °C or less, drive 79 °C or less |
| The same with one main fan off | Power goes down by itself to 86 W or 100 W |
| Both main fans off | The pod starts an orderly shut-down within 2 minutes |
| Start at -20 °C after a night in the cold | Starts without help. The main fans rest until the module has passed 5 °C, and the module gets 90 W at most until then |

**The 100 W limit of the T5000** may be lifted only after four tests have passed: step 7 of RK-CAR, U11 at 130 W on the plate at 75 °C, step 14 of RK-PWR and step 14 of RK-CAR. No test lifts it by itself. It takes new firmware for RK-PWR (`POWER_T5000` in [limits.h](../firmware/rk-pwr/src/limits.h)) and a new `normal_watt_t5000` in `/etc/rk1/host.conf`.

If a value is too high, check gel, pads, fan direction and mesh, and lower the power limit until the cause is found. **Every pod:** 60 minutes of full load at room temperature without a fault or reduced power, temperatures like the first five pods.

### Vibration test

**Laboratory, first pods.** Random vibration after ISO 16750-3 Test IV, 27.1 m/s² rms, 8 h for each axis, then shock with 500 m/s² for 6 ms. The fixture must hold the **body** itself, because levers and rear toes do not carry the shock (C). It is not designed yet.

Lead measuring wires through the hole of the membrane, behind radar R3. The pod runs at 13.5 V during the test. **Watch the supply. A loose contact shows there first:**

| Watch | Pass |
|---|---|
| Battery current, 23.5 V bus, voltage at J2 of RK-CAR, 10,000 samples per second or more (P) | Bus 23.0 to 23.9 V, no gap, no restart |
| Error counters of cameras, Ethernet and CAN, PPS count | No new errors |
| Event log of both boards | No `CHANNEL_TRIP`, `CARRIER_PG` or `PPS_MISSING` |
| First mode of the lidar before and after | 60 Hz or more. Calculated 214 Hz along and 223 Hz across. Change below 5 % (T) |

Afterwards check screws, plugs, lugs and leak rate. If the supply had gaps, look first at W5, J2 of RK-PWR and the battery lugs.

**Cameras, first unit:** calibrate, then shake and heat the pod, then calibrate again. If a camera has moved by more than 5 pixels, the clamp spring is not enough and the camera module needs its own screws.

**Every pod:** a short sweep at low level or a hammer test. First mode within 5 % of the first good pod (T).

## 8. Calibration

Run the pod for one hour before (C, time constant). Lid and floor do not have the same temperature, and this turns the cameras against the lidar: 0.05° at a difference of 20 K. The calculation has 8 K at most with a running fan (C). The accept limits are targets.

| Step | Set-up | Accept |
|---|---|---|
| Each camera alone | Target wall, camera or target moved through the whole image | Mean error below 0.3 pixel |
| Camera to lidar | Room with targets of known place, seen by camera and lidar, near and far | Below 0.1° and 5 mm against a check target that was not used. Goal 0.05° |
| Radar to lidar | Corner reflectors at 5 to 10 m on open ground, seen by both | Yaw and elevation below 0.5° |
| IMU to lidar | Pod turned through known angles | Below 0.1° |
| Heading of the antennas | Known line under open sky, 10 minutes | Offset stored. Scatter about 0.64° rms |
| Time | PPS, camera trigger, lidar, IMU | Lidar 10 µs, camera 50 µs, IMU 100 µs. Radar 5 ms, not met in the calculation (5.9 ms) |

Before calibration the error is about 6 pixels in the wide and 25 pixels in the long range cameras (C). If a camera is far worse, look at its holder, pin and clamp spring. The files go to `/etc/rk1/calibration/` on the pod and into the record. Calibrate again after a camera, its holder, a radar, the lidar or its plate was out.

## 9. Burn-in and end of line test

**Burn-in:** 24 hours at full load with all sensors and recording, with five restarts, some from cold and some from hot (T). Pass: no fault in `/rk1/events`, no new errors, no unplanned restart. After a repair the 24 hours start again.

**End of line test** on the car cable, 13.8 V:

| Test | Pass |
|---|---|
| Polarity at the plug of the car cable, insulation | Battery voltage, positive, L1 to L3 and L2 to L4. Insulation as in section 7 |
| `rk1-selftest`, all 19 functions | No FAIL. Its limits: supplies of RK-CAR within 5 %, IMU 150 messages per second or more, PPS every second, system clock within 100 µs, module below 90 °C |
| Cameras | 30 ±1 frames per second on six cameras, 10 minutes, no error. No dirt or light spot on a dark target |
| Lidar, radars | 10 Hz, full circle. Five buses ERROR-ACTIVE, a reflector on the right side of each |
| GNSS | Fix and heading under open sky, signal values recorded |
| Fans | All three turn. Stop a rear one: `FAN_0` or `FAN_1` appears |
| Power | Compare with 84 / 95 W idle and 177 / 233 W typical (T4000 / T5000 at 130 W, C). Limit from the first five pods |
| Start, ignition, off lead, stop loop | Starts when it is plugged in, with the ignition off. After the ignition was on once: shut-down in order 60 s after ignition off. Off lead closed: shut-down in order, stays off. Off current 5 mA or less. J14 opens with the stop loop |
| Levers, catch, sling | 1,200 N for each lever, pull at the arm noted. Gap behind the rear lugs 0.5 ±0.1 mm. Both levers and the rear catch snap, the release tab opens the catch. Sling pulled tight, 20 mm of slack at most |
| Grips | Both grips go on with four M8 screws at 10 Nm. After that the plug screws RK1-337 close the threads, 5 Nm |
| Mass | Weigh the pod and write **the measured value** on the label. Expected about 17.35 kg (C). That misses the target of 17 kg by about 0.35 kg. The strength was calculated with 18 kg: **do not release a pod above 18 kg** |

## 10. Tests in a laboratory

The full matrix is in [compliance and safety](compliance-and-safety.md).

| Test | On | Note |
|---|---|---|
| Load dump and pulses, ISO 16750-2 and ISO 7637-2 | RK-PWR boards | Before the first car |
| Random vibration and shock, ISO 16750-3 | First pods | With the supply watched |
| Water and dust, target IP67 | Closed pod | After vibration and temperature cycles. The connector is listed with IP66 (E) |
| Heat with sun, storage at -40 and +85 °C, damp heat, salt spray | First pods | |
| EMC, radio with five radars, static discharge | First pods | Make a first scan with stage C2 |
| Load on rails, hooks, levers and crossbars | Rails with a dummy of 18 kg, crossbars 600 and 940 mm apart | Slip of the clamps in the crash: safety only 1.1 at 4 Nm (C) |
| Rear catch | Housing, or a test piece with the same nose | 1,770 N upward, the design load. 590 N in driving with both levers open (C) |
| Sling with its lug | Housing, or a test piece with the same lug | 6.8 kN, the pull at 20 mm of slack with crossbars 600 mm apart. Safety of the lug against yield 1.6 (C) |
| Carrying grips | Housing | 230 N on each side, twice the weight in uneven hands (C) |

## 11. Records

One record for each pod under its serial number:

- Numbers of section 5, revisions of boards and parts, lots of gel, glue and seal
- **Measured values** of all tests, not only "pass"
- Versions of all programs, parameters, calibration files with date and temperature
- Torque list, leak rate, insulation value, first mode, faults and repairs

The signing keys are not in this record.

## 12. Spare parts

| Group | Parts |
|---|---|
| Wear parts, each pod | Rear fans, inside fan, intake mesh, fuse, sling, plastic liners and pads, shims RK1-149 and RK1-228, dome screws and caps, plug screws RK1-337 |
| For each opening of the lid | Cord seal, gel, pads P4, P5 and P14. With RK-CAR out also P1 to P3 and the pads of the drive, with RK-NET P6 to P8, with RK-PWR P10 to P12 |
| Workshop | One camera of each lens with holder and clamp spring, one radar of each type with carrier, windows with glue, one dome, RK-PWR, RK-NAV, inside cables, car cable |
| Exchange only at the maker | RK-CAR with module, RK-NET, lidar |

Quantities are in the lists of [bom](../bom/README.md). After an exchange repeat the programming, the self-test, the leak test and, for sensors, the calibration.

## 13. Open points

- Missing: hole patterns of lidar, radars, antennas and cameras. The drawings are not released before they are in.
- Limits for leak rate, insulation, signal in the closed pod, temperatures and lever force need the first units.
- Not designed: test adapters for boards and leak test, block for the load cell, vibration fixture, test bars for the rails, target room, cradle.
- The pod misses the mass target of 17 kg by about 0.35 kg. The owner decides if the target or the pod changes.
