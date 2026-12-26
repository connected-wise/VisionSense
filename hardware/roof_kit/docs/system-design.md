# System design of the RK1 roof pod

**State: design on paper, December 2026. Nothing has been built, measured or certified.** Numbers come from the CAD model, from scripts in this repository or from maker data.

| Mark | Meaning |
|---|---|
| CAD | measured on the model |
| CALC | calculated or simulated by a script or by hand |
| EX | read in a search excerpt, not checked in the data sheet |
| EST | estimate |

If a number here differs from [spec.yaml](../spec/spec.yaml) or from the document of a board, the other file counts.

## 1. What it is and for whom

RK1 is one sealed aluminium box on the crossbars of a car. It holds the sensors, the computer, the network, the time base and the power supply. One cable goes into the car.

It is for teams that develop and test automated driving with a trained driver at the wheel. It records and computes. It has no connection to steering or brakes. It is not for unattended driving.

There are two variants with the same boards, housing and sensors:

| Variant | Module | Computing power (EX) | Memory (EX) | Module power, default and maximum |
|---|---|---:|---:|---|
| RK1-T4, standard | Jetson T4000 | 1200 TFLOPS, FP4 | 64 GB | 70 W, 90 W |
| RK1-T5 | Jetson T5000 | 2070 TFLOPS, FP4 | 128 GB | 120 W, 130 W by design. **100 W for now**, see section 13 |

## 2. What the customer gets and must provide

| The customer gets | The customer provides |
|---|---|
| Pod with all sensors, computer and drive | Car with two aluminium crossbars: T-slot of 20 to 24 mm, **600 to 940 mm apart** (CAD), rated for 65 kg or more. No drilling |
| Two rails that stay on the crossbars, with hooks, stops and levers | Check of the roof load for this car, about 31 kg with crossbars of 8 kg (CALC) |
| One cable of 4.5 m with fuse holder and branches for network, service, stop and ignition | 12 V battery that the cable reaches within 6.0 m, and a point for the ignition wire or an off switch |
| Sling with 20 kN strength, length set for the car | Trained driver, permission for the test |
| Firmware, Linux setup and ROS 2 packages: sensor data, time, health, recorder | Driving software, and correction data for GNSS if centimetres are needed |
| | An independent stop for a car with drive-by-wire. The kit only offers a contact, see section 11 |

**Setup.** Once for each car: rails on the crossbars, cable to the battery. After that:

1. Screw on the two grips. Two persons and a hoist, or three persons, lift the pod.
2. Put the front lugs into the hooks, with the rear raised by about 6 degrees. Lower the rear until the catch snaps.
3. Close two levers until their catches snap.
4. Clip in the sling and pull its buckle tight.
5. Plug in the cable. The pod starts at once.
6. Take off the grips.

Before step 5 a meter check shows that the housing does not touch the car. Two persons alone lift more than the NIOSH method allows at this height. That stays the rule until a trial shows that two are enough.

The [installation guide](installation-guide.md) has the details. Off the car the pod needs a cradle, because the lugs reach 39 mm below its floor.

## 3. Main numbers

| Item | Value | Basis |
|---|---|---|
| Pod, length x width | 420 x 400 mm | CAD |
| Top of the lidar above the crossbars | 296 mm, limit 300 mm | CAD |
| Pod | 17.10 kg, and about 0.25 kg of wires, glue and coats that are not drawn. **Target 17 kg, missed by about 0.35 kg** | CAD volume, bought parts and the 0.25 kg EST |
| Rails with levers, clamps and screws | 5.11 kg | CAD volume |
| Power at the pod connector, T4000: idle / typical / worst | 84 / 177 / 230 W | CALC |
| Power at the pod connector, T5000 at 130 W: idle / typical / worst | 95 / 233 / 275 W | CALC |
| The same, T5000 at 100 W, worst | 241 W | CALC |
| Battery current at 9.5 V with 4.5 m of cable, worst, T4000 / T5000 at 130 W | 25 / 30 A | CALC |
| Drain with the kit off | 1.1 mA | CALC, needs the sleep mode of the firmware |
| Supply range | 9 to 16 V, full power from 9.5 V at the pod | CALC |
| Lidar, dark target of 10 % | 90 m, 360 x 44 degrees | EX |
| Person found by lidar / long range cameras / wide cameras | 68 / 152 / 40 m | CALC, detection limits assumed |
| Heading from the two antennas, car standing, open sky | 0.64 degrees rms | scaled from a value for 1 m, EST. The lidar hides part of the sky, section 7 |
| Ambient for full module power, in the sun | -20 to 45 °C, T5000 at 100 W | CALC |
| Ambient with lower power / storage | up to 55 °C / -40 to 85 °C | target, not checked |
| Speed | 130 km/h, strength calculated for 160 km/h | CALC |
| Sealing of the space with the boards | IP67 | target, not tested |

The power figures come from [power.py](../analysis/power.py). They contain the inside fan: 0.7 W at its normal 50 % (CALC) and 6.7 W at full speed in the worst case (EX).

## 4. Block diagram

```mermaid
flowchart LR
  subgraph car["In the car"]
    BAT["12 V battery"] --> FUSE["Fuse 40 A or 50 A"]
    PC["Computer or network"]
    SW["Optional: ignition, off switch, stop switch, contact motion permitted"]
  end
  subgraph pod["Roof pod"]
    CON["Car connector"]
    PWR["RK-PWR: protection, 23.5 V bus, switched outputs, supervisor"]
    CAR["RK-CAR: T4000 or T5000, NVMe drive, 10 Gbit/s port"]
    NET["RK-NET: Ethernet switch, clock, five CAN FD channels"]
    NAV["RK-NAV: GNSS receiver, IMU, PPS, trigger"]
    CA["RK-CAM4 A"]
    CB["RK-CAM4 B"]
    L["Lidar"]
    R["Five radars"]
    C1["Cameras C0 to C3"]
    C2["Cameras C4, C5"]
    A["Two GNSS antennas"]
    F["Two main fans"]
    FI["Inside fan"]
  end
  FUSE --> CON
  CON -- "battery" --> PWR
  SW --- CON
  CON -- "control, service CAN" --- PWR
  PC -- "10GBASE-T" --- CON
  CON -- "10GBASE-T" --- CAR
  PWR -- "23.5 V" --> CAR
  PWR -- "23.5 V" --> L
  PWR -- "23.5 V" --> R
  PWR -- "12 V" --> CA
  PWR -- "12 V" --> CB
  PWR --> F
  PWR -- "UART" --- NET
  NET -- "PCIe, SPI, UART" --- CAR
  CAR -- "12 V" --> NET
  CAR -- "12 V" --> FI
  NET -- "12 V" --> NAV
  L -- "1000BASE-T" --- NET
  R -- "CAN FD" --- NET
  NAV -- "UART, PPS, 30 Hz trigger" --- NET
  A --> NAV
  NET -- "trigger" --> CA
  NET -- "trigger" --> CB
  C1 -- "GMSL2" --- CA
  C2 -- "GMSL2" --- CB
  CA -- "CSI-2" --> CAR
  CB -- "CSI-2" --> CAR
```

| Board | Job | Origin |
|---|---|---|
| [RK-CAR](../electronics/rk-car/DESIGN.md) | Carrier of the module | Changed copy of the open Antmicro Jetson AGX Thor baseboard, Apache-2.0 |
| [RK-CAM4](../electronics/rk-cam4/DESIGN.md), 2 per pod | Four camera inputs, supply of the cameras over coax | Changed copy of the open Antmicro GMSL deserializer, Apache-2.0 |
| [RK-NET](../electronics/rk-net/DESIGN.md) | Network, clock, CAN FD | Own design |
| [RK-PWR](../electronics/rk-pwr/DESIGN.md), revision B | Supply from the car, switching, supervisor | Own design |
| [RK-NAV](../electronics/rk-nav/DESIGN.md) | Position, heading, motion, time, trigger | Own design |

The kit needs no unit in the cabin. An older plan for one (RK-CAB) is paused.

## 5. Main choices and what was dropped

| Choice | Reason | Dropped |
|---|---|---|
| One pod of 420 x 400 mm | One part to lift and lock. The sensors keep their places to each other when it leaves the car | Frame with sensors at the roof edges and separate boxes. It sees more of the road near the car (section 12), but it covered seven times the area and had many plugs |
| Computer on the roof | One cable into the car | Computer in the trunk: six coax cables, lidar network and five CAN buses through the door seal |
| T4000 as standard | Less heat. In a published table it reaches 66 to 92 % of the T5000 on five models ([table](https://www.edge-ai-vision.com/2026/01/accelerate-ai-inference-for-edge-and-robotics-with-nvidia-jetson-t4000-and-nvidia-jetpack-7-1/), EX) | T5000 in every kit. It stays the option on the same boards |
| Change an open carrier design | A new carrier with a 699 pin module connector is the largest risk in the electronics | Carrier from zero |
| 23.5 V bus | Half the current of 12 V. The radars accept 32 V at most, and the input protection of the carrier opens at 25.3 V | 12 V bus, 48 V bus |
| Two fans in a wet duct | With both fans stopped and the car standing, the module plate would settle at 134 °C or more (CALC) | Pod without fans |
| One round connector, MIL-DTL-38999 | Battery, 10 Gbit/s network and all small signals in one plug | Two or three plugs, tables in the [cable document](../mechanical/cable/README.md) |
| Cameras with 3 MP and built-in image processing | They need no tuning of raw images | 8 MP raw cameras with about twice the data |
| CAN FD, one channel for each radar | Classic CAN would need 251 % of its time (CALC) | Classic CAN. 100BASE-T1 stays the second path if the radar maker cannot confirm CAN FD |
| Hardware clock and trigger | Meets the limits of lidar, cameras and IMU in section 9 | Time stamps made by software |
| No short range lidars | Even at the roof edges they only cut the unseen road from 16 to 12 m² (SUV, CALC). Cameras on the car body do more | Two more lidars |

## 6. Compute

The module runs JetPack 7.2 with Linux kernel 6.8 and ROS 2 Jazzy. The drive sits on RK-CAR. The drive of 1 TB from the parts list holds about a quarter of an hour of raw data or about 5 hours with H.265 (CALC, from the 4 TB values in the [analysis](../analysis/README.md)). The node for H.265 is not written.

The [firmware](../firmware/README.md) of both microcontrollers ran on a PC and in a processor emulator only. The [ROS 2 packages](../software/README.md) ran against simulated boards. The [Linux drivers](../software/linux/README.md) compile, no more. Still missing: the pin tables of the module for RK-CAR, the register tables of the camera maker, and the flash image and address of the network chip.

## 7. Sensors

| ID | Sensor | Direction | Field of view | Range |
|---|---|---|---|---|
| L0 | Lidar Ouster OS1-128 | all round | 360 x 44 degrees | 90 m at 10 % |
| C0, C4 | Camera, wide | front, rear, 4 degrees down | 118 degrees | person 40 m |
| C2, C3 | Camera, wide | left, right, 12 degrees down | 118 degrees | person 40 m |
| C1, C5 | Camera, long range | front, rear | 30 degrees | person 152 m |
| R0 | Radar smartmicro DRVEGRD 171 | front | 100 x 20 degrees | 240 m |
| R1 to R4 | Radar smartmicro DRVEGRD 169 | four corners at 45 degrees | 130 x 15 degrees | 130 m |
| A0, A1 | GNSS antennas u-blox ANN-MB2-00, 236 mm apart | sky | | |
| - | Receiver Septentrio mosaic-G5 P3H, IMU IIM-42652 | on RK-NAV below the lidar | | |

The cameras are Sony ISX031 types with 1920 x 1536 pixels at 30 images per second. Sensor data are EX, camera ranges CALC.

- Lidar, at least one camera and at least one radar see every direction. The wide cameras overlap by 28 degrees at each corner.
- The camera set follows a [public driving dataset](https://nvidia.github.io/ncore/conversions/pai/pai.html), with one wide rear camera in place of its two rear side cameras.
- The radars look out of open pockets, without a cover.
- The lidar hides 11.9 % of the sky above 10 degrees from each of the two antennas (CAD). For the heading both antennas must see a satellite, so about 24 % of the sky is lost there (CALC). Measure the effect with the lidar in place.
- Above 10 km/h the direction of travel is a better heading than the two antennas.
- Where people can step on the road, the [analysis](../analysis/README.md) advises 65 km/h at most, for a wet road and a trained driver.

## 8. Power chain

Battery, fuse, one cable, RK-PWR. On RK-PWR the current passes a surge stopper with reverse protection, then a converter to 23.5 V with a limit of 300 W. Carrier, lidar, each radar, each camera board and each main fan have their own switched output with a current limit. A 5 V supply for the supervisor is always on.

| Rule | Value |
|---|---|
| Cable from the pod to the battery posts | 6.0 m at most. Planned: 4.5 m |
| Battery wires | Two 8 AWG for each pole, all four in one tight bundle. Minus goes to the battery post, not to the body |
| Fuse in plus | 40 A for T4000, 50 A for T5000, within 0.2 m of the battery |
| Voltage drop at the 33.6 A limit | 0.44 V with 4.5 m, 0.56 V with 6.0 m (CALC) |

**Why the length is limited.** The converter draws constant power. With a wide or long cable loop its input starts to swing. The limit is 4 µH, and the simulation swings from about 5 µH.

A battery in the trunk or below the rear seats fits. A battery in the engine bay needs 6 to 7.6 m on the reference car (EST). **Such a car is allowed only if the measured way is 6.0 m or less.**

**The housing is connected to battery minus.** Plastic liners, laminate and rubber pads keep it off the metal of the car. Two checks with a meter belong to it: the polarity at the cable, at the first plug on each car and after work on the cable, and the resistance from housing to car at each fitting of the pod, before the cable goes in. With the cable plugged in, the meter always shows a connection, so a check at each start is not possible. How often to measure is our choice, the owner decides.

## 9. Data and time chain

| Path | Way | Load (CALC) |
|---|---|---|
| Cameras | GMSL2 over coax, RK-CAM4, CSI-2 over flat cable, module | 56 % of the busiest CSI-2 port |
| Lidar | 1000BASE-T, switch, network chip, PCIe | 27 % |
| Radars | CAN FD, five controllers on RK-NET, SPI | 24 to 48 % |
| GNSS, IMU | RS-422 from RK-NAV to RK-NET, UART | |
| To the car | 10GBASE-T, falls back to 1 Gbit/s | 93 % with all raw images, 71 % in the smaller format NV12 |

RK-NAV makes the time. Its pulse once per second (PPS) sets the clock of the network chip, and this clock leads the lidar over PTP. The module stamps the radar messages. RK-NAV also makes the 30 Hz trigger for the cameras, locked to the same pulse.

| Sensor | Error (CALC) | Limit |
|---|---:|---:|
| Lidar | 1.5 µs | 10 µs |
| Camera, trigger edge | 22 µs | 50 µs |
| IMU | 15 µs | 100 µs |
| Radar | 5.9 ms | 5 ms, **not met** |

- The radar value consists of estimates. Measure it.
- Without GNSS the clocks run on together. The lidar limit is reached after 69 s, the camera limit after 155 s (CALC).
- **As delivered, the cameras do not follow the trigger.** The settings for it must come from the camera maker.

## 10. Cooling

Heat in the pod: 204 W with T4000, 249 W with T5000 at 130 W (CALC).

1. The module passes its heat through 1.0 mm of gel (nominal, measured in every unit) into the lid, a 10 mm plate with fins of 36 mm.
2. Two 80 mm fans pull air in below the front edge of the dome, over the fins and out at the rear, 80 m³/h (CALC, 20 % error).
3. Inside the closed space, gap pads bring the heat of the boards to floor and lid. One small fan moves the air.

| Car standing in the sun, module at 90 / 130 W | 45 °C | 50 °C | Limit |
|---|---:|---:|---:|
| Module plate | 65 / 71 °C | 70 / 76 °C | 75 / 80 °C (EX) |
| Module plate, T5000 at 100 W | 66 °C | 71 °C | 80 °C (EX) |
| Air inside | 67 / 69 °C | 72 / 74 °C | 70 °C, target at 45 °C |

The error is about 4 K, so the margin of 4 to 5 K at 50 °C is thin. RK-CAR sets the ambient limit, not the plate: full power holds up to about 49 °C with the T4000 and 48 °C with the T5000 at 100 W. Between 45 and 50 °C the recording rate must go down as well, because the drive gets too warm.

- **One main fan stops:** the pod runs on, module at 86 W (T4000) or 100 W (T5000).
- **Both stop and the car stands:** the plate reaches its limit in 4.0 / 3.0 minutes at 45 °C and 2.0 / 1.4 minutes at 50 °C, counted at full power and with the heat stored in the lid only. The firmware asks for 30 W at once and starts the shutdown after 30 s. It ends within 2 minutes.
- **In the cold** the main fans rest until the module has passed 5 °C, and rest again below 0 °C. While they rest, the module gets 90 W at most. They are rated from -20 °C (EX), the lowest ambient of the kit. Nothing in the firmware measures the outside air, so **do not start the kit below -20 °C**.

All cases are in [cooling.md](../mechanical/pod/cooling.md), the parts on the boards in [board-temperatures.md](../mechanical/pod/board-temperatures.md).

## 11. On the roof, and how the supply behaves

Two front hooks and two rear levers hold the pod on the rails. Each lever presses 1200 N down (CALC). A catch at the rear snaps by itself and holds the pod if both levers are open. The sling is the last hold. It goes to the crossbar, pulled tight, with 20 mm slack at most.

| Load (CALC) | Result |
|---|---|
| Worst driving case: 160 km/h with gust, pothole, acceleration | 388 N on a hook, 295 N on a lever. The preload is 4.1 times that, 2.0 times with one lever open |
| Crash with 15 g | The clamps on the crossbars hold with a safety of only 1.1 against slipping at 4 Nm. At 6 Nm it is 1.7, but the clamps then keep only 1.2 against yield. The sling is the second hold |
| Lowest vibration mode on the crossbars | 19 Hz at 600 mm distance, 18 Hz at 760 mm, 17 Hz at 940 mm, 16 Hz required |
| Drop of 100 mm on the bare lugs | Not survived, the lugs bend from about 40 mm on. Use the cradle |

[strength.md](../mechanical/pod/strength.md) has all cases, calculated with 18 kg for the pod.

Supply events (CALC, times from the firmware):

| Event | What the kit does |
|---|---|
| Battery connected | Starts by itself when the battery has more than 9.0 V. The module gets its supply after about 10 s. Sensors follow, cameras only after the computer reports ready |
| Plugged into a car with power | The same. It starts at once, also with the ignition off |
| Ignition wire connected | Follows the ignition from the first time that it was on. The board forgets this when it loses power. 60 s after ignition off it asks the computer to stop, files are closed, then all outputs go off |
| Off switch closed | Stops in order and stays off |
| Neither ignition wire nor off switch | Nobody can switch the pod off at the car. It runs until the battery is at 11.5 V. The guide asks for one of the two |
| Engine start, battery down to 6 V | The bus stops at about 7.9 V. **The computer restarts.** The supervisor keeps running |
| Low battery, below 11.5 V for 60 s, ignition not seen since the board got power | Stops in order. Starts again above 12.8 V |
| Low battery with the ignition on, engine off | **Only a fault message.** The pod runs until the bus stops at about 7.9 V. The car does not start any more |
| Jump start, 26 V for 60 s | Runs through |
| Load dump up to 101 V (battery comes off while the alternator charges) | The bus shuts off and comes back within 0.6 s. The computer stays off for at least 10 s, then restarts |
| Load dump limited to 35 V by the alternator | Runs through |
| Wrong polarity, -14 V | Blocked |
| Computer silent for 180 s after the start | Supply off and on again, three times at most. Not during a service hold, which keeps the computer on for [flashing](../software/linux/README.md#flashing) |

**The stop loop is not a safety function.** It has one channel. Opening it opens the contact "motion permitted" and reports it. Computer and sensors run on. Without a stop switch the kit runs and the contact stays open.

## 12. Blind zones near the car

**The pod is not a parking sensor.** It stands in the middle of the roof, and the roof hides the road next to the car.

Distance from which camera or lidar see the road over the full width or length of the car (CALC, flat roofs, generic cars):

| Car | Front | Rear | Side | Unseen road within 5 m |
|---|---:|---:|---:|---:|
| Hatchback | 2.1 m | 4.4 m | 2.2 m | 55 m² |
| SUV | 2.7 m | 4.7 m | 2.9 m | 77 m² |
| Van | 8.4 m | 9.6 m | 5.1 m | 139 m² |
| For comparison: SUV, same sensors at the roof edges | 1.7 m | 1.5 m | 0.8 m | 16 m² |

- At 2 m beside an SUV the lidar sees what is higher than 0.8 m, the cameras what is higher than 1.1 m. Of a child of 1.0 m only the top 0.16 m is in the lidar data.
- The radars see a child of 1.0 m from 2.9 m in front, 4.5 m behind and 5.9 m beside an SUV.
- The ends of the rails hide a strip from the front wide camera (SUV: full width from 4.6 m instead of 2.9 m). Lidar and camera together lose nothing.

Rules that follow:

1. Software must not move a standing car on the basis of the pod alone.
2. A person checks around the car before it drives off.
3. Who needs the near zone adds sensors on the car body. Four wide cameras there leave 8 m² on the SUV.

## 13. Limits

- **T5000 at 100 W.** The converter U11 on RK-CAR feeds the module. Nobody has measured its loss. At 130 W and 45 °C it would reach 122 °C with a gap pad on its top and 136 °C without, limit 125 °C. A second model gives about 8 K more. The limit may be lifted only after four tests have passed: step 7 of [RK-CAR](../electronics/rk-car/DESIGN.md) (loss of U11), U11 at 130 W on a [plate at 75 °C](manufacturing-and-test.md#heat-test), and the 1 ms peak in step 14 of [RK-PWR](../electronics/rk-pwr/DESIGN.md) and in step 14 of RK-CAR. No test lifts it by itself: it is fixed in the firmware of RK-PWR (`POWER_T5000`) and set in `host.conf` of the module, and both must be changed.
- **Peak of the T5000.** The module may draw 330 W for 1 ms. If three tolerances are at their bad end, the battery needs 12 V or more. Below that the computer restarts (CALC).
- **No kit goes into a car** before the tests in the [hardware audit](hardware-audit.md) have passed.
- Hooks and levers do not carry the shock test of the specification. The pod needs its own fixture for it.
- Nobody has examined radio emission and immunity.

## 14. Risks and the test that closes each one

Ranked by how much of the design has to change if the test fails.

| | Risk | Test | Passed when |
|---:|---|---|---|
| 1 | No finished driver for this camera chain exists, and the camera settings are missing | Answer of the camera maker, then one camera on [RK-CAM4](../electronics/rk-cam4/DESIGN.md), steps 7 and 8 | Images for 10 minutes without link errors, trigger delay known |
| 2 | The link between network chip and switch on RK-NET has never been tried | [RK-NET](../electronics/rk-net/DESIGN.md) step 8. The boards after RK-CAR wait for it, only RK-PWR may come earlier | 1000 Mbit/s for 24 h without errors, 100 cold starts |
| 3 | U11 gets too hot | RK-CAR step 7, then U11 at 130 W on a [plate at 75 °C](manufacturing-and-test.md#heat-test) | Below 3 W at 5.7 A and below 110 °C. On the plate below 125 °C with reserve |
| 4 | Supply: load dump, input that swings, restart, module peak | [RK-PWR](../electronics/rk-pwr/DESIGN.md) steps 9, 13, 14, 19 | No damage, no swing with 5 µH, input below 45 V. Module peak: RK-PWR alone keeps its bus above 18 V. With RK-CAR (its step 14) 19 V or more at the carrier |
| 5 | Cooling is weaker than calculated | Metal lid, fans and a heater of 90 and 130 W in place of the module | Plate below 75 / 80 °C at the highest ambient |
| 6 | Pod comes loose, or the car roof carries less | Samples of lever and catch, pull test, vibration mode on real crossbars, roof load of each car | Calculated forces with their safety, no slip at the clamps, 16 Hz or more |
| 7 | Water gets in | Spray, then immersion of the closed pod | IP67 |
| 8 | Someone relies on the pod close to the car | Measure the unseen zone on a real car with a dummy of 1.0 m | Distances as in section 12 or better, rules in the guide |
| 9 | Radar without CAN FD, or with late data | Answer of the maker, then measure the delay | Targets over CAN FD, delay within the limit that the owner sets |
| 10 | Housing touches the car body | Meter: polarity at the first plug on each car, housing to car at each fitting | Right polarity, no connection |
| 11 | Own electronics disturb GNSS or a radio | [RK-NAV](../electronics/rk-nav/DESIGN.md) step 16, first EMC measurement | No limit is set yet. First comparison: the same antennas 1 m away from the pod |
| 12 | Heading is too coarse | RK-NAV step 10, then again below the lidar | About 0.64 degrees rms |

The procedures belong in the [test plan](manufacturing-and-test.md).

## 15. Open decisions for the owner

| Decision | Options |
|---|---|
| Battery in the engine bay | Leave these cars out, or design a second battery with a charger in the trunk |
| Near zone | Accept the rules of section 12, or add an outside connector for two more cameras. The inputs are free |
| Which cars | Limit for the unseen zone of each class. A van loses most of its near view |
| Module of the first pod | The parts list has a T5000, held at 100 W. T4000 is the standard variant |
| Mass | Accept about 17.35 kg, or save 0.35 kg for the target of 17 kg |
| Torque of the clamps on the crossbars | 4 Nm with a slip safety of 1.1 in the crash, or 6 Nm with 1.7, if the slot of the real crossbar carries 128 MPa at its lip |
| Rail ends in the view | They cover 10 to 11 % of the image of C0 and C4 and 8 % of the view of R0 (CAD). Accept it, or cut the front ends to x 420 mm. Such rails fit crossbars up to 800 mm apart and help C0. The rear ends hold the cable clamps and stay. The [analysis](../analysis/README.md) advises to keep 980 mm |
| Lifting | Two persons and a hoist, or three persons. A trial on a car decides if two persons are enough |
| Low battery with the ignition on | Leave it as a message, or let the pod stop in order also then |
| Switching off | Make ignition wire or off switch a must for each kit, as the guide proposes, or not |
| Meter check of the housing | At each fitting, as the guide proposes, or less often |
| Time limit of the radars | Raise it to 10 ms, or keep 5 ms and measure |
| Heading | Are 0.64 degrees standing enough? |
| Parts WGI210IT, HX5120NLT and EEHZU1E102UP | Buy for the first two boards before the proof, or choose others |
| Licence of the files without one | Mechanics, print files, documents and three boards state no licence, see [Licences](../README.md#licences). Choose one before others use the files |

All documents are listed in the [README](../README.md).
