# Build guide for the first unit of revision F

From the parts to a unit on a parked car. **Nobody has done this yet.** The order follows from the model: every step was checked there for room, but not with real parts in hand.

You need the [order list](order.md), the [drawings](drawings/RK1-F-drawings.pdf), the [print files](print/README.md) and the [wiring plan](wiring.md).

## Before you order metal

Five answers from makers move holes in our parts. Get them first, change the numbers in [unit.py](unit.py), run the checks and make the drawings again.

| Question | Changes |
|---|---|
| Carrier board: place of the mounting holes and of all plugs | spacers in the computer box |
| Camera: place of its two screw holes, length of the thread | camera holder F-20 |
| Radar: size, holes, supply voltage, how to set four addresses | radar bracket F-12, cover F-24 |
| Computer box: thickness of the floor, flat inside | gel pad and screws to the heat sink |
| Converter and lidar: hole patterns | base plate F-03, lidar plate F-09 |

## Step 1: on the table

Everything lies open and is fed from a laboratory supply. No housing, no car.

1. Test the two boards alone, first start as in their design documents: [RF-PWR](../electronics/rf-pwr/DESIGN.md#first-start), [RF-IO](../electronics/rf-io/DESIGN.md#first-start).
2. Load the [program](../firmware/rf-pwr/README.md) on RF-PWR. Turn the ignition input on and off and watch it switch.
3. Connect the converter. Without load it gives 24 V. Raise the current step by step to 12 A.
4. Start the Jetson on its carrier board from RF-IO. Install the system.
5. One camera, then all seven.
6. One radar at a time. Give each its address before the next one goes on the bus. **Ask first whether a car radar may transmit on a bench in your country.** Where it may not, do this step in a parked car.
7. Receiver with both antennas beside a window or outside, then the motion sensor, drive, and lidar in the full version.
8. Let it run for 24 hours at full load. Write down temperature, power and lost pictures.

Go on when cameras, position and drive, and the radars if allowed, run for 24 hours without a gap.

## Step 2: the metal

| No. | Do | Check |
|---:|---|---|
| 1 | Rivet nuts into the rails F-22, hooks F-17 on them, caps in the ends | hooks tight, no play |
| 2 | Heat sink F-04: sawn, drilled, threads cut. Clean the face that meets the box | flat within 0.1 mm |
| 3 | Computer box: cut the opening for the cable entry, drill the eight holes in the floor | burrs away, no chips inside |
| 4 | Paste on the floor of the box, eight M4 with sealing washers from inside into the heat sink, 1.5 Nm | thin even line of paste at the edge |
| 5 | Spacers, gel pad, carrier board with the Jetson face down onto the pad. Camera boards, RF-IO | pad pressed all over |
| 6 | Pull all cables through the entry, close it. Lid on the box | light inside the box, no light outside |
| 7 | Posts F-14 below the heat sink, base plate F-03 below, M6 x 80 from below, 8 Nm | box hangs free, foam strip all around |
| 8 | Power box with RF-PWR, converter, nav box with receiver and motion sensor, antenna posts F-16 with the antennas | antennas 390 mm apart, both the same way round |
| 9 | Fan plate F-06 with both fans, blowing out to the rear. Air guide F-07, F-08. Cover sheet F-05 | fans turn freely, all gaps closed with foam |
| 10 | Camera brackets F-11, holders F-20 with cameras, hoods F-21 | each camera on the direction in the table below |
| 11 | Radar brackets F-12 with the radars. Data drive in its holders F-13 | plug of the radar on the inner side |
| 12 | Connector plate F-19 with the car plug and the network socket | |
| 13 | Full version: posts F-15 at 3 Nm, plate F-09, lidar. Base version: cap F-23 later in the dome | plug of the lidar to the rear |
| 14 | Wires after the [wiring plan](wiring.md), a label on both ends | with a meter before the first power: no short, right poles |

Direction of the sensors, 0 is straight ahead, positive to the left:

| Sensor | Direction | Down |
|---|---:|---:|
| Two front cameras | 0° | 3° |
| Side cameras, front | 75° left and right | 3° |
| Side cameras, rear | 105° left and right | 3° |
| Rear camera | 180° | 3° |
| Radars, front | 45° left and right | 2° |
| Radars, rear | 135° left and right | 2° |

The brackets give these angles. Nothing has to be adjusted, the calibration finds the small rest.

## Step 3: the covers

1. Print, glue and paint housing and dome, [see there](print/README.md).
2. Glue in the windows F-28 and F-29, the radar covers F-24 and the grille F-10. Let it set for a day.
3. Housing over the sensors, straight down. Ten M4 x 10 from below, 1.2 Nm.
4. Mesh F-30 into the air intake, two M3. Dome on, eight M4, 1.2 Nm. Caps F-31 into the screw holes.
5. Service hatch F-25 with its seal, four M3.

Both covers come off again without moving a sensor. Torques in this guide are proposals for ASA and aluminium, try them on a spare piece.

## Step 4: tests before the car

| Test | Passed when |
|---|---|
| Weight on a scale | below 18.5 kg without rails |
| Heat: full load, closed, both fans at full speed, in a room of 25 °C, two hours | module plate at 50 °C or less with the T4000 at 90 W, 58 °C with the T5000 at 130 W. Calculated: 45 and 53 °C |
| The same with one fan unplugged, one hour | 57 °C or less with the T4000, 67 °C with the T5000. Calculated: 52 and 62 °C |
| Water: garden shower from all sides for 10 minutes, lid of the box opened afterwards | dry inside both boxes |
| Pull: 50 kg upward and 50 kg to the rear, on the rails | nothing slips, nothing bends for good. This is only a first look, the crash load is about five times as high |
| Radar through its cover | target at 20 m is as strong as without the cover, within 2 dB |
| Pictures through the windows | sharp to the edge, no reflection of the sun |

## Step 5: on the car

1. Crossbars on the car after their manual, 530 to 810 mm apart. Rails F-22 across them with four clamp feet. Look up the roof load of the car: unit, rails and crossbars weigh about 25 kg together.
2. Two people lift the unit: front tongues below the hooks, set it down at the rear, turn both knobs tight. A strap around each rail as a second hold.
3. Measure base plate against car body: more than 10 kiloohm. The unit must not touch the body with metal, see [Ground](wiring.md#ground).
4. Fuse out. Lay the car cable to the battery and measure the poles at its plug. Then plug in, then the fuse.
5. Park in an open place, start, check all sensors, calibrate. The program for the calibration is not written yet.
6. Drive on private ground first, walking speed, then 30 km/h. Stop and check all screws after 10 and after 50 km.

**Not on a public road** until the unit has passed the shaker test, the crash hold of the rails is confirmed and the [approval questions](../docs/compliance-and-safety.md) are settled for your country.
