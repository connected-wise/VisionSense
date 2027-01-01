# RK1 roof unit, revision F

State, 29 December 2026: the whole unit is modelled, inside and outside. View, heat and strength are calculated, every part is checked against every other. Wiring plan, our two boards, drawings, print files, order list and build guide are ready. **Nothing has been built or tested.**

[![Stills from the film of the unit](film.jpg)](film.mp4)

**[Film, 34 seconds, no sound](film.mp4)**: the unit, its parts, how it goes on the car and what it sees. In the film the unit has its product name, VisionSense 360. RK1 is the working name in these documents. All of it is computed from the model. The view angles of cameras and radars are true and checked against the street scene with rays, only the range is drawn shorter. The map at the end is a simulation: points in sight of the seven cameras while driving, with exact depth, small gaps in the road filled. The software that makes such a map from real pictures still has to be written.

![Front](front.jpg)

One unit for the roof with everything in it. It has the shape of the [original pod](../renders/README.md), 25 % wider and lower, with the same lidar. Dome and housing are only covers. All sensors and the computer stand on one metal plate.

| | |
|---|---|
| Computer | Jetson T4000 or T5000 on a bought carrier board, in a sealed box |
| Cameras | 7 with 3 megapixels and HDR: two in front as a stereo pair, two on each side, one at the rear |
| Radar | 4, one in each corner |
| Lidar | optional, screwed on four posts. The mount takes the Ouster OS1 or the RoboSense Fairy |
| Position | GNSS with two antennas, gives heading at standstill, and a motion sensor |
| Tilt | cameras 3 degrees, radars 2 degrees downward |
| Size | 420 x 500 mm. Housing with dome 142 mm high, top of the lidar 271 mm above the crossbars |
| Weight in the model | 17 kg, and 2.7 kg for the two rails that stay on the car |

![Rear](rear.jpg)
![On the roof](roof.jpg)
![Car from the front](car.jpg)
![Car from behind](back.jpg)

## Inside

![Dome and housing off](inside.jpg)
![Heat sink and lidar off as well](lower.jpg)
![Boxes cut open, with the boards](boards.jpg)
![Cut through the middle](section.jpg)
![Layers](layers.jpg)

- **Base plate**, 5 mm aluminium, cut with a laser. Its four tongues hold the unit on the rails: in front below two hooks, at the rear below two clamps with a knob each.
- **Computer**: carrier board with the Jetson in a bought die-cast box, floor up. A gel pad leads the heat into the floor of the box, a standard heat sink sits on the other side. The lid is below and opens through the base plate.
- **Air**: in through the gap below the dome, through the fins, out through two waterproof fans at the rear. Rain takes the same way, the electronics sit in their own sealed boxes beside it.
- **Service**: data drive, network, USB and HDMI are behind the front panel.
- **Calibration**: dome and housing lift off and no sensor moves.

| Made for us | How |
|---|---|
| Housing, dome, air guide, grille, drive holder | printed, for a series the first two are formed from plastic sheet |
| Base plate, fan plate, cover sheet, 7 camera and 4 radar brackets | laser cut, bent |
| Heat sink | standard profile, sawn and drilled |
| Lidar plate, posts, hooks, clamps | simple milled and turned parts |

No casting, no special heat sink.

## Power and wiring

Two small boards of our own connect the bought parts. The [wiring plan](wiring.md) has all cables, plugs and fuses.

| Board | Where | Does |
|---|---|---|
| [RF-PWR](../electronics/rf-pwr/DESIGN.md) | power box | protects against the car, switches with the ignition, lets the computer shut down first. [Program](../firmware/rf-pwr/README.md) |
| [RF-IO](../electronics/rf-io/DESIGN.md) | computer box | a fuse for every load, 12 V for the radars, CAN |

## Build it

| | |
|---|---|
| [Build guide](build.md) | order of the steps, tests on the table and on the car |
| [Order list](order.md) | everything for one unit, with the questions to the makers. Also as [table](order-list.csv) |
| [Drawings](drawings/RK1-F-drawings.pdf) | ten sheets, with flat patterns for the laser in [drawings/dxf](drawings/dxf) and one STEP file for every part in [step](step) |
| [Print files](print/README.md) | eleven plates for the Bambu Lab H2C |
| [Wiring plan](wiring.md) | cables, plugs, fuses |

Some makers have to answer a question before metal is cut. The model has assumed places for the holes of the carrier board, cameras, radars, converter and lidar.

## What it sees

Seen by the cameras at 1.25 m height, between 4 and 40 m from the unit:

| | Large SUV, roof at 1.91 m | Mid-size SUV, roof at 1.58 m |
|---|---|---|
| One camera or more | 96 % | 100 % |
| Two cameras or more | 87 % | 90 % |
| Person of 1.4 m hidden up to | front 0.2, rear 3.9, sides 2.1 m | front 0, rear 0.3, sides 1.2 m |
| Object 0.8 m high and 0.3 m wide hidden up to | front 2.4, rear 7.5, sides 2.9 m | front 0.6, rear 2.3, sides 2.2 m |

- Two cameras see every direction from 13 m on. Straight behind, over 32 degrees, it is one. The two rear radars cover that strip as well.
- **Close behind a large SUV** the roof hides low objects. A small camera at the tailgate, 1.05 m high, brings the 7.5 m down to 0.5 m. It is an option, the eighth input of the carrier board is free for it.
- **Radars** look 150 degrees wide through covers in the skin. They pick up an object 0.8 m high from 5.0 m on the large and 3.6 m on the mid-size SUV.
- **Lidar**: the unit leaves the view free all around down to 19 degrees below the horizon. The roof of the large SUV hides more: 18 degrees are left in front and 11.5 at the rear.
- Tilting the cameras further down gives almost nothing, because the edge of the roof is the limit.

## Heat

At 45 °C outside, in the sun, with the car standing:

| | T4000, 90 W | T5000, 130 W |
|---|---|---|
| Both fans at 60 % | 71 °C | 80 °C, only up to 128 W |
| Both fans at full speed | 65 °C | 73 °C |
| One fan failed, the other at full speed | 72 °C | 82 °C, only up to 121 W |
| Limit at the module plate | 75 °C | 80 °C |

This is a calculation with an assumed number of fins and assumed pressure losses. Take 5 K as the error.

## Strength

Calculated for 160 km/h with 72 km/h of head wind, a pothole and a crash of 15 g. The smallest safety is 1.7 at the tongues of the base plate, wanted is 1.5. The unit has to be tested on a shaker before it goes on a road.

## Bought parts still to confirm

| Part | Type | Open |
|---|---|---|
| Carrier board | [Seeed reComputer J601](https://www.seeedstudio.com/reComputer-J601-Carrier-Board-for-Jetson-AGX-Thor-p-6937.html), T4000 and T5000, 8 cameras with its two camera boards | place of the mounting holes |
| Cameras | Sensing SG3S-ISX031C with the 118 and 100 degree lenses. The maker of the carrier board [names this camera](https://wiki.seeedstudio.com/recomputer_jetson_robotics_j601_interfaces_usage/) and shows a [view all around the car](https://wiki.seeedstudio.com/jetson_fisheye_surround_view_demo/) with it | place and thread of its two screws |
| Radars | [ZLY CTMRR-130Pro](https://www.zlyradar.com/product/ctmrr-130pro-120m-77ghz-can-fd-adas-corner-radar-sensor/), CAN FD | size (room for 76 x 50 x 22 mm), supply, separate addresses, approval for the country of use |
| Computer box | [Hammond 1550WJ](https://www.newark.com/hammond/1550wjbk/enclosure-instrument-alum-black/dp/05T6385), 275 x 175 x 67 mm, IP66 | thickness of the floor (model: 4 mm), flat inside |
| Heat sink | [Fischer SK 56](https://il.farnell.com/fischer-elektronik/sk-56-200-sa/heat-sink-alum-extruded-0-3k-w/dp/1211722), 300 x 40 mm, 250 mm long | number of fins |
| Fans | [San Ace 9WPA0824P4G001](https://uk.rs-online.com/web/p/axial-fans/2176666), 80 mm, 24 V, IP68 | |
| Power box | [Hammond 1590WP1](https://www.hammfg.com/part/1590WP1), 153 x 83 x 50 mm, IP65 | |
| Cable entry of the computer box | [icotek KEL-DPZ 24](https://www.icotek.com/Produkte/PDFs/de_AT/KEL-DPZ.pdf), IP66 | |
| Position | [Holybro H-RTK UM982](https://docs.holybro.com/gps-and-rtk-system/h-rtk-unicore-um982/specification) with two antennas, 390 mm apart. It has no motion sensor, that is a part of its own | reception below the dome, box for both |

## Limits

- The windows cut the outer corners of the pictures: 10 % at the side cameras, 4 % at the rear. No sight above or straight ahead is lost.
- The rails and crossbars take 18 to 19 % of the front and rear pictures, all of it on the own roof.
- The radars look through plastic. Its thickness has to be tuned and measured with the chosen radar.
- The crossbars must stand 530 to 810 mm apart. The clamps slide on the rails.

## Not finished

- The ROS 2 packages in [../software](../software/README.md) are set up for the sensors of the first pod. Topics, frames and drivers for these seven cameras and four radars still have to be adapted.
- The program for the calibration is not written.
- Answers of the makers, see [bought parts](#bought-parts-still-to-confirm).

## Make it again

| Command | Result |
|---|---|
| `python unit.py unit.glb` | the model. `--cap` for a cap in place of the lidar, `--half` for the cut |
| `python checks.py` | overlaps, wall thickness, loose parts, cables, service, view, size, heat. 6 minutes |
| `python order.py`, `python order.py check` | order list, its screws against the model |
| `python drawings/flat.py`, `python drawings/make.py` | flat patterns, drawings, STEP files |
| `python print/make.py`, `python print/slice.py` | print files with their checks, grams and hours |
| `python heat.py`, `python strength.py`, `python wiring.py` | heat, strength, currents and wires |
| `python view.py unit.glb big cameras` | view around the car. Also `mid`, and `near` or `lidar` |
| `python photos.py FOLDER OUT inside,lower,boards,layers,section` | labelled pictures |

`outside.py` holds shape and place of the sensors, `unit.py` everything inside.

The cars in the pictures and in the view calculation are the ones of [revision E](../rev-e/README.md#credits).
