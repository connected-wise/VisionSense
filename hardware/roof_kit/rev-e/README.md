# RK1 roof unit, revision E

State, 28 December 2026: complete CAD model. The view of the sensors is calculated on 3D models of two SUVs. Drawings, wiring plan, strength calculation, order list and print files are not done. Nothing has been built or tested.

![Full version on a large SUV](car.jpg)

One unit for the roof of a car, with everything in it. All sensors stand in one ring, high enough to look over the edges of the roof. The computer sits below them and slides out at the rear.

![Close view](near.jpg)

There is one unit. The base version has a cap on top. The full version has the lidar screwed on in the same place.

| | Base | Full |
|---|---|---|
| Computer | Jetson T4000 | Jetson T5000 |
| On top | cap | lidar, 96 lines, 360 x 32 degrees, 80 m at 10 % reflection |
| Cameras | 8 with 3 megapixels and HDR: wide to all four sides, tele and stereo pair in front, 60 degrees to the rear | the same |
| Radar | 4, one in each corner, 150 degrees and 120 m each | the same |
| Position | GNSS with two antennas, gives heading at standstill, and motion sensor | the same |
| Size | 442 x 642 mm, 332 mm above the crossbars | the same, 408 mm above the crossbars |
| Space taken | 94 l, 19.9 % of the first design | 116 l, 24.6 % |
| Weight in the model | 23.5 kg | 24.3 kg |

![Rear with the hatch](rear.jpg)
![Base version with the cap](base.jpg)

## Why it changed

The version before, revision D, lay flat on the crossbars with its cameras only 36 mm above them. They looked along the roof, so the car hid most of what stood near it. Its checks had left out the car, that was the mistake. It is removed and stays in the history.

Now the cameras stand 233 mm above the crossbars, and every view is worked out on a complete car with crossbars and unit in place.

Other makers solve it the same way:

| System | What it shows | Used here |
|---|---|---|
| Waymo | [Cameras in a ring on the roof, main lidar above them, more sensors low on the car](https://techcrunch.com/2020/03/06/inside-the-next-gen-tech-on-waymos-self-driving-jaguar-i-pace/amp/). The present version has [13 cameras, 4 lidars and 6 radars](https://waymo.com/blog/2024/08/meet-the-6th-generation-waymo-driver/) | ring below the lidar, high above the roof |
| Lucid, Nuro and Uber | [Raised halo on the roof](https://techcrunch.com/2026/01/05/this-is-ubers-new-robotaxi-from-lucid-and-nuro) | the same |
| NVIDIA Hyperion 10 | [14 cameras, 9 radars, 1 lidar, 12 ultrasonic sensors](https://www.nvidia.com/en-us/solutions/autonomous-vehicles/drive-hyperion/) | wide and tele cameras together, one lidar |
| Webasto | [4 radars, 4 lidars and 16 cameras in one roof module](https://www.webasto.com/en-int/roof/roof-systems-autonomous-driving.html) | everything in one unit |

Those systems also have sensors low on the car. This unit has none, see [limits](#limits).

## What it sees

![Pictures of all eight cameras](camera-views.jpg)
![Directions and range](directions.png)

| Camera | Picture | A car still covers 20 pixels at | For |
|---|---|---|---|
| Front, left, right, rear | 118 x 92 degrees | 84 m | all around, close range |
| Front tele | 30 x 24 degrees | 330 m | traffic lights, far traffic |
| Stereo pair, 276 mm apart | 60 x 46 degrees | 165 m | distance without lidar |
| Rear, middle | 60 x 46 degrees | 165 m | fast traffic from behind |

There is a camera for each of the four views that NVIDIA's open driving model [Alpamayo](https://github.com/NVlabs/alpamayo) reads: front wide, cross left, cross right, front tele. Height and direction differ from the cars it was trained on, so this has to be tried.

![What is hidden close to the car](close-range.png)

Hidden from the bumper or the door on:

| | Large SUV, roof at 1.91 m | Mid-size SUV, roof at 1.58 m |
|---|---|---|
| Person of 1.4 m | front 0, rear 2.0, sides 0.9 m | front 0, rear 0, sides 0.3 m |
| Object 0.8 m high and 0.3 m wide | front 1.4, rear 4.3, sides 1.7 m | front 0.4, rear 1.3, sides 1.2 m |
| Ground | front 3.3, rear 6.8, sides 2.6 m | front 2.2, rear 2.9, sides 2.2 m |

The object is the test object of UN Regulation 158. It counts as seen when its top 150 mm show over the full width.

## Inside

![Covers off](inside.jpg)
![Cut through the middle](section.jpg)
![Cut level through the computer](plan.jpg)
![Computer pulled out](open.jpg)
![Layers](layers.jpg)

- **Sensors**: every camera, every radar, the antennas, the motion sensor and the bridge of the lidar are bolted to one plate, 5 mm thick, on four posts. No cover touches them. So the calibration can stay when a cover or the computer comes off.
- **Computer**: carrier board with the Jetson module in a sealed die-cast box, floor up. The board hangs on four spacers. One gel pad leads the heat into the floor of the box, a standard heat sink sits on the other side. For service on the bench the lid of the box is below.
- **Plugs**: all of them are on one panel behind the locked hatch. T4000 to T5000 means one other cartridge.
- **Air**: in through the gap below the lid, down through two waterproof fans and the heat sink, out through the base plate. Rain takes the same way. Every part on this way is sealed on its own.
- **Power box**: on the left. Converter from 12 to 24 V, fuses, relays, signals to the car.
- **Free bay**: on the right, for a radio or a second computer. A box of 260 x 120 x 150 mm fits, the plate has M6 threads for it.

## On the car

![From behind](back.jpg)

1. Clamp the two runners to the crossbars. They stay on the car.
2. Set the unit down on them and push it forward under the two hooks.
3. Tighten the two knobs behind the hatch, push the computer in, connect it, lock the hatch.

Without the computer the unit weighs about 16 kg. The computer is about 7 kg.

Place it as far forward as the front camera still looks over the edge of the roof and the hood in one line. That was 0.75 m behind the middle of the large SUV and 0.60 m on the mid-size SUV.

## Parts

Made for us: lid, body, hatch, window ring and black liner formed from plastic sheet, two flat plates, bent sheet brackets, a turned foot for the lidar and a printed grille. We cast nothing, and the heat sink is a standard profile. The STEP files are in [step](step).

| Bought part | Type | Still to confirm |
|---|---|---|
| Carrier board | [Seeed reComputer J601](https://www.seeedstudio.com/reComputer-J601-Carrier-Board-for-Jetson-AGX-Thor-p-6937.html), 168 x 155 mm, takes T4000 and T5000, up to 8 GMSL2 cameras | mounting holes, place of the plugs, camera boards |
| Cameras | Sony ISX031, sealed, up to 35 x 35 x 37 mm. First kit: [Sensing SG3S-ISX031C](https://www.seeedstudio.com/SG3S-ISX031C-GMSL2F-p-6245.html), it comes with all three lenses and is on the list of the carrier board. Series: [Arducam ISX031](https://www.arducam.com/3mp-isx031-8-channel-gmsl2-camera-kit-for-nvidia-jetson-agx-orin-120-db-hdr-built-in-isp-led-flicker-mitigation-ip67-waterproof-up-to-15-m-cable-extension.html) | Arducam: lenses of 60 and 30 degrees, driver for Jetson Thor |
| Camera cables | [Mini-FAKRA to four FAKRA](https://www.metabee.com/product-detail/metabee-mini-fakra-quad-z-coded-female-to-4-x-fakra-male-cable-hfm-high-speed-b-type-cable_24303) | plug family of the carrier board, HFM or Mate-AX |
| Radars | [ZLY CTMRR-130Pro](https://www.zlyradar.com/product/ctmrr-130pro-120m-77ghz-can-fd-adas-corner-radar-sensor/), CAN FD | size (model: 76 x 50 x 22 mm), separate addresses, approval for the country of use |
| Lidar | [RoboSense Fairy](https://aifitlab.com/products/robosense-fairy-lidar), 75 mm wide, 70 mm high, IP67 | hole pattern, height of the optical centre, side of the plug |
| Computer box | [Hammond 1550WJ](https://www.newark.com/hammond/1550wjbk/enclosure-instrument-alum-black/dp/05T6385), 275 x 175 x 67 mm, IP66 | thickness of the floor (model: 4 mm), flat inside |
| Heat sink | [Fischer SK 47](https://www.tme.com/us/en-us/details/sk47-250sa/heatsinks/fischer-elektronik/sk-47-250-sa/), 200 x 40 mm, 250 mm long | number of fins |
| Fans | [San Ace 9WPA1212P4G001](https://products.sanyodenki.com/en/sanace/dc/splash-proof-fan/9WPA1212P4G001/), 120 mm, IP68 | |
| Power box | [Hammond 1550WF](https://www.hammfg.com/1550W.htm), about 171 x 121 x 101 mm | height, the shops disagree |
| Converter | [12 to 24 V, 10 A, potted, IP67](https://zaitronics.com.au/products/12v-to-24v-10a-dc-dc-boost-converter-voltage-booster-module-ip67) | behaviour while the engine starts |
| Position | [Holybro H-RTK UM982](https://holybro.com/products/h-rtk-unicore-um982) with two antennas, 510 mm apart in the unit | reception below the lid |

The bought carrier board gets the first units running. The boards in [electronics](../electronics) stay the way to an own board. They would need a new outline for this box.

## Checks

`python check.py` runs all of them, `python check.py --cap` for the base version. Both versions pass. Results of 28 December 2026 for the full version:

| Check | Result |
|---|---|
| Parts inside one another | none among 154 parts |
| Loose parts | none, all 616 bodies touch their neighbour down to the base plate |
| Cables | 19, clear of all parts and of each other |
| Service | body lifts off, computer slides out, lid passes over the lidar |
| Front and rear cameras | nothing of the unit or the crossbars in the picture |
| Side cameras | crossbars in 6 % of the picture |
| All around | in every direction at least one camera sees a person from 6 m and an object 0.8 m high from 8 m, measured from the middle of the car |
| Radars | 150 x 24 degrees through the black liner, white frame in 1 to 2 % |
| Lidar | free all around from 15.8 degrees down to 15.8 up |
| Heat, T4000 at 90 W | 70 °C at the module plate, limit 75 °C |
| Heat, T5000 at 130 W | 79 °C at the module plate, limit 80 °C |

Heat is for 45 °C outside, sun, a standing car and both fans at full speed. It is a calculation with assumed pressure losses and an assumed number of fins, so take 5 K as the error. The T5000 has almost no reserve in this case. If one fan fails, the T4000 has to go down to about 66 W and the T5000 to about 79 W.

## Limits

- **Close behind a large SUV** a low object is hidden up to 4.3 m. The reversing camera of the car covers this. A wide camera at the tailgate can also take the place of the 60 degree rear camera.
- The crossbars hide two narrow strips at each side of the car.
- The lowest ring of the lidar meets the road about 8 m from the car. Closer in, only cameras and radars see.
- The crossbars must stand 260 to 360 mm apart. Cars with fixed bars further apart need two extra profiles.
- The unit adds 0.41 m to the height of the car, 0.33 m with the cap. Mind garages.
- The radars look through the black liner. Its thickness has to be tuned and measured with the chosen radar.
- The carrier board has two CAN FD ports with the T4000 and four with the T5000. With the T4000 two radars share one port.

## Not done yet

1. Data and drawings of the bought parts, see the table above.
2. Strength of posts, plates, runners and clamps for hard braking and a crash, wind load. Until then the unit stays on the bench.
3. Wiring plan and earth points.
4. Drawings, order list, print files for the H2C and prototype guide for this version.
5. Reading eight cameras, four radars and the lidar together on the bought carrier board.

## Files

| File | Content |
|---|---|
| `unit.py` | the model. `python unit.py out.glb` for pictures, `python unit.py --step` for the STEP files |
| `check.py`, `heat.py` | checks and heat calculation |
| `sight.py`, `cars.npz` | view of the cameras around the two SUVs |
| `maps.py`, `pictures.py` | maps and labelled pictures. The street pictures need the full car models, which are not in this folder |
| `step/` | the parts made for us as STEP files |

## Credits

- Large SUV: [CARLA](https://carla.org) vehicle assets, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), changed: simplified for the view check, brand marks removed for the pictures.
- Mid-size SUV: [Autoware sample vehicle](https://github.com/autowarefoundation/sample_vehicle_launch), Apache 2.0, changed: simplified.
- Streets in the pictures: panoramas from [Poly Haven](https://polyhaven.com), CC0.
