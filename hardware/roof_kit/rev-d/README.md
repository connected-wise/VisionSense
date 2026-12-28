# RK1 roof unit, revision D

State, 28 December 2026: complete CAD model with checks. Drawings, wiring plan, strength calculation, order list and print files are not done. Nothing has been built or tested.

![Full version](full.jpg)

A flat unit that sits directly on the two crossbars of a car, like a roof box. All sensors stand behind one dark band, with a radar in each of the four corner faces. Inside are bought parts that are sealed on their own, so the shell only has to give shape and keep sun and stones away.

There is one unit. The base version has a flat cap in the middle of the lid. The full version has the lidar in the same place.

| | Base | Full |
|---|---|---|
| Computer | Jetson T4000 | Jetson T5000 |
| In the middle of the lid | flat cap | lidar, 96 lines, 360 x 32 degrees, 80 m at 10 % reflection |
| Radar | 4, one in each corner, 150 degrees and 120 m each | the same |
| Cameras | 6: wide to all four sides, tele front and rear, 3 megapixels with HDR | the same |
| Position | GNSS with two antennas, gives heading at standstill, and motion sensor | the same |
| Size | 780 x 550 mm, top 96 mm above the crossbars | the same, top 218 mm |
| Weight in the model | 17.8 kg | 18.3 kg |

![Base version](base.jpg)
![Rear with the two locks](rear.jpg)
![Side](side.jpg)
![On the car](car.jpg)

## How it is built

![Layers](exploded.jpg)
![Lid off](open.jpg)

- **Frame**: two standard 40 x 20 aluminium profiles from crossbar to crossbar. Everything bolts to them. Eight bolts clamp them to the crossbars.
- **Computer**: a bought carrier board in a bought die-cast box. A bought heat sink is screwed on the box. Two bought waterproof fans pull air in through the gap between lid and band, along the fins, and blow it out below.
- **Lidar**: stands on a turned foot, held by four screws, on a bridge of 4 mm sheet that is bolted to both rails. The lid carries nothing. The cone around the lidar is part of the lid.
- **Sensors**: each camera and each radar has its own bracket of bent sheet. Changing one takes a few screws and one plug.
- **Lid**: hooks in front, two key locks at the rear. It lifts off over the lidar, then every part and every plug is open to the hand.
- **Car side**: three sockets in the right side of the underside, for power, network and signals.

Made for us: two shells formed from plastic sheet, the cone, the cap, the foot of the lidar and a set of bent sheet brackets. The box gets holes and a flat aluminium block between module and lid. Nothing is cast, and no heat sink is made for us.

## Bought parts in the model

| Part | Type | Still to confirm |
|---|---|---|
| Carrier board | [Seeed reComputer J601](https://www.seeedstudio.com/reComputer-J601-Carrier-Board-for-Jetson-AGX-Thor-p-6937.html), 8 camera inputs, takes T4000 and T5000 | height, place of the plugs, if the camera boards are included |
| Cameras | [e-con STURDeCAM31](https://www.e-consystems.com/camera-modules/sony-isx031-ip69k-gmsl2-hdr-camera.asp), Sony ISX031, IP69K | driver for Jetson Thor. The [Sensing SG3S-ISX031C](https://www.seeedstudio.com/SG3S-ISX031C-GMSL2F-p-6245.html) is on the list of the carrier board and is the second choice |
| Radars | [ZLY CTMRR-130Pro](https://www.zlyradar.com/product/ctmrr-130pro-120m-77ghz-can-fd-adas-corner-radar-sensor/), CAN FD | size, separate addresses, view through the painted shell, approval for the country of use |
| Lidar | [RoboSense Fairy](https://aifitlab.com/products/robosense-fairy-lidar), 75 mm wide, 70 mm high, IP67 | hole pattern, height of the optical centre, side of the plug |
| Box | [Hammond 1550WJ](https://www.newark.com/hammond/1550wjbk/enclosure-instrument-alum-black/dp/05T6385), 275 x 175 x 67 mm, IP66 | inside size against the carrier board |
| Heat sink | [Fischer SK 47](https://www.tme.com/us/en-us/details/sk47-250sa/heatsinks/fischer-elektronik/sk-47-250-sa/), 200 x 40 mm, 250 mm long | number of fins |
| Fans | [San Ace 9WPA1212P4G001](https://products.sanyodenki.com/en/sanace/dc/splash-proof-fan/9WPA1212P4G001/), 120 mm, IP68 | |
| Converter | [12 to 24 V, 10 A, potted, IP67](https://zaitronics.com.au/products/12v-to-24v-10a-dc-dc-boost-converter-voltage-booster-module-ip67) | behaviour while the engine starts |
| Position | [Holybro H-RTK UM982](https://holybro.com/products/h-rtk-unicore-um982) with two antennas | reception below the lid |

The bought carrier board gets the first units running. The boards RK-CAR, RK-PWR and the others in [electronics](../electronics) stay the way to an own board. They would need a new outline for this box.

## Checks

`python check.py` runs all of them, `python check.py --cap` for the base version. Results of 28 December 2026:

| Check | Result |
|---|---|
| Parts inside one another | none |
| Cables | clear of all parts |
| Front and rear cameras | nothing in the picture |
| Side cameras | crossbar only lower than 8 degrees below the horizon, 2 percent of the picture |
| Radars | crossbar only lower than 6 degrees below the horizon |
| Lidar | free all around from 13.5 degrees down to 15.8 up. The lowest 2.3 degrees end on the lid |
| Space taken | 108 litres with lidar, 23 percent of the first design (1080 x 1120 x 390 mm) |
| Heat, T4000 at 90 W | 71 °C at the module plate, limit 75 °C |
| Heat, T5000 at 130 W | 79 °C at the module plate, limit 80 °C |

The roof of the car itself is not in these checks. Heat is for 45 °C outside, sun, a standing car and both fans at full speed. It is a calculation with an assumed number of fins and assumed pressure losses, so take 5 K as the error. The T5000 has almost no reserve in this case. If one fan fails, the T4000 keeps full power and the T5000 has to go down to about 113 W.

## Limits

- The crossbars must stand 590 to 645 mm apart.
- The underside reaches 33 mm below the top of the crossbars. The roof has to be lower than that.
- The base version has no lidar. Distance comes from radar and cameras.
- The radars look through the plastic of the shell. Thickness and paint have to be tuned and measured.

## Not done yet

1. Data and drawings of the bought parts, see the table above.
2. Strength of frame, bridge and clamps for hard braking and a crash, wind load on the lid. Until then the unit stays on the bench.
3. Wiring plan, fuses, earth points and water drains.
4. Drawings, order list, print files and prototype guide for this version.
5. Reading six cameras, four radars and the lidar together on the bought carrier board.

## Files

| File | Content |
|---|---|
| `unit.py` | the model. `python unit.py out.glb` for pictures, `python unit.py --step` for the STEP files |
| `check.py`, `heat.py` | checks and heat calculation |
| `step/` | the parts made for us as STEP files |
