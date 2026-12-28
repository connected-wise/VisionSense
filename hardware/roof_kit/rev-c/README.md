# Revision C: one unit, four corner radars

State, 28 December 2026: housing, seat of the lidar, mount and cooling exist as a CAD model with checks. The boards inside are block models. The new main board, drawings, wiring and an order list are not done. Nothing has been built or tested.

![Full version](full.jpg)

There is one unit. It leaves the factory with a blank cap or with a lidar on the same seat, and with a T4000 or a T5000 on the same board. Housing, boards, sensors and cables are the same.

| | Base | Full |
|---|---|---|
| Computer | Jetson T4000 | Jetson T5000 |
| On the seat | blank cap | spinning lidar, 16 or 32 lines, 360 degrees |
| Radar | 4, one in each corner, 120 degrees each | the same |
| Cameras | 6: wide to all four sides, tele front and rear | the same |
| Position | GNSS with centimetre corrections, motion sensor | the same |
| Size | 315 x 319 mm, top 197 mm above the crossbars | the same, top 274 mm |
| Weight in the model | 10.1 kg, rails and feet 4.9 kg | 11.0 kg, rails and feet 4.9 kg |

The space it takes, 27 litres with lidar, is about 6 percent of the first design (1080 x 1120 x 390 mm).

![Base version](base.jpg)
![Rear](rear.jpg)
![On the car](car.jpg)

## How it is built

![Layers](exploded.jpg)

- **Body**: one aluminium casting with the four radar pockets, the six camera seats and the belly with three flush sockets for power, network and signals. Seal faces, windows and threads are machined after casting.
- **Radars**: each one sits flush in its corner face behind a rubber seal. Their fields overlap by 30 degrees, so the circle has no gap.
- **Lid**: aluminium plate with fins. It closes the sealed space and takes the heat of the Jetson module. Air enters below the front edge of the cover, runs through the fins and leaves through two fans at the rear.
- **Seat of the lidar**: a turned aluminium column, bolted to the lid from below. The lidar stands on its foot, and four M5 screws hold the foot on the seat. The cover carries nothing. For the base version a cap goes on with the same four screws.
- **Cover**: white plastic, one piece, four small screws at the sides.
- **Mount**: two rails of standard 40 x 40 profile, bolted to the body from below with four M8 screws that do not show. Four feet hold them on the crossbars with one bolt each. The rear feet slide, for crossbars 600 to 800 mm apart. The pod stands at the front end, so no rail is in front of the cameras.

![Inside](open.jpg)

## Checks

`python check.py` runs all of them, `python check.py --cap` for the base version. Results of 28 December 2026:

| Check | Result |
|---|---|
| Parts inside one another | none, 83 parts |
| Front cameras | nothing in the picture |
| Side cameras | crossbar from 12 degrees below the horizon, 8 percent of the picture |
| Rear cameras | rails from 4 degrees below the horizon, crossbar from 8 degrees, 21 to 24 percent of the picture |
| Front radars | free above 12 degrees below the horizon |
| Rear radars | free above 6 degrees below the horizon |
| Lidar | free all around, 15 degrees down to 15 up. The roof of the car itself is not in this check |
| Heat, T4000 at 90 W | 66 °C at the module plate, limit 75 °C |
| Heat, T5000 at 130 W | 73 °C at the module plate, limit 80 °C |

Heat is for 45 °C outside, sun and a standing car, with both fans at half speed. It is a calculation with assumed pressure losses, so take 5 K as the error.

## Limits

- The corner radars see about 40 m. There is no long range radar in front. Far ahead the unit has the tele camera, and in the full version the lidar.
- The base version has no lidar. Distance comes from radar and cameras.
- A lidar with 16 or 32 lines gets few points from small objects far away.
- The GNSS antenna sits under the cover beside the seat. The lidar hides part of its sky towards the front.

## Not done yet

1. Main board with six camera ports, two lanes each. The present RK-CAR brings out only four camera clocks. The power board RK-PWR stays.
2. Radars and lidar: hole patterns and sizes from the drawings of the chosen types. The model uses 96 x 58 x 24 mm for a radar, 103 mm diameter and 76 mm height for the lidar.
3. Four radars on the CAN buses with separate addresses, and their approval for the country of use.
4. Seal grooves, cable paths, vent and earth points in the housing, draft angles for the casting.
5. Strength of seat, rails and feet for hard braking and a crash. Until then the unit stays on the bench.
6. Drawings, order list, print files and prototype guide for this version.

## Files

| File | Content |
|---|---|
| `pod.py` | the model. `python pod.py out.glb` for pictures, `python pod.py --step` for the STEP files |
| `check.py`, `heat.py` | checks and heat calculation |
| `step/` | our own parts as STEP files. Body and cover fit on the bed of a Bambu Lab H2C |
