# RK1 roof unit, revision F

State, 29 December 2026: the outside is modelled and the view of the sensors is calculated. The parts inside have only been placed as boxes. Drawings, wiring, strength and heat calculation, order list and print files follow. Nothing has been built or tested.

![Front](front.jpg)

This is the shape of the [original pod](../renders/README.md), wider and lower, with the same lidar.

| | Original pod | Revision F |
|---|---|---|
| Width | 400 mm | 500 mm |
| Length | 420 mm | 420 mm |
| Height above the crossbars, with lidar | 296 mm | 271 mm |
| Housing with dome, without lidar | 150 mm high | 142 mm high |
| Cameras | 6 | 8, one more window at the rear end of each side |
| Radar | 4 in the corners, 1 in front | 4 in the corners, the front panel has room for one more |
| Cable | right side | rear, beside the grille |
| Rails | 40 mm high | 25 mm high |

![Rear](rear.jpg)
![On the roof](roof.jpg)
![Car from the front](car.jpg)
![Car from behind](back.jpg)

## What it sees

Six wide cameras of 118 x 92 degrees look to the front, to the rear and four times to the sides, 75 degrees left and right of the front and of the rear. A tele camera of 30 degrees looks to the front, a camera of 60 degrees to the rear.

From 13 m on, two cameras see every direction. The exception is a strip of 1 to 2 degrees on both sides of the front, there it is one camera.

| Hidden from the bumper or the door on | Large SUV, roof at 1.91 m | Mid-size SUV, roof at 1.58 m |
|---|---|---|
| Person of 1.4 m | front 0.2, rear 3.9, sides 2.5 m | front 0, rear 0, sides 1.4 m |
| Object 0.8 m high and 0.3 m wide | front 2.6, rear 7.5, sides 3.1 m | front 0.6, rear 2.3, sides 3.0 m |

- **Lidar**: free down to 23 degrees below the horizon to the front and rear, 20 degrees at the sides and 18 degrees above the corners, as far as the unit itself goes. The roof of the large SUV covers more than that: 18 degrees are left in front and 11.5 at the rear.
- **Limits**: behind a large SUV a low object is hidden up to 7.5 m. The reversing camera of the car has to cover that. The crossbars hide a strip beside the doors.

## Inside

The sealed space is 50 mm high and 1437 cm² in plan. The bought carrier board, the converter, relays, position receiver and network switch fit beside one another in it, placed as boxes with assumed sizes. The heat sink is 300 instead of 222 mm wide and its fins 27 instead of 36 mm high, so the area of the fins stays the same.

## Make it again

```bash
python outside.py unit.glb
```

```bash
python view.py unit.glb big cameras
```

`view.py` also takes `mid` for the smaller car, and `near` or `lidar` instead of `cameras`. Pictures of the unit alone: `python ../renders/scripts/pod_scenes.py front unit.glb front.png 64 1`.
