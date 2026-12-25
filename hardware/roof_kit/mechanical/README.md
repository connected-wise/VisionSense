# RK1 compact pod: mechanical design

Status: concept with the corrections from the cooling and strength estimates. Nothing here has been built or tested. There are no drawings.

One housing holds the computer, all sensors and the antennas. Two rails stay on the crossbars. The pod hooks in at the front, drops down at the back and locks with two levers. One cable goes to the car.

![Front](../renders/concept/pod-front.jpg)
![Rear](../renders/concept/pod-rear.jpg)

The two images still show the first version of the pod, before the corrections below.

| Item | Value | Basis |
|---|---|---|
| Body length x width | 420 x 400 mm | CAD |
| Height above the crossbar, with lidar | 296 mm, was 263 mm | CAD |
| Body underside, top of the rails | 42 mm, 40 mm above the crossbar | CAD |
| Lidar optical centre | 259 mm above the crossbar | CAD |
| Mass of the pod | about 15.5 kg, without screws, seals, inside cables and gap pads | CAD volume times density, part masses partly estimated |
| Mass of rails, clamp feet, hooks, stops, levers and catch | about 3.4 kg, tubes 2.3 kg | CAD |
| Sensors | 1 lidar, 5 radars, 6 cameras, 2 antennas | [pod.py](pod/pod.py) |
| Module plate at 50 °C ambient, sun, standing, T4000 / T5000 | 70 / 75 °C, limit 75 / 80 °C | flow network, error about 5 K |

## What changed against the first version

Reasons and numbers are in [cooling.md](pod/cooling.md) (design E) and [strength.md](pod/strength.md).

| Part | Now |
|---|---|
| Air intake | Slot 12 mm high under the dome edge, in front and at both front corners, with mesh. The side louvres are gone |
| Fins | 36 mm high, 5 mm pitch, cover sheet 1 mm above them, side sheets to the fan bay |
| Lid | 10 mm thick |
| Fan bay | Front wall open over 166 x 37 mm. Fans 16 mm behind it, sealed with a shroud. The cover sheet closes the top |
| Lidar support | Four 13 mm posts from the lid to a metal plate. The plate carries a collar with two cooling rings, about 400 cm² in the open air |
| Dome | Corners cut lower, so the lidar rises 9 mm over the body and not 21 mm. The lowest beam passes the dome with 2.6 mm |
| Dome fixing | Eight posts on the sensor pockets |
| Antennas | 13 mm above the cover sheet on ground plates, so that air passes below them |
| Rails | Tube 40 x 40 x 3 mm, 980 mm long, 6061-T6, with eight clamp angles |
| Holding parts | Front hooks with 15° taper and rear stops with 0.5 mm gap on the inner side walls of the rails. Cam levers on the outer side walls. Four 2 mm rubber pads. Lugs under the body, nothing cuts into it |
| Second retention | Spring catch in the middle of the rear edge, on a 30 x 15 mm tie between the rails |
| Camera boards | New positions, board B turned by 90°. 4 mm standoffs on 2 mm shelves |
| RK-CAR | 1.71 mm thick |
| RK-NAV | Jacks on the underside, metal cover on top |

**To fit the pod:** put the front lugs into the hooks with the rear raised by about 4°, push forward, lower the rear until the catch snaps, close both levers. The levers swing up by 105° before they touch the body.

## Checks

Calculated on the CAD solids, not measured:

- No collisions between parts, apart from the lid and fins (one piece) and the cable in its plug.
- Cooling with the geometry of this model: 80 m³/h, margin +5.4 K for T4000 and +5.1 K for T5000. This is the same as design E.
- One fan stopped: the margin is -0.7 and -2.3 K. The firmware must then limit the module to 86 or 115 W.
- Lidar posts with the beam model of strength.py: first mode 218 Hz, safety 3.5 in the shock of the specification. With 12 mm posts the heavier plate leaves 2.7.

## Open

- **Back-draught flaps do not fit.** The fan bay is 46 mm deep and the fan, its 16 mm inlet gap and the grille use all of it.
- **The air around the boards reaches 82 to 86 °C.** Gap pads and an internal fan are not in the CAD. The boards need a check at 75 °C.
- **Shock with a safety of 3 is not met by the rails** (1.5 to 2.6). See strength.md.
- The hooks sit 38 mm further in and the levers 33 mm further out than strength.md assumes. The corner forces and the twist of the tubes must be calculated again.
- The cam shape, the lever safety catch, the spring of the rear catch and the open lever sign are not designed. The sling to the crossbar is not in the CAD.
- The dome edge spans 192 mm over the intake between two posts. Its stiffness was not checked.
- The lugs reach 39 mm below the body. The pod cannot stand flat on a table.
- `cooling.py` and `strength.py` were written for the first version of `pod.py` (commit 31f91ce). They must be adapted before they are run again on this model.

The first enclosure concept (1080 x 1120 mm) was dropped. The files in [cad](cad) that remain are shared helpers: board and sensor models, export and shape tools. The [specification](../spec/spec.yaml) and the documents still describe the first concept and will be updated to the pod.

Build the model:

```bash
cd pod && python pod.py /tmp/pod.glb
```
