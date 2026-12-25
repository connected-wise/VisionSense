# RK1 pod: mechanical design

Status: detailed design on paper. Nobody has built or tested it. The model, the part list and the STEP files are ready for a quote from a machine shop. There are no drawings: tolerances and threads are in this file.

One housing holds the computer, all sensors and the antennas. Two rails stay on the crossbars. The pod hooks in at the front, drops down at the back and locks with two levers. One cable goes to the car.

![Front](../renders/concept/pod-front.jpg)
![Rear](../renders/concept/pod-rear.jpg)

The pictures show the earlier concept. The outer shape is the same, but the connector now sits on the right side.

| Item | Value | Limit |
|---|---|---|
| Length x width of the pod | 420 x 400 mm | 420 x 400 mm |
| Height above the crossbars, with lidar | 296 mm | 300 mm |
| Underside of the pod, top of the rails | 42 mm, 40 mm above the crossbars | |
| Pod | 16.74 kg | 17 kg |
| Rails with levers, feet and screws, on the car | 5.20 kg | |
| Centre of mass of the pod (x, y, z) | 2.1, 3.1, 106.5 mm | |
| Part numbers | 73 made, 39 bought. 203 screws in 28 sizes | |

Masses come from volume and density. The masses of boards, module, fans and cables are partly estimated.

## Files

| File | Content |
|---|---|
| [pod/parts.csv](pod/parts.csv) | All parts: number, quantity, material, process, finish, mass, maker, order code. Screws with torque and thread lock |
| [pod/step](pod/step) | `RK1-000` is the pod with rails. One file for every machined, turned, bent or formed part. `RK1-114` holds all eight caps, their tops differ |
| [pod/pod.py](pod/pod.py) | Builds the model and holds the assembly order. The parts are in `body.py`, `top.py`, `inside.py`, `mounts.py`, `hold.py`, `harness.py`, sizes in `dims.py`, screws in `hardware.py` |
| [cable](cable/README.md) | Wires, plugs and the cable to the car |
| [pod/check.py](pod/check.py) | Recomputes collisions, gaps, views, sealing, water, screws, tool access, ways in and out, masses. Ends with an error when a limit is broken |
| [pod/cooling.md](pod/cooling.md), [pod/strength.md](pod/strength.md) | Heat and load estimates |

```bash
cd pod
python pod.py pod.glb --step     # model for renderings, step/ and parts.csv
python check.py                  # about 4 minutes
```

## Design

| Part | How it is made |
|---|---|
| Housing RK1-101 | Milled from a block 422 x 402 x 142 mm, 4 mm walls, 3 mm above the lid level. Inner corners R6, made for a 12 mm cutter. The room below the lid land needs a T-slot cutter, 60 mm with a 16 mm neck. Bosses, raised floors for the gap pads and the lugs are part of the block |
| Lid RK1-102 | 10 mm plate with 45 fins, 36 mm high, 1.6 mm thick, 5 mm pitch. Pedestal above the module. Cord seal 3 mm in a groove. 22 screws M4, one every 57 mm along the edge |
| Dry and wet areas | Boards, camera wells and connector are dry. Radar pockets, fan bay, fins and the space below the dome get wet. Ten drains of 6 mm lead out through the floor. All cables between the areas pass sealed glands M12 or M16 |
| Membrane | M12 x 1.5, in the wall behind radar R3, out of the spray |
| Radars | On a sheet carrier with a rubber pad below. Two screws from above, below the dome. The radar comes straight out to the front. Gap to the pocket 1 mm (R0: 3 mm at the ends), no cover in front of the face |
| Cameras | Each in its own well with a holder that sets the tilt (4, 0 and 12 degrees). Window 31.4 x 31.4 x 2 mm glued in with a 0.3 mm gap. A foam ring keeps stray light off the lens |
| Lidar | On plate RK1-105, held by four posts. The four plate screws are free beside the lidar. RK-NAV hangs in a sealed cup below the plate |
| Dome RK1-110 | Thermoformed ASA, 3 mm wall, 2 degrees draft at the skirt. Eight screws in dimples below flush caps. No screw shows on the front and the left side, on the right side only the four of the connector |
| Intake mesh RK1-111 | Frame with two screws. It lifts out for cleaning after the dome |
| Fans | Behind the rear grille, in a shroud, with plugs in the trough below. Four screws through the grille, four inside |
| Clamping | Front hooks with 15 degrees taper. Cam levers push down with 1,200 N each and stand 8 degrees behind their dead centre. A spring catch locks each lever. The open lever stands up by 60 degrees and shows its orange side |
| Second hold | Spring catch in the middle of the rear edge. Sling with at most 20 mm slack |
| Insulation from the car | POM liners at hooks and stops, laminate below the steel caps of the toes and at the rear tie, rubber pads. The clamp feet stay metal on metal, see strength.md |

## Assembly

`check.py` tests each step: room for the driver at every screw, and a free way for the parts that come out in service.

| Step | What goes in |
|---:|---|
| 0 | Rails on the car |
| 1 | Housing with windows, connector, cable glands, membrane, inserts, shoes |
| 2 | RK-PWR and its pads, slid in below the land |
| 3 | RK-NET, its pads and its spacer |
| 4 | Pads and drive, RK-CAR without the module |
| 5 | Module on RK-CAR |
| 6 | Shelves of the camera boards, inside fan |
| 7 | Camera boards |
| 8 | Flat cables, wires, coax down to the wells |
| 9 | Cameras in their holders, from above |
| 10 | Lid with seal, gel and pads |
| 11 | Fans with shroud and grille, from behind |
| 12 | Spacers, cover sheet, lidar posts |
| 13 | Radars on their carriers, from outside |
| 14 | Caps of the camera wells |
| 15 | Dome posts, mesh, antennas, RK-NAV with its cup on the lidar plate |
| 16 | Lidar on its plate, plate on the posts |
| 17 | Dome, screws, caps |
| 18 | Pod on the rails, cable, sling |

Notes:

- RK-PWR slides 27 mm to the rear below the land of the lid. Its plugs go in before RK-CAR. One corner is covered by the land: a hexagon spacer M3 x 25 holds it instead of a screw.
- The middle post of RK-CAR stands 10.5 mm in front of the plug J2 of RK-PWR. The two middle contacts of J2 stay empty, see "Open".
- The lid screws are tightened crosswise to 2 Nm and again after 24 hours.
- Stainless screws in aluminium get thread lock or paste. Wet places use A4.
- The lugs reach 39 mm below the floor. The pod needs a cradle on the bench and in transport.

## On the car

1. Put the front lugs into the hooks with the rear raised by about 6 degrees. Push forward.
2. Lower the rear until the catch snaps.
3. Close both levers until their catches snap.
4. Hook in the sling.
5. Plug in the cable.

To take it off: cable, sling, levers, then pull the release tab at the rear, lift the rear by about 6 degrees, pull back by 22 mm and lift.

## Service

| Job | Steps |
|---|---|
| Clean the intake mesh | 8 caps and dome screws, dome up over the lidar, 2 screws, mesh out |
| Camera | Dome off, cap (4 screws), plug, 2 screws, camera 1.3 mm back and up. The boards stay |
| Radar | Dome off, 2 screws from above, radar out to the front, plug |
| Fan | Grille (4 screws), 4 inner screws, fan out to the rear, plug. The pod stays on the car |
| Lidar | Dome off, cable open, 4 screws, plate up with lidar and RK-NAV |
| Boards | Dome, lidar plate, antennas, cover sheet, 22 lid screws, lid up. New cord seal and gel |

## Fits and tolerances

General: ISO 2768-mK. The values below matter for the function.

| Place | Value |
|---|---|
| Land for the lid | flat within 0.1 mm, Ra 1.6, no coating steps |
| Groove for the cord | 3.6 ±0.05 mm wide, 2.3 ±0.05 mm deep, cord 3.0 mm, pressed by 23 % |
| Pedestal of the lid to the seal face | ±0.1 mm. Gel gap 0.6 mm at nominal height. Measure the real gap on the first unit |
| Raised floors for the gap pads | ±0.1 mm to the board bosses |
| Seat of a window | flat within 0.05 mm, glue gap 0.3 ±0.1 mm |
| Seat of a camera holder | 0.1 mm to the window, pin 3 h8 in a slot. The rest is calibration |
| Hook liner | 1.0 mm POM on taper, stop and sides. Lug 26 mm in a channel of 26.4 mm |
| Distance between the inner sides of the rails | 200 ±0.3 mm, set with the rear tie before the feet are tightened |
| Gap behind the rear lugs | 0.5 mm, +0.3 / -0.2 |
| Shoe of the lever | Shims below the laminate in steps of 0.1 mm until the lever closes with the wanted force |
| Dome | 3 mm after forming, 2.5 mm or more at the corners. Trim edge ±0.5 mm. The nearest part inside is 1.5 mm away or more |
| Edge of the dome over the intake | 12 mm above the seam strip, ±1 mm |

### Threads in the housing

The STEP files show core holes. Depth is the depth of the core hole.

| Thread | Count | Depth (mm) | For |
|---|---:|---:|---|
| M2 | 4 | 9 | RK-CAR |
| M2.5 | 5 + 12 | 8 | RK-NET, camera holders |
| M3 | 8, 8 | 8, 9 | RK-PWR, camera shelves |
| M3 | 10, 24 | 7, 10 | cable tie bases, caps of the camera wells |
| M3 | 4, 2 | 7, 8 | connector, intake mesh |
| M4 | 22, 5, 4 | 9, 10, 10.5 | lid, fan shroud, inside fan |
| M5 | 4, 1 | 9.5, 8 | dome posts, earth stud |
| M12 x 1.5 | 6 | through | glands of the radars, membrane |
| M16 x 1.5 | 1 | through | gland of the fans |
| Hole 3 H7 | 6 | 6 | pins of the camera holders |
| Hole 2.7 | 1 | 9 | stud of RK-CAR below the SFP cage |

### Gap pads

| Pad | Size (mm) | Pressed (mm) | Order (mm) | Between |
|---|---|---:|---:|---|
| P1, P2, P3 | 27 x 26, 19 x 28.5, 11.5 x 26.5 | 1.5, 3, 2 | 2, 4, 2.5 | floor and RK-CAR |
| P4, P5 | 11 x 35, 7 x 7 | 2, 2 | 2.5, 2.5 | lid and RK-CAR |
| P6, P7, P8 | 26 x 26, 24 x 26, 30.5 x 17 | 3, 3, 2 | 4, 4, 2.5 | floor and RK-NET |
| P9 | 2 pieces 26 x 18 | 4 | 5 | shelves and RK-CAM4 |
| P10, P11, P12 | 80 x 60, 36 x 24, 24 x 15 | 2 | 2.5 | floor and RK-PWR |
| P13 | 2 pieces 23 x 17 | 1 | 1.5 | RK-NAV, cover and lidar plate |
| P14 | 4 x 4 | 1 | 1.5 | lid and U11 of RK-CAR |
| Drive | 70 x 22 below, 66 x 21 above | 2.1, 1.5 | 2.5, 2 | floor, drive and RK-CAR |

## Checks

Geometry only, calculated by `check.py` on this model. 169 checks passed, 0 failed.

| Check | Result |
|---|---|
| Collisions between parts of more than 0.5 mm³ | none, 338 parts with the crossbars |
| Lidar, lowest beam at -22 degrees | 2.6 mm above the dome |
| Cameras C1, C5 | the pod is not in the image |
| Cameras C0, C2, C3, C4 | the pod covers 2.5, 4.6, 4.5, 2.7 % of the image, all in the corners, more than 59 degrees off the axis |
| Radars | no part of the pod in the field of view, no cover in front |
| Dry space | 6.12 l free air, closed. Thinnest wall to the wet side 2.5 mm |
| Water below the dome | 9.2 ml stay, all drains open |
| Dome wall | 99.6 % of the area has 2.8 mm or more |
| Coax of the cameras | bend radius 30 mm, limit 26 mm |
| Flat cables | bend radius 2.05 mm, limit 2 mm |
| Tool access | a straight key or a ball end key reaches all 203 screws |
| Way of the pod off the rails | rear up 6 degrees, 22 mm back, up: free |

## Open

**Must be settled before parts are ordered**

- **J2 of RK-PWR and the middle post of RK-CAR.** The post stands in front of the plug. Only the four outer contacts of J2 can get wires. The [cable list](cable/README.md) already works with four. The current per contact (5.5 A at 11 A) must be confirmed for RK-PWR, and the real length of the plug must be measured.
- **Hole patterns that are not at hand:** lidar base (M3 from below), radars, antennas (M4), camera module. The plates carry no holes for them yet.
- **Not chosen:** camera module, angled plugs of the radars and cameras, cable glands, fan plugs, T-bolts, sling. Their sizes in the model are estimates. See the rows with the basis OPEN in parts.csv.
- **T-slot of the crossbar:** 22 mm opening assumed. The nuts of the feet follow the bar of the car.

**Calculations that belong to older geometry**

- strength.md was made before the shoe, the front pads and the levers got their present shape. The front pads moved back by 12 mm, so that the pod can turn in its hooks. The foam on the drive has 1.5 mm here and 2.5 mm there. The edge of the steel cap ends 2.2 mm beside the contact of the cam. The finite element runs of the toes, lugs and floor must be repeated on this model.
- cooling.md was made with the housing before this step. `cooling.py` stops with an error on this model: it reads the seats of the lidar posts in the lid as holes above the module. The seats must count as metal there. A trial run with that change, not kept here, gave plate temperatures within 0.2 K of cooling.md, except with both fans stopped.

**Known limits**

- **The rails weigh 5.20 kg.** Steel lever bases, screws and T-bolts make up the difference to the first estimate of 3.4 kg.
- The ends of the rails are in the view of cameras C0 and C4 (10 % of the image) and of radar R0. This has no limit yet.
- The lever force, the spring of the rear catch and the friction that holds the open lever need samples.
- Water: about 9.2 ml stay in corners below the dome after rain, none of it at a seal. The pod was not sprayed.
- Boards, inner cables and the camera boards need the lid off. That is a workshop job.

`cad` holds helpers: board models, sensor models, export and shape tools.
