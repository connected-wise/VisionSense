# RK1 pod: mechanical design

Status: detailed design on paper. Nobody has built or tested it. The model, the part list, the STEP files and the drawings are ready for a quote from a machine shop. Parts can be ordered when the points under "Open" are settled.

One housing holds the computer, all sensors and the antennas. Two rails stay on the crossbars. The pod hooks in at the front, drops down at the back and locks with two levers. One cable goes to the car.

![Front](../renders/pod-front.jpg)
![Rear](../renders/pod-rear.jpg)

Rendered from the CAD model. More pictures: [renders](../renders/README.md).

| Item | Value | Limit |
|---|---|---|
| Length x width of the pod | 420 x 400 mm | 420 x 400 mm |
| Height above the crossbars, with lidar | 296 mm | 300 mm |
| Underside of the pod, top of the rails | 42 mm, 40 mm above the crossbars | |
| Distance of the crossbars | 600 to 940 mm, no drilling on the car. At 940 mm the clamps end flush with the rails | 600 to 940 mm |
| Pod | 17.10 kg, plus about 0.25 kg that is not in the model | 17 kg is the target. Strength is calculated with 18 kg |
| Rails with levers, clamps and screws, on the car | 5.11 kg | |
| Centre of mass of the pod (x, y, z) | 2.6, 3.1, 105.9 mm | |
| Part numbers | 122 without screws, 34 kinds of screws. The pod on the car has 206 screws in 28 sizes, the grips have 8 more | |

Masses come from volume and density. The masses of boards, module, fans and cables are partly estimated. Glue, thread lock, ties and the inner wires count as 0.25 kg (estimate). **The pod misses the target of 17 kg by about 0.35 kg.** The extra metal is in longer thread bosses, corner radii for the cutters and threads for the grips.

## Files

| File | Content |
|---|---|
| [drawings](drawings/README.md) | 33 sheets with dimensions and tolerances, as [one PDF](drawings/RK1-drawings.pdf) and as SVG |
| [pod/parts.csv](pod/parts.csv) | All parts: number, quantity, material, process, finish, mass, maker, order code. Screws with torque and thread lock |
| [pod/step](pod/step) | `RK1-000` is the pod with rails, simplified. One exact file for every machined, turned, bent or formed part. `RK1-114` holds all eight caps, their tops differ |
| [pod/pod.py](pod/pod.py) | Builds the model and holds the assembly order. The parts are in `body.py`, `top.py`, `inside.py`, `mounts.py`, `hold.py`, `harness.py`, sizes in `dims.py`, screws in `hardware.py` |
| [cable](cable/README.md) | Wires, plugs and the cable to the car |
| [pod/check.py](pod/check.py) | Recomputes collisions, gaps, views, sealing, water, reach of the cutters, screws, tool access, ways in and out, crossbar distances, masses. Ends with an error when a limit is broken. [cutters.py](pod/cutters.py) holds the cutters |
| [pod/cooling.md](pod/cooling.md), [pod/strength.md](pod/strength.md) | Heat and load estimates |

```bash
cd pod
python pod.py pod.glb --step     # model for renderings, step/ and parts.csv
python check.py                  # about 6 minutes
```

## Design

| Part | How it is made |
|---|---|
| Housing RK1-101 | Milled from a block 422 x 402 x 142 mm, 4 mm walls, 3 mm above the lid level. Below the lid land the sealed space has four heights: z 46, 60, 74 and 85. Corners R6 low down, R14 to R30 where only a T-slot cutter reaches. Bosses, raised floors for the gap pads and the lugs are part of the block |
| Lid RK1-102 | 10 mm plate with 45 fins, 36 mm high, 1.6 mm thick, 5 mm pitch. Pedestal above the module. Cord seal 3 mm in a groove. 22 screws M4 along the edge, 68 mm apart at most |
| Dry and wet areas | Boards, camera wells and connector are dry. Radar pockets, fan bay, fins and the space below the dome get wet. Ten drains of 6 mm lead out through the floor, six slots of 16 x 4.5 mm at lid level through the side walls. All cables between the areas pass sealed glands M12 or M16 |
| Membrane | M12 x 1.5, in the wall behind radar R3, out of the spray |
| Radars | On a sheet carrier with a rubber pad below. Two screws from above, below the dome. The radar comes straight out to the front. Gap to the pocket 1 mm (R0: 3 mm at the ends), no cover in front of the face. The sheath of the cable ends behind the gland, four single wires with 40 mm of slack go to the plug |
| Cameras | Each in its own well with a holder that sets the tilt (4, 0 and 12 degrees). The spring RK1-148 presses the camera against two hard faces: the frame in front and the tray below. Window 33.8 x 33.8 x 2 mm with a black print on the inner face, glued in with a 0.3 mm gap. A foam ring keeps stray light off the lens |
| Lidar | On plate RK1-105, held by four posts. The four plate screws are free beside the lidar. RK-NAV hangs in a sealed cup below the plate |
| Dome RK1-110 | Thermoformed ASA, 3 mm wall, 2 degrees draft at the skirt. Eight screws in dimples with 5 degrees draft below flush caps. No screw shows on the front and the left side except the two plugs of the grip threads, on the right side also the four of the connector |
| Intake mesh RK1-111 | Frame with two screws. It lifts out for cleaning after the dome |
| Fans | Behind the rear grille, in a shroud, with plugs in the trough below. Four screws through the grille, four inside |
| Rails | Tube 40 x 40 x 3 mm. Clamps RK1-202 go over the rail and slide to the crossbars. No hole is drilled for the distance |
| Clamping | Front hooks with 15 degrees taper. The left hook guides the pod, the right one has 1 mm more play on each side. Cam levers push down with 1,200 N each and stand 8 degrees behind their dead centre. A spring catch locks each lever. The open lever stands up by 60 degrees and shows its orange side |
| Second hold | Spring catch in the middle of the rear edge. Sling with a slide buckle, slack 20 mm at most |
| Grips | Two carrying grips RK1-226 with bow handles, on two threads M8 in each side wall. Only on the pod while it is carried. Four holes for shackles, for a hoist |
| Insulation from the car | POM liners at hooks and stops, laminate below the steel caps of the toes and at the rear tie, rubber pads. The clamps stay metal on metal, see strength.md |

### What the parts that are not chosen yet must meet

| Part | Demand | Why |
|---|---|---|
| Lens of C0, C2, C3, C4 | Entrance pupil at most **5 mm behind the front of the lens** and 0.5 mm off its axis. Barrel 15.2 mm or less at the front | The windows are made for it. A deeper pupil sees the edge of the window |
| Camera module | 25.4 mm square. Its front face and its underside must bear 15 N from the spring | Final way of fixing follows the module. Its own threads are better if it has them |
| Radar plugs | Angled, 17 x 24 x 16 mm at most, wires out at the side, their bend radius 6 mm | Room behind the radar |
| Plugs at RK-NAV | Angled SMA, 13 mm high at most | A straight plug needs 44.6 mm below the board, there are 31.4 mm |

## Assembly

`check.py` tests each step: room for the driver at every screw, and a free way for the parts that come out in service.

**Before step 1, on the bench: the harness of the lid.** Lead the lidar cable (W7 and W8) and the cable of RK-NAV (W11) through the glands of the lid, nuts loose. Fit their lower plugs only then: they do not pass a gland.

| Step | What goes in |
|---:|---|
| 0 | Rails on the car, see "First time on a car" |
| 1 | Housing with windows, connector, cable glands, membrane, inserts, shoes, stud below RK-NET, bases for cable ties, plugs in the grip threads |
| 2 | Lid on the bench beside the housing, its three cables in the loose glands. RK-PWR and its pads, slid in below the land. All its plugs, also J5 for the lidar |
| 3 | RK-NET with its pads on its spacer and its stud. **Three screws loose.** Plugs J2 (lidar) and J7 (RK-NAV) from the lid |
| 4 | Pads and drive. **Both flat cables into the underside of RK-CAR.** RK-CAR without the module, mated with RK-NET, then tightened. Then the three screws of RK-NET |
| 5 | Module on RK-CAR. Its screws come with the module, they are not in the model |
| 6 | Shelves of the camera boards, inside fan |
| 7 | Camera boards |
| 8 | Flat cables on the camera boards, wires, coax down to the wells |
| 9 | Cameras in their holders, from above |
| 10 | Measure the gel gap, see below. Lid with seal, gel and pads. Pull its three cables up through the loose glands while it goes down. Lid screws, then the gland nuts from above. Then the six caps of step 14, for the leak test |
| 11 | Fans with shroud and grille, from behind |
| 12 | Spacers, cover sheet, lidar posts |
| 13 | Radars on their carriers, from outside |
| 14 | Caps of the camera wells. For leak test 1 they go on right after the lid in step 10 and stay on, because the wells belong to the dry space |
| 15 | Dome posts, mesh, antennas, RK-NAV with its cup on the lidar plate |
| 16 | Lidar on its plate, plate on the posts |
| 17 | Dome, screws, caps |
| 18 | Pod on the rails, cable, sling |

Notes:

- RK-PWR slides 27 mm to the rear below the land of the lid. One corner is covered by the land: a hexagon spacer M3 x 20 holds it instead of a screw.
- The screw of RK-NET at x 21.7, y 50.3 would lie below RK-CAR. A stud M2.5 stands there and only guides the board. The other three screws hold it.
- The middle post of RK-CAR stands 10.5 mm in front of the plug J2 of RK-PWR. The two middle contacts of J2 stay empty. Four contacts carry 5.5 A each at 11 A.
- The lid screws are tightened crosswise to 2 Nm and again after 24 hours.
- Stainless screws in aluminium get thread lock or paste. Wet places use A4.
- The lugs reach 39 mm below the floor. The pod needs a cradle on the bench and in transport. The cradle is not designed.
- The three cables of the lid have 150 mm of extra length. It lies as one flat loop between the cover sheet and the dome, at the left edge (x -110 to 0, y 100 to 170). To lift the lid, loosen the gland nuts first.

### Gel gap above the module, in every unit

Nominal 1.0 mm, up to 0.8 mm more or less when all tolerances add up (assumed values).

1. Put three small balls of soft putty on the plate of the module. Lay on the lid without the cord, tighten four screws, take it off, measure the putty.
2. Above 1.5 mm: glue the shim plate RK1-150 (0.5 mm) to the pedestal with the same gel.
3. 0.4 to 1.5 mm: go on. Below 0.4 mm: do not close the lid. Mill the pedestal or find the wrong part.

### Shoes and force of the levers

- The cam is 0.21 mm away from the shoe in the model. Shims RK1-149 of 0.05, 0.1 and 0.2 mm below the laminate of the shoe set the force. 0.05 mm changes it by about 250 N (from the assumed stiffness in strength.md).
- Target 1,200 N down for each lever. **Measure it:** once for each lever with a load cell of 5 kN on a block that stands in for the toe. Read at the same time with a spring scale the pull at the end of the arm when it passes its highest point. On the pod compare this pull.
- Check the pull again after the first day, after 1,000 km and then every three months (proposal). The liners creep, and nobody has measured how much. Add 0.05 mm when the pull has fallen by a fifth.

### Cameras after assembly

Calibrate. Then shake and heat one unit (test plan) and calibrate again. If a camera has moved by more than 5 pixels, the spring is not enough and the module needs its own screws. Look at the two screws M2 x 3 of each spring: they must not stand out of the frame towards the camera, 0.2 mm remain.

## First time on a car

1. Slide the clamps RK1-202 and the T-bolts on the rails to the distance of the crossbars, 600 to 940 mm. Screw the rear tie between the rails.
2. Lay the rails on the crossbars and the setting gauge RK1-224 into both front hooks, against their stops. It sets the rail distance of 200 ±0.3 mm and brings both hooks to the same x.
3. Tighten the eight nuts of the clamps crosswise to 4 Nm. Take the gauge out. It must come out by hand.
4. Fit the pod, close the levers. Measure the gap behind both rear lugs with a feeler gauge. Set 0.5 ±0.1 mm with the shims RK1-228 behind the liners.
5. Put the cable clamps into the two rivet nuts beside the rear crossbar: x -390 and -458 at 600 mm, -322 and -458 at 760 mm, -322 and -390 at 940 mm.

## On the car

**Two persons and a hoist, or three persons,** until a trial has shown that two are enough. The pod weighs more than the NIOSH method allows for two at this height, see the [installation guide](../docs/installation-guide.md). Screw on the two grips RK1-226 first (4 screws M8, 10 Nm). For a hoist use four shackles in their upper holes and long slings or a spreader that keep off the dome.

1. **Pod.** Put the front lugs into the hooks with the rear raised by about 6 degrees. Push forward. Lower the rear until the catch snaps.
2. **Two levers.** Close both until their catches snap.
3. **Sling.** Hook it in and pull the slide buckle tight.
4. **Cable.** Plug it in.

Then take off the grips and close their threads with the plug screws RK1-337, 5 Nm (our choice, not calculated).

To take it off: grips on, cable, sling, levers, then push the release tab at the rear down and hold it, lift the rear by about 6 degrees, pull back by 22 mm and lift.

## Service

Times are estimates for a trained person, nobody has tried them. The last four jobs are workshop jobs with the pod in its cradle.

| Job | Steps | Parts that must be new | Time |
|---|---|---|---:|
| Clean the intake mesh | 8 caps and dome screws, dome up over the lidar, 2 screws, mesh out | none | 15 min |
| Camera | Dome off, cap (4 screws), plug, 2 screws, camera 1.3 mm back and up. Front cameras C0 and C1: take out the intake mesh first (2 screws), it covers a screw of each cap. The boards stay. Calibrate | none | 30 min and calibration |
| Radar | Dome off, 2 screws from above, radar 40 mm out to the front, plug | none | 25 min |
| Fan | Grille (4 screws), 4 inner screws, fan out to the rear, plug. The pod stays on the car | none | 15 min |
| Lidar | Dome off, cable open, 4 screws, plate up with lidar and RK-NAV | none | 30 min |
| Lid open | Dome, lidar plate, antennas, mesh, six well caps, cover sheet, gland nuts loose, 22 screws, lid up and beside the housing | cord seal, gel, pads P4, P5, P14 | 1 h, back 1.5 h |
| Module | Lid open, screws of the module, module up | as above, pads of the module | 3 h |
| **SSD** | Module out as in the row above, camera boards with shelves, inside fan, plugs, 4 screws M2 (RK1-503) and the middle screw M2.5 (RK1-504), RK-CAR up. The drive lies below it. Way back: loosen the three screws of RK-NET first, as in steps 3 and 4 | as above, pads P1 to P3 and of the drive | 4.5 h |
| RK-NET | As SSD, then 3 screws and the plugs of RK-NET | as SSD, pads P6 to P8 | 5 h |
| RK-PWR | As SSD, then battery lugs, plugs, 7 screws and a spacer, board to the front and up. RK-NET can stay | as SSD, pads P10 to P12 | 5 h |

A drive that is changed often should not sit here. Use the network for recordings, or an external drive in the car.

## Fits and tolerances

General: ISO 2768-mK. The values below matter for the function. The [drawings](drawings/README.md) hold all of them.

| Place | Value |
|---|---|
| Land for the lid | flat within 0.1 mm, Ra 1.6, no coating steps |
| Groove for the cord | 3.6 ±0.05 mm wide, 2.3 ±0.05 mm deep, cord 3.0 mm, pressed by 23 % |
| Pedestal of the lid to the seal face | ±0.1 mm. Gel gap 1.0 mm at nominal height, measured in every unit |
| Raised floors for the gap pads | ±0.1 mm to the board bosses |
| Seat of a window | flat within 0.05 mm, glue gap 0.3 ±0.1 mm |
| Seat of a camera holder | 0.1 mm to the window, pin 3 h8 in a slot. The rest is calibration |
| Hook liner | 1.0 mm POM on taper, stop and sides. Left lug 26 mm, right lug 24 mm, both in a channel of 26.4 mm |
| Distance between the inner sides of the rails | 200 ±0.3 mm, set with gauge and rear tie |
| Gap behind the rear lugs | 0.5 ±0.1 mm, set with shims |
| Shoe of the lever | Shims in steps of 0.05 mm |
| Dome | 3 mm after forming, 2.5 mm or more at the corners. Dimples: 5 degrees draft, R2 at both edges. **Ask the forming shop for a sample and measure the wall in the dimples**, a hand formula gives about 1.2 mm for walls without draft. Trim edge ±0.5 mm. The nearest part inside is 1.5 mm away or more |
| Edge of the dome over the intake | 12 mm above the seam strip, ±1 mm |

### Threads in the housing

The STEP files show core holes with a flat bottom. Depth is the depth of the core hole. Threads from a wet side keep 2 mm of metal or more towards the dry space, measured behind the tip of the drill. The threads in the floor keep 2 mm below a flat hole bottom: drill them with a flat end.

| Thread | Count | Depth (mm) | For |
|---|---:|---:|---|
| M2 | 4 | 9 | RK-CAR |
| M2.5 | 5 + 12 | 8 | RK-NET with its stud, camera holders |
| M3 | 8, 8 | 8, 9 | RK-PWR, camera shelves |
| M3 | 10, 24 | 7, 10 | cable tie bases, caps of the camera wells |
| M3 | 4, 2 | 8.5, 8 | connector, intake mesh |
| M4 | 22, 5, 4 | 8, 8.9, 10.5 | lid, fan shroud, inside fan |
| M5 | 4, 1 | 9.5, 8 | dome posts, earth stud |
| M8 | 4 | 17 | carrying grips, in the side walls |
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

Geometry only, calculated by `check.py` on this model. 207 checks passed, 0 failed.

| Check | Result |
|---|---|
| Collisions between parts of more than 0.5 mm³ | none, 343 parts with the crossbars |
| Lidar, lowest beam at -22 degrees | 2.6 mm above the dome, limit 2 mm |
| Cameras C1, C5 | the pod is not in the image. Free up to 19 degrees off the axis, 15 are needed |
| Cameras C0, C2, C3, C4 | the pod covers 0.2, 2.8, 2.6, 0.9 % of the image, all in the corners, more than 59 degrees off the axis. Worst of five places of the pupil, 5 mm deep and 0.5 mm off the axis |
| Radars | no part of the pod in the field of view, no cover in front |
| Dry space | 6.00 l free air, closed, also without the screws of the lid, the connector and the well caps. Thinnest wall to the wet side 2.5 mm |
| Metal between threads from a wet side and the dry space | 2.0 mm or more behind the tip of the drill |
| Thinnest place of the floor, below the threads | 2.0 mm with flat hole bottoms |
| Reach of the cutters in the dry space | 6.8 cm³ of 5,982 are not reached, largest place 0.5 cm³. It stays as metal, no part needs that room |
| Water below the dome | 9.7 ml stay on level ground, 11.3 to 14.7 ml with the car tilted by 5 degrees. All drains open |
| Dome wall | 99.6 % of the area has 2.8 mm or more in the model |
| Coax of the cameras | bend radius 30 mm, limit 26 mm. 1.6 mm or more beside every other part |
| Flat cables | bend radius 2.05 mm, limit 2 mm |
| Single wires of the radars | bend radius 6 mm, 25 mm to spare with the radar 40 mm out |
| Tool access | a straight key or a ball end key reaches all 206 screws |
| Crossbars at 600, 760 and 940 mm | clamps, cable, sling and rails do not touch each other or the pod |
| Way of the pod off the rails | rear up 6 degrees, 22 mm back, up: free |

## Open

**Must be settled before parts are ordered**

- **Hole patterns that are not at hand:** lidar base (M3 from below), radars, antennas (M4), camera module. The plates carry no holes for them yet.
- **Not chosen:** camera module with its lens, angled plugs of the radars and cameras, cable glands, fan plugs, T-bolts, sling with buckle, handles. Their sizes in the model are estimates. See the rows with the basis OPEN in parts.csv, and the demands above.
- **Plug J2 of RK-PWR:** measure the real length of the plug at the post of RK-CAR.
- **T-slot of the crossbar:** 22 mm opening assumed. The nuts of the clamps follow the bar of the car.
- **Reach of the cutters:** show the 3D file to a machine shop. The check uses 12 mm mills tilted up to 45 degrees and T-slot cutters. Four bosses of RK-PWR and one of RK-NET lie below the land and need a right angle drilling head.
- **Stop pin of the lever, RK1-DR-07 sheet 5:** the height of its hole has only the general tolerance. The angle behind dead centre can change by up to about 0.9 of 8 degrees (calculated). Before the release give this hole a position tolerance of 0.1 mm to the hole of the lever pin.
- **The transport cradle** is not designed.

**Known limits**

- **Mass.** About 17.35 kg with everything that is not drawn, target 17 kg. The rails weigh 5.11 kg.
- **The lidar hides 11.9 % of the sky above 10 degrees from both GNSS antennas**, up to 56 degrees elevation and 58 degrees wide at 30 degrees. The accuracy of heading in the RK-NAV document is for open sky. Test the heading with the lidar in place.
- The ends of the rails are in the view of cameras C0 and C4 (10 to 11 % of the image) and of radar R0 (8 %). This has no limit yet.
- The lever force, the spring of the rear catch, the spring of the cameras and the friction that holds the open lever need samples.
- The edge of the steel cap ends 2.2 mm beside the contact of the cam.
- The clamps hold the pod in a crash with a safety of only 1.1 against sliding at 4 Nm. 6 Nm give 1.7, if the slot of the bar allows it, see strength.md. The sling is the second hold.
- Water: up to 15 ml can stay in small pools below the dome and in the pockets. The pod was not sprayed.
- Boards, inner cables, SSD and camera boards need the lid off. That is a workshop job.

`cad` holds helpers: board models, sensor models, export and shape tools.
