# Print files for the Bambu Lab H2C

Ready plates for the prototype: a fit model of the whole pod (C1), the printed parts of the working pod (C2) and five plates of test prints (T). Materials, temperatures and rules are in [settings.md](settings.md).

**Nothing was printed, and no file was opened in Bambu Studio.** All checks here are calculations on the files.

**Before you print, run `check_print.py`.** The files here come from the CAD state of 2026-12-26, 02:45 UTC. The CAD is not released yet and can still move. The check names every part that has changed. Then build the files again, see [Run it again after a CAD change](#run-it-again-after-a-cad-change).

| Stage | For | Never |
|---|---|---|
| C1 fit model | Standing on a table or on the crossbars of a parked car. Shows sizes, plugs, cable bends and the order of assembly | Never drive with it. Never leave it on a car alone or in wind. It keeps no water out |
| C2 working pod | Bench, parked car, slow private ground with the sling hooked in, see [../frame/README.md](../frame/README.md) | No printed part carries a road load. Lid, base plate, rails, hooks, levers, catch and sling are metal |

![C1 put together](pictures/C1-together.jpg)

## How much

<!-- table sums -->
| Stage | Plates | Pieces | PETG (kg) | PLA (kg) | ASA (kg) | Hours |
|---|---:|---:|---:|---:|---:|---:|
| T test print | 5 | 15 | 0.04 |  | 0.35 | 17 |
| C1 fit model | 23 | 236 | 5.09 | 1.11 |  | 154 |
| C2 working pod | 7 | 20 |  |  | 1.74 | 85 |
<!-- end sums -->

Grams contain support and brim. **Grams and hours are an estimate** with PrusaSlicer and a printer profile made from the H2C numbers in [printer.py](printer.py) ([slicer.py](slicer.py)). The real numbers come from Bambu Studio. Order 20 % more filament for failed prints.

Two ways to save:

- **Buy the two rail tubes, that is the normal way.** Two square aluminium tubes 40 x 40 x 3 mm, 980 mm long, line `R-TUBE-C1` of the [order list](../../bom/order-stage-c.csv), holes as in the drawing of the rails. Then skip plates C1-22 and C1-23. That saves 20 hours and 1.0 kg PETG, and it is stiffer. Printed tubes stand 305 mm high on a foot of 40 mm. They are the riskiest print of C1.
- Skip dummies when the real part is there. The real part is always the better test.

## Files

| File | Content |
|---|---|
| `plates/*.3mf` | One file for each plate, pieces placed as they shall be printed. The number is the order of printing |
| `stl/T.zip`, `stl/C1.zip`, `stl/C2.zip` | One STL for each piece, lying as it is printed. Equal pieces are there once |
| `stl/T1-fit-coupon-*.step` | The joint coupon as CAD file, for changing the gaps |
| [print-list.csv](print-list.csv) | Every piece: plate, count, material, preset, walls, support, side on the plate, grams, hours, notes |
| `presets/*.json` | Small presets that change only a few values of the official ones. **Not tried in the program** |
| `pieces.json`, `slices.json`, `checks.json` | Places of all pieces in the pod, results of the slicer, thin walls and overhangs. The scripts use them |

A piece has the number of its part and a letter, for example `101-A`. Front left is A, front right B, rear left C, rear right D. Small parts without a number are marked in the list.

## Open a plate in Bambu Studio

These steps are from memory and from the profile files.

1. Choose the printer "Bambu Lab H2C 0.4 nozzle" and the plate "Textured PEI".
2. Open one 3MF file. The files hold shapes and places only, no settings. If the program asks whether to load them as one object with several parts, say no.
3. Compare with the picture of the plate below. If the program moved the pieces, put them back by hand. **Do not use the automatic orientation.** The side on the plate was chosen for strength and for the seal faces.
4. Choose filament and process preset from the list and change the few values in the table "Settings for each kind of part" of [settings.md](settings.md). Or import the files in `presets/`.
5. Column "Nozzle": "left" and "right" mean that the plate reaches into the strip of 25 mm that only this nozzle reaches. "any" is free.
6. Support only where the list says so. The brim is in the list as well.
7. Slice, look through the layers, compare grams and hours with the list. A difference of more than a third means that a setting is wrong.

If a preset file does not load, make the changes by hand. The names of the brim types in it are from memory.

## Print this first

| Order | Plates | Why |
|---|---|---|
| 1 | T-01 | Shows the right gap for keys, joints and holes in PETG. Less than two hours |
| 2 | C1-01, C1-02 | Two quarters show whether the joint fits. Try it before you print the rest |
| 3 | Rest of C1 | In the order of the numbers. Rails and dummies can run on a second printer. C1-20 has tall thin pieces on a brim of 8 mm: watch its first layers |
| 4 | T-02 to T-05 | ASA: gaps, shrinkage, leaks, dome surface. **Before any C2 plate** |
| 5 | C2 | Only after the frame parts are there and were measured. The holes of the walls must fit the real plate |

What each test must show stands in [settings.md](settings.md), "Test prints to do first".

## Plates

### Test prints

![Plates of the test prints](pictures/T-plates.jpg)

<!-- table plates T -->
| Plate | Pieces | Material | Nozzle | Support | Height (mm) | Grams | Hours |
|---|---|---|---|---|---:|---:|---:|
| `T-01-T1-fit-coupon-PETG` | T1P-B, T1P-A, T1P-X x3 | PETG | any | no | 34 | 40 | 1.3 |
| `T-02-T1-fit-coupon-ASA` | T1S-A, T1S-B, T1S-X x3 | ASA | any | yes | 34 | 46 | 2.5 |
| `T-03-T2-long-corner` | T2 | ASA | any | no | 60 | 136 | 4.7 |
| `T-04-T3-leak-box` | T3-C, T3-A, T3-B | ASA | any | no | 44 | 139 | 6.4 |
| `T-05-T4-dome-sample` | T4 | ASA | any | yes | 79 | 32 | 1.8 |
| **5 plates** | 11 different, 15 in all | | | | | **394** | **17** |
<!-- end plates T -->

T-02 has two small shelves on the walls. Print one on Support for ABS and one on plain ASA with 0.2 mm of gap, and compare.

### C1 fit model

![Plates 1 to 12](pictures/C1-plates-1.jpg)
![Plates 13 to 23](pictures/C1-plates-2.jpg)

<!-- table plates C1 -->
| Plate | Pieces | Material | Nozzle | Support | Height (mm) | Grams | Hours |
|---|---|---|---|---|---:|---:|---:|
| `C1-01-housing-front-left` | 101-A | PETG | any | yes | 103 | 433 | 12.0 |
| `C1-02-housing-front-right` | 101-B | PETG | any | yes | 103 | 409 | 11.4 |
| `C1-03-housing-rear-left` | 101-C | PETG | any | yes | 103 | 461 | 12.2 |
| `C1-04-housing-rear-right` | 101-D | PETG | any | yes | 103 | 345 | 9.5 |
| `C1-05-housing-small-parts` | 101-L, 101-G, 101-H, 101-E1, 101-E2, 101-K, 101-X x10, 101-J, 101-F x2 | PETG | any | no | 26 | 90 | 2.6 |
| `C1-06-lid-and-cover-1` | 103-A, 102-C, 103-C, 102-X x11 | PETG | left | no | 18 | 173 | 4.2 |
| `C1-07-lid-and-cover-2` | 102-B, 102-A | PETG | left | no | 37 | 281 | 7.2 |
| `C1-08-lid-and-cover-3` | 103-B, 102-D | PETG | left | no | 38 | 129 | 3.4 |
| `C1-09-dome-front` | 110-A, 110-B | PETG | any | yes | 207 | 326 | 6.4 |
| `C1-10-dome-rear` | 110-C, 110-D | PETG | any | yes | 208 | 339 | 6.7 |
| `C1-11-posts-and-mounts-1` | 128, 129, 105, 106, 127 x2, 111-B, 114-D x2, 114-B, 134, 121-B x2, 113 x2 | PETG | any | no | 31 | 205 | 5.5 |
| `C1-12-posts-and-mounts-2` | 126, 106, 127 x2, 132, 131, 108, 123 x2, 111-A, 121-A, 114-B, 114-A x2, 114-C, 134, 122-B x2, 109 x3, 113 | PETG | any | no | 14 | 137 | 3.8 |
| `C1-13-posts-and-mounts-3` | 121-A, 122-A x2, 111-C, 114-C, 134 x3, 109, 113 x5 | PETG | any | no | 13 | 33 | 1.2 |
| `C1-14-small-parts-supported` | 107, 210R, 210L, 211L, 211R, 217, 118 x2, 116 x2, 117 x2 | PETG | any | yes | 53 | 116 | 3.6 |
| `C1-15-fins` | 102-F | PLA | any | no | 36 | 224 | 3.6 |
| `C1-16-dummies-1` | 401-B, 401-A, 403, 402, 401-C, 310-A, 317 x2, 304-A, 304-B x4, 330 x5, 133 | PLA | any | no | 50 | 216 | 5.9 |
| `C1-17-dummies-2` | 302, 307 x2, 303 x4, 405-A, 119 x2 | PLA | any | no | 26 | 343 | 8.5 |
| `C1-18-dummies-3` | 308 x2, 404 x2, 405-B, 309, 119 x4, 310-B | PLA | any | no | 25 | 132 | 3.7 |
| `C1-19-dummies-supported` | 301, 311, 305 x6, 306 x6 | PLA | any | yes | 74 | 192 | 6.3 |
| `C1-20-tall-parts` | 201-X x6, 104 x4, 221 x16, 112 x8, 212 x2 | PETG | any | no | 118 | 287 | 8.4 |
| `C1-21-rail-parts` | 214, 202 x4, 203L, 203R, 207R, 207L, 220 x4, 205R, 205L, 222 x2, 215L, 215R, 219 x4, 209-R, 209-L, 208-B x2, 208-A x2 | PETG | any | no | 40 | 321 | 8.6 |
| `C1-22-rail-tubes-left` | 201L-D, 201L-A, 201L-C, 201L-B | PETG | any | no | 304 | 503 | 9.8 |
| `C1-23-rail-tubes-right` | 201R-D, 201R-A, 201R-C, 201R-B | PETG | any | no | 304 | 503 | 9.8 |
| **23 plates** | 114 different, 236 in all | | | | | **6199** | **154** |
<!-- end plates C1 -->

### C2 working pod

![Plates of C2](pictures/C2-plates.jpg)

<!-- table plates C2 -->
| Plate | Pieces | Material | Nozzle | Support | Height (mm) | Grams | Hours |
|---|---|---|---|---|---:|---:|---:|
| `C2-01-wall-front-left` | 101-A | ASA | any | yes | 93 | 321 | 16.9 |
| `C2-02-wall-front-right` | 101-B | ASA | any | yes | 93 | 325 | 17.1 |
| `C2-03-wall-rear-left` | 101-C | ASA | any | yes | 93 | 270 | 14.4 |
| `C2-04-wall-rear-right` | 101-D | ASA | any | yes | 93 | 239 | 12.9 |
| `C2-05-dome-front` | 110-A, 110-B | ASA | any | yes | 207 | 269 | 10.8 |
| `C2-06-dome-rear` | 110-C, 110-D | ASA | any | yes | 208 | 280 | 11.3 |
| `C2-07-small-parts` | 129, 111-A, 111-B, 111-C, 114-D x2, 114-B x2, 114-A x2, 114-C x2 | ASA | any | no | 12 | 35 | 1.7 |
| **7 plates** | 16 different, 20 in all | | | | | **1739** | **85** |
<!-- end plates C2 -->

Support for ABS as a second filament needs a prime tower. Free places of 60 x 60 mm that both nozzles reach, middle of the tower on the plate:

<!-- table tower -->
| Plate | x | y |
|---|---:|---:|
| `C2-01-wall-front-left` | 155 | 130 |
| `C2-02-wall-front-right` | 155 | 180 |
| `C2-03-wall-rear-left` | 195 | 160 |
| `C2-04-wall-rear-right` | 195 | 180 |
<!-- end tower -->

## Put C1 together

![C1 large pieces pulled apart](pictures/C1-apart.jpg)

- No glue on the large joints. C1 can be taken apart again. Where the table says glue, it joins small pieces: DP8010 for PETG, or superglue (M).
- Real M3 and M4 screws cut their thread into the holes. The holes wear out after a few times, so do not test the same screw again and again.
- Before you start: remove brim and support, scrape the edges of the laps and the pockets of the keys clean. If a key sits tight, take 0.1 mm off its sides with a file.
- **The order matters.** `check_print.py` moves all pieces along these steps and looks for pieces in the way (C). The table is written from [order.py](order.py).
- The steps follow the [mechanical assembly](../../mechanical/README.md#assembly). Seals, pads and glue lines of the real pod are left out.

<!-- table order -->
| Step | What | How |
|---:|---|---|
| 1 | Housing | Push 101-A and B together across the car, then C and D. Push the front half onto the rear half. Turn it over and press the ten bow tie keys 101-X into the floor |
| 2 | Lugs | Screw 101-E, F, G, H and J on from below, 101-K with its screws from the fan bay. Tape 101-L below the front radar. **From here on the housing stands on two wooden bars**, see below |
| 3 | Outside of the housing | Tape the six windows 119 into their seats. Real glands, vent and car connector, or the dummy: glue 310-B to 310-A, then push it in from outside |
| 4 | RK-PWR | Set the plug pairs 317 of the fans into their opening. Lower 403 with its rear edge 27 mm in front of its place, push it to the rear below the land of the lid, then down. The hexagon spacer M3 x 20 holds the corner below the land |
| 5 | RK-NET | Lower 402, move it 5 mm to the rear above the floor, then down. A stud or a set screw M2.5 x 10 stands in the corner that RK-CAR covers. Put the sleeve 133 on the board |
| 6 | RK-CAR | Glue 401-A on 401-B before. Set the five spacers 330, lower the board, screws M2 x 20. One M2.5 x 20 goes through RK-CAR, the sleeve 133 and RK-NET into the floor. Then the module 401-C |
| 7 | Shelves and inside fan | Camera shelf A (131) and B (132), inside fan 309, then the two camera boards 404 on the shelves. **Lay the real flat cables, coax cables and wires now** and look at every bend |
| 8 | Cameras | Push a camera 305 with its plug 306 into its holder: 116 front and rear left, 117 front and rear right, 118 at the sides. A dowel pin 3 x 8 sets the angle. Lower it into the well 1.5 mm behind the window, then push it forward |
| 9 | Lid | Lay the four quarters 102 on a flat table, keys 102-X from above. Lower the lid. Its screws M4 x 12 tie the quarters together. Then the fins 102-F with tape |
| 10 | Fans | Shroud 128, fans 308 and grille 129 from behind |
| 11 | Cover sheet | Eight spacers 112 with set screws M4 x 16. Glue the strip 103-C below the joint of 103-A and 103-B. Lower the sheet, **before the lidar posts and the lidar plate**. Five plugs 134 |
| 12 | Radars | Radar 302 or 303 with its plug 304 on its carrier 126 or 127, then from outside into the pocket. The real cable first |
| 13 | Caps of the camera wells | Screw the posts 121-B and 122-B on their caps with countersunk M4 x 10 from below. Then 121 front, 122 rear, 123 at the sides |
| 14 | On the cover sheet | Dome posts 109. Glue the ends of 111-A, B and C together, then the intake grille on the housing. Sleeves 113, antenna plates 106, antennas 307 |
| 15 | Lidar | Lidar posts 104 with a drop of glue into the lid. On the table: glue 405-A on 405-B, board into the cup 107, cover 108, both below the lidar plate 105, lidar 301 on top. Then the plate on its posts |
| 16 | Dome | Quarters 110 together like the housing, then down over the lidar. Four M4 x 25 at the corners, four M4 x 12 at the cameras. The caps 114 have 1 to 4 notches in the lower rim, the list says where each kind goes |
| 17 | Rails | Join the tubes 201 with the plugs 201-X, countersunk M3 x 12 from both sides. Sleeves 221 from the side, end caps 220, pads 219 with tape. The clamp feet 202 go over the tubes from above, their T-bolts M8 go into the slot of the bar |
| 18 | Hooks and levers | Hooks 203, stops 205 and end plates 215 on the inner sides, then the rear tie 214 with the catch 217. Pin 208-A, lever base 207, stop pin 212. Glue the cam 209 into the lever 210, push both on the pin, washer 208-B, catch 211. Cable clamps 222 |
| 19 | Pod on the rails | Levers open. Set the front lugs into the hooks first, let the rear down, close both levers. The plug 311 goes onto the connector last. The way of the pod into the hooks is checked by `../../mechanical/pod/check.py` |
<!-- end order -->

**Two wooden bars as a stand.** The lugs reach 39 mm below the floor, so the housing cannot stand on a table. Cut two bars 45 x 45 x 300 mm from straight timber. Lay them across the car direction, with their middle at x = -70 and x = 80 (from the axis of the lidar, front is plus). The floor rests on them, lugs and connector hang free, the lowest point is 6 mm above the table (C). The same bars carry C2.

**Rails on a table.** Lay two wooden strips, 20 mm high or more, below the clamp feet, where the crossbars will be. The T-bolts reach 8.5 mm below the feet.

**Smaller version,** housing, lid and dome only: leave the lugs of plate C1-05 off. Then the housing stands flat on the table.

What is not printed:

- Seals, foams, tapes, thermal pads, gel, cords.
- Glands, vent, ground stud, car connector parts, coax, flat cables, wires, bases for cable ties.
- Six dowel pins 3 x 8 for the camera holders, springs and baffles of the cameras. Hexagon spacer M3 x 20 of RK-PWR, set screws M2.5 of RK-NET and RK-CAR.
- Spring and pivot screws of the levers and the rear catch, T-bolts, sling, screws, inserts of the fan shroud, rotors of the fans, carrying grips, type plate.

## Put C2 together

![C2 large pieces pulled apart](pictures/C2-apart.jpg)

1. Let the pieces lie for a day. Measure them (next chapter).
2. Press in the inserts: 18 M4 from below into the foot, one or two M4 in each joint, 4 M5 on top for the dome posts. How: [settings.md](settings.md), "Screws and inserts".
3. Cut the threads for the glands with a tap: M12x1.5 and M16x1.5. The holes are printed as core holes. Turn slowly, ASA gets soft when it is warm.
   Cut the 24 threads of the caps of the camera wells and the 2 of the mesh with an M3 hand tap. The holes of 2.6 mm are 10 and 8 mm deep. Turn slowly and stop at the bottom. No thread lock on ASA. Tighten these screws by hand to 0.2 Nm (assumed, try it on a scrap piece with the same hole first), not to the 0.9 and 0.6 Nm of the metal pod. Stripped hole: fill it with epoxy and cut it again.
4. Join the walls dry on the metal plate with the strip below. All 18 holes must meet their inserts. If not, stop and measure.
5. Take them off. Roughen tongues and grooves with 120 grit, wipe with isopropyl alcohol. Silicone adhesive into groove and lap, push together, screws M4 x 16 with washer, 0.6 Nm. Let it cure flat on the metal plate with baking paper between. Time from the data sheet of the adhesive.
6. Sand the foot flat on a glass plate with 240 grit. A groove runs along the outer edge of the foot so that water drips off there. Keep it free.
7. Mount the ring of walls as in the [frame assembly](../frame/README.md#assembly), step 3. Lugs, heat block and fan plate are on the metal plate before. The metal ring needs a foam strip of 3 mm on the ledge. The walls stay on for good, the boards go in from above later.
8. Lid on the ring, six caps RK1-121 to RK1-123 with seals RK1-141 on the wells, then the dome: silicone in the laps, screws into the posts. Four of the posts stand on the caps.
9. **Water test before any board goes in.** Dry paper inside, lid, six caps with their seals and dome on as in step 8, watering can for 10 minutes from above and from all sides. No hose, no jet: the walls are not made for it. How and what then: [Water](../frame/README.md#water). After it only dome, caps and lid come off, not the walls. The caps go on again after the cameras and the lid.

**Never lift C2 by the printed walls or the dome.** Hold it at the metal plate or at the rails. When the CAD has threads for carrying grips in the side walls, the script leaves them closed in C2. In C1 they are there to look at only.

The intake grilles 111 of C2 are only there until the metal mesh is there. The printed fan shroud and the camera holders of C1 are not for C2.

## Extra screws and inserts

These come on top of the screws of the pod, or in place of them.

<!-- table screws -->
| Stage | Screw | Count | Where |
|---|---|---:|---|
| C1 | ISO 10642 M4 x 40 | 4 | front tongues |
| C1 | ISO 10642 M4 x 30 | 4 | rear stop lugs |
| C1 | ISO 10642 M4 x 40 | 4 | toes for the levers |
| C1 | ISO 10642 M3 x 25 | 2 | nose for the rear catch |
| C1 | ISO 10642 M3 x 12 | 2 | lug for the sling |
| C1 | ISO 10642 M3 x 20 | 8 | antenna plate through its spacer and the cover sheet into the lower spacer, in place of M3 x 8 |
| C1 | ISO 7380-1 M4 x 25 | 4 | dome through the four corner posts into the housing, in place of M4 x 12 |
| C1 | ISO 10642 M4 x 10 | 4 | posts on the caps of the front and rear camera wells, from below |
| C1 | ISO 10642 M3 x 12 | 24 | joints of the rail tubes |
| C1 | ISO 7380-1 M3 x 12 | 2 | washers on the lever pins |
| C1 | ISO 4762 M2.5 x 20 | 1 | RK-CAR and RK-NET through their spacer into the floor |
| C2 | ISO 4762 M4 x 16 with washer | 2 | joint of the walls, left |
| C2 | insert M4 x 8.1 | 2 | joint of the walls, left |
| C2 | ISO 4762 M4 x 16 with washer | 2 | joint of the walls, right |
| C2 | insert M4 x 8.1 | 2 | joint of the walls, right |
| C2 | ISO 4762 M4 x 16 with washer | 2 | joint of the walls, front |
| C2 | insert M4 x 8.1 | 2 | joint of the walls, front |
| C2 | ISO 4762 M4 x 16 with washer | 1 | joint of the walls, rear |
| C2 | insert M4 x 8.1 | 1 | joint of the walls, rear |
| C2 | insert M4 x 8.1 | 18 | foot of the walls, for the screws of the frame from below |
| C2 | insert M5 x 9.5 | 4 | top of the walls, for the four corner posts of the dome |
<!-- end screws -->

## Measure

Tools: caliper 300 mm, feeler gauges, glass plate or flat table, square. Measure one day after printing, at 20 to 25 °C.

| What | Where | Good | If not |
|---|---|---|---|
| Length of each quarter | Outside, along both sides. Values in the CAD model or in `pieces.json`, field `size` | C1 0.5 mm, C2 0.3 mm | Change the field "shrinkage" of the filament, see T2 |
| Housing or walls together | 420 x 400 mm, over the flat sides | 1.0 mm | Laps not clean, keys tight |
| Step at a joint | Straight edge over the joint | C1 0.4 mm, C2 0.2 mm | Sand |
| Foot of the C2 walls | On glass, feeler gauge below | 0.3 mm. The strip takes up 1 mm | Sand, or print again |
| Opening for the lid | 321 x 392 mm | 0.5 mm | Lid must drop in without force |
| Twist | Diagonals of the housing | Both the same within 1 mm | Loosen, press on a flat table, tighten |

Write the values down with plate number, filament colour and spool. The next print uses the correction.

## What differs from the CAD model

[check_print.py](check_print.py) puts the pieces together again and compares them with the CAD parts. Everything it finds must be in this list, or it reports an error.

<!-- table changes -->
| Stage | Part in the CAD model | Difference |
|---|---|---|
| C1 | `pod_body` | no recess for the type plate |
| C1 | `pod_body` | holes for the dome screws made for M4 |
| C1 | `pod_body` | standing skins thinner than 0.8 mm left out |
| C1 | `pod_body` | screws that hold the lugs |
| C1 | `pod_body` | pockets for bow tie keys in the underside |
| C1 | `pod_dome` | cut flat by 0.4 mm where it stands on the plate |
| C1 | `pod_lid` | smooth holes of 8.2 mm for the pins of the printed lidar posts |
| C1 | `pod_lid` | pockets for bow tie keys in the top face |
| C1 | `pod_fins` | only every fourth fin, on thin strips. Outer size and the free places round posts, spacers and screws stay. Notch below the joint of the cover |
| C1 | `lidar_post_0` | smooth pin of 8 mm in place of the M6 stud |
| C1 | `pod_lid_spacer_0` | M3 thread at the upper end |
| C1 | `gnss_post_0` | sleeve without stud and thread |
| C1 | `pod_dome_post_0` | sleeve without stud and thread |
| C1 | `lidar_plate` | grooves between the cooling rings filled |
| C1 | `pod_lid_cap_c0` | post as a separate piece, countersunk hole below it |
| C1 | `pod_lid_cap_c1` | post as a separate piece, countersunk hole below it |
| C1 | `pod_lid_cap_c4` | post as a separate piece, countersunk hole below it |
| C1 | `pod_lid_cap_c5` | post as a separate piece, countersunk hole below it |
| C1 | `radar_carrier_r0` | the bosses of the two nuts reach down to the sheet |
| C1 | `radar_carrier_r1` | the bosses of the two nuts reach down to the sheet |
| C1 | `radar_carrier_r2` | the bosses of the two nuts reach down to the sheet |
| C1 | `radar_carrier_r3` | the bosses of the two nuts reach down to the sheet |
| C1 | `radar_carrier_r4` | the bosses of the two nuts reach down to the sheet |
| C1 | `fan_shroud` | self cut holes of 3.5 mm in place of the inserts |
| C1 | `pod_dome_cap_0` | notches in the lower rim, so that the four kinds can be told apart |
| C1 | `pod_dome_cap_1` | notches in the lower rim, so that the four kinds can be told apart |
| C1 | `pod_dome_cap_4` | notches in the lower rim, so that the four kinds can be told apart |
| C1 | `pod_dome_cap_5` | notches in the lower rim, so that the four kinds can be told apart |
| C1 | `rail_0` | self cut holes in place of the rivet nuts |
| C1 | `rail_0` | countersunk holes of the joints |
| C1 | `rail_1` | self cut holes in place of the rivet nuts |
| C1 | `rail_1` | countersunk holes of the joints |
| C1 | `clamp_0` | hole for the stop pin 0.2 mm wider |
| C1 | `lever_0` | seat of the cam 0.2 mm wider on each side |
| C1 | `lever_0` | boss 0.3 mm lower, so that the arm lies on the plate too |
| C1 | `clamp_1` | hole for the stop pin 0.2 mm wider |
| C1 | `lever_1` | seat of the cam 0.2 mm wider on each side |
| C1 | `lever_1` | boss 0.3 mm lower, so that the arm lies on the plate too |
| C1 | `lever_pin_0` | pin of 9.6 mm with a washer and a screw in place of the ring in a groove |
| C1 | `rk_car` | plugs and cards that hang in the air are left out, the real ones go there |
| C1 | `rk_car` | parts that stand over the edge of the board reach down to its underside |
| C1 | `rk_net` | parts that stand over the edge of the board reach down to its underside |
| C1 | `rk_cam4_a` | plugs and cards that hang in the air are left out, the real ones go there |
| C1 | `rk_cam4_a` | parts that stand over the edge of the board reach down to its underside |
| C1 | `rk_cam4_b` | plugs and cards that hang in the air are left out, the real ones go there |
| C1 | `rk_cam4_b` | parts that stand over the edge of the board reach down to its underside |
| C1 | `fan_left` | struts and hub reach down to the face of the frame, no blades |
| C1 | `fan_right` | struts and hub reach down to the face of the frame, no blades |
| C1 | `fan_inside` | hub reaches down to the face of the frame |
| C1 | `connector` | two holes for pieces of filament |
| C1 | `rk_car_spacers` | round, with a smooth hole |
| C1 | `rk_net_spacer` | sleeve without stud and thread |
| C2 | `pod_dome` | cut flat by 0.4 mm where it stands on the plate |
<!-- end changes -->

The walls of C2 are a new part: the walls of the CAD housing at 3 mm, with a foot, a ledge for the metal ring, bosses and ribs. They have no CAD part to compare with. The script checks them against the 241 parts of the frame, boards and sensors that stand beside them, and it lowers every board, shelf and camera into the finished ring of walls.

## Run it again after a CAD change

```bash
pip install cadquery numpy scipy shapely matplotlib pillow numba trimesh manifold3d
python make_print.py         # plates, STL, pieces.json
python slice_print.py        # needs prusa-slicer 2.7 or newer
python check_print.py        # all checks
python write_list.py         # list, presets, tables of this page
python show_print.py         # pictures
```

One stage: add `T`, `C1` or `C2`. The scripts read the pod model in `../../mechanical/pod` and the frame in `../frame/c2_frame.py`. Set `RK1_MODEL` to use another folder with `mechanical`, `spec` and `electronics`. Set `PRINT_CACHE` to a folder outside of the repository to keep the CAD model between two runs.

On two busy processor cores the five steps took about 35 minutes together: 3 to build, 21 to slice, 7 to check, 1 for list and pictures.

Seams, keys, places on the plates and numbers are searched again each time. Parts that are no longer equal become several kinds with a number behind the letter, for example 101-E1 and 101-E2. The note in the list says where each kind goes. The scripts stop with a message when something no longer fits, for example when no place for a seam is left. Look at the pictures after each change.

| Script | Work |
|---|---|
| [printer.py](printer.py) | All numbers: printer, materials, gaps, limits. `--check` compares with the profile files, `--seams` lists places for cuts |
| [solids.py](solids.py), [pieces.py](pieces.py), [plates.py](plates.py) | CAD to closed meshes, joints and texts, placing on plates, 3MF and STL |
| [c1.py](c1.py), [c2.py](c2.py), [tests.py](tests.py) | The pieces of each stage |
| [order.py](order.py) | Order of assembly of C1, ways of the boards into C2. Source of the table above and of the check |
| [slicer.py](slicer.py), [pictures.py](pictures.py) | Estimate with PrusaSlicer, pictures |

## What was checked

Result for the files in this folder, on the CAD state of 2026-12-26: **88 checks, 0 failed**.

`check_print.py` does this for every stage:

- Every STL and every body in the 3MF files is closed, one body, right volume, right count.
- Every plate: pieces with brim inside the area of the nozzle, nothing overlaps, height below the limit.
- The pieces put together are the CAD part, apart from the list above.
- First layer: contact area for the size of each piece, large faces that would start in the air, brim of tall pieces, pull on the plate from pieces that lean.
- Joints: pieces are moved along the way of assembly in steps and must not touch on the way. No two printed pieces are in the same place at the end.
- C1: the whole order of assembly above, 85 moves, each against all pieces that are there already.
- C2: walls against frame, boards, sensors and plugs. The foot covers the seal strip. The ways of boards, shelves, fan and cameras from above, and the way of the key to their screws.
- Thin walls, and free spans of pieces without support.
- The files still belong to the CAD model that is loaded.

The pictures of all plates and the first layer of the dome plates and of the plates with tall and small parts were looked at.

Points to know:

- Some CAD parts are thin sheets: cover 1.0 mm, caps 1.0 mm. They print with two or three lines and bend easily.
- PrusaSlicer reports "potentially lost branch" of the tree support on plates C1-02, C1-03, C1-04, C1-10 and C2-06, and for C1-04 also "wrong branches". Look at the support there in the preview.
- **The dome quarters are the hardest prints.** They lean by 2° and are 208 mm high. Their centre of mass is 18 to 20 mm beside the foot (C). Brim and support must stay as in the list. Print T-05 first, in ASA.
- The connector faces, plugs and sensors are as good as the CAD model. Where the CAD model says "estimated", the dummy is estimated too.
