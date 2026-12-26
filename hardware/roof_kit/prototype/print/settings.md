# Print settings for the Bambu Lab H2C

How to print the parts of the prototype: printer limits, materials, presets, rules for cutting the pod into pieces, and four test prints to do first. All numbers also stand in [printer.py](printer.py). [make_print.py](make_print.py) reads them from there, and the tables below are written by it. The files, the plates and the assembly are in [README.md](README.md).

**Nothing was printed.** The Bambu Studio program was not available, so no preset was opened in it. The letters say where a value comes from:

| Letter | Source |
|---|---|
| P | Profile files of Bambu Studio 02.09 for the H2C. `printer.py --check` compares them with our numbers |
| E | Excerpt of a web search. The page itself was not opened. Links at the end |
| M | General knowledge from memory |
| C | Calculated here |
| D | Our decision, to be proven by the test prints |

## Short version

1. **C1 is printed in PETG HF, its dummies in PLA.** Fast, no heated chamber. Keep it out of the sun.
2. **C2 walls and dome are printed in ASA**, white outside, with the chamber at 65 °C, the door shut, and hours of slow cooling.
3. The pod is 420 x 400 mm and the plate is 330 x 320 mm. A half does not fit either, not even turned (C). **Housing and dome are cut into four pieces.**
4. In C2 screws hold the joints and silicone seals them. No glued joint carries a load.
5. Do test prints T1 to T4 before any large ASA part. They give the real gaps and the real shrinkage.
6. A printed part never carries a road load. Lid, base plate, rails, claws and levers of C2 are metal.

## The printer

<!-- table area -->
| Nozzle | Reach x | Reach y | Height | Piece with 8 mm brim | Same, with prime tower | Piece with 5 mm brim |
|---|---:|---:|---:|---:|---:|---:|
| Left, one hotend | 0 to 325 | 0 to 320 | 320 | 305 x 300 x 315 | 235 x 300 x 315 | 311 x 306 x 315 |
| Right, up to six hotends | 25 to 330 | 0 to 320 | 325 | 285 x 300 x 320 | 215 x 300 x 320 | 291 x 306 x 320 |
| Both in one job | 25 to 325 | 0 to 320 | 320 | 280 x 300 x 315 | 210 x 300 x 315 | 286 x 306 x 315 |
<!-- end area -->

Sizes in mm. The piece sizes keep the brim and 2 mm of free edge on each side and 5 mm of height (C). The prime tower is only needed with a second filament, for example a support material.

| Fact | Value | From |
|---|---|---|
| Nozzle changer | The right side changes between up to six hotends by itself. The left hotend is fixed | P, E |
| Excluded area | None in the normal presets. With clump detection switched on, keep x 145 to 251, y 310 to 320 free | P |
| Chamber | Heated, up to 65 °C. The start program waits for it when the filament asks for 40 °C or more | E, P |
| End of a print | Plate and chamber heating go off at once. There is no slow cooling | P |
| Layer height | 0.08 to 0.28 with the 0.4 nozzle, 0.12 to 0.42 with the 0.6 nozzle | P |
| Plate | Textured PEI is the default. The program blocks the Cool Plate, the smooth PEI or high temperature plate and the 3D effect plate | P |
| Accuracy | Maker: movement better than 0.05 mm with the camera calibration plate. One user still measured a 50 mm PETG block 0.28 mm short | E |

Which side prints what (P):

- **TPU only on the right.** The machine file blocks it on the left.
- **PPA-CF and PPS-CF only on the left.** PET-CF with the 0.6 nozzle too.
- ASA, PETG, PLA, PC, PA6-GF, PAHT-CF and the support materials run on both sides.
- Filaments with glass or carbon fibre need a hardened nozzle.
- One 0.6 hotend comes with the printer set according to a shop page (E). Look into the box.

## Materials

<!-- table materials -->
| Material | Preset, 0.4 nozzle | Nozzle | Plate | Chamber | Fan, at overhangs (%) | Flow 0.4 / 0.6 (mm³/s) | Drying, AMS 2 Pro or AMS HT | Side | Use |
|---|---|---:|---:|---:|---|---|---|---|---|
| ASA | `Bambu ASA @BBL H2C` | 270 | 100 | 65 | 10 to 35, 80 | 20 / 25 | 65 °C 12 h, 80 °C 8 h | any | C2 walls, dome and small parts |
| PETG | `Bambu PETG HF @BBL H2C` | 245 | 70 | off | 20 to 40, 100 | 25 / 30 | 65 °C 12 h, 65 °C 12 h | any | C1 housing, lid and dome, gauges |
| PLA | `Bambu PLA Basic @BBL H2C` | 220 | 55 | off | 60 to 80, 100 | 25 / 30 | 45 °C 12 h, 45 °C 12 h | any | C1 dummies, indoors only |
| TPU | `Bambu TPU 95A HF @BBL H2C 0.4 nozzle` | 230 | 35 | off | 100, 100 | 12 / 12 | 65 °C 12 h, 75 °C 18 h | right only | feet, grommets, dummy of the radar pad, cradle |
| PC | `Bambu PC @BBL H2C` | 280 | 110 | 60 | 10 to 40, 60 | 20 / 25 | 65 °C 12 h, 80 °C 8 h | any | not needed |
| PA6-GF | `Bambu PA6-GF @BBL H2C 0.4 nozzle` | 265 | 100 | 60 | 10 to 30, 40 | 10.5 / 10.5 | 65 °C 12 h, 85 °C 12 h | any | not needed. Takes up water and changes its size, hardened nozzle |
| PAHT-CF | `Bambu PAHT-CF @BBL H2C 0.4 nozzle` | 290 | 100 | 60 | 10 to 30, 40 | 8 / 8 | 65 °C 12 h, 85 °C 12 h | any | only when a small ASA part is too soft. Not near antennas or bare boards, hardened nozzle |
| PET-CF | `Bambu PET-CF @BBL H2C 0.4 nozzle` | 270 | 100 | 50 | 1 to 80, 75 | 5 / 5 | 65 °C 12 h, 80 °C 12 h | left only | as PAHT-CF. On the product list, hardened nozzle |
| Support ABS | `Bambu Support for ABS @BBL H2C 0.4 nozzle` | 270 | 90 | 60 | 10 to 30, 80 | 6 / 6 | 65 °C 12 h, 80 °C 4 h | any | contact layers below ASA |
| Support PLA/PETG | `Bambu Support For PLA/PETG @BBL H2C 0.4 nozzle` | 210 | 60 | off | 20 to 30, 100 | 6 / 6 | 60 °C 12 h, 60 °C 12 h | any | contact layers below PETG and PLA, only at visible faces |
<!-- end materials -->

Temperatures in °C. Preset, temperatures, fan, flow and drying are P. Flow is for the standard hotend. The names for the 0.6 nozzle are in `printer.py`. The file lists the drying values without a legend. We read the first pair as AMS 2 Pro and the second as AMS HT, because the first never exceeds 65 °C and the second 85 °C.

Why these:

- **ASA for C2.** Floor, lid and box air reach 64 to 70 °C in the sun at 45 °C ambient ([cooling.md](../../mechanical/pod/cooling.md), C). ASA bends under load only at 92 to 100 °C, PETG HF at 62 to 69 °C, PLA at about 57 °C (E). With both fans stopped the metal goes far above 100 °C. That would ruin ASA too, so the thermal shutdown must work before C2 stands in the sun.
- **ASA outside.** It keeps its strength in sunlight better than ABS and PETG (M). The excerpts gave clear numbers for ABS and PETG only (E). White stays cooler than black.
- **No PC, PA6-GF or PAHT-CF needed.** They are harder to print, and the nylons take up water and change size (M). The parts that need their strength are metal.
- **Carbon fibre never in front of a radar or an antenna** (M).
- **Pads and seals are bought**, not printed: silicone cord 3.0 and 1.8 mm, thermal pads, rubber below the radars. Printed TPU has fine leaks and takes a set (M). Print TPU only for feet, cable grommets, a cradle and dummy pads. TPU 95A HF cannot go through the AMS, feed it from the outside spool holder on the right (E).

## Settings for each kind of part

<!-- table jobs -->
| Setting | C1 shell | C1 tall | C1 dummy | C1 dome | C2 wall | C2 dome | C2 small | soft |
|---|---|---|---|---|---|---|---|---|
| Material | PETG | PETG | PLA | PETG | ASA | ASA | ASA | TPU |
| Parts | housing, lid, large outside parts | rail tubes, posts, pins and sleeves that stand on a small foot | boards, module, lidar, radars, cameras, fans, antennas | dome quarters | wall ring of the working pod | dome quarters | fan shroud, grille, caps, cable holders, drill jigs that get warm | feet, grommets, cradle, dummy pads |
| Process preset, 0.4 nozzle | `0.24mm Standard @BBL H2C` | `0.24mm Standard @BBL H2C` | `0.24mm Standard @BBL H2C` | `0.20mm Standard @BBL H2C` | `0.20mm High Quality @BBL H2C` | `0.20mm High Quality @BBL H2C` | `0.20mm Standard @BBL H2C` | `0.20mm Standard @BBL H2C` |
| Process preset, 0.6 nozzle | `0.30mm Standard @BBL H2C 0.6 nozzle` | `0.30mm Standard @BBL H2C 0.6 nozzle` | `0.30mm Standard @BBL H2C 0.6 nozzle` | `0.24mm Balanced Quality @BBL H2C 0.6 nozzle` | `0.24mm Balanced Strength @BBL H2C 0.6 nozzle` | `0.24mm Balanced Quality @BBL H2C 0.6 nozzle` | `0.24mm Balanced Strength @BBL H2C 0.6 nozzle` | `0.24mm Balanced Strength @BBL H2C 0.6 nozzle` |
| Layer 0.4 / 0.6 (mm) | 0.24 / 0.3 | 0.24 / 0.3 | 0.24 / 0.3 | 0.2 / 0.24 | 0.2 / 0.24 | 0.2 / 0.24 | 0.2 / 0.24 | 0.2 / 0.24 |
| Wall loops 0.4 / 0.6 | 3 / 2 | 3 / 2 | 2 / 2 | 4 / 3 | 5 / 4 | 4 / 3 | 4 / 3 | 3 / 2 |
| Top, bottom layers | 4, 4 | 4, 4 | 4, 3 | 5, 4 | 6, 5 | 6, 5 | 5, 5 | 4, 4 |
| Infill | 15 % gyroid | 15 % gyroid | 10 % gyroid | 15 % gyroid | 25 % gyroid | 25 % gyroid | 40 % gyroid | 20 % gyroid |
| Brim (mm), gap to the part | 5, 0.1 | 8, 0 | none | 12, 0 | 8, 0 | 12, 0 | 5, 0 | none |
| Support | own material, tree | none | own material, tree | own material, tree, on the plate only | Support for ABS as contact layers, or ASA with a gap | ASA with a gap, tree, on the plate only | Support for ABS as contact layers | none, design without |
| Seam | aligned, painted on an inner corner | aligned, on an edge | aligned | aligned, on the joint edge | aligned, painted on an inner corner, not on a seal land or joint | aligned, on the joint edge | aligned, on an edge | aligned |
| Chamber | off | off | off | off | 65 | 65 | 65 | off |
<!-- end jobs -->

Start from the named preset and change only what the table shows. Speeds stay as in the preset (P): outer wall 60 mm/s in "High Quality", 200 mm/s in the others. With the 0.6 nozzle the flow limit of the filament slows the print down. Five loops fill a 4 mm wall and four loops a 3 mm wall without infill between them (C). That is wanted for tight walls.

The 0.4 nozzle is the normal case. Take 0.6 for large plain pieces. Use 0.4 for threads, seal grooves, joints and everything in T1.

### Order for a large ASA part

1. Dry the filament and keep it in the dry box while printing.
2. Clean the textured plate, thin film of the maker's glue stick, door and lid shut. Room with fresh air, ASA smells and gives off styrene (M).
3. Run the bed levelling for high temperature once before the first ASA part (E).
4. Plate 100 °C, chamber 65 °C. Let the start program wait for the chamber.
5. First layer must be complete and flat. Stop when a corner lifts, it does not get better.
6. After the end: **keep the door shut.** Five hours for parts longer than 150 mm, one hour for small ones (D). One user of the sister model H2D kept parts flat with 5 to 10 hours, and saw 1 to 2 mm of bend without it (E).
7. Take the plate out when it is below 40 °C (D). Bend the plate, do not lever the part.
8. Cut the brim off first, then the support.
9. Let the part lie flat for a day. Then measure and press the inserts in.

PETG and PLA: no chamber heating, vent open as the preset sets it, take off when the plate is below 40 °C.

### Support

- **Support for ABS** below ASA: distance 0 and closed contact layers, as the maker says for ABS (E). Users report that it can stick hard to ASA (E). Print the small sample first (see T1). Only the contact layers use it, the rest is ASA.
- **ASA on ASA**: distance 0.2 mm (P). The face below gets rough. Fine for inside faces, not for a seal land.
- For PETG use its own material. "Support For PLA/PETG" only below faces that people see.

## Rules for the split

### Size and place of the cuts

- Longest side: 250 mm in ASA, 300 mm in PETG and PLA (D). The plate allows more, but ASA warps. Longer ASA pieces only after T2 has passed.
- No cut through a camera window, the car connector, a cable gland, a seal groove, an insert or a screw seat. At least 8 mm between a cut and the edge of a hole.
- No crossing of four pieces in one point. Shift the cut of the front half against the rear half.
- A cut through a flat wall is good. A cut through a pocket wall is allowed in C1 and avoided in C2.

`printer.py --seams` searches the housing model for free places. make_print.py uses the best ones. Result with the CAD state of 2026-12-26 (C). A later state moves the cuts, see `--seams`:

| Cut | Place | What it cuts | Pieces |
|---|---|---|---|
| C1, across the car | x = 15 | Two pad floors. Next boss 3 mm away | Front and rear half |
| C1, front half, along the car | y = -9 | The pocket of the front radar and one pad floor. Next boss 9.5 mm away | 195 x 217 and 195 x 191 |
| C1, rear half, along the car | y = -45 | The fan bay and two pad floors. Next boss 6 mm away | 233 x 245 and 233 x 163 |
| C2, left and right wall | x = 0 | Flat walls | Front pieces 210 x 200 and 210 x 208 |
| C2, front wall | y = 0 | The wall behind the front radar and the 2 mm roof above it | Same pieces |
| C2, rear wall | y = -40 | Wall in front of the fan bay. The plugs of RK-PWR stand at y -16 to 38 | 218 x 240 and 218 x 172 |

Piece sizes contain the 8 mm of the lap. Every cut of C1 along the car crosses at least one pocket: between the front radar and the camera beside it there are only 2.5 mm. The distances count to the outside of a boss, the edge of its hole is 2 to 3 mm further away. In C1 the cut also crosses the seal groove in the lid. C1 keeps no water out, so that does not matter.

All pieces stay below 250 mm and fit both nozzles with brim (C). The ring of walls in C2 has its own search in [c2.py](c2.py), because boards, radars and screws sit on the metal frame. Both searches run again with each build.

### Joints of C1

The joints can be opened again. No glue, no water.

- **Walls:** half step. A lap 1.5 mm thick and 8 mm long on the outside goes over the next piece, 0.2 mm gap.
- **Floor:** bow tie keys from below, one every 60 mm. Key 24 long, 14 wide at the ends, 8 in the middle, 2.4 thick, in a pocket 2.6 deep.
- **Hold:** the lid screws and the rails tie the pieces together. There are no screws across the joints.
- **Dome:** half step in the middle of the 3 mm wall, 8 mm long. Its screws hold the quarters.
- The key sets the position, the step closes the light gap. Print keys flat, so that the layers run along the pull.

### Joints of C2

The metal frame carries lid, boards and sensors. The printed walls only keep water and wind out.

| Joint | Shape | Hold | Seal |
|---|---|---|---|
| Wall to wall, below the lid | Tongue 3.0 x 5.0 in a groove 3.4 x 5.4, in a rib that reaches 16.5 mm inwards. Tongue 5 mm behind the outside face | 2 screws M4 x 16 into inserts, 18 mm apart, 11.5 mm behind the outside face, on the dry side. Only 1 in the rear wall, its rib starts at z 60 above a board | Silicone adhesive in the groove (DOWSIL 7091, on the product list) |
| Wall to wall, above the lid | Lap 1.5 mm thick, 8 mm long | Dome screws | Silicone adhesive. Only splash water behind it |
| Wall to metal plate | Flat foot of the wall on a bought EPDM strip, 8 mm wide | 18 screws M4 from below into inserts, at most 105 mm apart, in holes of 5.8 mm | The strip, 3 mm thick, pressed to 2 mm |
| Wall to metal ring | Ledge of the wall 3 mm below the ring | None, the ring stands on its posts | Foam strip 3 mm |
| Lid to ring | Metal on metal, as in the road pod | Lid screws | Silicone cord 3 mm in the groove of the lid |
| Dome quarter to dome quarter | Half step, 8 mm | Dome screws and silicone adhesive in the step | The adhesive. The lid below is tight anyway |

Reasons:

- **ASA grows more than aluminium.** From 20 to 67 °C a 400 mm wall grows 1.3 mm more than the plate, 0.7 mm on each side of the fixed screw (C, expansion values E and M). A hard glue line would break. So: holes with 0.9 mm of room on each side of the screw and a thick soft strip.
- **Two part acrylic glue DP8010** softens at about 61 °C (E). It may join C1 repairs. It must not hold anything near the lid or the plate.
- Studies found that ASA glues worst of the usual print plastics (E). That is one more reason for screws.
- Whether DOWSIL 7091 sticks to printed ASA was not found. T3 shows it. Roughen with 120 grit and wipe with isopropyl alcohol. Acetone dissolves ASA (M).

How C2 gets tight: walls at least 3 mm with solid loops, no seam line of the print on a seal land, sealed joints, then a water test **before any electronics go in**. If a wall itself weeps, brush two thin coats of epoxy on the outside (E). The foot of the walls is sanded flat on a glass plate after joining.

### Gaps

<!-- table fits -->
| Fit | Gap on each side (mm) | For |
|---|---:|---|
| press | 0.10 | pin that stays in |
| key | 0.20 | bow tie key, short tongue, short step |
| slide | 0.30 | sliding faces longer than 50 mm |
| glue | 0.20 | tongue in groove with glue |
| loose | 0.40 | large faces, caps that come off often |
| plug | 0.30 | opening for a real plug or cable gland |
| bought | 0.30 | seat for a bought part of up to 100 mm, longer ones need growth() on top |
<!-- end fits -->

Search excerpts give 0.2 to 0.3 mm for sliding parts and 0.4 mm and more for large faces (E). The choice is D. T1 corrects it.

### Screws and inserts

<!-- table threads -->
| Thread | Free hole | Self cut hole, C1, in C2 only well caps and mesh | Insert | Hole for the insert | Depth of the hole | Smallest boss | Torque (Nm) | Clamp force (N) |
|---|---:|---:|---|---:|---:|---:|---:|---:|
| M2 | 2.6 | 1.7 |  |  |  |  |  |  |
| M2.5 | 3.1 | 2.15 |  |  |  |  |  |  |
| M3 | 3.6 | 2.6 | RX-M3x5.7 | 4.0 | 6.7 | 7.2 | 0.4 | 667 |
| M4 | 4.7 | 3.5 | RX-M4x8.1 | 5.6 | 9.1 | 9.8 | 0.6 | 750 |
| M5 | 5.7 | 4.4 | RX-M5x9.5 | 6.4 | 10.5 | 11.6 | 1.0 | 1000 |
| M6 | 6.8 | 5.3 |  |  |  |  |  |  |
| M8 | 9.2 |  |  |  |  |  |  |  |
<!-- end threads -->

Sizes in mm. Insert, hole and smallest wall come from the table of the insert maker ruthex (E). The page did not name the columns, so we read the hole size from the pattern. Holes, torques and clamp forces: M, D and C.

- Press the insert in with a soldering iron, at the print temperature or 10 °C above (E): about 270 to 280 °C in ASA, 245 to 255 °C in PETG. Stop 0.2 mm below the face, press flat with a cold metal plate.
- Hole 1 mm deeper than the insert (E). Chamfer 0.5 mm.
- The screw must pull the insert against the plastic from behind or press the parts together. It must never pull the insert out of its hole in a part with load.
- The fan shroud drawing has 6 mm long M4 inserts. The bought ones are 8.1 mm long. The hole must be 9.1 mm deep.
- No insert for M2.5 is listed because no hole size was found. Use a nut or, in C1, the self cut hole.
- The walls of C2 have 26 self cut holes M3: 24 for the well caps, 2 for the mesh. There is no room for inserts. Cut these threads with a hand tap and tighten to 0.2 Nm only (assumed), see [Put C2 together](README.md#put-c2-together), step 3.

### Shape limits

| Rule | Value | From |
|---|---|---|
| Overhang without support, faces that are seen or sealed | 45° from vertical | M |
| Same, inside faces | 55° from vertical. The presets add support beyond that | P |
| Bridge without support | 10 mm. 15 mm inside caps and hooks, where nobody sees the face | D |
| Thinnest wall | 1.2 mm for ribs, 2.0 mm for a C1 shell, 3.0 mm for a wall that keeps water out | D |
| Outside corners in plan | Radius 3 mm or more against warping. The pod has 16 mm | E |
| Edge on the plate | Chamfer 0.5 mm, no radius | D |
| Horizontal holes above 8 mm | Teardrop or flat roof | M |
| Groove for cord 3.0 | 3.8 x 2.3 mm, presses the cord by 23 % | D, C |
| Groove for cord 1.8 | 2.4 x 1.35 mm, presses the cord by 25 % | D, C |

### Direction on the plate

- Seal lands and joint faces lie on the plate or stand upright. Never on support.
- Screws and hooks pull along the layers, not across them. ASA holds 37 MPa along and 31 MPa across the layers (E), less at a bad layer.
- **Housing pieces of C1:** floor on the plate, open side up. Lugs are separate parts, metal in C2.
- **Dome quarters:** on the long side skirt, tilted by 2 degrees, because the skirt has 2 degrees of draft. The skirt is not quite flat: without a correction only 0.3 to 0.4 cm² touch the plate, and the piece falls over. So the scripts cut 0.4 mm off at the bottom, and it stands on 17 to 20 cm². T4 does the same with 8 cm². **The centre of mass is 18 to 20 mm beside the foot** (C). Brim 12 mm without a gap and the support hold it: never leave one of them out, and stop when the brim lifts. Space below overhangs that needs support: about 25 cm³. With the outside up it would be 1100 cm³ (C, front left quarter). Height 208 mm, so no draught.
- **Tall pieces:** all pieces more than three times as high as their foot is wide have a brim of 8 mm or more, above 100 mm without a gap (D). Rail tubes 305 mm: brim 10 mm, two plates, so that a tube that falls does not take all others with it. `check_print.py` looks at the first layer of every piece.
- **C2 walls:** standing as in the pod, foot on the plate. So the face on the seal strip is the smooth first layer. The ledge for the ring needs support.
- **Bosses:** axis upright, or an insert hole that points sideways with a flat roof.

### Shrinkage

All presets have the correction at 100 %, which means none (P). ASA shrinks by about 0.4 to 0.5 % (E). That is 0.8 to 1 mm on a 200 mm piece, and it adds up at each joint.

1. First T2 with 99.6 % in the field "shrinkage" of an own copy of the ASA preset. The field works in X and Y only (E).
2. Wait a day, then measure the two marked lengths at 20 to 25 °C.
3. New value = old value x measured length / designed length. `shrink_preset()` does it.
4. Do not scale the model. Holes and gaps are corrected with T1, not with this value.
5. Repeat T2 only when the change is above 0.2 %. Use one value for one colour and spool type.

## Test prints to do first

Files: `plates/T-01` to `T-05`. T1 also as STEP in [stl/](stl/). Contents and sizes stand in `TESTS` in `printer.py`, [tests.py](tests.py) builds them.

| Test | Material | What it is | Size (mm) |
|---|---|---|---|
| **T1 fit coupon** | PETG, then ASA | Two plates with the joint of C1 or C2, bow tie pockets with gaps 0.15, 0.20 and 0.25, bosses for M3, M4 and M5 inserts (one M4 boss 0.8 mm too thin on purpose), holes 3.4 to 4.9, 60 mm of the 3 mm seal groove. In ASA also one small face on Support for ABS and one on ASA with a gap | 100 x 70 x 34 |
| **T2 long corner** | ASA | A quarter of the outside of the pod: wall 4 mm, floor strip 30 mm wide. Two pairs of small blocks, 180 and 170 mm from outer face to outer face | 210 x 200 x 60 |
| **T3 leak box** | ASA | Box of two halves with the C2 joint, 6 mm lid with 3 mm cord and 4 screws M4 x 12. 6 screws M4 x 16 hold the halves | 80 x 80 x 50 |
| **T4 dome sample** | ASA | Cut out of the dome model at the front corner, with one screw seat | 140 x 45 x 80 |

Order: T1 in PETG, then C1 can start. T1 in ASA, T2, T3, T4, then C2.

| Test | Passes when | If not |
|---|---|---|
| T1 joint and keys | The key goes in by hand and does not rattle. Step between the two outside faces at most 0.2 mm | Too tight: next larger gap in `FIT`. Loose: next smaller one. Step: check the shrinkage value first |
| T1 insert | Stands within 1° of the axis, does not sink when hot. Holds twice the torque of the table. M4 holds 250 N of pull for 10 minutes | Turns: hole 0.1 smaller or two more loops. Boss splits: thicker boss. Tilted: use the tip set and a stand |
| T1 holes | M3 and M4 screws fall through the holes 3.6 and 4.7 | Take the next hole of the row that works and change `HOLE` |
| T1 groove | Width within 0.15 and depth within 0.1 mm. The cord stays in upside down | Width: outer wall slower. Depth: check the first layer height |
| T1 support | Comes off by hand, face flat within 0.2 mm | Support for ABS sticks: use ASA with 0.2, then 0.25 mm distance |
| T2 warping | On a glass plate no corner lifts more than 0.3 mm. The wall leans at most 0.5 mm over 60 mm. No open layer | In this order: glue stick and clean plate, brim 12 mm, longer cooling, ears on the corners, shorter pieces |
| T2 length | After correction within 0.3 mm on 180 mm | New shrinkage value, see above |
| T3 water | Filled with water and dye, lid shut, turned on each side: outside dry after 24 hours. Then one hour at 65 to 70 °C empty, and once more | Leak at the joint: more silicone, DP8010 as a comparison. Leak at the wall: one more loop, nozzle 5 °C hotter, then epoxy coat. Leak at the cord: sand the land |
| T4 dome | Wall at least 2.6 mm everywhere, screw seat flat, outside without open layers, support off without damage | More loops, outer wall slower, or outside up with much more support |

T3 at 24 hours is harder than rain. It does not replace the water test of the whole C2 pod.

## What is not known

- No preset and no plate file was opened in Bambu Studio. Names and values can change with a new version. Run `printer.py --check` with its profile folder.
- The highest plate temperature of the H2C was found only for its sister models (120 °C, E).
- The heated chamber has 65 °C in the search excerpts. A forum title speaks of 70 °C. The page was not read.
- How ASA shrinks in this printer, how well silicone holds on it, and how tight a printed wall is: T2 and T3 answer it.

## Sources

Profile files (P): Bambu Studio 02.09, folder `resources/profiles/BBL`, files for "Bambu Lab H2C 0.4 nozzle" and "0.6 nozzle" with everything they inherit.

Search excerpts (E), read on 2026-12-25:

| Topic | Link |
|---|---|
| Printer, nozzle changer, chamber | [maker blog](https://blog.bambulab.com/bambu-lab-h2c-where-multi-material-vortek-system-meets-engineering-precision), [review](https://tomshardware.com/3d-printing/bambu-lab-h2c-review), [box content](https://www.matterhackers.com/store/l/bambu-lab-h2c-combo-3d-printer/sk/MVFSRXRY), [forum title on 70 °C](https://forum.bambulab.com/t/h2c-new-max-chamber-temp-70c/216062) |
| Chamber temperature, bed levelling | [maker wiki](https://wiki.bambulab.com/en/software/bambu-studio/chamber-temperature), [manual H2](https://wiki.bambulab.com/en/h2/manual/screen-operation) |
| TPU and fibre filaments, side | [TPU guide H2D](https://wiki.bambulab.com/en/h2/h2d-tpu-printing-guide), [limits H2D](https://wiki.bambulab.com/en/filament-acc/filament/h2d-filament-config-limit) |
| Accuracy | [review](https://www.hackster.io/news/the-maker-s-toolbox-bambu-lab-h2c-3d-printer-review-8d2e610d5b5f), [measured blocks](https://makerworld.com/models/2060044) |
| ASA data | [data sheet](https://polyalkemi.no/wp-content/uploads/2024/01/Bambu_ASA_Technical_Data_Sheet.pdf), [expansion, Luran S](https://rolec.com/fileadmin/Media/bb/02/ASA%20Luran-en.pdf) |
| PETG HF data | [shop page](https://eu.store.bambulab.com/en-ro/products/petg-hf) |
| Shrinkage | [maker wiki](https://wiki.bambulab.com/en/knowledge-sharing/3d-prints-shrinkage), [forum](https://forum.bambulab.com/t/whats-your-preferred-method-for-measuring-percent-shrinkage/72940) |
| Warping, slow cooling | [forum](https://forum.bambulab.com/t/asa-filament/181292), [guide](https://printpal.io/wiki/warping-and-curling), [guide](https://help.prusa3d.com/en/article/warping_2011/) |
| Support for ABS | [maker wiki](https://wiki.bambulab.com/en/filament-acc/filament/support-for-abs), [forum on ASA](https://forum.bambulab.com/t/asa-support-material-gap/224344) |
| Plates | [engineering plate](https://www.digitmakers.ca/products/bambu-lab-engineering-plate-h2c) |
| Gaps | [guide](https://www.sovol3d.com/blogs/news/fdm-3d-printing-tolerances-clearances-how-to-design-parts-that-fit) |
| Inserts | [table of ruthex](https://www.3djake.com/ruthex/m2-m3-m4-m5-threaded-insert-assortment-box), [temperature](https://www.prusa3d.com/en/product/heat-set-inserts-m3-standard-100-pcs/), [depth](https://qidi3d.com/blogs/guides/heat-set-inserts-3d-prints) |
| Glue | [DP8010 data sheet](https://multimedia.3m.com/mws/media/1235404O/dp8010-technical-data-sheet.pdf), [study on print plastics](https://libmast.utm.my/Record/ntu-10356%2F139972/Description) |
| Water | [Formlabs](https://formlabs.com/global/white-papers/3d-printing-watertight-enclosures-and-pressure-testing-results/), [Prusa](https://blog.prusa3d.com/watertight-3d-printing-part-2_53638/index.md) |
| Sunlight | [ABS, ASA](https://pmc.ncbi.nlm.nih.gov/articles/PMC8659210), [PETG](https://pmc.ncbi.nlm.nih.gov/articles/PMC10146359/), [roof colour](https://heatisland.lbl.gov/index.php/projects/projects-cool-cars) |
