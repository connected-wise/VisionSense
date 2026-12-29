# Metal frame of the working pod C2

The frame takes the place of the milled housing. A flat base plate carries boards, sensors, lid and all holding points. Nine short posts and a ring carry the finned lid with the lidar. Printed walls stand around it and keep water and wind out. They carry only themselves, the dome and the wind on the dome.

**Nothing was built or tested.** Everything here is calculated from the CAD model. The letters say where a value comes from: C calculated here, M from memory, D our decision, to be proven.

## Limits of use

| Limit | Value | Why |
|---|---|---|
| Where | Bench, parked car, private ground without other traffic | Prototype without any approval |
| Speed | **30 km/h** (D) | Loads on the hooks and levers are about half of those of the road pod, see below |
| Sling | Always hooked in, 20 mm of slack at most | It is the last hold if hooks or levers fail. The lug is made for the pull at 30 km/h, **not for the pull of the road pod** |
| Ambient, standing in the sun | **35 °C**. Up to 40 °C with a painted plate | Air at RK-CAR |
| Module power | T4000 90 W, T5000 100 W | Same reason |
| Water | Rain on a parked car. No jet, no car wash, no spray from a wet road | Strip seal and printed walls |
| Mass | 17.4 to 17.7 kg with harness, foam and glue (C). **That is 0.4 to 0.7 kg above the 17 kg of the design** | Strength is calculated with 18 kg |

Lifting to the roof: three persons. C2 has no carrying grips, because printed walls cannot hold them. So the hoist of the road pod does not fit here. Hold the pod below the plate edge at the left and at the right side, outside of the rails. Never lift it at the dome, at the printed walls, at the lid or at a radar.

## Files

| File | Content |
|---|---|
| [C2-frame.pdf](C2-frame.pdf) | 9 sheets: assembly with part and screw list, all parts with sizes, room for the printed walls |
| [dxf/](dxf/) | Contours 1:1 for laser, water jet and milling: C2-01, C2-02, flat sheets C2-11, C2-12, C2-13, C2-15. Layer names say depth and thread. `C2-walls.dxf` is for the split of the printed parts |
| [step/](step/) | One STEP file for each part, `C2-00_frame.step` with all parts in place |
| [c2_frame.py](c2_frame.py) | The model. Takes all places from the pod model |
| [c2_check.py](c2_check.py) | Collisions, screws, tool access, room for the walls, rails, mass |
| [c2_strength.py](c2_strength.py), [strength.json](strength.json) | Strength at 30 km/h |
| [c2_heat.py](c2_heat.py), [heat.json](heat.json) | Temperatures against the milled housing |
| [drawings.py](drawings.py) | Writes PDF, DXF and STEP |

Coordinates are those of the pod: x to the front, y to the left, z up from the top of the crossbars, origin in the axis of the lidar.

## Parts and how to make them

No welding. All parts are bolted. Aluminium is EN AW-6082-T6 or 6061-T6 where nothing else is said.

| Part | Qty | Made from | Work |
|---|---:|---|---|
| C2-01 base plate | 1 | Plate 8 mm, 415 x 395 mm | CNC mill, two set-ups: from above outline, pockets, blind threads. From below countersinks, counterbores, threads for the lugs |
| C2-02 lid ring | 1 | Plate 5 mm | Laser or water jet, then tap 22 x M4 and countersink 18 holes |
| C2-03 post | 9 | Flat bar 30 x 12 mm | Saw, mill both ends to 41 mm in one clamping, drill 2 holes |
| C2-04 camera post | 6 | Bar or plate 30 x 50 x 60 mm | CNC mill, one part for all six cameras |
| C2-05 heat block | 1 | Plate 15 mm | CNC mill, one set-up, four steps |
| C2-06 front lug | 2 | Bar 35 x 35 mm | CNC mill, left and right are the same |
| C2-07 rear stop | 2 | Bar 30 x 25 mm | CNC mill, left and right are the same |
| C2-08 toe for the lever | 2 | Bar 45 x 30 mm | CNC mill, left and right are the same |
| C2-09 striker | 1 | Bar 30 x 25 mm | CNC mill |
| C2-10 lug for the sling | 1 | Bar 35 x 35 mm | CNC mill |
| C2-11, C2-12 radar feet | 1 + 4 | Sheet 3 mm, EN AW-5754 | Laser, one bend. Holes for the radar are missing on purpose, they come after the drawing of the radar you bought |
| C2-13 fan plate | 1 | Sheet 2 mm, EN AW-5754 | Laser, one bend, 8 press nuts M4 |
| C2-14 nut strip | 1 + 4 | Flat bar 8 x 6 mm | Saw, drill, tap |
| C2-15 holder of the connector | 1 | Stainless sheet 3 mm, 1.4301 | Laser, one bend, tap 4 x M3 |

- Order plate, ring and sheets from a sheet service with the DXF files. The other parts go to a milling service with STEP and PDF.
- **Do not anodise.** Leave the parts bare or let them be chromated (conductive). Anodised faces do not conduct, and the frame is the earth.
- **The 32 threads M6 for the lugs carry all road loads, and they are short.** The core hole is 7 mm deep in a plate of 8 mm, the screw goes 5.9 mm in, about 5.1 mm of thread carry (C). Ask for milled threads. A tap has a tapered end of 1.5 mm or more and does not cut full thread down to 5.9 mm in this hole (M).
- Check each M6 thread: a gauge or a screw must go in 6.2 mm by hand. Ask for three trial threads in a rest of the same plate, same tool, same set-up. Tighten them to 10 Nm. If one strips, do not use the plate. Never cut a thread twice.
- Parts that stay as in the road pod: lid, cup, lidar posts, camera holders, caps of the camera wells, windows, glands, membrane, connector, rails, levers, catch, liners of hooks and stops, steel caps and laminates of the toes, fans, boards, pads.

## Assembly

Torques are in the screw list on sheet 1 and in `c2_frame.py`. Medium thread lock on all screws into aluminium, none on the printed walls.

**The frame stands on two bars.** The lugs reach 39 mm below the plate. Take two wooden bars 45 x 45 x 300 mm, cut from straight timber, and lay them across the car direction with their middle at x = -70 and x = 80. They touch only the bare plate, the lugs hang 6 mm above the bench (C). For screws from below move the bars to the edge of the bench so that this part hangs over it, or turn the frame over while it is still empty.

The boards go in last. So the water test finds an empty box, and after it only dome, well caps and lid come off again. Walls, posts and ring stay as they were tested.

| Step | Work |
|---:|---|
| 1 | **Lugs**, 32 x M6 x 16 from below, 8 Nm. Clean all contact faces. Tighten rear stops, striker and sling lug at once, in the middle of their play. Leave front lugs and toes finger tight. Set the plate on the finished rails and close both levers: they pull the front lugs into the hooks. Both front lugs must touch their hooks, feeler gauge 0.05 mm. Now tighten front lugs and toes, there is room for the key from below (C). Set the gap behind both rear stops to 0.5 ±0.1 mm with the shims RK1-228, as in the [installation guide](../../docs/installation-guide.md). Mark each screw with paint |
| 2 | Heat block, bases for cable ties, earth stud M5 with a ring terminal, fan plate. The fan plate does not go in later |
| 3 | EPDM strip 8 x 3 mm on the plate, joint at the rear. Set the glued walls on it. Sealant below the 18 screw heads, tighten from the middle of each side, 0.6 Nm |
| 4 | **Heat paste on both ends of all nine posts.** Posts and ring, 18 x M4 x 50, 2.5 Nm. Foam 3 mm lies between the ledge of the walls and the ring |
| 5 | Camera posts from above through the open wells, M5 x 50, 4 Nm. All six can come out again from above when the lid is off (C) |
| 6 | Holder of the connector from below, with 3 mm EPDM foam between sheet and wall. Connector, glands, membrane, windows. Close each gland with a piece of round rod |
| 7 | **Water test**, see [Water](#water). Lid with its cord, 22 screws. Six caps RK1-121 to RK1-123 with seals RK1-141 on the wells, then the dome: four of its posts stand on the caps. After the test only dome, caps and lid come off |
| 8 | **Boards, all from above through the ring** (C, ways in the table below): RK-PWR, RK-NET, RK-CAR, module, camera shelves, inside fan. Lid beside the pod, plugs, flat cables and the order of the screws as in steps 2 to 8 of the [mechanical assembly](../../mechanical/README.md#assembly). The gap pads are the same as in the housing, but P6, P7 and P8 are two layers of 2.5 mm, pressed to 3.8 mm |
| 9 | Radars with their feet from outside, fans, cameras. The screws of the radar feet come from below: move the wooden bars so that this side of the pod hangs over the edge of the bench, and hold the other side down. Lay the camera cable C0 6 mm and C4 10 mm away from the posts of the side cameras. The model shows them in the way of the housing, there they would touch |
| 10 | Lid on the ring with a new silicone cord, 22 x M4 x 12, 2 Nm. **Then the six caps go on the wells again.** They come off before the lid and go on after it, because their corners stand over its edge (C). Then mesh, lidar, cup and dome as in the road pod. The mesh covers one screw of each front cap |

| Board | Way in, seen from its place |
|---|---|
| RK-PWR | Straight down, 27 mm in front of its place, to 15 mm above it. Push it 24 mm to the rear, lower it to 5 mm, push the last 3 mm, set it down. Its plugs go on before RK-NET. Some of its screws need a ball end key, tilted by 15 degrees or less |
| RK-NET | Down, 5 mm in front of its place and 1 mm to the right. At 20 mm above its place push it over, then down |
| RK-CAR, module, inside fan | Straight down |
| Camera shelf A (left) | Down, 2 mm to the right of its place. At 18 mm push it over, then down |
| Camera shelf B (right) | Down, 4 mm behind its place and 4 mm to the left. At 12 mm push it over, then down |

### Small parts that differ from the housing

The boards stand on bought spacers here, so some screws are longer. The spacers are plain sleeves without a thread. These lengths are not in the screw list of the road pod, only M3 x 8 is.

| Place | Spacer | Screw |
|---|---|---|
| RK-PWR | 8 x M3, 2 mm, 6 mm wide | 7 x M3 x 8. The covered corner at (-146, -119) takes the hexagon spacer M3 x 20 **with a stud of 8 mm**. With 6 mm only 2.4 mm are in the plate |
| RK-NET | 5 x M2.5, 4 mm, 5 mm wide | 3 x M2.5 x 10. A set screw M2.5 x 10 stands in the corner below RK-CAR |
| RK-CAR above RK-NET | 1 plain sleeve, 10 mm, 5 mm wide, hole 2.8 | 1 x M2.5 x 20 through both boards into the plate. The spacer RK1-133 of the housing does not fit: its stud is 3 mm too short |
| RK-CAR | 5 x M2.5, 8 mm, 5 mm wide, below the ones of the carrier | 4 x M2 x 20. Below the SFP cage a set screw M2.5 x 16 |
| Camera shelves | 8 x M3, 10 mm, 5.5 mm wide, plain hole | 8 x M3 x 16, low head |
| Inside fan | 4 x M4, 5 mm, 8 mm wide | 4 x M4 x 35 |

**Screws in the printed walls: 24 of the well caps (M3 x 10) and 2 of the mesh (M3 x 6).** They go into threads cut in ASA, there is no room for inserts. Cut the threads with an M3 hand tap before the walls go on the plate, see [Put C2 together](../print/README.md#put-c2-together). No thread lock on ASA. Tighten by hand to 0.2 Nm (assumed, try it on a scrap piece with the same hole first), not to the 0.9 and 0.6 Nm of the metal pod. Stripped hole: fill it with epoxy and cut it again.

### Paste and paint

The posts carry heat from the plate to the lid. Dry joints cost 5 K, no posts would cost 22 K in the air of the box (C). So paste is a must.

Matt black paint on the underside and on the free inside faces of the plate brings another 3 K. Paint before the assembly and mask all contact faces: lugs, holder, posts, heat block, spacers, pads, radar feet, camera posts, earth stud and the 10 mm wide line of the strip. No paint in a thread.

### Earth and insulation

- All metal parts are one earth. Plate, posts, ring and lid touch metal to metal. The radars, the camera holders and the shell of the connector get earth through their metal feet.
- Measure from the earth stud to each of these parts, to the lid and to the shell of the connector: 0.1 Ω or less (D).
- The frame is battery minus and must stay insulated from the car, as in the road pod. The same plastic liners at hooks and stops, the laminate below the steel caps and the rubber pads do that.
- Measure on the rails with the cable unplugged: 1 MΩ or more when dry. Do this at each fitting.

## Water

The plate has no hole into the closed space, except the 18 screws of the walls. They end in blind inserts. The seal line is 1532 mm long. Rain that gets behind the walls into the pockets of radars and fans runs off over the plate edge and through two drains.

What it can take: rain on a parked car. What it cannot take: a jet, spray from the road, standing under water. There is no IP value.

**Test, step 7 of the assembly.** The box has no boards in it. Dry paper on the plate. Close it: lid, six caps RK1-121 to RK1-123 with seals RK1-141 on the wells, then the dome. Without the caps the water runs through the wells into the box. Pour with a watering can for 10 minutes, from above and from all sides. No hose, no jet. Take off dome, caps and lid. The paper must be dry. If it is not, find the place with coloured water, seal it and repeat. After the test walls, posts and ring stay on. Only the lid gets a new cord.

## Where the printed walls meet the frame

This list is for the split of the printed parts. Contours are on sheet 9 and in `dxf/C2-walls.dxf`. In Python they are `SEAL_FOOT`, `BAND`, `WALL_X`, `ROOM`, `RING_PLAN` and `PLATE_PLAN` of `c2_frame.py`.

| Face or hole | Place | Height z (mm) |
|---|---|---|
| Top of the plate | Whole foot | 50 |
| EPDM strip 8 x 3 mm, pressed to 2 mm | 4 mm to each side of `SEAL_FOOT` | 50 to 52 |
| **Underside of the printed foot**, flat, 8 mm wide | On the strip | **52** |
| 18 inserts M4, hole 9.1 mm deep from below | `WALL_X`, table on sheet 9. Boss 9.8 mm | 52 to 61, room up to 62 |
| Room for the foot | `ROOM['foot of the walls']` | 50 to 56 |
| Room for the wall | `ROOM['wall beside the closed space']`, 1 mm inside to 3 mm outside of the housing face | 50 to 91 |
| Ledge below the ring, with 3 mm foam pressed to about 2 mm | `ROOM['ledge below the ring']`, cut out at the nine posts | top at 89, room 85 to 91 |
| Ring | Outer contour `RING_PLAN`, 0.6 mm gap to the wall | 91 to 96 |
| Drip edge | Outside of the plate edge, gap 0.8 mm | 52 down to 46 |
| Legs of the camera posts | Leave out the fields `WELL_LEGS`, 17 x 25 mm at each camera. The wall goes around them | 50 to 104 |
| Notch for the front radar | x from 182.5, y -74 to 74. No plate here | 42 to 50 |
| Trough for the plugs of the fans | x to -184.5, y -40.5 to 64.5 | from 46 |
| Pad behind the connector | x -105 to -55, outer face at y -204, 3 mm foam in front of it. Round pocket 40.5 mm around (-80, z 70), 5.5 mm deep, for the barrel. Behind it an opening 30 mm wide, z 57 to 84, for the wires (M, try it with the real wires). 4 blind holes 4 x 5 mm at 38.1 mm distance for the ends of the screws | 46 to 94 |
| Cable glands of the corner radars, M12 | 4 mm higher than in the housing | 62 |
| Cable gland of the front radar, M12 | As in the housing | 72 |
| Cable gland of the fans, M16 | 8 mm higher than in the housing | 66 |
| Membrane, M12 | As in the housing | 72 |

- Keep the joints of the quarters at x = 0 and y = 0. No screw is nearer than 14 mm to them.
- The holes in the plate are 5.8 mm for M4. ASA grows up to 0.8 mm more than the plate at the corner screws from 20 to 70 °C (C, with expansion values from memory). Do not glue the walls to the metal.
- Nothing of the walls may touch lid, posts, radar feet or camera posts. Gap 0.5 mm or more.
- The screw at (-155.5, -28.6) and its neighbours sit close to RK-PWR. The foot is cut out there for the board, see the green field on sheet 9.

## Numbers

All calculated, nothing measured.

### Strength at 30 km/h

Same load cases as in [strength.md](../../mechanical/pod/strength.md): gust of 20 m/s, potholes, braking, one lever open, crash of 15 g. Here with 30 km/h and 18 kg. Yield of the plate 240 MPa. Run on the CAD model of 26 December 2026.

| Value | C2 at 30 km/h | Road pod |
|---|---:|---:|
| Largest pull in driving, one hook | 149 N | 388 N |
| Largest pull in driving, one lever | 152 N | 295 N |
| One lever open: hook / other lever | 347 / 251 N | 811 / 589 N |
| Preload of each hook and lever | 1200 N | 1200 N |

So with both levers closed the preload is about 8 times the pull, with one lever open 3.5 times.

| Place | Load | Safety |
|---|---|---:|
| Base plate | One lever open, pothole, wind | 4.8 against yield |
| Base plate | Crash 15 g | 3.3 against yield |
| Lugs | One lever open, pothole, wind | 4.5 against yield |
| Screws of the front lug, 6 x M6 | Crash on the flat stop | 3.4 against slip |
| Screws of the rear stop, 2 x M6 | Hit from behind, 1721 N | 1.6 against slip, 6 against shear |
| Sling lug and plate | 2811 N, the peak at 20 mm of slack, down | 3.1 against yield |
| Screws of the sling lug, 4 x M6 | 2811 N along the car | 1.9 against slip |
| The same | 2811 N sideways | **slips**, then 2.1 against shear |
| M6 thread in the plate, 5.1 mm carry | Preload at 8 Nm | 1.5 against stripping |
| The same, badly cut, 4.5 mm carry | 8 Nm / trial at 10 Nm | 1.3 / 1.06. Anything worse strips in the trial |
| Posts with lid and lidar, 6.9 kg | Crash 15 g | 8 against slip |
| Foot of the front radar | 15 g | 2.2 against yield (130 MPa, M) |
| Holder of the connector | 200 N pull at the cable | 1.9 against yield (210 MPa, M) |

- First mode of the whole frame with the lid: 104 Hz up, 133 Hz sideways, 156 Hz along. Camera post 840 Hz, front radar on its foot 55 Hz.
- **Closing the levers bends the frame.** The plate turns by 0.2° below the front cameras C0 and C1, by 0.09° or less below the others, and the lid by 0.03°. Without the lid it is 0.75°. So calibrate the cameras only with the lid on and both levers closed on the rails, and check them again after each fitting.
- The road pod has a calculated pull of 6811 N in the sling. The screws of C2 do not hold that sideways: 0.86 against shear. So C2 never goes on a road.
- After a crash, a drop or a pull of the sling the frame goes out of use.

### Heat

Model of [cooling.md](../../mechanical/pod/cooling.md) with printed walls and this frame. Its error is about 4 K. Standing in the sun, T4000 at 90 W / T5000 at 100 W.

| At 35 °C ambient | Module plate (°C) | Air in the box (°C) | Room to the first board limit (K) | Ambient at which this room is zero (°C) |
|---|---:|---:|---:|---:|
| Milled housing | 55 / 56 | 57 / 57 | 14 / 12 | 49 / 47 |
| **C2, bare, paste at the posts** | 56 / 57 | 64 / 65 | **7 / 5** | **42 / 40** |
| C2, plate painted on the underside and inside | 56 / 57 | 61 / 61 | 10 / 8 | 45 / 43 |
| C2 without paste | 56 / 57 | 69 / 70 | 1.8 / -0.1 | 37 / 35 |

- The converter U11 on RK-CAR is not in the column of the room, it has its own value. With its pad P14 on top it reaches 100 / 105 °C at 35 °C ambient in the bare C2, limit 125 °C. The finer model of the board audit gives about 8 K more. So P14 and the limit of 100 W count for C2 too.
- The module does not suffer, its heat goes straight into the lid. The boards do, because their heat has to pass the posts.
- The base plate gets up to 71 °C in the sun. Do not touch it with bare hands after a hot day.
- With one main fan stopped the room at 35 °C is 1.9 / -0.2 K. Then switch the module down.

### Model checks

`c2_check.py`: 89 checks passed, 0 failed. No collision of the frame with the pod, the rails or the levers. There is room for the key at every screw, in the order of the assembly above. Only RK-PWR needs a ball end key. The two wooden bars touch the bare plate only. The boards, camera holders and the lid stand within 0.05 mm of the heights in the housing. The rear lifts out past the open levers by 6°, then the pod comes 22 mm back and up, as the road pod does.

| Mass | kg |
|---|---:|
| Frame C2-01 to C2-15 | 4.74 |
| Its screws, spacers and small parts | 0.58 |
| Parts of the road pod that stay | 10.82 |
| Printed walls, by the slicer / as solid ASA | 1.00 / 1.23 |
| Harness, glue and foam (assumed) | 0.30 |
| **Sum** | **17.4 to 17.7** |
| Road pod with the milled housing, same model, without harness | 17.10 |

Thinner walls bring nothing: the printed walls are already 3 mm where they are free, and solid.

## Run it again

```bash
python c2_frame.py        # model, list of parts with mass
python c2_check.py        # checks, exit code 1 if one fails
python c2_strength.py     # writes strength.json, about 10 minutes. With a name only this block, for example: c2_strength.py plate
python c2_heat.py         # writes heat.json, about 15 minutes
python drawings.py        # writes PDF, DXF and STEP
```

All sizes come from `../../mechanical` and `../../spec`. When they change, run all five. Nothing has to be typed in by hand, except the numbers in this README.

| Variable | Use |
|---|---|
| `RK1_MODEL` | Other folder that holds `mechanical/` and `spec/`, for a trial version of the pod |
| `C2_POD_CACHE`, `C2_HEAT_CACHE` | File that keeps the meshes for the next run. Delete it when the pod has changed |

## Open

- The CAD of the pod is not released. All files and values here belong to its state of 26 December 2026. After a change run the five scripts again, see above.
- The patterns of the radar holes. They are not in the documents we have.
- Sealing of strip, foam and connector: only the water test shows it.
- The mass is above the 17 kg of the design. Weigh the finished pod. Above 18 kg the strength values do not hold.
- A carrier for the hoist. Until then three persons lift C2.
- How often the pod can be clamped without a new calibration of the cameras. Measure it with one target wall and five fittings.
