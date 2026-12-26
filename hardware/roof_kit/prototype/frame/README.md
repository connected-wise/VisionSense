# Metal frame of the working pod C2

The frame takes the place of the milled housing. A flat base plate carries boards, sensors, lid and all holding points. Nine short posts and a ring carry the finned lid with the lidar. Printed walls stand around it and keep water and wind out. They carry only themselves, the dome and the wind on the dome.

**Nothing was built or tested.** Everything here is calculated from the CAD model. The letters say where a value comes from: C calculated here, M from memory, D our decision, to be proven.

## Limits of use

| Limit | Value | Why |
|---|---|---|
| Where | Bench, parked car, private ground without other traffic | Prototype without any approval |
| Speed | **30 km/h** (D) | Loads on the hooks and levers are about half of those of the road pod, see below |
| Sling | Always hooked in, 20 mm of slack at most | It is the last hold if hooks or levers fail |
| Ambient, standing in the sun | **35 °C**. Up to 40 °C with a painted plate | Air at RK-CAR |
| Module power | T4000 90 W, T5000 100 W | Same reason |
| Water | Rain on a parked car. No jet, no car wash, no spray from a wet road | Strip seal and printed walls |
| Mass | 17.2 kg with walls of 4 mm, and about 0.3 kg for harness, foam and glue (C). **That is 0.5 kg above the 17 kg of the design.** Walls of 3 mm save about 0.3 kg | Strength is calculated with 18 kg |

Two persons lift it. Hold it below the plate edge at the left and at the right side, outside of the rails. Never lift it at the dome, at the printed walls, at the lid or at a radar.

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
| C2-04 camera post | 6 | Bar or plate 25 x 45 x 54 mm | CNC mill, one part for all six cameras |
| C2-05 heat block | 1 | Plate 15 mm | CNC mill, one set-up, four steps |
| C2-06 front lug | 2 | Bar 30 x 30 mm | CNC mill, left and right are the same |
| C2-07 rear stop | 2 | Bar 30 x 20 mm | CNC mill, left and right are the same |
| C2-08 toe for the lever | 2 | Bar 40 x 25 mm | CNC mill, left and right are the same |
| C2-09 striker | 1 | Bar 25 x 20 mm | CNC mill |
| C2-10 lug for the sling | 1 | Bar 30 x 30 mm | CNC mill |
| C2-11, C2-12 radar feet | 1 + 4 | Sheet 3 mm, EN AW-5754 | Laser, one bend. Holes for the radar are missing on purpose, they come after the drawing of the radar you bought |
| C2-13 fan plate | 1 | Sheet 2 mm, EN AW-5754 | Laser, one bend, 8 press nuts M4 |
| C2-14 nut strip | 1 + 4 | Flat bar 8 x 6 mm | Saw, drill, tap |
| C2-15 holder of the connector | 1 | Stainless sheet 3 mm, 1.4301 | Laser, one bend, tap 4 x M3 |

- Order plate, ring and sheets from a sheet service with the DXF files. The other parts go to a milling service with STEP and PDF.
- **Do not anodise.** Leave the parts bare or let them be chromated (conductive). Anodised faces do not conduct, and the frame is the earth.
- The threads for the lugs carry all road loads. Check each M6 thread with a gauge: 6 mm of full thread. Do not cut an M6 thread twice.
- Parts that stay as in the road pod: lid, cup, lidar posts, camera holders, windows, glands, membrane, connector, rails, levers, catch, liners of hooks and stops, steel caps and laminates of the toes, fans, boards, pads.

## Assembly

Torques are in the screw list on sheet 1 and in `c2_frame.py`. Medium thread lock on all screws into aluminium, none on the printed walls.

1. Clean all contact faces. Bolt on the lugs from below: 32 x M6 x 16, 8 Nm. Mark each screw with paint.
2. Heat block, bases for cable ties, earth stud M5 with a ring terminal.
3. RK-PWR, fan plate, RK-NET on their spacers. The gap pads are the same as in the housing, but P6, P7 and P8 need 3.8 mm instead of 3, 3 and 2 mm.
4. EPDM strip 8 x 3 mm on the plate, joint at the rear. Set the printed walls on it. Put sealant below the 18 screw heads and tighten from the middle of each side, 0.6 Nm.
5. RK-CAR. Then **heat paste on both ends of all nine posts**, set posts and ring, 18 x M4 x 50, 2.5 Nm. Foam 3 mm lies between the ledge of the walls and the ring.
6. Camera posts from above through the open wells, M5 x 50, 4 Nm. Move the camera cable C0 by 4 mm and C4 by 10 mm so that they pass beside the posts.
7. Radars with their feet from outside, inside fan, holder of the connector from below with 3 mm EPDM foam between sheet and wall.
8. Lid on the ring with silicone cord, 22 x M4 x 12, 2 Nm. Then lidar, cup and dome as in the road pod.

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

What it can take: rain on a parked car. What it cannot take: a jet, spray from the road, standing under water. There is no IP value. Test it with a watering can for 10 minutes **before the boards go in**, with paper on the plate.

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

Same load cases as in [strength.md](../../mechanical/pod/strength.md): gust of 20 m/s, potholes, braking, one lever open, crash of 15 g. Here with 30 km/h and 18 kg. Yield of the plate 240 MPa.

| Value | C2 at 30 km/h | Road pod |
|---|---:|---:|
| Largest pull in driving, one hook | 149 N | 379 N |
| Largest pull in driving, one lever | 153 N | 287 N |
| One lever open: hook / other lever | 348 / 252 N | 789 / 574 N |
| Preload of each hook and lever | 1200 N | 1200 N |

So with both levers closed the preload is about 8 times the pull, with one lever open 3.5 times.

| Place | Load | Safety |
|---|---|---:|
| Base plate | One lever open, pothole, wind | 4.8 against yield |
| Base plate | Crash 15 g | 3.3 against yield |
| Lugs | One lever open, pothole, wind | 4.5 against yield |
| Screws of the front lug, 6 x M6 | Crash on the flat stop | 3.4 against slip |
| Screws of the rear stop, 2 x M6 | Hit from behind, 1721 N | 1.6 against slip, 6 against shear |
| Sling lug and plate | 3500 N down. The calculated peak is 1334 N | 2.5 against yield |
| Screws of the sling lug, 4 x M6 | 3500 N along the car | 1.5 against slip |
| The same | 3500 N sideways | **slips**, then 1.7 against shear |
| M6 thread in the plate, 5.9 mm | Preload at 8 Nm | 1.7 against stripping |
| Posts with lid and lidar, 6.9 kg | Crash 15 g | 8 against slip |
| Foot of the front radar | 15 g | 2.2 against yield (130 MPa, M) |
| Holder of the connector | 200 N pull at the cable | 1.9 against yield (210 MPa, M) |

- First mode of the whole frame with the lid: 104 Hz up, 133 Hz sideways, 156 Hz along. Camera post 840 Hz, front radar on its foot 55 Hz.
- **Closing the levers bends the frame.** The plate turns by 0.2° below the front cameras C0 and C1, by 0.09° or less below the others, and the lid by 0.03°. Without the lid it is 0.75°. So calibrate the cameras only with the lid on and both levers closed on the rails, and check them again after each fitting.
- After a crash, a drop or a pull of the sling the frame goes out of use.

### Heat

Model of [cooling.md](../../mechanical/pod/cooling.md) with printed walls and this frame. Its error is about 4 K. Standing in the sun, T4000 at 90 W / T5000 at 100 W.

| At 35 °C ambient | Module plate (°C) | Air in the box (°C) | Room to the first board limit (K) | Ambient at which this room is zero (°C) |
|---|---:|---:|---:|---:|
| Milled housing | 55 / 56 | 57 / 57 | 14 / 12 | 49 / 47 |
| **C2, bare, paste at the posts** | 56 / 57 | 64 / 65 | **7 / 5** | **42 / 40** |
| C2, plate painted on the underside and inside | 55 / 56 | 61 / 61 | 10 / 8 | 45 / 43 |
| C2 without paste | 55 / 57 | 69 / 70 | 1.7 / -0.2 | 37 / 35 |

- The module does not suffer, its heat goes straight into the lid. The boards do, because their heat has to pass the posts.
- The base plate gets up to 71 °C in the sun. Do not touch it with bare hands after a hot day.
- With one main fan stopped the room at 35 °C is 1.8 / -0.3 K. Then switch the module down.

### Model checks

`c2_check.py`: 76 checks passed, 0 failed. No collision of the frame with the pod, the rails or the levers. All 139 screws can be reached straight with a key. The boards, camera holders and the lid stand within 0.05 mm of the heights in the housing. The rear lifts out past the open levers by 6°, then the pod comes 22 mm back and up, as the road pod does.

| Mass | kg |
|---|---:|
| Frame C2-01 to C2-15 | 4.74 |
| Its screws and spacers | 0.57 |
| Parts of the road pod that stay | 10.79 |
| Printed walls, 4 mm, solid ASA | 1.15 |
| **Sum** | **17.24** |
| Road pod with the milled housing, same model | 16.74 |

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

- All values here belong to the pod model before its last corrections. The scripts have to run again on the final model.
- The patterns of the radar holes. They are not in the documents we have.
- The threads in the 8 mm plate are short. Tighten one M6 to 10 Nm in a piece of the same plate before the first drive.
- Sealing of strip, foam and connector: only the water test shows it.
- The mass is above the 17 kg of the design. Weigh the finished pod. Above 18 kg the strength values do not hold.
- How often the pod can be clamped without a new calibration of the cameras. Measure it with one target wall and five fittings.
