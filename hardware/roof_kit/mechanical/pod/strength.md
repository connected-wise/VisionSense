# Strength of the pod: estimate

Status: calculated with [strength.py](strength.py), all values in [strength.json](strength.json). Hand formulas, a small beam model of rails, crossbars and lidar posts, and block models (cubes of 1 to 1.5 mm cut from [pod.py](pod.py)) of single places. Nothing was built or tested. Run time about 8 minutes, `--quick` without the block models about 1.5 minutes.

## Answer

- **On the road the design holds, after one change: the rear toes are too weak.** As drawn, the leg of the toe (10 x 14 mm) carries 180 MPa from the lever preload alone, safety 1.3 against yield. With the other lever open it yields. A leg of 24 x 22 mm brings 3.9 and 2.6.
- **The hooks 38 mm further in and the levers 33 mm further out cost little.** Worst driving pull 378 N per hook and 289 N per lever. The tubes twist by 1.5 mrad at 3.7 MPa.
- **The lid has almost no land to sit on.** A 12 mm wide strip along the lid edge finds metal under only 8 % of its area: narrow steps in front and behind. Seal, screws and the heat path into the body need a rim all around.
- **Shock test (500 m/s², 6 ms) with the pod on a fixture: the levers and toes do not carry it.** The fixture must hold the body itself.
- **Drop of 100 mm onto the bare lugs: not survived.** The toes bend from about 30 mm on. The pod needs a transport cradle.

All values use 17 kg for the pod. The CAD weighs 15.52 kg. Lugs, rim, bosses for the pads and the inside fan add about 0.7 kg (estimate). The required safety is 3 against yield in driving.

## Dimensions for the CAD

Kit coordinates in mm. x forward, y left, z up from the top of the crossbars. Both sides are mirrored.

| Item | Dimension | Number that forces it |
|---|---|---|
| **Rear toe, leg** | x -162 to -138, y 143 to 165 (24 x 22 mm instead of 10 x 14). Fillet R8 to the floor on the cam side for y 143 to 160, R8 in front over the full width. Foot and cam face stay | safety 1.3 as drawn, 3.9 with the change |
| **Front lug** | x 166 to 180 (14 mm instead of 12). Fillet to the floor R3 in front (the hook top at z 39 leaves 3 mm), R5 behind | safety 2.9 as drawn, 3.6 with the change, one lever open |
| Rear stop lug | no change, 12 x 26 mm | safety 7.9 in the crash |
| **Sling lug, new** | x -206 to -182, y -56 to -44 (12 mm thick), z 12 to 42, hole Ø14 along y at x -194, z 29, edges R2 | 3.5 kN, safety 3.0 |
| **Lid rim, new** | Along the whole lid edge, also along the four corner pockets: 16 mm wide from the lid edge inward, 5 mm deep (z 91 to 96). At each screw a boss Ø10, 10 mm deep, thread not drilled through. 0.34 kg | 8 % of the edge has land today, the rest a 0.6 mm gap |
| Lid screws | 22 x M4 A2-70, spacing 68 mm at most, 2.0 Nm, 6 mm thread engagement at least, 8 mm where there is room. Outside the seal | clamps 5.1 times the load of the seal |
| Lid seal | Silicone cord 3 mm in a groove in the lid, on the inner 5 mm of the rim. The outer 11 mm touch metal to metal and carry the screws, 6 mm from the lid edge | heat path, see [cooling.md](cooling.md) |
| Vent | Pressure equalising membrane in the body. It is not in the CAD | sealed: 44 kPa at 2000 m and 85 °C, 4.9 kN on the lid, screw safety 3.5, lid bulges 0.3 mm |
| Dome screws | 8 x M4 with washer Ø12, 0.5 Nm, hole Ø6 in the dome, 8 mm thread | 230 N per screw, dome grows by 0.9 mm on 200 mm |
| Dome edge | no ninth post | moves 0.6 mm at most, slot is 12 mm |
| Lever pin | Ø10 mm, class 10.9, instead of Ø9 | safety 2.35 with Ø9, 3.2 with Ø10 |
| Hook and lever blocks on the rail | 4 x M6 each, two rows 22 mm apart, through both side walls of the tube, with sleeves | tube wall safety 3.1. Screws in one wall only were not checked again |
| Clamp feet | 8 x M8 T-bolts at 4 Nm, nuts 60 mm long, no change | slip safety 7.7 driving, 1.2 in the crash |
| Rear catch | 1,730 N design load instead of 1,300 N | 577 N in driving |
| Connector wall | 4 mm stays. Hole Ø40, 4 x M3, 6 mm engagement in the bosses | safety 13 at 200 N on the cable |

The proposed toes, front lugs, sling lug and rim were cut against every part of the CAD. Nothing overlaps. The rim is clear of all parts down to z 86.

**Clash to solve:** the hole of the car connector (Ø40 at z 70) reaches z 90. A rim deeper than 5 mm would cut it. Keep the 10 mm screw bosses out of x -102 to -58 on the right side.

**Thread in 6061-T6.** At the engagement in the table the screw yields before the thread strips:

| Screw, engagement | Thread strips at (kN) | Screw yields at (kN) |
|---|---:|---:|
| M3, 6 mm | 5.9 | 2.3 |
| M4, 8 mm (6 mm) | 10.5 (7.9) | 4.0 |
| M5, 10 mm | 16.4 | 6.4 |
| M6, 12 mm | 23.6 | 9.0 |
| M8, 16 mm | 42.0 | 16.5 |

## Forces at the holding points

Gust 20 m/s. Pull per corner, with a factor of 1.3 for uneven sharing. "High" means drag 1.2 and lift 0.8 instead of 0.8 and 0.4.

| Load case | Hook (N) | Lever (N) | One lever open: hook, other lever (N) |
|---|---:|---:|---:|
| Braking 0.8 g | 0 | 0 | 0, 0 |
| Lateral 0.5 g, 130 km/h, side gust | 41 | 23 | 45, 23 |
| 160 km/h, head gust: drag 210 N, lift 229 N | 78 | 16 | 78, 28 |
| Same, high: drag 316 N, lift 458 N | 186 | 98 | 264, 195 |
| Pothole rebound, 3.6 g | 136 | 151 | 390, 296 |
| Braking, lateral, pothole, 160 km/h, side gust | 225 | 266 | 630, 409 |
| **Worst driving case: 0.5 g acceleration, pothole, 160 km/h, head gust, high** | **378** | **289** | **789, 575** |
| City crash, 15 g forward | 0, plus 1,625 forward | 248 | 0, 493 |
| Fixture: vibration of the specification, 3 sigma, 15 g | 754 | 834 | not a use case |
| Fixture: shock of the specification, 84 g at the pod | 4,408 | 4,872 | not a use case |

**Preload:** each lever pulls 1,200 N down and 840 N forward, 1,465 N along its line at 35° from vertical. That is 4.2 times the worst driving pull with both levers closed and 2.1 times with the other lever open. Holding capacity of the lever: 2.1 kN.

**Both levers open:** the pod lifts off at 189 km/h without gust, 117 km/h with it, 62 km/h with high coefficients. The rear opens by 6 mm in a pothole, 17 mm at 130 km/h and 30 mm with a gust. The rear catch holds it (577 N, design 1,730 N).

**Sling:** 687 N steady when a loose pod turns its large face into the wind at 160 km/h with a gust. The snatch depends on the slack: 3.5 kN at 20 mm, 5.0 kN at 50 mm, 6.8 kN at 100 mm. The 20 kN sling keeps a safety of 5.7, 4.0 and 2.9. The sling lug is designed for 3.5 kN, so 20 mm slack is a hard limit.

## Rails and first mode

| Crossbar distance (mm) | First mode on wing bars (Hz) | On rigid bars (Hz) | Rail stress in driving (MPa) | Safety, 6061-T6 |
|---:|---:|---:|---:|---:|
| 600 | 19 | 71 | 12 | 20 |
| 760 | 18 | 45 | 15 | 16 |
| 900 | 17 | 33 | 18 | 13 |
| 940 | 17 | 31 | 19 | 13 |

- The 16 Hz of the specification needs a crossbar of 29,400 mm⁴ or more. A wing bar has about 40,000 mm⁴ (assumed). With 25,000 mm⁴ the mode falls to 15 Hz.
- In the crash the rails carry 13 MPa and the crossbars 55 MPa.
- **The levers outside and hooks inside the tube twist it** with 30 Nm: 3.7 MPa and 1.5 mrad. The pod tilts by 0.03° in pitch and 0.04° in roll in driving.
- Roof load: 21.3 kg on the crossbars, 29.9 kg with 8 kg of rack and the cable. That leaves 20 kg at a 50 kg limit, 45 kg at 75 kg, 4 kg at 34 kg.

## Lidar on its posts

Four posts Ø13 x 110 mm, plate with lidar and RK-NAV.

| | Along | Sideways |
|---|---:|---:|
| First mode (Hz), required 60 | 226 | 235 |
| Safety, vibration 3 sigma | 25 | 27 |
| Safety, shock on the fixture (76 g at the plate) | 3.9 | 4.3 |

The tilt from wind and braking is 0.003°. A post pulls with 1.3 kN and 13 Nm at its foot in the shock. One M5 or M6 screw per post with the engagement above is enough.

## Body around the lugs

The block models give one stress for a peak cube in a sharp corner and one that 0.1 % of the cubes pass. The table uses the second.

| Place and load | As drawn: MPa, safety | Proposal: MPa, safety |
|---|---:|---:|
| Front lug, preload and one lever open, 1,989 N | 84, 2.9 | 67, 3.6 |
| Front lug, crash, 1,625 N on the tip | 60, 4.0 | 43, 5.6 |
| Front lug, shock on the fixture, 4,408 N | 186, 1.3 | 149, 1.6 |
| **Rear toe, preload, 1,465 N along the lever** | **180, 1.3** | **62, 3.9** |
| Rear toe, preload and other lever open, 2,167 N | 267, 0.9 | 91, 2.6 |
| Rear toe, shock on the fixture, 5,948 N | 731, 0.3 | 251, 1.0 |
| Body floor above the toe, preload | 87, 2.8 | 36, 6.6 |
| Rear stop lug, hit from behind, 1,625 N | 30, 7.9 | no change |
| Wall at the car connector, 200 N on the cable | | 18, 13 |

- The proposed toe keeps less than 3 with the other lever open. This is a fault, the pod stays on, and the driver has to stop. A thicker leg does not help much, because the thin floor above the toe then takes the load.
- The connector wall moves 0.07 mm. The screws pull with 260 N each. Only 2.4 mm of metal stay between the hole and a boss.
- The sling lug was calculated by hand: 79 MPa when the sling pulls sideways, 53 MPa under the hole.

## Dome over the intake

The dome edge spans 192 mm between two posts, 12 mm above the lid frame. Load: 3,660 Pa, 160 km/h with a 20 m/s head gust.

| | As drawn | With a ninth screw at y = 0 |
|---|---:|---:|
| Movement of the edge, net pressure coefficient 2 (mm) | 0.6 | 0.03 |
| Stress (MPa), safety cold | 4, 11 | 2, 23 |
| First mode of the edge (Hz) | 362 | 421 |
| Pressure at which the edge folds up by itself, divided by the load, cold and at 80 °C | 33 and 16 | 646 and 323 |
| Reduced speed U / (f c), cold and at 80 °C | 3.6 and 5.0 | 3.1 and 4.3 |

**The edge is stiff enough and does not diverge.** Flutter cannot be excluded by a hand formula. The reduced speed is low, and plates usually need more than about 6 (general knowledge, weak). Check it on the first dome with a leaf blower or on the road. The ninth screw is the remedy if the edge hums.

Suction on the whole dome: 472 N, design load 1,417 N, 230 N per screw. Under the washer 2.6 MPa, against about 22 MPa for hot ASA.

## Drop and shock

| Pod falls 100 mm onto its toes, rigid floor | Force per toe | Load on the pod | Toe, safety |
|---|---:|---:|---:|
| On both toes | 29 kN | 345 g | 0.56 |
| On one toe | 41 kN | 244 g | 0.40 |

The toe yields from a drop height of about 30 mm. No lug size changes that. A cradle with 4 mm of working travel brings the load to 50 g, which takes about 10 mm of foam (estimate). **Proposal: the pod always stands in a foam cradle that carries the body, not the lugs.** The lidar allows 100 g for 11 ms (search excerpt).

**Shock on the test fixture:** the body answers with 84 g, because its first mode is near the 6 ms pulse. This would take 5.9 kN per lever. The fixture has to clamp the body at the front lugs and at the side walls. How is open.

## Assumptions and error

| Assumption | Basis | Possible error |
|---|---|---|
| Drag 0.8, lift 0.4, side 1.0, air 1.2 times faster over the roof, gust included | assumed | wind forces half to double |
| Crossbar 40,000 mm⁴, feet 1.0 m apart | assumed, 80 x 30 mm wing bar | first mode 15 to 21 Hz |
| Pothole 60 mm deep, 600 mm long, 20 to 100 km/h, quarter car | general knowledge | factor 2, more likely too high |
| Crash 10 g x 1.5 | search excerpt, factor assumed | factor 1.5 |
| Yield 240 MPa for 6061-T6, 450 MPa for A2-70, 900 MPa for class 10.9, 45 MPa for ASA, half when hot | general knowledge | 10 % |
| Seal cord 3 N/mm, friction 0.2, corner stiffness 5 kN/mm, resonance gain 10 | assumed | 30 to 50 % |
| Stress in inside corners | cubes of 1 to 1.5 mm | 20 % |

With twice the driving loads and one lever open, the other lever pulls 1,150 N against 1,200 N of preload.

**Checks**

- Rear toe as drawn, by hand: 1,200 N down and 840 N forward at (-173.8, 15.9) bend the leg at the floor with 42 Nm. On 10 x 14 mm that gives 180 MPa, plus 9 MPa pressure, together 189 MPa. The block model gives 180 MPa.
- Dome edge, by hand as a flat strip 192 x 60 x 3 mm with fixed ends: 4.8 mm and 125 Hz. The block model gives 0.6 mm and 362 Hz. Both differ by the same factor of 8 in stiffness, which is the curve and the skirt of the dome.
- Sag of rails and crossbars 0.0606 mm by hand, 0.0608 mm in the beam model. The vibration spectrum adds up to 27.1 m/s².
- Block solver on known cases: cantilever 0.126 mm against 0.128 mm by hand, clamped plate 0.0308 against 0.0305 mm.

**Not covered:** fatigue of the lugs and of the lidar posts, the hook on the rail, the lever itself (bought or own part), screws in one tube wall, loads on boards and sensors inside the pod, a pod that is not centred between the bars, wind noise, hail.
