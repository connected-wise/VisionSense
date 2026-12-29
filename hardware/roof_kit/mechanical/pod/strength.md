# Strength of the pod: estimate

Status: calculated with [strength.py](strength.py), all values in [strength.json](strength.json). Hand formulas, a small beam model of rails, crossbars and lidar posts, and block models (cubes of 1 to 1.5 mm cut from [pod.py](pod.py)) of single places. Nothing was built or tested. A plate model bends the boards under the gap pads. Run time 10 to 18 minutes, `--quick` without the block models about 5 minutes on two cores.

The last run used the pod with the corrections of the independent check. See [What changed](#what-changed).

## Answer

- **On the road the design holds.** The lowest safeties against yield in driving are 3.5 to 3.8 at the front lugs and 5.5 at the rear toes. With one lever open, which is a fault, they fall to 2.8 and 3.7. The clamps over the rail keep 1.8 from tightening alone.
- **In a crash the pod is held by friction between clamps and crossbars, with a safety of only 1.1 at 4 Nm.** At 6 Nm it is 1.7, but then the clamps keep only 1.2 against yield and the lip of a crossbar slot carries 128 MPa. Ask for the slot of the real crossbar. The sling is the second hold.
- **The boards bend too much under ordinary gap pads.** Pads P1 to P12 must be ultra soft (0.06 MPa), the drive needs foam on its back, and the module joint must be gel. The pedestal may push on the module with 10 N at most, or 34 N with a floor post below RK-NET.
- **The cam needs the steel cap.** On bare aluminium its nose (R5) presses with 508 MPa, and 6061-T6 yields at about 400 MPa. With the cap it is 856 MPa against 1,670 MPa.
- **Two persons can lift with the grips:** safety 3.4 with twice the weight and uneven hands.
- **Shock test (500 m/s², 6 ms) with the pod on a fixture: levers and toes do not carry it.** The fixture must hold the body itself.
- **Drop of 100 mm onto the bare lugs: not survived.** The toes bend from about 40 mm on. The pod needs a transport cradle.

All values use 18 kg for the pod. The CAD weighs 17.1 kg. Wires, glue and coats come on top, about 0.25 kg. The target of the specification is 17 kg. The required safety is 3 against yield in driving.

## What the design relies on

These sizes are in the CAD. A change of one of them needs a new run.

| Item | Dimension | Number that forces it |
|---|---|---|
| Rear toe, leg | 24 x 22 mm, fillets R8 to the floor | safety 5.5 with preload, 3.7 with the other lever open |
| Front lugs | 14 mm thick. Left 26 mm wide, right 24 mm. Fillets R3 in front, R5 behind | safety 3.8 and 3.5 in the worst driving case, 3.0 and 2.8 with one lever open |
| Shoe on the toe | 2 mm G10 laminate, 3 mm steel cap with 1,000 MPa yield or more. The nose of the cam is steel too | 508 MPa on aluminium, limit 400 MPa |
| Liners in hooks and at the rear stops | 1 mm hard plastic (black POM) | insulation, 3.7 MPa on the taper |
| Sling lug | 24 x 12 mm, hole Ø14 | 6.8 kN at 20 mm slack, safety 1.6. At 10 mm slack 2.1 |
| Clamp over the rail | 40 mm long, 8 x M8 T-bolts at 4 Nm, nuts 60 mm long. No hole in the rail. No plastic below | bending 122 MPa beside the rail, 132 MPa in the web, safety 1.8 |
| Lever pin | Ø10 mm, class 10.9 | safety 4.6, and 3.1 at three times the pull |
| Blocks on the rail | 4 x M6 each, two rows, through both side walls of the tube, with sleeves | wall of the tube 46 to 79 MPa, safety 3.0 to 5.2 |
| Rear catch | 1,770 N design load | 590 N in driving, both levers open |
| Grips | Plate 5 mm, two M8 on each side, 16 mm engagement | 230 N each side, plate 70 MPa, safety 3.4 |
| Lid screws | 22 x M4 A2-70, 68 mm apart at most, 2.0 Nm, 8 mm engagement | clamps 4.6 times the load of seal and shock |
| Lid seal | Cord 3 mm. The land outside of it carries metal to metal | heat path, see [cooling.md](cooling.md) |
| Vent | Pressure equalising membrane | without it 44 kPa at 2000 m and 85 °C, 4.6 kN on the lid, screw safety 3.3, lid bulges 0.3 mm |
| Dome screws | 8 x M4 with washer Ø12, 0.5 Nm, hole Ø6 in the dome | 231 N per screw, dome grows by 0.9 mm on 200 mm |
| Module joint | Gel of 7.5 W/mK. Lay it in 8 to 10 thin beads. Close the lid crosswise over 5 minutes | one closed patch of gel needs 75 N at 0.1 mm per minute, beads about 2 N |
| Floor post below RK-NET | To z 54 at (-38.2, 81.2) | strain 440 instead of 480 µm/m, triples the push that the module may take |
| Pads P1 to P12, P14 | Ultra soft, modulus 0.06 MPa or less. Thickness to buy: 1 mm more for P2, P6, P7, P9, 0.5 mm more for all others | table below |
| Foam on the drive | As soft as the pad below, 3 to 3.2 mm before pressing, insulating. The drive must have its chips on one side only | drive bends to 930 µm/m without, 210 with it |
| Connector wall | 4 mm, 4 x M3 in blind bosses | safety 34 at 200 N on the cable |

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
| Lateral 0.5 g, 130 km/h, side gust | 37 | 20 | 37, 20 |
| 160 km/h, head gust: drag 217 N, lift 230 N | 73 | 12 | 73, 21 |
| Same, high: drag 325 N, lift 460 N | 181 | 94 | 254, 188 |
| Pothole rebound, 3.6 g | 145 | 156 | 410, 309 |
| Braking, lateral, pothole, 160 km/h, side gust | 234 | 273 | 653, 425 |
| **Worst driving case: 0.5 g acceleration, pothole, 160 km/h, head gust, high** | **388** | **295** | **811, 590** |
| City crash, 15 g forward | 0, plus 1,721 forward | 260 | 0, 517 |
| Fixture: vibration of the specification, 3 sigma, 15 g | 805 | 867 | not a use case |
| Fixture: shock of the specification, 84 g at the pod | 4,706 | 5,065 | not a use case |

**Preload:** each lever pulls 1,200 N down and 840 N forward, 1,465 N along its line at 35° from vertical. That is 4.1 times the worst driving pull with both levers closed and 2.0 times with the other lever open. Holding capacity of the lever: 2.2 kN.

**Both levers open:** the pod lifts off at 198 km/h without gust, 126 km/h with it, 68 km/h with high coefficients. The rear opens by 7 mm in a pothole, 17 mm at 130 km/h and 29 mm with a gust. The rear catch holds it (590 N, design 1,770 N).

**Sling.** 690 N steady when a loose pod turns its large face into the wind at 160 km/h with a gust. The snatch depends on the slack and on the free length, which follows from the distance of the crossbars:

| Distance of the crossbars (mm) | Free length (mm) | Snatch, tight (kN) | 10 mm slack (kN) | 20 mm slack (kN) | Safety of the 20 kN sling at 20 mm |
|---:|---:|---:|---:|---:|---:|
| 600 | 51 | 1.4 | 5.0 | 6.8 | 2.9 |
| 760 | 129 | 1.4 | 4.0 | 5.3 | 3.8 |
| 940 | 219 | 1.4 | 3.4 | 4.5 | 4.5 |

The lug on the pod carries 5.0 kN with a safety of 2.1 and 6.8 kN with 1.6, both against yield. **Pull the buckle tight. 20 mm is the hard limit.** The sling only works after both levers and the catch have failed.

## Grips and lifting

| | Load | Result |
|---|---|---|
| Two persons, twice the weight, 1.3 for uneven hands | 230 N on each side | plate 70 MPa, safety 3.4. Screws M8: 650 N each, safety 25 |
| Hoist, two of four shackle holes carry | 230 N each | 4 MPa beside the hole |

By hand formulas. The threads sit 16 mm deep in bosses of the side walls. The wall itself was not calculated.

## Insulation from the car

The pod is at battery minus and must not touch the metal of the car. One closed barrier is enough. It lies between the pod and the rails, at eleven places:

| Place | Plastic | Load (N) | Pressure (MPa) |
|---|---|---:|---:|
| 2 front hooks, taper | POM 1 mm | 2,011, preload and one lever open | 3.7 |
| 2 front hooks, flat stop | POM 1 mm | 1,721, crash | 6.2 |
| 2 rear stops | POM 1 mm | 1,721, crash | 4.0 |
| 2 toes, below the steel cap | G10 2 mm | 1,465 preload, 2,185 with the other lever open | 17, 26 |
| Rear catch | G10 1 mm at the ends of the tie | 1,770 design | 15 |
| 4 pads on the rails | EPDM | weight | |

- Hard plastic carries 60 MPa or more, G10 about 400 MPa across the sheet (general knowledge). Creep over years is not calculated.
- EPDM filled with carbon black can conduct. Order an insulating grade.
- The sling is polyester and insulates by itself.
- **The clamps on the crossbars stay metal on metal.** Plastic below the T-bolts loses preload by creep. With 25 % loss (assumed) the slip safety in the crash falls from 1.1 to 0.8. A second barrier there adds no insulation that the first one lacks.

| Pressure of the cam nose (MPa) | Preload | Other lever open | Yields below the surface at |
|---|---:|---:|---:|
| Nose 5 mm, aluminium on aluminium, without the cap | 508 | 620 | 401 |
| Nose 16 mm, aluminium on aluminium | 284 | 347 | 401 |
| **Nose 5 mm, steel on steel cap** | 856 | 1,045 | 1,670 |

The foot of the toe behind the shoe is 15 mm high and keeps a safety of 6.8 and 4.6 (by hand).

## Rails and first mode

| Crossbar distance (mm) | First mode on wing bars (Hz) | On rigid bars (Hz) | Rail stress in driving (MPa) | Safety, 6061-T6 |
|---:|---:|---:|---:|---:|
| 600 | 19 | 68 | 13 | 19 |
| 760 | 18 | 44 | 16 | 15 |
| 900 | 17 | 32 | 19 | 13 |
| 940 | 17 | 30 | 20 | 12 |

- The 16 Hz of the specification needs a crossbar of 31,200 mm⁴ or more. A wing bar has about 40,000 mm⁴ (assumed). With 25,000 mm⁴ the mode falls to 15 Hz.
- In the crash the rails carry 14 MPa and the crossbars 58 MPa.
- **The levers outside and hooks inside the tube twist it** with 31 Nm: 3.8 MPa and 1.6 mrad. The pod tilts by 0.03° in pitch and 0.04° in roll in driving.
- Clamps on the crossbars, 4 Nm: slip safety 7.1 along the car and 12 sideways in driving, 1.1 in the crash. Friction 0.2 assumed.
- Roof load: 23.3 kg on the crossbars, 31.9 kg with 8 kg of rack and the cable. That leaves 18 kg at a 50 kg limit, 43 kg at 75 kg, 2 kg at 34 kg.

## Lidar on its posts

Four posts Ø13 x 110 mm, plate with lidar and RK-NAV.

| | Along | Sideways |
|---|---:|---:|
| First mode (Hz), required 60 | 214 | 223 |
| Safety, vibration 3 sigma | 22 | 24 |
| Safety, shock on the fixture (77 g at the plate) | 3.4 | 3.8 |

The tilt from wind and braking is 0.003°. A post pulls with 1.5 kN and 15 Nm at its foot in the shock. One M5 or M6 screw per post with the engagement above is enough.

## Body around the lugs

The block models give one stress for a peak cube in a sharp corner and one that 0.1 % of the cubes pass. The table uses the second.

| Place and load | MPa | Safety |
|---|---:|---:|
| Front lugs, preload and one lever open, 2,011 N, left / right | 81 / 86 | 3.0 / 2.8 |
| Front lugs, preload and worst driving case, 1,588 N, left / right | 64 / 68 | 3.8 / 3.5 |
| Front lugs, crash, 1,721 N on the tip, left / right | 58 / 62 | 4.1 / 3.9 |
| Front lugs, shock on the fixture, 4,710 N, left / right | 190 / 202 | 1.3 / 1.2 |
| Rear toe, preload, 1,465 N along the lever | 44 | 5.5 |
| Rear toe, preload and other lever open, 2,184 N | 65 | 3.7 |
| Rear toe, shock on the fixture, 6,184 N | 184 | 1.3 |
| Body floor above the toe, preload | 26 | 9.2 |
| Rear stop lug, hit from behind, 1,721 N | 30 | 8.0 |
| Wall at the car connector, 200 N on the cable | 7 | 34 |

- The front lugs keep less than 3 only with one lever open. This is a fault, the pod stays on, and the driver has to stop.
- The connector wall moves by less than 0.01 mm. The screws pull with 260 N each. 2.3 mm of metal stay between the hole and a boss.
- The sling lug was calculated by hand: 154 MPa when the sling pulls sideways, 102 MPa under the hole, both at 6.8 kN.

## Pads and boards

Plate model of each board on its screws. All height tolerances press the pads more: 0.3 mm, for RK-PWR 0.15 mm (assumed). Strain on the board surface, limit 500 µm/m (usual limit for ceramic capacitors and solder balls, general knowledge). Points closer than 5 mm to a screw are left out.

| Board | Soft pads, 0.2 MPa: strain, movement | Ultra soft, 0.06 MPa: strain, movement | Safety |
|---|---:|---:|---:|
| RK-CAR, all pads and the foam of the drive | 1,630, 1.24 mm | 480, 0.38 mm | 1.0 |
| RK-CAR, same, with the floor post below RK-NET | 1,410, 0.93 mm | 440, 0.37 mm | 1.1 |
| RK-NET | 970, 0.61 mm | 360, 0.23 mm | 1.4 |
| RK-CAM4 | 580, 0.26 mm | 200, 0.09 mm | 2.5 |
| RK-PWR | 660, 0.63 mm | 430, 0.40 mm | 1.2 |
| NVMe drive | 1,290, 1.03 mm | 930, 0.79 mm | 0.5 |
| NVMe drive with foam on its back | 250, 0.17 mm | 210, 0.16 mm | 2.4 |
| RK-CAR, pedestal pushes with 300 N | 2,290, 1.46 mm | 2,040, 0.80 mm | 0.2 |

- The largest force is 46 N at P10. All pads together push with about 170 N.
- **The module takes 10 N from the lid, 34 N with the floor post.** Its four spacers stand 7 to 15 mm beside the supports of RK-CAR. A phase change pad needs several hundred newton (general knowledge), so it is out.
- Pads of 3 and 6 W/mK with this softness exist from memory. The order codes are open. Dispensed gel does the same job.
- The limits are close: 480 against 500 µm/m, with an error of about 30 %. A strain gauge on the first RK-CAR beside connector and drive settles it.
- RK-NET is held by three screws and guided by one stud in the CAD. The model takes four screws.

## Dome over the intake

The dome edge spans 192 mm between two posts, 12 mm above the lid frame. Load: 3,660 Pa, 160 km/h with a 20 m/s head gust.

| | As drawn | With a ninth screw at y = 0 |
|---|---:|---:|
| Movement of the edge, net pressure coefficient 2 (mm) | 0.3 | 0.02 |
| Stress (MPa), safety cold | 2.6, 18 | 1.3, 35 |
| First mode (Hz) | 295 | 299 |
| Pressure at which the edge folds up by itself, divided by the load, cold and at 80 °C | 59 and 29 | 847 and 424 |
| Reduced speed U / (f c), cold and at 80 °C | 4.4 and 6.2 | 4.3 and 6.1 |

**The edge is stiff enough and does not diverge. Flutter cannot be excluded.** Plates usually need a reduced speed of more than about 6 (general knowledge, weak). A dome at 80 °C reaches that value at 160 km/h with a gust. A ninth screw does not change it, because the roof of the dome moves in this mode and not the edge. Check it on the first dome with a leaf blower or on the road. If it hums, glue a rib below the front of the dome.

Suction on the whole dome: 473 N with a pothole, design load 1,420 N, 231 N per screw. Under the washer 2.6 MPa, against about 22 MPa for hot ASA.

## Drop and shock

| Pod falls 100 mm onto its toes, rigid floor | Force per toe | Load on the pod | Toe, safety |
|---|---:|---:|---:|
| On both toes | 42 kN | 478 g | 0.62 |
| On one toe | 60 kN | 338 g | 0.44 |

The toe yields from a drop height of about 40 mm. No lug size changes that. A cradle with 4 mm of working travel brings the load to 50 g, which takes about 10 mm of foam (estimate). **Proposal: the pod always stands in a foam cradle that carries the body, not the lugs.** The lidar allows 100 g for 11 ms (search excerpt).

**Shock on the test fixture:** the body answers with 84 g, because its first mode is near the 6 ms pulse. This would take 6.2 kN per lever. The fixture has to clamp the body at the front lugs and at the side walls. How is open.

## What changed

| Change | Effect |
|---|---|
| Mass 18 kg instead of 17 kg, CAD 17.1 kg instead of 15.52 kg | forces from inertia +6 % |
| Toe, front lugs, rim, sling lug, shoes, lever pin and connector bosses are read from the CAD. The run before compared a drawing with proposals | the proposals are built in, the column "as drawn" is gone |
| Rear toe with its real leg of 24 x 22 mm, fillets and shoe | safety 5.5 with preload. The proposal had 3.9, the first drawing 1.3 |
| Right front lug 24 mm wide, 2 mm less than the left one | safety 2.8 instead of 3.0 with one lever open |
| Clamps over the rail instead of feet with a screw through the rail | new check: 122 and 132 MPa, safety 1.8 |
| Crash slip safety | 1.1 instead of 1.2, from the higher mass |
| Sling as long as the way at each distance of the crossbars, instead of one length of 500 mm | 6.8 kN instead of 3.5 kN at 20 mm slack, because a short sling is stiffer |
| Grips | new check, safety 3.4 |
| Dome with dimples and thicker corners as in the CAD | edge moves 0.3 instead of 0.6 mm, but the first mode falls from 362 to 295 Hz |

## Assumptions and error

| Assumption | Basis | Possible error |
|---|---|---|
| Drag 0.8, lift 0.4, side 1.0, air 1.2 times faster over the roof, gust included | assumed | wind forces half to double |
| Crossbar 40,000 mm⁴, feet 1.0 m apart | assumed, 80 x 30 mm wing bar | first mode 15 to 21 Hz |
| Pothole 60 mm deep, 600 mm long, 20 to 100 km/h, quarter car | general knowledge | factor 2, more likely too high |
| Crash 10 g x 1.5 | search excerpt, factor assumed | factor 1.5 |
| Yield 240 MPa for 6061-T6, 450 MPa for A2-70, 900 MPa for class 10.9, 45 MPa for ASA, half when hot | general knowledge | 10 % |
| Seal cord 3 N/mm, friction 0.2, corner stiffness 5 kN/mm, resonance gain 10 | assumed | 30 to 50 % |
| Board modulus 22 GPa, pad modulus 0.06 and 0.2 MPa, gel 300 Pa s | general knowledge, gel assumed | strain 30 %, gel force factor 3 |
| Stress in inside corners | cubes of 1 to 1.5 mm | 20 % |

With twice the driving loads and one lever open, the other lever pulls 1,180 N against 1,200 N of preload.

**Checks**

- Rear toe by hand: 1,200 N down and 840 N forward at (-173.8, 15.9) bend the leg at the floor with 42 Nm. A leg of 24 x 22 mm gets 26 MPa. The block model gives 44 MPa. The rest is the inside corner and the thin floor beside the leg.
- Dome edge, by hand as a flat strip 192 x 60 x 3 mm with fixed ends: 4.8 mm. The block model gives 0.3 mm. The curve and the skirt of the dome make the difference.
- Sag of rails and crossbars 0.0641 mm by hand, 0.0644 mm in the beam model. The vibration spectrum adds up to 27.1 m/s².
- Plate model of the boards on known cases: square plate on four edges 0.5286 mm against 0.5285 mm, its largest strain in the corner 479 against 483 µm/m, strip 0.2911 against 0.2909 mm.
- Block solver on known cases: cantilever 0.126 mm against 0.128 mm by hand, clamped plate 0.0308 against 0.0305 mm.

**Not covered:** fatigue of the lugs and of the lidar posts, the hook on the rail, the lever itself (bought or own part), the side walls around the threads of the grips, vibration of the boards, loads on the sensors inside the pod, creep of the plastic liners, a pod that is not centred between the bars, wind noise, hail.
