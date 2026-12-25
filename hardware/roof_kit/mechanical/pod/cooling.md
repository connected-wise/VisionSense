# Cooling of the compact pod: estimate

Status: calculated with [cooling.py](cooling.py), all values in [cooling.json](cooling.json). Nothing was built or measured. The script reads the geometry from [pod.py](pod.py) and runs in about 2 minutes. The air model is a flow network, not CFD.

## Answer

**As drawn: no, for both modules. With the air ducted through the fins (design E): yes for the module plate, but the margin of 5 K is only as large as the error of this estimate.** The footprint can stay. T4000 and T5000 get the same margin, because the T4000 plate may reach 75 °C and the T5000 plate 80 °C (search excerpt).

Two other things in the pod are not solved by design E: the air around the boards (82 and 86 °C) and the lidar (79 to 88 °C). See below.

Module at full power (90 W and 130 W), 50 °C ambient, sun 1000 W/m², car standing, T4000 / T5000:

| Design step | Air, total and through the fins (m³/h) | Plate (°C) | Margin to the plate limit (K) | Highest ambient (°C) | Module power held at 50 °C (W) |
|---|---:|---:|---:|---:|---:|
| A: as drawn | 7, 0 | 143 / 166 | -68 / -86 | -15 / -31 | 0 / 0 |
| B: fan bay wall opened, fans moved and shrouded | 94, 7 | 86 / 96 | -11 / -16 | 39 / 35 | 41 / 60 |
| C: B + cover sheet and side sheets | 82, 82 | 72 / 79 | +3 / +1 | 53 / 51 | 108 / 140 |
| D: C with a front slot instead of the side louvres | 87, 87 | 72 / 78 | +3 / +2 | 53 / 52 | 112 / 144 |
| **E: D + 5 mm fin pitch, 10 mm lid, lidar posts** | 80, 80 | **70 / 75** | **+5 / +5** | **55 / 55** | **134 / 172** |
| F: E + heat pipes, 38 mm deep fans, pod 12 mm longer | 95, 95 | 67 / 71 | +8 / +9 | 58 / 59 | 178 / 228 |

Build the first prototype as E, with drain holes at the lid edge and in the fan bay, and keep the room for F. If the heater test at the end of this page shows less than 5 K of margin, go to F.

## What the air does

- **As drawn, no air reaches the fins.** The front wall of the fan bay is closed above the lid up to z 121, and the fans stand 1 mm behind it. The bay is open at the top, so the fans blow their own air back over the frame.
- **Opening the wall is not enough.** The side louvres face the flat side of the outer fins. The air goes over the fin tips and only 7 % passes between the fins.
- **Side louvres work against the wind.** The pressure at the sides of a moving pod is lower than behind it. With an assumed coefficient of -0.15 the wind cancels the fans at 161 km/h, with -0.5 at 88 km/h. At that point design C misses the limit by 24 and 34 K. A slot under the front edge gains from the wind.
- **The grille throttles the fans.** The fans stand 1 mm in front of it, so only the slots in front of the rotor rings carry air: 49 of 70 cm².
- **The dome covers the whole lid.** The fins see neither sun nor wind. With stopped fans the heat has no way out.

In design E the fans give 118 Pa: 24 Pa for the slot, 23 Pa for the grille, the rest for fins, fan bay and turns. They run at about 30 % of their free flow, close to stall and loud.

## Changes to the shape

| Change | Number that forces it (T4000 / T5000) |
|---|---|
| Open the fan bay wall above the lid over 166 mm, from the lid top to the cover sheet. Move the fans 15 mm back, seal frame and bay roof | 1 mm gap in front of the fans, 7 m³/h |
| Cover sheet 1 mm above the fins, side sheets to the fan bay | +14 / +17 K |
| Intake slot 12 mm high under the dome edge, along the front and both front corners, with mesh. Close the side louvres | 8 mm costs 1 K, 16 mm brings 0.4 K |
| **Raise the lidar by 21 mm or more** | The lowest beam (-22°) already cuts the dome edge by up to 9 mm in the corners as drawn. The slot lifts the dome by another 12 mm |
| Fin pitch 5 mm instead of 6 mm | +2.7 / +3.4 K. 4 mm brings 4.6 / 5.9 K but clogs sooner |
| Lid plate 10 mm instead of 7 mm, 3 mm upward | +1.0 / +1.5 K |
| Lidar on four posts, two in line with the air, no round mast. [strength.md](strength.md) needs the posts anyway, but calculated them 21 mm shorter | 12 mm posts cost 1.7 / 2.1 K, a 110 mm mast 7 / 9 K |
| Cooling plate under the lidar, 300 cm² in the open air, or 20 mm posts | Lidar housing 86 / 88 °C at 22 W without it |
| Back-draught flap behind each fan, and an open wire guard instead of the printed grille | One fan stopped: -1 / -2 K without, +4 / +4 K with both |
| For F: heat pipes or a vapour chamber over 200 x 200 mm. 80 x 38 mm fans | +2.5 / +3.8 K. +0.9 / +1.2 K |
| Fin height: keep 36 mm | 42 mm brings 1.3 / 1.7 K, 24 mm costs 5 / 6 K |

## Design E in other conditions

| 50 °C ambient, module at full power | Margin, T4000 / T5000 (K) | Module power held (W) |
|---|---:|---:|
| Intake mesh fouled, four times the loss | +4 / +3 | 120 / 155 |
| Wind from behind, 36 km/h, car standing | +4 / +4 | 123 / 158 |
| Altitude 2000 m | +4 / +3 | 117 / 152 |
| Battery at 9.5 V, more loss in RK-PWR | +5 / +5 | 132 / 169 |
| Driving 100 km/h | +12 / +12 | 197 / 241 |
| **One fan stopped** | **-1 / -2** | **86 / 115** |
| One fan stopped, flap behind each fan | +3 / +2 | 113 / 147 |
| Both fans stopped, driving 100 km/h | +10 / +10 | 167 / 206 |
| Both fans stopped, driving 50 km/h | -5 / -8 | 63 / 88 |
| Both fans stopped, standing | -59 / -75 | 0 / 0 |

**One fan stopped:** air flows back through the stopped rotor, and the running fan has only its half of the grille. Without flaps the firmware must lower the module power.

**Both fans stopped, standing:** the plate reaches its limit after 1 to 4 minutes. With the module off and everything else at full load, the plate still climbs to about 90 °C. The kit has to shut down completely, not only throttle.

**Start at -25 °C:** the fans are rated from -20 °C (search excerpt) and stay off. At full power the plate settles at 50 °C at night and 60 °C in the sun (T4000), or 71 and 81 °C (T5000). **A T5000 at 130 W in the sun can pass its 80 °C limit with the fans off.** The firmware must cut its power or the kit needs a fan rated for lower temperature. The lid passes +5 °C after 21 to 27 minutes. Standing in the sun, the fans are needed from about -10 °C (T4000) and -26 °C (T5000).

**Air in the closed space:** 82 and 86 °C. [RK-CAR](../../electronics/rk-car/DESIGN.md) assumes 60 °C, [RK-NET](../../electronics/rk-net/DESIGN.md) 65 °C. Gap pads from the hot parts to floor and lid plus a small internal fan bring it to 71 and 74 °C. That is still above both. The boards need the pads, the internal fan and a new check at 75 °C. The pod is not released at 50 °C ambient before that check. The body with cameras and radars reaches 71 to 74 °C, and RK-PWR assumes a floor of 65 °C.

**Lidar:** the four posts end on a lid of 65 to 68 °C. With 12 mm posts the housing reaches 79 to 81 °C at 15 W and 86 to 88 °C at 22 W. The search excerpt gives +85 °C as the upper operating temperature, only with a mount that works as a heat sink. A plate with 300 cm² in the open air gives 75 and 76 °C at 22 W. The outside heat transfer is assumed.

**Heat in the pod, T4000 / T5000:** 213 / 258 W. Module 90 / 130 W, boards and converter losses 61.7 / 66.4 W, cameras and radars 37.4 W, lidar and RK-NAV 24 W ([power.json](../../analysis/results/power.json), worst case, plus 3.4 W for the camera boards). At 9.5 V battery voltage [RK-PWR](../../electronics/rk-pwr/DESIGN.md) loses about 5 / 7 W more. The fans add 17 W behind the fins. The dome absorbs 47 W of sun. When dirty it absorbs 93 W, which costs 0.7 K.

**Temperature steps in design E (K):** intake air 2.7 / 2.9, fins and air 12.5 / 15.1, spreading from the module into the lid 3.6 / 5.7, pad and pedestal 0.8 / 1.2.

## Assumptions and how far off this can be

| Assumption | Basis | Effect of the error on design E (K) |
|---|---|---:|
| Intake air 2 K above ambient over the hot roof. Check: 5 K | assumed | -2.6 / -2.6 |
| Fin heat transfer for channels of the real shape. Check: -20 % | general knowledge | -1.6 / -2.0 |
| 10 % of the outlet air comes back. Check: 30 % | assumed | -1.5 / -1.8 |
| Half of the lidar heat goes into the lid. Check: all | assumed, fits the 12 mm posts | -1.1 / -1.1 |
| Fan 9WPA0824P4G001: 139 m³/h, 210 Pa, minus 10 % for the tight space. Check: minus another 25 % | search excerpt, curve shape assumed | -0.9 / -1.1 |
| Lid 6063, 200 W/mK. Check: 6061, 167 W/mK | general knowledge | -0.8 / -1.2 |
| Painted or anodised body, 10 W/m²K at the sides. Check: half | general knowledge | -0.8 / -0.9 |
| Losses of slot and grille 1.5 times, of the fan bay 2 times | general knowledge | -0.5 / -0.7 each |
| Wind pressure coefficient 0.5 at the front slot, -0.15 at the sides, -0.8 at the front with wind from behind | assumed | wind cases only |
| Phase change pad 0.30 °C·cm²/W. Check: gel | search excerpt | -0.5 / -0.8 |

- All errors at random: about ±4 K. All in the bad direction at once: -11 / -12 K. Design E would then hold full power only up to about 45 °C (T4000) and 43 °C (T5000).
- Take ±5 K for C to F and ±20 % for the air flow. Design B fails over its whole range (-6 to -18 K, -10 to -24 K). For design A the numbers are rough, the no is certain.
- Solver checks (`cooling.py --check`): a finer grid moves the plate by 0.2 K. With the simpler heat transfer formula of [thermal.py](../../analysis/thermal.py) the finned lid of the older large unit gives 0.120 °C/W, thermal.py gives 0.119. That formula (wide parallel plates) is about 1.3 K too good for design E, so this page no longer uses it.
- A separate hand calculation with one lid temperature and one air path gives 70.0 / 74.9 °C and 79 m³/h for design E. The script gives 69.6 / 74.9 °C and 80 m³/h. Both share the assumptions above.
- The 1 mm gap over the fins lets about 3 % of the air pass (hand calculation, about 0.2 K). It is not in the model.
- Not covered: noise, ice, salt and leaves in the fins, uneven flow at the front fin edge, hot spots inside the module.

**First test:** lid with fins, cover sheet, grille and two fans on a 100 x 87 mm heater at 90 and 130 W, with both fans and with one, before any body is machined.
