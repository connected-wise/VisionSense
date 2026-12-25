# Cooling of the pod: estimate

Status: calculated with [cooling.py](cooling.py), all values in [cooling.json](cooling.json). Nothing was built or measured. The script reads the geometry from [pod.py](pod.py), the pads and part losses from [board_temperatures.py](board_temperatures.py), and runs in about 11 minutes. The air model is a flow network, not CFD. Values are given for T4000 / T5000 (90 / 130 W).

## Answer

- **The module plate is safe.** Standing in the sun it reaches 64 / 69 °C at 45 °C ambient and 69 / 74 °C at 50 °C. The limits are 75 / 80 °C (search excerpt). That leaves 11 K at 45 °C and 6 K at 50 °C, with an estimated error of ±4 K.
- **The air inside meets the 70 °C target at 45 °C:** 66.6 / 69.4 °C. It needs all gap pads and one inside fan. Without both it is about 15 K hotter.
- **RK-CAR sets the ambient limit, not the plate.** With all pads and the new parts from [board-temperatures.md](board-temperatures.md), T4000 holds full power up to about 49 °C. T5000 holds it up to 45 °C with almost nothing left.
- **T5000 needs a pad on top of converter U11 (P14).** Without it U11 reaches 138 °C at 45 °C, limit 125 °C, and the module may take only 106 W. With it 123 °C and 135 W. The resistance inside the chip is assumed (20 K/W). The board check gives up to 14 K error for U11, so this must be measured first.
- **The drive also ends at 45 °C.** At 50 °C and 8 W of recording load its controller passes 85 °C by 1 / 4 K. The firmware has to lower the recording rate there.
- **One main fan stopped:** the pod keeps running at 86 / 115 W. **Both stopped and the car stands:** orderly shutdown of the whole kit. Stopping the module alone is not enough.

## Load cases

Module at full power, sun 1000 W/m², car standing, unless the row says otherwise. Box air is the mean in the closed space. "Held" is the module power at which the plate reaches its limit.

| Case | Air (m³/h) | Plate, 45 °C | Box air, 45 °C | Plate, 50 °C | Margin, 50 °C (K) | Box air, 50 °C | Held, 50 °C (W) |
|---|---:|---:|---:|---:|---:|---:|---:|
| **Standing** | 80 | 64 / 69 | 67 / 69 | 69 / 74 | 6.1 / 6.0 | 72 / 74 | 140 / 179 |
| Dirty dome, absorptance 0.6 | 80 | 65 / 70 | 67 / 70 | 70 / 75 | 5.5 / 5.4 | 72 / 75 | 134 / 174 |
| Dirty intake mesh, four times the loss | 64 | 65 / 71 | 68 / 71 | 70 / 76 | 4.8 / 4.5 | 73 / 76 | 127 / 164 |
| Wind from behind, 36 km/h | 67 | 65 / 70 | 67 / 70 | 70 / 75 | 5.1 / 4.8 | 72 / 75 | 130 / 167 |
| Altitude 2000 m | 78 | 66 / 71 | 68 / 71 | 71 / 76 | 4.5 / 4.1 | 73 / 76 | 124 / 161 |
| Battery at 9.5 V | 80 | 64 / 69 | 67 / 70 | 69 / 74 | 5.9 / 5.8 | 72 / 75 | 138 / 177 |
| Driving 100 km/h | 104 | 57 / 61 | 56 / 58 | 62 / 66 | 13 / 14 | 61 / 63 | 206 / 251 |
| Inside fan stopped | 80 | 64 / 69 | 67 / 70 | 69 / 74 | 6.2 / 6.1 | 72 / 75 | 140 / 179 |
| **One main fan stopped, 86 / 115 W** | 39 | 68 / 73 | 70 / 73 | 73 / 78 | 1.6 / 2.0 | 75 / 78 | 96 / 128 |
| One main fan stopped, full power | 39 | 69 / 75 | 71 / 75 | 74 / 80 | 0.9 / -0.4 | 76 / 80 | 96 / 127 |
| Both stopped, driving 100 km/h | 56 | 59 / 64 | 57 / 59 | 64 / 69 | 11 / 11 | 62 / 64 | 179 / 219 |
| Both stopped, driving 50 km/h | 25 | 72 / 80 | 73 / 78 | 77 / 85 | -2.4 / -4.7 | 78 / 83 | 77 / 103 |
| **Both stopped, standing** | 0 | 132 / 155 | 125 / 141 | 137 / 159 | -62 / -79 | 129 / 146 | 0 / 2 |
| Both stopped, standing, module off, the rest on | 0 | 83 / 83 | 87 / 87 | 88 / 88 | | 91 / 91 | 0 / 0 |

- After both fans stop, the plate reaches its limit in 5.0 / 4.0 minutes at 45 °C and in 2.8 / 2.2 minutes at 50 °C. This counts the heat stored in the lid only. With lid and body it takes about twice as long.
- Heat in the pod: 204 / 249 W. The module gives 90 / 130 W, the boards 43 / 48 W, the drive 8 W, the radars 23 W, the lidar 22 W, the cameras 14 W, RK-NAV 3 W.

## Start at -20 °C

The main fans are rated from -20 °C (search excerpt). Below that they stay off.

| Main fans off, -20 °C | T4000 | T5000 |
|---|---:|---:|
| Plate at full power, night / sun | 61 / 72 °C | 83 / 94 °C |
| Plate with the module at 30 W, night / sun | 27 / 38 °C | 27 / 37 °C |
| Highest ambient at full power without fans, night / sun | -5 / -16 °C | -24 / -35 °C |
| Lid passes +5 °C after | 25 min | 19 min |

A T5000 with stopped fans must stay at 90 W. It then reaches about 72 °C in the sun, the same as T4000. The model covers the settled state and one time constant (about 1 h), not ice in the fins.

## Air inside

**Fan:** San Ace 9GT0612P4G001, 60 x 60 x 25 mm, 12 V, 75.6 m³/h, 243 Pa, -40 to +85 °C, with PWM and tacho (all from a search excerpt). It connects to J15 on RK-CAR.

**Place:** flat above the floor, centre x 84, y 36, z 55 to 80. It overlaps no part in the CAD. The gap is 9 mm to the floor and 16 mm to the lid. The nearest face of the module is 11 mm away.

**Air path:** the fan sucks from the floor and blows up at the lid beside the pedestal. The air spreads under the lid to the walls, gives its heat to lid and walls, falls down at the sides and at the rear, and flows back over and under the boards. About 3 m³/h reach the space behind the module carrier.

**Speed:** 50 % PWM. It moves 35 m³/h at 5 Pa and takes 0.7 W. At 30 % the boards see the same air within 0.3 K. At 100 % the air gets 2 K hotter, because the fan then adds its own heat.

| Air at the board, standing (°C) | 45 °C | 50 °C | Inside fan stopped, 50 °C | One main fan, 86 / 115 W, 50 °C | Highest allowed, board check |
|---|---:|---:|---:|---:|---:|
| RK-CAR | 68 / 71 | 73 / 76 | 76 / 79 | 77 / 80 | 72 / 71 |
| RK-NET | 67 / 70 | 72 / 75 | 76 / 79 | 76 / 79 | 77 |
| RK-CAM4 A | 67 / 70 | 72 / 75 | 73 / 75 | 76 / 78 | 76 |
| RK-CAM4 B | 67 / 70 | 72 / 75 | 71 / 74 | 76 / 78 | 76 |
| RK-PWR | 68 / 71 | 73 / 76 | 76 / 80 | 77 / 80 | 78 / 77 |

The last column needs all pads and the new parts of the board check. RK-CAR is limited by its M.2 sockets (80 °C rating) and load switches, T5000 with P14. **At 50 °C RK-CAR is 1 / 5 K over.** The other boards keep 1 to 5 K. A stopped inside fan or main fan costs 3 to 4 K. T5000 then passes the RK-CAR value by 3 K already at 45 °C, and at 50 °C two to three more boards pass theirs.

| Part, standing (°C) | 45 °C | 50 °C | Limit |
|---|---:|---:|---:|
| RK-CAR U11 without P14 | 116 / 138 | 121 / 143 | 125 |
| **RK-CAR U11 with P14** | **104 / 123** | **109 / 128** | 125 |
| RK-CAR U13 | 95 / 99 | 100 / 104 | 125 |
| RK-NET U2 | 87 / 90 | 92 / 95 | 125 |
| RK-CAM4 U7 | 88 / 90 | 93 / 95 | 125 |
| RK-PWR Q6 | 87 / 93 | 92 / 98 | 150 |
| NVMe drive at 8 W, mean surface | 76 / 79 | 81 / 84 | 85, industrial grade |
| **NVMe drive, controller** | 81 / 84 | **86 / 89** | 85 |
| RK-NAV receiver U4 | 73 / 75 | 78 / 80 | 85 |
| Lidar housing at 22 W | 70 / 72 | 75 / 77 | 85 (search excerpt) |

**RK-NAV and lidar:** the cooling plate under the lidar carries both. The neck around it stays at 51 to 57 °C, so the plate loses about two thirds of the lidar heat to the air. The rest, 6 to 8 W, goes down the four posts into the lid.

## Module power held

Standing in the sun. The smaller of plate limit and U11 limit counts.

| Ambient (°C) | U11 without P14 (W) | U11 with P14 (W) | Plate (W) | Held, T4000 / T5000 with P14 (W) |
|---:|---:|---:|---:|---:|
| 35 | 124 | 156 | 256 / 296 | 90 / 130 |
| 40 | 115 | 146 | 217 / 256 | 90 / 130 |
| 45 | 106 | 135 | 178 / 217 | 90 / 130 |
| 50 | 97 | 124 | 138 / 178 | 90 / 124 |
| 55 | 88 | 113 | 99 / 138 | 90 / 113 |
| 45, one main fan | 99 | 124 | 128 / 159 | 86 / 115 |
| 50, one main fan | 90 | 114 | 96 / 127 | 86 / 114 |
| 45, altitude 2000 m | 104 | 131 | 160 / 196 | 90 / 130 |

## What the firmware has to do

No sensor sits on the lid, in the ambient air or at U11. The firmware can read the drive, the module power, three thermistors on RK-PWR, the TMP102 on RK-NAV and the three fan tachos. U11 follows from two of them, as a straight line through eight cases of the model, largest error 1.5 K against the model:

**U11 (with P14) = 0.95 x drive temperature + 0.394 x module power - 3 °C**

| Reading | Action |
|---|---|
| U11 estimate above 122 °C | Lower the module power in steps of 5 W until it is below 118 °C. For T5000 at 45 °C this starts at about 128 W |
| P14 not fitted, T5000 | Fixed power limit of 95 W |
| Drive above 79 °C | Halve the recording rate, then lower the module power by 10 W. Above 82 °C stop recording and close the files. The controller is about 5 K hotter than the mean surface. It is assumed that the sensor of the drive shows the mean surface |
| RK-PWR thermistor above 95 °C, above 110 °C | Lower the module power, switch the bus off (limits from its DESIGN.md) |
| RK-NAV TMP102 above 82 °C | Set the lidar to standby (mode from general knowledge). Above 85 °C switch it off |
| Tacho of one main fan lost | Module to 86 / 115 W at once, warning to the driver |
| Tacho of both main fans lost | Module to 30 W at once. Start the orderly shutdown of the whole kit within 2 minutes when the car stands. Above 50 km/h it may drive on at 60 / 80 W |
| Tacho of the inside fan lost | Warning, service. Boards get 3 K hotter. The U11 rule does the rest |
| TMP102 below -18 °C at power-on | Main fans off, module at 90 W at most. Main fans on when the drive reaches 60 °C, or the TMP102 0 °C. No tacho signal then: stop, warn, retry after 5 minutes |
| Always | Inside fan at 50 % from power-on, also in the cold |

The module and the drive also protect themselves. Those limits were not looked up for this page. **A 10 kOhm thermistor beside U11 on the next RK-CAR board would replace the estimate.**

## What each measure is worth

One thing changed at 50 °C, standing. This is why the air path looks as it does.

| Change | Margin of the plate (K) | Air at RK-CAR (K) |
|---|---:|---:|
| As designed | 6.1 / 6.0 | 73 / 76 °C |
| No cover sheet over the fins, the air goes over the tips | -9.1 / -11.7 | +7 / +8 |
| Fin pitch 6 mm instead of 5 mm | -2.4 / -3.0 | +1.9 / +2.4 |
| Lid plate 7 mm instead of 10 mm | -1.1 / -1.5 | 0 |
| Intake slot 8 mm, 16 mm instead of 12 mm | -0.6, +0.3 | +0.5, -0.2 |
| Open wire guard instead of the grille | +0.4 | -0.3 |
| Main fans 80 x 80 x 38 mm | +1.0 / +1.1 | -0.8 |
| Heat pipes in the lid, 200 x 200 mm | +2.1 / +3.0 | +0.4 / +0.6 |
| No gap pads and no inside fan | -0.7 | +27 / +29 |
| Gap pads, no inside fan | 0 | +2.7 / +3.1 |
| Inside fan, no gap pads | -0.6 | +14 / +15 |
| Ribs under the lid around the fan, 8.5 mm high | 0 | -1.3 / -1.4 |
| Ribs on the floor inside, area doubled | 0 | 0 |
| Ribs under the body outside, area x 1.7 | +0.3 / +0.4 | -0.9 / -1.0 |
| **Flat gasket between lid and body, no metal contact** | +1.0 | **+3.1** |
| Bare metal inside instead of anodised or painted | 0 | +2.6 / +2.8 |

**No ribs are needed.** Ribs under the lid are the reserve if the test shows more than 70 °C.

**The lid must touch the body.** With a flat gasket the floor under the pads gets 7 K hotter (79 / 82 °C).

## Dimensions for the CAD

| Item | Dimension | Number that forces it |
|---|---|---|
| Inside fan | 60 x 60 x 25 mm, centre (84, 36), z 55 to 80, blowing up. Four posts from the floor (z 46) to z 55, hole pitch 50 mm (general knowledge), M4. Keep 9 mm below and 16 mm above free | 3 K at RK-CAR |
| Pads P1 to P13 | As in [board-temperatures.md](board-temperatures.md), no change | 27 K at RK-CAR together with the fan |
| Pad P14 | Top of U11, 4 x 4 x 1 mm, 6 W/mK. Lid boss x 4.5 to 8.5, y -24.7 to -20.7, 27 mm long down from z 96. Better: a boss of 12 x 12 mm that steps down to 4 x 4 mm over the last 8 mm (below z 77, beside choke L3), or one stepped boss with P5. By hand that brings another 2 K | U11 138 to 123 °C, T5000 |
| Pad under the drive | 22 x 70 x 2 mm, 6 W/mK, as in the board check | controller 84 °C at 45 °C for T5000, limit 85 °C |
| Lid joint | Metal to metal, at least 6 mm wide all around, flat within 0.1 mm (assumed). The screws sit in this land, the cord in a groove on its inner side. No flat gasket | 3 K box air, 7 K floor |
| Rim under the lid edge | The CAD has almost no land for the lid, only a 0.6 mm gap to the wall over 9 tenths of the outline. The numbers on this page assume 6 mm of land. Dimensions of the rim in [strength.md](strength.md) | as above, and the seal |
| Surface inside | Anodised or painted, also the lid. Joint faces bare or conversion coated | 2.6 / 2.8 K at the boards |
| Fins, lid, cover sheet, slot, main fans | No change | |

## Assumptions and error

Change at 50 °C when one assumption is wrong:

| Assumption, and the wrong value tried | Basis | Margin of the plate (K) | Air at RK-CAR (K) |
|---|---|---:|---:|
| Intake air 2 K above ambient over the hot roof. 5 K | assumed | -2.5 / -2.5 | +2.2 / +2.2 |
| Heat transfer in the fins. 20 % less | general knowledge | -1.4 / -1.8 | +1.1 / +1.4 |
| 10 % of the outlet air comes back. 30 % | assumed | -1.3 / -1.6 | +1.3 / +1.7 |
| Lid 6063, 200 W/mK. 6061, 167 W/mK | general knowledge | -0.8 / -1.2 | 0 |
| Main fan 9WPA0824P4G001, 139 m³/h, 210 Pa, less 10 %. Another 25 % less pressure | search excerpt | -0.8 / -1.0 | +0.6 / +0.8 |
| Body outside 10 W/m²K at the sides, 6 below. Half | general knowledge | -0.7 / -0.8 | +2.0 / +2.3 |
| Loss of slot and grille. 50 % more | general knowledge | -0.5 / -0.6 | +0.4 / +0.5 |
| Lid joint 1500 W/m²K over 6 mm. 500 | assumed | +0.4 | +1.3 |
| Radars give 30 to 60 % of their heat straight to the outside. Nothing | assumed | -0.3 | +0.7 |
| Heat transfer inside. 30 % less | assumed | 0 | +0.6 |
| All at random (root of the squares) | | ±3.5 / ±4.0 | ±3.9 / ±4.3 |
| All in the bad direction at once | | -8.3 / -9.9 | +11 / +13 |

**Checks**

- The energy balance closes within 0.02 W in every case.
- A 5 mm grid instead of 8 mm (`cooling.py --check`) moves plate, box air and the air at RK-CAR by 0.2 K or less.
- U11 of T5000 at 45 °C by hand. Without P14 it sits 67 K above its air at 5.7 W, so 11.8 K/W. The new path has 20 K/W in the chip, 10 K/W in the pad and 10 K/W in a boss of 4 x 4 x 27 mm, together 41 K/W to a lid of about 62 °C. That gives 121 °C, the model 123 °C.
- Hand calculation with one lid temperature and one metal temperature, no code shared with the model: plate 64.0 / 69.3 °C at 45 °C, the model gives 63.9 / 69.0 °C. Air 76 m³/h against 80. Box air 64.1 / 66.9 °C against 66.6 / 69.4 °C. Floor 63 / 65 °C against 67 / 70 °C. The hand calculation takes the metal as one piece, so it is too cold at the floor. Both share the assumptions above.

**Not covered:** noise, ice, leaves and salt in the fins, uneven flow at the front fin edge, hot spots inside the module, tolerance of the pad gaps, solar load on the lidar.

**First test:** lid with fins, cover sheet, grille and both fans on a 98 x 84 mm heater at 90 and 130 W, with both fans and with one. **Second test:** RK-CAR with the drive, pads P1 to P5 and P14 on a plate held at 75 °C, converter U11 loaded with 130 W, thermocouple on U11.
