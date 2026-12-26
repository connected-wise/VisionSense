# Cooling of the pod: estimate

Status: calculated with [cooling.py](cooling.py), all values in [cooling.json](cooling.json). Nothing was built or measured. The script reads the geometry from [pod.py](pod.py), the pads and part losses from [board_temperatures.py](board_temperatures.py), and runs in about 12 minutes. The air model is a flow network, not CFD. Last run: on the pod with the corrections of the independent check, see [What changed](#what-changed). Values are given for T4000 / T5000 (90 / 130 W). **T5000 is limited to 100 W until the four tests in section 13 of the [system design](../../docs/system-design.md) have passed.** The 130 W columns show what the cooling can do later.

## Answer

- **The module plate is safe.** Standing in the sun it reaches 65 / 71 °C at 45 °C ambient and 70 / 76 °C at 50 °C. The limits are 75 / 80 °C (search excerpt). That leaves 9 to 10 K at 45 °C and 4 to 5 K at 50 °C, with an estimated error of ±4 K.
- **T5000 at 100 W** has 14 K at 45 °C and 9 K at 50 °C at the plate.
- **The air inside meets the 70 °C target at 45 °C:** 66.7 / 69.5 °C. It needs all gap pads and one inside fan. Without both it is about 15 K hotter.
- **RK-CAR sets the ambient limit, not the plate.** With all pads and the new parts from [board-temperatures.md](board-temperatures.md), T4000 holds full power up to about 49 °C. T5000 at 100 W holds up to about 48 °C, at 130 W only up to 45 °C with almost nothing left.
- **Converter U11 on RK-CAR limits T5000. It needs pad P14 on its top, for both modules.** At 130 W and 45 °C it reaches 136 °C without the pad and 122 °C with it, limit 125 °C. A second, finer model from the board audit gives about 8 K more. At 100 W and 50 °C the two models give 113 and 119 °C with the pad, 125 and 132 °C without it. So 100 W holds with P14, also with one main fan stopped (117 and 123 °C). Measure U11 before the limit is lifted.
- **The drive ends between 45 and 50 °C.** At 50 °C and 8 W of recording load its controller stands at 85 / 88 °C, the limit is 85 °C. The firmware has to lower the recording rate there.
- **One main fan stopped:** the pod keeps running at 86 W (T4000) and 100 W (T5000, 115 W later). **Both stopped and the car stands:** orderly shutdown of the whole kit. Stopping the module alone is not enough.

## Load cases

Module at full power, sun 1000 W/m², car standing, unless the row says otherwise. Box air is the mean in the closed space. "Held" is the module power at which the plate reaches its limit.

| Case | Air (m³/h) | Plate, 45 °C | Box air, 45 °C | Plate, 50 °C | Margin, 50 °C (K) | Box air, 50 °C | Held, 50 °C (W) |
|---|---:|---:|---:|---:|---:|---:|---:|
| **Standing** | 80 | 65 / 71 | 67 / 69 | 70 / 76 | 4.9 / 4.3 | 72 / 74 | 126 / 162 |
| Dirty dome, absorptance 0.6 | 80 | 66 / 71 | 67 / 70 | 71 / 76 | 4.3 / 3.7 | 72 / 75 | 122 / 157 |
| Dirty intake mesh, four times the loss | 64 | 66 / 72 | 68 / 71 | 71 / 77 | 3.7 / 2.7 | 73 / 76 | 116 / 149 |
| Wind from behind, 36 km/h | 67 | 66 / 72 | 67 / 70 | 71 / 77 | 3.9 / 3.1 | 72 / 75 | 118 / 152 |
| Altitude 2000 m | 77 | 67 / 73 | 68 / 71 | 72 / 78 | 3.3 / 2.3 | 73 / 76 | 113 / 146 |
| Battery at 9.5 V | 80 | 65 / 71 | 67 / 71 | 70 / 76 | 4.8 / 4.1 | 72 / 76 | 125 / 160 |
| Driving 100 km/h | 104 | 58 / 63 | 56 / 58 | 63 / 68 | 12 / 12 | 61 / 63 | 186 / 226 |
| Inside fan stopped | 80 | 65 / 71 | 67 / 70 | 70 / 76 | 5.0 / 4.4 | 72 / 75 | 127 / 162 |
| **One main fan stopped, 86 / 115 W** | 39 | 70 / 74 | 70 / 73 | 75 / 80 | 0.4 / 0.5 | 75 / 78 | 89 / 118 |
| One main fan stopped, full power | 39 | 70 / 77 | 71 / 75 | 75 / 82 | -0.2 / -2.1 | 76 / 80 | 88 / 117 |
| Both stopped, driving 100 km/h | 56 | 60 / 65 | 57 / 59 | 65 / 70 | 10 / 9.7 | 62 / 64 | 163 / 199 |
| Both stopped, driving 50 km/h | 25 | 73 / 81 | 73 / 78 | 78 / 86 | -3.5 / -6.3 | 78 / 83 | 72 / 97 |
| **Both stopped, standing** | 0 | 134 / 157 | 125 / 142 | 138 / 161 | -64 / -81 | 130 / 146 | 0 / 2 |
| Both stopped, standing, module off, the rest on | 0 | 83 / 83 | 87 / 87 | 88 / 88 |  | 91 / 91 | 0 / 0 |

- After both fans stop, the plate reaches its limit in 4.0 / 3.0 minutes at 45 °C and in 2.0 / 1.4 minutes at 50 °C. This counts the heat stored in the lid only. With lid and body it takes about 2.6 times as long.
- Heat in the pod: 204 / 249 W. The module gives 90 / 130 W, the boards 43 / 48 W, the drive 8 W, the radars 23 W, the lidar 22 W, the cameras 14 W, RK-NAV 3 W.

## Start at -20 °C

The main fans are rated from -20 °C (search excerpt). They start only when the module is above 5 °C, see [the table for the firmware](#what-the-firmware-has-to-do).

| Main fans off, -20 °C | T4000 | T5000 |
|---|---:|---:|
| Plate at full power (90 / 130 W), night / sun | 62 / 73 °C | 86 / 96 °C |
| Plate with the module at 30 W, night / sun | 27 / 38 °C | 27 / 38 °C |
| Highest ambient at full power without fans, night / sun | -7 / -18 °C | -26 / -37 °C |
| Lid passes +5 °C after | 26 min | 20 min |

A T5000 with stopped fans must stay at 90 W. It then reaches about 73 °C in the sun, the same as T4000. The model covers the settled state and one time constant (about 1 h), not ice in the fins.

## Air inside

**Fan:** San Ace 9GT0612P4G001, 60 x 60 x 25 mm, 12 V, 75.6 m³/h, 243 Pa, -40 to +85 °C, with PWM and tacho (all from a search excerpt). It connects to J15 on RK-CAR.

**Place:** flat above the floor, centre x 84, y 40.3, z 55 to 80. It overlaps no part in the CAD. The gap is 9 mm to the floor and 16 mm to the lid. The nearest face of the module is 11 mm away.

**Air path:** the fan sucks from the floor and blows up at the lid beside the pedestal. The air spreads under the lid to the walls, gives its heat to lid and walls, falls down at the sides and at the rear, and flows back over and under the boards. About 3 m³/h reach the space behind the module carrier.

**Speed:** 50 % PWM. It moves 35 m³/h at 5 Pa and takes 0.7 W. At 30 % the boards see the same air within 0.3 K. At 100 % the air gets 2 K hotter, because the fan then adds its own heat.

| Air at the board, standing (°C) | 45 °C | 50 °C | Inside fan stopped, 50 °C | One main fan, 86 / 115 W, 50 °C | Highest allowed, board check |
|---|---:|---:|---:|---:|---:|
| RK-CAR | 68 / 71 | 73 / 76 | 75 / 79 | 77 / 79 | 72 / 71 |
| RK-NET | 67 / 70 | 72 / 75 | 76 / 79 | 76 / 79 | 77 |
| RK-CAM4 A | 67 / 70 | 72 / 75 | 72 / 75 | 76 / 78 | 76 |
| RK-CAM4 B | 67 / 70 | 72 / 75 | 71 / 74 | 76 / 78 | 76 |
| RK-PWR | 68 / 71 | 73 / 76 | 76 / 80 | 77 / 80 | 78 / 77 |

The last column needs all pads and the new parts of the board check. RK-CAR is limited by its M.2 sockets (80 °C rating) and load switches, T5000 with P14. **At 50 °C RK-CAR is 1 / 5 K over**, T5000 at 100 W 2 to 3 K. The other boards keep 1 to 5 K. A stopped inside fan or main fan costs 3 to 4 K. T5000 then passes the RK-CAR value by 3 K already at 45 °C, and at 50 °C two to three more boards pass theirs.

| Part, standing (°C) | 45 °C | 50 °C | Limit |
|---|---:|---:|---:|
| RK-CAR U11 without P14 | 114 / 136 | 119 / 141 | 125 |
| **RK-CAR U11 with P14** | **103 / 122** | **108 / 126** | 125 |
| RK-CAR U13 | 94 / 98 | 99 / 103 | 125 |
| RK-NET U2 | 87 / 89 | 92 / 94 | 125 |
| RK-CAM4 U7 | 88 / 90 | 93 / 95 | 125 |
| RK-PWR Q6 | 87 / 92 | 92 / 97 | 150 |
| NVMe drive at 8 W, mean surface | 75 / 77 | 80 / 82 | 85, industrial grade |
| **NVMe drive, controller** | 80 / 83 | **85 / 88** | 85 |
| RK-NAV receiver U4 | 73 / 75 | 78 / 80 | 85 |
| Lidar housing at 22 W | 70 / 72 | 75 / 77 | 85 (search excerpt) |

**RK-NAV and lidar:** the cooling plate under the lidar carries both. The air in the neck around it stays at 52 to 57 °C, so the plate loses about two thirds of the lidar heat to the air. The rest, 6 to 8 W, goes down the four posts into the lid.

## Module power held

Standing in the sun. The smaller of plate limit and U11 limit counts, and 100 W for T5000 until the four tests named at the end of this page have passed.

| Ambient (°C) | U11 without P14 (W) | U11 with P14 (W) | Plate (W) | **Limit of plate and U11, with P14 (W)** | T5000 later, if the test confirms the model (W) |
|---:|---:|---:|---:|---:|---:|
| 35 | 128 | 160 | 232 / 268 | 90 / 100 | 130 |
| 40 | 119 | 149 | 197 / 232 | 90 / 100 | 130 |
| 45 | 109 | 138 | 161 / 197 | 90 / 100 | 130 |
| 50 | 100 | 127 | 125 / 161 | 90 / 100 | 127 |
| 55 | 91 | 116 | 90 / 125 | 90 / 100 | 116 |
| 45, one main fan | 102 | 127 | 118 / 147 | 86 / 100 | 115 |
| 50, one main fan | 93 | 116 | 89 / 118 | 86 / 100 | 115 |
| 45, altitude 2000 m | 107 | 134 | 146 / 179 | 90 / 100 | 130 |

**Full power ends at 49 / 48 °C, RK-CAR sets this.** The rows for 50 and 55 °C do not count RK-CAR and the drive. They are not a permission. The step to 55 °C with less power is not checked.

**Second model for U11.** The board audit used a finer copper model with no shared code. It gives 146 °C as built and 129 °C with a pad on top, at 70 °C air and 5.7 W. Scaled to this air:

| T5000 at 100 W, with P14 | Plate, margin | Air at RK-CAR | Drive | U11, this model | U11, audit model |
|---|---:|---:|---:|---:|---:|
| 45 °C, standing | 66 °C, 14 K | 69 °C | 75 °C | 108 °C | 114 °C |
| 50 °C, standing | 71 °C, 9 K | 74 °C | 80 °C | 113 °C | 119 °C |
| 50 °C, one main fan stopped | 77 °C, 3 K | 78 °C | 84 °C | 117 °C | 123 °C |

In the audit model U11 reaches 125 °C with P14 at 125 W (45 °C) and 114 W (50 °C). Without P14 it is 97 and 89 W.

## What the firmware has to do

No sensor sits on the lid, in the ambient air or at U11. The firmware can read the drive, the module power, three thermistors on RK-PWR, the TMP102 on RK-NAV and the three fan tachos. U11 follows from two of them, as a straight line through eight cases of the model:

**U11 (with P14) = 0.95 x drive temperature + 0.387 x module power - 3 °C**

Against the last run of the model the line reads 1.1 K low on average and 2.5 K at most. The audit model gives about 5 K more at 100 W. So the power goes down from an estimate of 118 °C, where the audit model stands close to the limit of 125 °C. The software has the same values ([rk1_heat.py](../../software/linux/host/root/usr/lib/rk1/rk1_heat.py)); a test compares it with this table.

| Reading | Action |
|---|---|
| T5000, always | Power limit of 100 W until the four tests have passed |
| U11 estimate above 118 °C | Lower the module power in steps of 5 W until it is below 115 °C |
| P14 not fitted, T5000 | Do not run it. For a bench test: 90 W, up to 45 °C |
| Drive above 79 °C | Halve the recording rate, then lower the module power by 10 W. Above 82 °C stop recording and close the files. The controller is about 5 K hotter than the mean surface. It is assumed that the sensor of the drive shows the mean surface |
| RK-PWR thermistor above 95 °C, above 110 °C | Lower the module power, switch the bus off (limits from its DESIGN.md) |
| RK-NAV TMP102 above 82 °C | Set the lidar to standby (mode from general knowledge). Above 85 °C switch it off |
| Tacho of one main fan lost | Module to 86 W (T4000) or 100 W (T5000) at once, warning to the driver |
| Tacho of both main fans lost | Module to 30 W at once. Start the orderly shutdown of the whole kit within 2 minutes when the car stands. Above 50 km/h it may drive on at 60 / 80 W |
| Tacho of the inside fan lost | Warning, service. Boards get 3 K hotter. The U11 rule does the rest |
| Module below 5 °C at power-on | Main fans off, module at 90 W at most, with either type. Main fans on when the module passes 5 °C, off again below 0 °C. So a fan full of ice is not switched on before the pod has warmed up. No tacho signal then: stop, warn, retry after 5 minutes |
| Always | Inside fan at 50 % from power-on, also in the cold |

The module and the drive also protect themselves. Those limits were not looked up for this page. **A 10 kOhm thermistor beside U11 on the next RK-CAR board would replace the estimate.**

## What each measure is worth

One thing changed at 50 °C, standing. This is why the air path looks as it does.

| Change | Margin of the plate (K) | Air at RK-CAR (K) |
|---|---:|---:|
| As designed | 4.9 / 4.3 | 73 / 76 °C |
| No cover sheet over the fins, the air goes over the tips | -8.5 / -11 | +6 / +8 |
| Fin pitch 6 mm instead of 5 mm | -2.4 / -3.0 | +1.9 / +2.5 |
| Lid plate 7 mm instead of 10 mm | -1.1 / -1.6 | 0 |
| Intake slot 8 mm, 16 mm instead of 12 mm | -0.5 / -0.7, +0.3 | +0.4 / +0.6, -0.2 |
| Open wire guard instead of the grille | +0.3 / +0.4 | -0.2 / -0.3 |
| Main fans 80 x 80 x 38 mm | +0.9 / +1.1 | -0.7 / -0.9 |
| Heat pipes in the lid, 200 x 200 mm | +2.2 / +3.1 | +0.4 / +0.6 |
| No gap pads and no inside fan | -0.7 | +26 / +29 |
| Gap pads, no inside fan | +0.1 | +2.5 / +2.9 |
| Inside fan, no gap pads | -0.6 | +14 / +15 |
| Ribs under the lid around the fan, 8.5 mm high | 0 | -1.3 / -1.4 |
| Ribs on the floor inside, area doubled | 0 | 0 |
| Ribs under the body outside, area x 1.7 | +0.3 / +0.4 | -0.8 / -1.0 |
| **Flat gasket between lid and body, no metal contact** | +1.0 | **+3.4** |
| Phase change pad under pressure instead of gel on the module | +1.2 / +1.7 | 0 |
| Bare metal inside instead of anodised or painted | 0 | +2.6 / +2.8 |

**No ribs are needed.** Ribs under the lid are the reserve if the test shows more than 70 °C.

**The lid must touch the body.** With a flat gasket the floor under the pads gets 7 K hotter (79 / 82 °C).

## Dimensions that the numbers need

All of them are in the CAD. `cooling.py` reads the sizes from there.

| Item | Dimension | Number that forces it |
|---|---|---|
| Inside fan | 60 x 60 x 25 mm, centre (84, 40.3), z 55 to 80, blowing up. Keep 9 mm below and 16 mm above free | 3 K at RK-CAR |
| Pads P1 to P13 | As in [board-temperatures.md](board-temperatures.md) | 26 K at RK-CAR together with the fan |
| Pad P14, part of the design | Top of U11, 6 W/mK, below a stepped boss of the lid | U11 136 to 122 °C at 130 W |
| Pad under the drive | 22 x 70 x 2 mm, 6 W/mK. Foam on the back of the drive | controller 83 °C at 45 °C for T5000, limit 85 °C |
| Softness of all pads, foam, floor post | See [strength.md](strength.md) | boards bend |
| Module joint | Dispensed gel, 7.5 W/mK, nominal gap 1.0 mm, measured in every unit | 0.5 mm more gel costs about 0.7 / 1.1 K (by hand). A pad under pressure would bring 1.2 / 1.7 K, but RK-CAR does not carry the pressure |
| Lid joint | Metal to metal, at least 6 mm wide all around, flat within 0.1 mm (assumed). The cord lies in a groove. No flat gasket | 3 K box air, 7 K floor |
| Surface inside | Anodised or painted, also the lid. Joint faces bare or conversion coated | 2.6 / 2.8 K at the boards |

## What changed

The run before used the model as it was before the independent check.

| Change in the model | Effect |
|---|---|
| Gel above the module 1.0 mm at nominal height instead of 0.6 mm, so 1.33 instead of 0.80 K cm²/W | plate +0.6 / +0.8 K |
| Lid as in the CAD: alloy 6063, 45 fins 1.6 mm thick, seats of the lidar posts counted as metal. The run before stopped at these seats | below 0.5 K together |
| Housing with four heights below the land, bosses, wider raised floors. Pad below the drive on its corrected place | drive 1.4 K colder, U11 0.6 K colder |
| Inside fan at y 40.3 instead of 36 | below 0.3 K at the boards |

Plate at 45 °C: 65.1 / 70.7 °C, before 64.4 / 69.7 °C. Box air: 66.7 / 69.5 °C, before 66.6 / 69.4 °C. The run used RK-PWR 8 mm beside its place in the CAD. An earlier run of both places differs by 0.1 K or less. No rule for the firmware changes.

## Assumptions and error

Change at 50 °C when one assumption is wrong:

| Assumption, and the wrong value tried | Basis | Margin of the plate (K) | Air at RK-CAR (K) |
|---|---|---:|---:|
| Intake air 2 K above ambient over the hot roof. 5 K | assumed | -2.5 / -2.5 | +2.2 / +2.2 |
| Heat transfer in the fins. 20 % less | general knowledge | -1.4 / -1.8 | +1.1 / +1.4 |
| 10 % of the outlet air comes back. 30 % | assumed | -1.3 / -1.6 | +1.3 / +1.7 |
| Lid 6063, 200 W/mK. 6061, 167 W/mK | general knowledge | -0.8 / -1.2 | +0.1 |
| Main fan 9WPA0824P4G001, 139 m³/h, 210 Pa, less 10 %. Another 25 % less pressure | search excerpt | -0.8 / -1.0 | +0.6 / +0.8 |
| Body outside 10 W/m²K at the sides, 6 below. Half | general knowledge | -0.7 / -0.8 | +2.0 / +2.3 |
| Loss of slot and grille. 50 % more | general knowledge | -0.5 / -0.6 | +0.4 / +0.5 |
| Gel 1.33 K cm²/W. 50 % thicker (1.5 mm) | general knowledge, change by hand | -0.7 / -1.1 | 0 |
| Lid joint 1500 W/m²K over 6 mm. 500 | assumed | +0.4 | +1.4 |
| Radars give 30 to 60 % of their heat straight to the outside. Nothing | assumed | -0.3 | +0.7 |
| Heat transfer inside. 30 % less | assumed | 0 | +0.6 |
| All at random (root of the squares) | | ±3.5 / ±4.0 | ±4.0 / ±4.4 |
| All in the bad direction at once | | -8.3 / -9.9 | +11 / +13 |

**Checks**

- The energy balance closes within 0.02 W in every case.
- A 5 mm grid instead of 8 mm (`cooling.py --check`) moved plate, box air and the air at RK-CAR by 0.2 K or less. This was tried on the model before the last corrections.
- U11 of T5000 at 130 W and 45 °C by hand. Without P14 it sits 66 K above its air at 5.7 W, so 11.6 K/W. The new path has 20 K/W in the chip, 10 K/W in the pad and 10 K/W in a boss of 4 x 4 x 27 mm, together 41 K/W to a lid of about 62 °C. That gives 120 °C, the model 122 °C.
- Hand calculation with one lid temperature and one metal temperature, no code shared with the model: plate 65.1 / 70.9 °C at 45 °C, the model gives 65.1 / 70.7 °C. Air 76 m³/h against 80. Box air 64.1 / 66.8 °C against 66.7 / 69.5 °C. Floor 63 / 65 °C against 67 / 69 °C. The hand calculation takes the metal as one piece, so it is too cold at the floor. Both share the assumptions above.

**Not covered:** noise, ice, leaves and salt in the fins, uneven flow at the front fin edge, hot spots inside the module, tolerance of the pad gaps, solar load on the lidar.

**First test:** lid with fins, cover sheet, grille and both fans on a 98 x 84 mm heater at 90 and 130 W, with both fans and with one. **Second test:** RK-CAR with the drive, pads P1 to P5 and P14 on a plate held at 75 °C, converter U11 loaded with 100 W and then 130 W, thermocouple on U11. The 100 W limit for T5000 goes only after four tests: this one, step 7 and step 14 of RK-CAR, and step 14 of RK-PWR (section 13 of the [system design](../../docs/system-design.md)).
