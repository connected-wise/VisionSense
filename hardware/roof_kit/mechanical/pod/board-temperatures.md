# Board temperatures in the closed pod

Status: calculated with [board_temperatures.py](board_temperatures.py), one row per part in [board_temperatures.csv](board_temperatures.csv). Nothing was built or measured. No data sheet was opened for this page: ratings come from the BOM, the order code, search excerpts or memory. The CSV says which.

Design case: 70 °C air in the closed space at 45 °C ambient, module at full power, battery at 13.5 V. Second case: 75 °C. The air estimate in [cooling.md](cooling.md) gives 66.7 / 69.5 °C at 45 °C ambient and 71.7 / 74.5 °C at 50 °C ambient (T4000 / T5000), with gap pads and an internal fan.

## Answer

- **Without gap pads no board stays inside its ratings at 70 °C air.**
- **With 13 gap pads and 8 changed order codes, T4000 holds at 70 °C air** in every function needed while driving. U11 then reaches 118 °C and has 7 K left, which is less than the error of its estimate. Two more points stay open. The USB power delivery chip U30 on RK-CAR passes its limit by 5 K, but it only serves the USB ports for service. The new 22 µF capacitor in 0603 has little voltage reserve on the 5 V rails.
- **T5000 does not hold.** The converter U11, which feeds the module, reaches 138 °C at 130 W of module power. Its limit is 125 °C. It holds up to about 104 W at 70 °C air and about 114 W at 65 °C.
- **At 75 °C air RK-CAR and RK-NAV do not hold**, even with pads and new parts. They miss by 3 K and 1 K (T4000). RK-NET, RK-CAM4 and RK-PWR hold with 1 to 3 K left.
- The NVMe drive and the SFP+ module must be industrial grade and need their own pads.

These margins are small. The error of the model is about 5 K for most parts and up to 14 K for U11 (from the checks below).

## Highest air temperature per board

Highest air in °C at which every fitted part stays inside its rating, T4000 / T5000. Metal temperatures move with the air. Values far from 70 °C only show how large the gap is.

| Board | No pads | With pads | Pads and new parts | What limits it then |
|---|---:|---:|---:|---|
| RK-CAR, needed while driving | 27 / 8 | 61 / 52 | **72 / 57** | T4000: load switch U46, M.2 sockets J13 and J14. T5000: U11, the next parts follow at 71 °C |
| RK-CAR, all parts | 27 / 8 | 61 / 52 | 65 / 57 | T4000: U30, no wide-range version found. T5000: U11 |
| RK-NET | 39 / 39 | 76 / 76 | **77 / 77** | fuse F1 |
| RK-CAM4 | 58 / 58 | 76 / 76 | **76 / 76** | ceramic capacitors C17 and C21 (85 °C) |
| RK-PWR | 53 / 46 | 78 / 77 | **78 / 77** | U8, U28, U29, U30 (85 °C parts) |
| RK-NAV | 62 / 62 | 73 / 73 | **74 / 74** | crystal Y1, fuse F1 |

RK-PWR: the two large pads P10 and P11 are planned in its DESIGN.md. With only these two it holds up to 72 / 70 °C. P12 brings the rest.

## Gap pads

Kit coordinates in mm. The bosses are aluminium blocks on the floor (top at z 46), the lid (underside at z 96) or the raised floor (z 50). They are part of the housing and of the lid in the pod CAD, in [body.py](body.py) and [top.py](top.py). There P1 is 27 x 26 mm (to y 93 on the board) and pad P14 on top of U11 is added, see [cooling.md](cooling.md). Pad thickness is the thickness when pressed.

| Pad | For | Area on the board x / y | Kit x / y | Board side, z | Metal and boss height | Pad, W/mK | Heat (W, T5000) |
|---|---|---|---|---|---|---|---:|
| P1 | RK-CAR U11 | 167 to 193 / 66 to 92 | 5 to 31 / -36 to -10 | bottom, 65.6 | floor, 18.1 | 26 x 26 x 1.5, **6** | 4.8 |
| P2 | RK-CAR U13, U12, U21 | 186.5 to 215 / 117 to 136 | -39 to -20 / -58 to -29.5 | bottom, 65.6 | floor, 16.6 | 28.5 x 19 x 3, 3 | 1.7 |
| P3 | RK-CAR U8, U13, C407 | 160 to 186.5 / 139.5 to 151 | -54 to -42.5 / -29.5 to -3 | bottom, 65.6 | floor, 17.6 | 26.5 x 11.5 x 2, 3 | 1.0 |
| P4 | SFP+ module, on its cage | 200 to 235 / 138 to 149 | -52 to -41 / -78 to -43 | top, 77.3 (A) | lid, 16.7 | 35 x 11 x 2, 3 | 2.2 |
| P5 | RK-CAR L3, on the choke | 176.4 to 183.6 / 94 to 101 | -4 to 3 / -26.6 to -19.4 | top, 74.3 | lid, 19.7 | 7 x 7 x 2, 3 | 1.2 |
| P6 | RK-NET U2 | 30 to 56 / 71 to 97 | -72 to -46 / 55 to 81 | bottom, 54 | floor, 5 | 26 x 26 x 3, 3 | 1.6 |
| P7 | RK-NET U1 | 36 to 62 / 36 to 60 | -35 to -11 / 49 to 75 | bottom, 54 | floor, 5 | 26 x 24 x 3, 3 | 1.1 |
| P8 | RK-NET five CAN chips, U15, Y3 | 1 to 18 / 7.5 to 38 | -13 to 17.5 / 93 to 110 | bottom, 54 | floor, 6 | 17 x 30.5 x 2, 3 | 2.2 |
| P9 | RK-CAM4 U7, on both boards | 18 to 44 / 34 to 52 | A: -24.7 to -6.7 / 137 to 163. B: 82 to 108 / -49 to -31 | bottom, 65.7 | shelf at z 61.7, no boss | 26 x 18 x 4, 3 | 1.4 |
| P10 | RK-PWR both converter phases | 50 to 110 / 5 to 85 | -145 to -65 / -73 to -13 | bottom, 52 | raised floor, 4 | 60 x 80 x 2, 3 | 10.7 |
| P11 | RK-PWR Q1, Q2, Q3 | 110 to 146 / 38 to 62 | -122 to -98 / -109 to -73 | bottom, 52 | raised floor, 4 | 36 x 24 x 2, 3 | 2.2 |
| P12 | RK-PWR U13, L5, U28, U29 | 2 to 26 / 28.5 to 43.5 | -103.5 to -88.5 / 11 to 35 | bottom, 52 | floor, 4 | 24 x 15 x 2, 3 | 1.2 |
| P13 | RK-NAV receiver U4 | 22.2 to 45 / 11.6 to 28 | 5 to 21.4 / -15 to 7.8 | top, 200.4 | lidar plate, underside z 216, see below | 22.8 x 16.4, 1 + 1, 3 | 1.0 |
| Drive | NVMe drive under RK-CAR | | -18.5 to 3.5 / -42 to 28 | underside, about 60.8 | floor, 12.8 | 22 x 70 x 2, **6** | 8.0 |

- A in the table and below marks an assumption.
- All bosses together weigh about 0.19 kg.
- No pad lies on a pin of a wired part. Under P2, P6, P7 and P9 sit small chip parts, 15 to 37 of them. The pads are 3 and 4 mm thick to leave room for them. No part sits in the area of the other pads on the bottom side. P8 ends 4 mm from the middle of the screw H1. Cut the corners of P10 around the screws H5 to H8.
- **P13:** the metal cover ends at z 208. Put a 1 mm pad and a 5.1 mm block between receiver and cover, and a 7 mm block and a 1 mm pad between cover and lidar plate.
- **U11 cools through the board, not through its top.** The bottom side under U11 is free of parts. The DESIGN.md of RK-CAR asks for a pad to the lid. That works for L3, but the top of the 4 mm chip passes little heat. A second pad on top of U11 brings 138 °C down to about 123 °C (A: 20 K/W inside the chip).
- **C405 to C407:** no pad. RK-CAR needs the 2.9 mm gap below them.
- P1 is thin and sits on an 18 mm boss. The tolerance of floor, standoffs and board has to be added up before the boss is made.

### Temperatures at 70 °C air

Hottest point of the part (junction, winding or body), T4000 / T5000. At 75 °C air add 5 K.

| Part | Loss (W) | No pads (°C) | With pads (°C) | Limit (°C) | Origin of the limit |
|---|---:|---:|---:|---:|---|
| RK-CAR **U11** SiC437, module supply | 3.9 / 5.7 | 152 / 182 | 118 / **138** | 125, absolute 150 | search |
| RK-CAR L3, choke of U11 | 0.8 / 1.1 | 124 / 140 | 87 / 93 | 125 | memory |
| RK-CAR U13 SiC437, 3.3 V | 1.3 | 122 / 127 | 97 / 99 | 125 | search |
| RK-CAR U21, USB hub | 0.8 | 111 / 116 | 84 / 85 | 125, ambient 85 | memory, search |
| SFP+ module, case | 2.5 | 110 / 113 | 78 / 79 | 85 industrial, 70 standard | search |
| RK-NET U2 KSZ9567S | 1.6 | 118 | 89 | 125, ambient 85 | memory, search |
| RK-NET U1 I210-IT | 0.81 | 120 | 86 | 125, ambient 85 | memory, BOM |
| RK-NET U10 to U14, CAN | 0.4 each | 131 | 82 | 150, ambient 125 | memory, code |
| RK-CAM4 U7 MAX96724 | 1.46 | 110 | 92 | 125, ambient 105 | memory, search |
| RK-PWR Q6, Q10 | 2.4 / 2.65 each | 121 / 130 | 92 / 95 | 150 | memory |
| RK-PWR U13, 12 V supply | 0.95 | 113 / 118 | 90 / 91 | 150 | memory |
| RK-PWR L2, L3 | 1.0 / 1.2 each | 109 / 116 | 82 / 84 | 125 | memory |
| RK-NAV U4, receiver, body | 0.79 | 93 | 76 | 85 | DESIGN.md |
| RK-NAV U1, 4 V supply | 0.21 | 100 | 94 | 150 | memory |

RK-NAV U4 sits under its metal cover. Without P13 it passes 85 °C at 62 °C air. With a 9.5 V battery Q6 reaches 99 / 105 °C with pads.

## Parts that fail anyway, and their replacement

The boards were not changed. Counts are parts over their limit at 70 °C air with all pads, T4000 / T5000.

| Part | Problem | Over the limit | Replacement, same footprint | Origin |
|---|---|---:|---|---|
| RK-CAR **U11** SIC437AED-T1-GE3 | 138 °C at T5000, limit 125 °C | 0 / 1 | None found. Limit the module to 100 W, or add the top pad and more vias, see below | |
| RK-CAR U3 LTC6994CDCB-1#TRMPBF | rated 0 to 70 °C, sits at 79 °C. It is also outside its rating below 0 °C | 1 / 1 | LTC6994HDCB-1#TRMPBF, -40 to 125 °C | search |
| RK-CAR U30 TPS65988DHRSHR | rated -10 to 75 °C, sits at 80 / 81 °C | 1 / 1 | None found. Service only. No USB power delivery above about 64 °C air | search |
| RK-CAR 22 µF 25 V 0805, CL21A226MAYNNNE (X5R) | up to 95 °C beside U11, limit 85 °C | 11 / 24 of 60 | GRM21BC81E226ME44L, X6S, 105 °C. Up to 1.45 mm high | search |
| RK-CAR 0.1 µF 50 V 0402, GRM155R61H104KE14D (X5R) | up to 98 °C | 7 / 9 of 175 | GRM155R71H104KE14D, X7R, 125 °C. Also for RK-CAM4 | search |
| RK-CAR 22 µF 0603, CL10A226MO7JZNC (X5R) | up to 89 °C: C64, C67, C70, C73 on 3.3 V, C35, C63, C66, C69, C72, C76 on 5 V | 8 / 10 of 35 | GRM188C80J226ME15D, X6S, 105 °C, but only 6.3 V. Good for 3.3 V rails. On 5 V little reserve, open | search |
| RK-CAR C245, C55, C56, GRM155C61E475ME15J (X5S) | up to 103 °C | 3 / 3 of 9 | GRM155D71A475ME15J, 10 V, X7T, 125 °C. These three sit on the VDRV pins of the converters, 5.25 V at most. **Not for C138 and C146, which see up to 20 V** | listing title. Limit from the 0603 sister part |
| RK-CAR 10 µF 6.3 V 0402, CC0402MRX5R5BB106 (X5R) | up to 86 °C | 0 / 1 of 18 | GRM155C80J106ME11D, X6S, 105 °C. Also for RK-CAM4 | search |
| RK-NET 22 µF 10 V 0805, GRM21BR61A226ME44L (X5R) | 79 °C, reaches its limit at 76 °C air | 0 | GRM21BZ71A226ME15L, X7R, 125 °C | search |
| RK-NAV C3 and C4, 10 µF 50 V 1206 (X5R) | 82 °C, over at 75 °C air | 0 | CL31B106KBHNNNE, X7R, 125 °C | search |

A capacitor over its rating does not fail at once. It ages faster and loses capacitance.

At 75 °C air these parts on RK-CAR are over by 1 to 4 K as well: load switches U40, U46, U47, U53, U55 (AP22615AWU-7), flash U29, U71, sockets J13 and J14 (80 °C, search on the connector family), cable socket J10 (85 °C assumed, exact part open), 1 µF and 4.7 µF capacitors C84 and C34, more capacitors of the codes above, and service parts (U34, U56, J7, J16, push buttons, lights). No wide-range versions were searched for these.

**U11:** the hottest converter has only 7 vias within 2.5 mm of its middle. U12 and U13 have 17. More vias under U11 would help in the next board version. The effect was not calculated.

**Fuses:** polymer fuses hold less current when hot. RK-NAV takes 0.16 A, with peaks of 0.29 A. This current runs through two fuses, RK-NET F1 (78 °C) and RK-NAV F1 (81 °C). The first choice of 0.5 A types would hold only 0.23 to 0.32 A at these temperatures. Both were changed: RK-NET F1 is MF-NSMF075/16X-2 with 0.75 A hold, RK-NAV F1 is 1812L110/33MR with 1.1 A hold at room temperature. The hold currents when hot stand in the design files of [RK-NET](../../electronics/rk-net/DESIGN.md) and [RK-NAV](../../electronics/rk-nav/DESIGN.md).

**STM32G474** (RK-PWR U33, RK-NAV U6): the CET6 version is good for 85 °C ambient, with 8 K left on RK-PWR and 6 K on RK-NAV. RK-NAV now has the CET3 version, 125 °C. RK-PWR still has CET6. CET3 is the better choice there too.

**BOM error to check:** RK-CAM4 C21, C22, C24 and C25, GRM158R60J226ME01D. The BOM text says X6S, but R6 in the code means X5R, 85 °C (memory). This page uses 85 °C.

## Capacitor life

Polymer hybrid capacitors. Life doubles for every 10 K below the rated temperature (memory). Hours at constant full power, T4000 / T5000. Rated life: 4000 h at 135 °C for the ZU series and 4000 h at 125 °C for the ZC series (search).

| Capacitors | No pads, 70 °C air | With pads, 70 °C air | With pads, 75 °C air |
|---|---|---|---|
| RK-CAR C405 to C407, EEHZU1E102UP | 112 / 117 °C, 20,000 / 14,000 h | 87 / 88 °C, 112,000 / 100,000 h | 80,000 / 71,000 h |
| RK-PWR C24, C25, C52, C53, EEHZU1V471UP | 107 / 114 °C, 28,000 / 17,000 h | 79 / 81 °C, 192,000 / 167,000 h | 136,000 / 118,000 h |
| RK-PWR C22, C23, C50, C51, EEHZC1J560P | 104 / 110 °C, 17,000 / 11,000 h | 78 / 79 °C, 104,000 / 95,000 h | 74,000 / 67,000 h |

Ten hours a day are 3650 h a year. With pads the capacitors do not limit the life of the kit. Makers usually do not promise more than about 15 years (memory). The other boards have no electrolytic capacitors. The coin cell BT1 (60 °C) stays unfitted.

## Drive, module and sensors at 45 °C ambient

| Item | Temperature, T4000 / T5000 (°C) | Limit (°C) | Result |
|---|---|---|---|
| Compute module, heat plate | 65 / 71, error about 4 K | 75 / 80 (search) | 10 / 9 K left |
| NVMe drive, 8 W, pad 2 mm and 6 W/mK | 77 mean, 82 at the controller (A: 4 W on 15 x 15 mm) | 85 industrial, 70 standard (search) | Industrial grade only. 3 K left at the controller, holds up to 73 °C air |
| NVMe drive, pad 3 mm and 3 W/mK | 81 mean, 96 at the controller | 85 | fails |
| SFP+ module, 10GBASE-T, 2.5 W, with P4 | 78 / 79 | 85 industrial, 70 standard (search) | Industrial grade only, for example SFP-10G-T-I. 6 K left |
| Lidar housing, 22 W, 300 cm² plate in the open air | 70 / 72 | 85, only with a mount that works as heat sink (search) | 13 K left. With the posts alone (calculated with 12 mm, they have 13 mm): 81 / 83, 2 K left |
| Camera modules, 2.4 W | 71 / 74 (A: 2 K/W to the body) | 85 (search) | 11 K left |
| Radars, 7 W and 4 W | 71 / 74 (A: up to 5 K above the body) | 85 for the 169 type (search). 171 type: open | 11 K left |
| Internal fan | 70 to 75, it stands in the box air | open | Take a fan rated for 85 °C. Many small fans end at 60 to 70 °C (memory) |

- DESIGN.md of RK-CAR asks for a 3 to 5 mm pad under the drive. That is too thick. Without any pad the drive slows down or fails.
- Industrial 4 TB drives with -40 to 85 °C exist (search). Whether the 85 °C is the case or the air is open, and so is the real power.
- At 50 °C ambient add 5 K to each line.
- One main fan stopped: cooling.json gives 5 / 6 K more in air and body, calculated without pads. With pads that means about 71 / 75 °C at 45 °C ambient and 76 / 80 °C at 50 °C (estimated). At 50 °C ambient the boards do not hold that. The firmware must lower the power.

## Method

- Each board is a thin plate on a 1 mm grid. Copper spreads the heat. Both sides give it to the air or to metal nearby. A second plate models the floor. Under the pads the floor is up to 6.5 K warmer than its mean.
- Two limits per part. "Around the part" is the board temperature without its own heat, compared with an ambient rating. "Part" is the hottest point, compared with a junction or case limit.
- Losses come from the DESIGN.md files and the formulas of [rk-pwr/calc.py](../../electronics/rk-pwr/calc.py). Missing ones were estimated from 90 to 95 % efficiency. Totals (T4000 / T5000): RK-CAR 13.1 / 15.2 W, RK-NET 5.8 W, RK-CAM4 2.0 W, RK-PWR 14.4 / 17.3 W, RK-NAV 1.8 W.

Assumptions with the largest effect, change at 70 °C air with pads, T5000:

| Assumption | Check | U11 (°C) | Other listed parts |
|---|---|---:|---|
| Copper covers 60 % of each layer, 70 % on RK-PWR | 40 % / 80 % | 148 / 132 | +4 / -3 K |
| Resistance from the part to the board | 1.5 times | 152 | up to +5 K |
| Heat transfer 15 W/m²K per side with an internal fan | 10 / 20 | 138 / 137 | about 1 K |
| Battery 13.5 V | 9.5 V | 138 | Q6 +10 K |

With 40 % copper RK-CAR (T4000) holds up to 70 °C instead of 72 °C. The same happens with 10 W/m²K. With 1.5 times the resistance it holds up to 67 °C, then limited by U11. The other boards move by 1 K or less.

**Not in the losses:** the copper loss of the tracks and planes, 2.1 W on RK-PWR at 9.5 V and 300 W, and at most 1.7 W on RK-CAR ([power_integrity.md](../../electronics/tests/power_integrity.md)). It spreads over the whole board. Its effect on the limits above was not calculated.

Further assumptions: underside of the module 8 K above the air, drive 10 K, lid 2 to 4.5 K below the air, floor and body equal to the air, half of the vias connect copper layers, SFP+ cage 10 mm high, all five CAN buses at the worst-case loss.

Checks of the script (`--checks`): the heat balance closes to 0.0 W on all boards, a 0.5 mm grid changes the parts above by 1 K or less. U11 alone on an open board gives 18.9 K/W. The data sheet value is 16 K/W on the maker's board.

## Not done and open

- The CSV lists parts with a loss of 0.15 W or more or a limit below 105 °C. Order codes without a row were judged from the BOM text, the code or memory to go to 105 °C or more. Nobody compared them one by one with data sheets.
- Ratings marked "memory" need a data sheet before an order, first those with less than 10 K left.
- RK-NAV sits below the lidar plate, outside the closed space. Its real air temperature was not calculated. It was checked at the same 70 and 75 °C.
- Not covered: cold start, the time a hot car needs to cool down, sun on RK-NAV, the cabin box, pressure of the pads on the boards.
- Operation between 50 and 55 °C ambient with lowered module power was not checked.

**First test:** RK-CAR on a floor plate with P1, heated to 70 °C, module supply loaded with 90, 100 and 130 W. Measure U11, L3 and C245. If U11 stays below 115 °C at 100 W, the model is on the safe side.
