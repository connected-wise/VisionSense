# RK-CAR rev A: compute carrier for Jetson T4000 and T5000

RK-CAR carries the compute module of the RK1 roof kit. It takes the 23.5 V kit bus, makes the module supplies, and connects the module to the cameras (two flat cables), the NVMe drive, the 10 Gbit/s uplink and RK-NET (FMC+ connector on the underside).

The board is a changed copy of the Antmicro Jetson AGX Thor baseboard 1.1.3 (Apache-2.0). The routed copper is Antmicro's. Our changes are a list of nineteen small items in [CHANGES.md](CHANGES.md).

This document describes the board for the compact pod (one lidar, six cameras). Positions and cables agree with spec.yaml.

| Item | Value |
|---|---|
| Revision | A, 2026-12-25, ECO-01 to ECO-19. **Never built, never powered.** The values below are calculated, simulated, measured in the layout file or read from documents |
| Size | 180 x 100 mm, 10 layers, 1.69 mm thick (stackup in the board file, includes the mask) |
| Parts, variant RK1 | 904 fitted, 174 not fitted, 185 BOM lines (fiducials included, no test points) |
| Supply | 23.5 V ±2 % on J2, 11 A continuous. RK-PWR allows peaks up to its fault limit of 27.5 A |
| Module | Jetson T4000 (standard) or T5000, connector 203456-0008 |
| Schematic | [rk-car-schematic.pdf](rk-car-schematic.pdf) |
| Fabrication files | [gerbers](fab/rk-car-gerbers.zip), [BOM](fab/rk-car-bom.csv), [placement](fab/rk-car-placement.csv), [order notes](fab/rk-car-order-notes.txt) |
| Scripts | [scripts/build.sh](scripts/build.sh) makes everything from the untouched upstream files |

![Top side](rk-car-top.jpg)

![Bottom side](rk-car-bottom.jpg)

The pictures show the bare board. The 3D models of the parts are not in the library.

Marks used for the origin of a value:

| Mark | Meaning |
|---|---|
| UP | Upstream schematic, board file or note, read by script |
| CALC | Calculated here |
| SIM | ngspice result, in [sim/peak-load.json](sim/peak-load.json) and [sim/start-chain.json](sim/start-chain.json) |
| EX | Read in a web search excerpt of a datasheet or forum page. The full document was not opened |
| MEM | General device knowledge. Not looked up |

Positions are KiCad board coordinates in mm, y down. The board spans x 59.88 to 239.98 and y 53.66 to 153.76. In the pod, x_kit = 97 - y and y_kit = 157 - x.

## 1. The three power questions, short

| Question | Answer |
|---|---|
| Does the board start by itself when 23.5 V arrives on J2? | Yes, after three changes, also after a short gap of the supply (SIM). The upstream switch SW2 decides between automatic and manual start. It is not fitted now, which is the automatic position (ECO-05). Two weak spots in the start chain are fixed (ECO-04, ECO-09). Section 5 |
| Where does the input protection open and close? | It opens at 25.3 V typical and closes again at 24.4 V typical. 23.5 V +2 % is 23.97 V, so the bus is safe. Section 4.2 |
| What is the current limit of the SYS_VIN_HV converter? | 14 A valley or about 15.5 A average upstream. 18 A valley or about 19.5 A average after ECO-03. Tolerance about ±20 % (assumed). Section 4.3 |

**Start without a cabin unit.** RK-CAR has no control input from the car. It starts whenever RK-PWR switches the 23.5 V on, and it has no stop input. An open stop loop cannot stop it.

**Camera boards without software.** The 3.3 V and 5 V on J11 and J10 come up together with +3V3 and +5V (ECO-11, section 9.2). Software can switch them off.

## 2. What is ours and what is Antmicro's

| Part of the design | Origin |
|---|---|
| Schematic, placement, routing, stackup, design rules, symbols, footprints | Antmicro, unchanged except for the list below |
| ECO-01 order code of J1 | Ours |
| ECO-02 three 1000 µF capacitors, their copper, three moved tracks | Ours |
| ECO-03, 04 two resistor values | Ours |
| ECO-09 values of four parts in the start chain, one resistor moved to another net | Ours |
| ECO-05, 07, 10 parts left out, ECO-06, 11 parts added to the build | Ours |
| ECO-08 logo removed, new marking | Ours |
| ECO-12 via holes 0.20 mm, filled and capped. ECO-18 In6 with 18 µm copper | Ours |
| ECO-13 value of R24. ECO-14 to 17 other order codes for J18, U3 and the ceramic capacitors | Ours |
| Scripts, simulation, checks, this document | Ours |

## 3. Block diagram

```mermaid
flowchart LR
  PWR["RK-PWR<br/>23.5 V, 11 A"] --> J2["J2 Mini-Fit 2x3"]
  J2 --> PROT["U9 input protection<br/>reverse and over-voltage"]
  PROT -- VCC --> U11["U11 15.9 V<br/>+ 3 x 1000 uF"]
  PROT -- VCC --> U75["U75 5 V always on"]
  PROT -- VCC --> PER["U12 5 V, U13 3.3 V<br/>U8 12 V, U10 fan"]
  U11 -- SYS_VIN_HV --> MOD["Jetson T4000 / T5000<br/>J1, 699 pins"]
  U75 -- "Q9, SYS_VIN_MV" --> MOD
  U75 --> U79["U79 3.3 V always on"]
  U79 --> SEQ["start and power-good logic<br/>U70 U72 U74 U3"]
  SEQ --> U11
  SEQ -- "MODULE_POWER_ON" --> MOD
  MOD -- "CARRIER_POWER_ON" --> PER
  CAMA["RK-CAM4 A"] -- "J11, 2 x 4 lane CSI-2" --> MOD
  CAMB["RK-CAM4 B"] -- "J10, 2 x 4 lane CSI-2" --> MOD
  MOD -- "PCIe C5 x4" --> SSD["J13 NVMe M.2 2280"]
  MOD -- "MGBE0, 10 Gbit/s" --> SFP["J12 SFP+ cage<br/>10GBASE-T module"]
  MOD -- "PCIe C2 x1, SPI, UART, I2C, GPIO" --> NET["J18 FMC+<br/>RK-NET"]
  PER -- "12 V, 3.3 V, 1.8 V" --> NET
  MOD -- "USB 2.0 + 3.2" --> REC["J3 recovery USB-C"]
  MOD -- "UART3" --> DBG["J7 debug USB-C"]
```

## 4. Power

### 4.1 Rails

All converters run from VCC, the bus behind the input protection, unless noted. The current ratings are Antmicro's schematic notes (UP). The output voltages are calculated from the feedback resistors.

| Rail | Source | Voltage | Rating | Load in the kit |
|---|---|---|---|---|
| VCC_IN | J2 | 23.5 V ±2 % | 11 A continuous, firmware rule of RK-PWR. Hardware fault limit 27.5 A | input protection |
| VCC | U9 with Q32, Q33, Q41, Q42 | same, minus the drop of the FETs | | all converters. 24 x 10 µF, 35 V (ECO-15) |
| SYS_VIN_HV | U11 SiC437 | 15.90 V | 9.5 A continuous | module main supply, 39 pins |
| +5V_AON | U75 SiC437 | 4.99 V | 6 A | +5V_SOM, 3.3 V always on, U70 |
| +5V_SOM (SYS_VIN_MV) | Q9 from +5V_AON | 4.99 V | part of the 6 A | module, 10 pins |
| +3V3_AON | U79 LD39100 from +5V_AON | 3.33 V | 1 A | start logic, module pin L53 (SYS_VIN_SV), EEPROM U54, current monitors |
| +5V | U12 SiC437 | 4.99 V | 12 A | 1.8 V, 1.15 V, USB VBUS, camera flat cables |
| +3V3 | U13 SiC437 | 3.32 V | 12 A | NVMe, SFP+ module, RK-NET logic, hub, camera flat cables |
| +12V | U8 SiC437 | 12.06 V | 2 A | RK-NET and RK-NAV through R247, inside fan of the pod on J15 through R25 |
| +1V8 | U7 TPS564247 from +5V | 1.80 V | 1.35 A | level shifters, V_ADJ of RK-NET through R248 |
| +1V15 | U69 TPS564247 from +5V | 1.15 V | 1 A | USB hub U21 |
| FAN_VDD_REG | U10 LT1616 | 5.6 to 12.3 V | 0.5 A | nothing. R418 is open. The inside fan takes +12V through R25. The two outside fans run from RK-PWR |
| +20V | U65 SiC437 | 20.4 V | 10 A | not fitted, ECO-07a |
| PMIC_BBATT | D1 from +3V3_AON. The clock cell BT1 is not fitted (ECO-10, section 7.3) | about 3.1 V while the board has power (CALC) | | clock of the module |

Power budget (CALC, module and drive figures assumed from their ratings, converter efficiency assumed 90 %):

| Load | T4000 | T5000 |
|---|---|---|
| Module, highest mode | 90 W | 130 W |
| NVMe drive | 8 W | 8 W |
| 10GBASE-T SFP+ module | 3 W | 3 W |
| RK-NET with RK-NAV (rk-net/calc.py) | 9.6 W | 9.6 W |
| Hub, TPM, logic, flat cables | 5 W | 5 W |
| Inside fan on J15, 12 V, 0.56 A at most (EX) | 6.7 W | 6.7 W |
| Input power at J2 | 136 W | 180 W |
| Input current at 23.5 V | 5.8 A | 7.7 A |

The limit is 11 A continuous at J2. One Mini-Fit Jr pin pair is rated 9 A or less depending on the wire (MEM). J2 has three pairs. The pod uses two of them, contacts 1, 3, 4 and 6, because a post of this board stands in front of the middle pair of RK-PWR J2. That is 5.5 A for each contact at 11 A.

### 4.2 Input protection

U9 (MAX16013) drives Q32 and Q33 as an ideal diode against reverse polarity and Q41 and Q42 as an over-voltage switch. D2 (PTVS26VS1UR, 26 V stand-off) clamps fast spikes on J2. R409 (232 kΩ) and R411 (11.8 kΩ) set the trip point.

| | Low | Typical | High | Origin |
|---|---|---|---|---|
| Opens above, bus rising | 25.0 V | 25.3 V | 26.0 V | SET threshold 1.21 / 1.223 / 1.26 V (EX [1]), CALC |
| Closes again below, bus falling | 23.8 V | 24.4 V | 25.0 V | SET threshold 1.15 / 1.18 / 1.21 V (EX [1]), CALC |

- The two 1 % resistors add about ±1.9 % on top. The upstream schematic gives 25.4 V.
- The highest normal bus voltage is 23.97 V. That is 1.0 V below the lowest trip point, or 0.5 V with both resistors at their worst end. The bus is safe.
- RK-PWR cuts the bus at 24.97 V typical (24.5 to 25.5 V, rk-pwr/DESIGN.md section 3.6). Both cut points are close together, so either board may act first. Both are safe.
- VCC has 24 capacitors of 10 µF, 35 V, X6S (GRM21BC8YA106KE11L, ECO-15), 0.24 mF nominal. RK-PWR can start up to 2.64 mF. The three new capacitors sit behind U11, so they add nothing to the inrush on J2.
- Upstream fits 22 µF, 25 V, X5R there. The bus reaches 23.97 V and is cut at 24.5 to 25.5 V. That leaves no margin for a 25 V part.
- **What is left at 23.5 V.** Ceramic capacitors lose capacitance under DC voltage. The bias curves of the maker could not be opened. Assumed: 20 to 30 % of 10 µF, so 48 to 72 µF for all 24. For the upstream part 10 to 20 % of 22 µF, so 53 to 106 µF. The new parts have about the same real capacitance, or a little less.
- **What that does.** The input ripple of U11 is 35 to 52 mV for a T4000 and 50 to 75 mV for a T5000 when all 24 capacitors share it, and 0.2 to 0.45 V if only the four beside U11 did all the work (CALC, [sim/vcc_input.py](sim/vcc_input.py)). U11 regulates its output, and 0.45 V is 2 % of its input. The ripple current is 2.7 or 3.8 A rms, shared by these capacitors.
- The two circuit simulations do not contain the capacitors on VCC, so ECO-15 cannot change them. Both were run again on 2026-12-25 and gave the same numbers.
- After a real over-voltage event a part at the low end closes again only below 23.8 V. The bus can sit at 23.97 V. The carrier may then stay off until RK-PWR switches its output off and on. The supervisor of RK-PWR does that when the carrier current stays near zero (rule in rk-pwr/DESIGN.md section 12.4).

### 4.3 SYS_VIN_HV converter and the module peak load

NVIDIA gives the module 200 W (T4000) or 330 W (T5000) for 1 ms. The module accepts 7 to 20 V on SYS_VIN_HV (schematic note, UP).

| Quantity | Upstream, R41 = 200 kΩ to ground | ECO-03, R41 = 499 kΩ to VDD | Origin |
|---|---|---|---|
| Valley current limit | 14 A | 18 A | EX [2] [3] |
| Average current at the limit | 15.55 A | 19.55 A | CALC, half of the 3.1 A ripple added, 500 kHz assumed |
| Soft start | 3 ms | 6 ms | EX [3] |
| Continuous label | 9.5 A | 9.5 A | UP |

**Why the capacitors are needed.** 330 W at 15.9 V is 20.8 A. The upstream converter gives 15.55 A. The missing 5.2 A for 1 ms has to come from capacitors. To stay above the power-good threshold of 14.31 V the rail needs 5.2 A x 1 ms / 1.59 V = 3.3 mF. The board has 17 ceramic capacitors of 22 µF, 25 V, X6S (ECO-16). At 15.9 V they keep about 75 µF (20 % left, assumed, as for the X5R parts of upstream). That lasts about 0.1 ms.

**What was done.** Three Panasonic EEHZU1E102UP (1000 µF, 25 V, 8 mΩ, 10 x 16.8 mm, EX [4]) on the bottom side, and the higher current limit.

![Module peak load](sim/peak-load.png)

Results of [sim/peak_load.py](sim/peak_load.py) (SIM, averaged converter model, base load 90 W or 130 W, power good falls at 14.31 V). The gains of the control loop in the model are **assumed**, not taken from the SiC437:

| Module | Capacitors | Current limit | Lowest voltage | Power good | 7 V limit |
|---|---|---|---|---|---|
| T4000, 200 W | none added | upstream, nominal | 15.57 V | holds | holds |
| T4000, 200 W | none added | upstream, -20 % | collapses | falls | fails |
| T4000, 200 W | 3 x 1 mF | any case above | 15.81 V | holds | holds |
| T5000, 330 W | none added | upstream or ECO-03 | collapses | falls | fails |
| T5000, 330 W | 3 x 1 mF | upstream, nominal | 13.64 V | falls for 0.57 ms | holds |
| T5000, 330 W | 3 x 1 mF | ECO-03, nominal | 15.22 V | holds | holds |
| T5000, 330 W | 3 x 1 mF, -20 % | ECO-03, nominal | 15.03 V | holds | holds |
| T5000, 330 W | 3 x 1 mF | ECO-03, -20 % | 13.80 V | falls for 0.42 ms | holds |
| T5000, 330 W | 3 x 1 mF, -20 % | ECO-03, -20 % | 13.12 V | falls for 0.80 ms | holds |

- **T4000: safe in every case.**
- **T5000: safe with nominal parts, not with every tolerance at its low end.** The module voltage stays inside 7 to 20 V in all cases. But a drop below 14.31 V makes U11 pull VDDIN_PWR_BAD low, and MODULE_POWER_ON goes low at once. Both come back about 0.5 ms after the rail (CALC: C236 with the 10 kΩ pull-up inside the module (5 V, EX [13]), U74 threshold 2.0 V (MEM [11])). U3 waits 10 ms, so the carrier does not switch itself off. The module sees MODULE_POWER_ON low for about 0.9 to 1.3 ms. **What it does then is not known.** It may stop while the carrier stays on. RK-PWR has to find that through the missing UART heartbeat (section 5.3).
- A T5000 board needs a valley limit of at least 15.7 A with nominal capacitors, 16.6 A with capacitors 20 % low (SIM). The nominal value is 18 A. **Do the load step of section 14, step 7 on every T5000 board and reject boards that fall below 14.5 V.**
- **The assumed loop gains hardly matter for these numbers.** With half and with double the gain the lowest voltage moves by 0.06 V at most on the T4000 and 0.12 V on the T5000 (SIM, `gain_check` in the JSON file). The missing charge decides, not the loop.
- Five capacitors would keep power good with every tolerance at its low end (14.41 V). There is no free area for the other two without moving routed parts. Do that in rev B if the T5000 becomes a volume product.
- With ECO-03 the inductor L3 (XAL7070-332) sees up to 21 A peak in a T5000 event. Its saturation rating is 19.4 A (EX [5]). The core saturates softly (MEM), and the event lasts 1 ms. The T4000 needs at most 14 A average, about 15 A peak. Check the inductor current on the bench before a T5000 build is released.

**Is U11 stable with 3 mF?** This is not shown yet. The simulation uses an averaged model and cannot answer it.

- In favour: Vishay says the SiC437 family is compensated inside and needs no added ESR in the output capacitors (EX [3]). Constant on-time control needs ripple that follows the inductor current, and the added capacitors give some. Their ESR time constant is 2.7 mΩ x 3 mF = 8 µs, against half an on-time of 0.68 µs (CALC, 500 kHz assumed). The ripple is only about 7 mV (CALC).
- Not known: the compensation inside the SiC437 and the largest output capacitance that Vishay allows.
- **Step 7 of section 14 decides.** The switch node must run without double pulses and the rail must settle without ringing. There is no pin to adjust the loop. If the test fails on a T4000 board, take C405 to C407 off: with ECO-03 the T4000 peak holds at 15.57 V without them, also with the current limit 20 % low (SIM). A T5000 board needs them, so there a failure means a new converter design.

**Input side.** A T5000 at 330 W pulls about 14.8 A from the bus for the module alone (CALC). With the other loads of the carrier it is 16.3 A (rk-pwr/DESIGN.md section 3.6). The carrier output of RK-PWR now has a hardware fault limit of 27.5 A (24.2 to 30.8 A) with a 10.4 ms timer. The first version had 13.75 A and would have cut into the peak. The limit of 11 A continuous is a firmware rule of RK-PWR: above 12.5 A for 100 ms (proposed) it turns the output off. A 1 ms peak does not reach that.

The simulation of RK-PWR (rk-pwr/DESIGN.md section 3.6) gives these lowest voltages during the peak. It is a behavioural model with an assumed battery source:

| Case | Lowest voltage | Result here |
|---|---|---|
| T4000, every simulated corner from 9.5 V battery | 21.9 V on the bus of RK-PWR | safe |
| T5000, typical, 9.5 V battery | 22.6 V at the carrier input | safe |
| T5000, lowest current limit of RK-PWR less its slope ramp, 12 V battery | 21.1 V at the carrier input | safe |
| The same, 9.5 V battery | 19.1 V | safe. U75 stays on, its enable pin has 1.74 V and needs 1.6 V |
| The same, bus capacitors of RK-PWR 20 % low as well | 18.2 V | **almost no margin.** The enable pin of U75 has 1.66 V. U11 needs 15.9 V plus its losses. It can make 16.2 V if its largest duty is 89 % (MEM), but only 15.3 V with the 84 % that the simulation of section 4.3 assumes |
| T5000, the same low limit, and the over-voltage cut of RK-PWR at its low end of 24.08 V, battery below 12 V | **the bus collapses**, 2.4 to 7.4 V at the carrier input | **the computer restarts** |

- No part of RK-CAR changes the last two rows. Another value for R251 would only move the enable point of U75. It would not help U11.
- **The last row is the larger risk.** Test it on the bench with the load step of section 14, step 14, at 9.5 V, 10.5 V, 12 V and 13.5 V battery. Pass limit: 19 V at J2 of the carrier. If a board fails, add bus capacitance on RK-PWR or keep the module at a lower power. The module stays at 100 W anyway until the four tests in section 13 of the [system design](../../docs/system-design.md) have passed.

**Soft start.** With 3.3 mF the upstream 3 ms ramp would hit the current limit and lag by 3.8 V. With 6 ms the converter peaks at 11.6 A, below the limit (SIM).

![Soft start](sim/soft-start.png)

**Discharge.** Q8 and R102 (220 Ω, 1206) empty the rail, and Q37 with R50 (470 Ω) empties +5V_SOM. Both work only while VIN_PWR_ON is low **and** +3V3_AON is present. There are two cases:

| Case | What happens | SYS_VIN_HV when the next start begins (CALC) |
|---|---|---|
| Shutdown by the operating system or S5, 23.5 V stays on | Q8 works at once. Time constant 0.68 s, 0.81 s with capacitors 20 % high | below 100 mV after 3.4 to 4.1 s |
| 23.5 V on J2 is cut first | +3V3_AON is gone and Q8 is off. The module takes the rail down until it stops (assumed). Then only the dividers R433 + R429 and R69 + R70 are left, 47 kΩ together, with a time constant of 145 s. **A pause of 5 or 10 s does not empty the rail** | Q8 empties it during the delay of U72 (section 5.1). From 15.9 V: 0.2 V typical, 4.7 V after the shortest delay |

In the second case +5V_SOM is at 3 mV or less, below the 100 mV that NVIDIA asks for. U11 may start with some volts on its output. Vishay lists the SiC437 for a start into a charged output (EX [2]). Step 9 of section 14 checks this. For rev B: drive the gate of Q8 from SYS_VIN_HV through a divider, so that the rail empties itself.

R102 sees 1.15 W at the start and 0.39 J in total (CALC). That is a short overload of a 0.25 W part. The usual limit is 2.5 times the voltage rating (MEM).

### 4.4 Current monitors

Four INA219 are fitted on I2C_SYS. A host PC can also read them through the debug USB port, because R111 and R112 join the bus to the FT230X. The bus pull-ups hang on +3V3, so this works only while +3V3 is on.

| Chip | Address | Rail |
|---|---|---|
| U50 | 0x41 | +5V |
| U60 | 0x42 | +3V3 |
| U22 | 0x45 | SYS_VIN_HV |
| U76 | 0x46 | +5V_AON |
| U66 | 0x48 | +20V, not fitted |

All shunts are 1 mΩ. No monitor sits on VCC. RK-PWR measures the total current.

## 5. Power sequence

### 5.1 From 23.5 V to a running module

| Step | What happens | Parts | Time, CALC |
|---|---|---|---|
| 1 | VCC rises. U75 starts when its enable pin passes 1.6 V | R75, R251 (ECO-04) | at VCC 17.6 V |
| 2 | +5V_AON, then +3V3_AON | U75, U79 | a few ms |
| 3 | U72 waits, then pulls PWR_BTN low through C251. This is a simulated button press | U72, C226, Q22, C251, R288, R308 (ECO-09) | 2.9 s, from 0.9 to 4.9 s (EX [6], CALC) |
| 4 | U70 accepts the press and latches its output high | U70 MAX16150A | 40 to 60 ms |
| 5 | FORCE_SHDN rises, if a module is plugged in (SOM_PRSNT low) | Q18 | |
| 6 | VIN_PWR_ON rises slowly | U74, R296, R24 (ECO-13), C404 | about 30 ms until U11 switches on at 1.6 V |
| 7 | Q9 switches +5V_SOM on, U11 makes SYS_VIN_HV | Q6, Q9, U11 | 6 ms ramp |
| 8 | Both power-good outputs release VDDIN_PWR_BAD. MODULE_POWER_ON goes high | U11, U75, R19, C236, U74 | about 0.5 ms with a module, 25 ms without |
| 9 | The module starts and sets CARRIER_POWER_ON | module | module dependent |
| 10 | 5 V, 3.3 V, 12 V, 1.8 V and 1.15 V start | U12, U13, U8, U7, U69 | a few ms |

The module supplies come before the carrier supplies. This is the order NVIDIA asks for (EX). The time from step 1 to step 8 is about 3 s, at most 5.2 s (CALC).

**Off level of VIN_PWR_ON (ECO-13).** U74 pulls this net down through R24 against R296 (49.9 kΩ to +3V3_AON). The enable pin of U11 and the gates of Q6, Q7 and Q20 hang on it. With the upstream value of 10 kΩ the net stays at 0.556 V in the off state. The transistors have a threshold of 0.5 to 1.0 V (EX [18]), so a low part would not switch off for sure, and the light at Q20 could glow. With 2.2 kΩ the level is 0.14 V and U74 sinks at most 1.5 mA (CALC). With C404 the net then falls below 0.5 V in about 5 ms, and reaches 1.6 V about 30 ms after U74 lets go, 24 ms with the old value (CALC). Check at bring-up: below 0.3 V in the off state, also at 60 °C (section 14, step 9). RK-PWR also removes the 23.5 V five seconds after a shutdown.

**Open points.** The pull-up of VDDIN_PWR_BAD inside the module is 10 kΩ. NVIDIA documents disagree on its voltage: the datasheet says 5 V, the design guide 1.8 V, a forum answer supports 5 V (EX [13]). With 1.8 V the pin would settle at 1.86 V, below the 2.0 V that U74 needs for a sure high level (MEM [11]). Typical parts would still start. Step 10 of section 14 measures it.

Forum threads say that NVIDIA asks for about 50 ms between a stable SYS_VIN_HV and MODULE_POWER_ON (EX [14]). Here it is about 0.5 ms, as on the upstream board. The footprint C8 on MODULE_POWER_ON is the place for a delay. It is not fitted, because a capacitor there also stretches the low pulse of section 4.3, and U3 switches the carrier off after 10 ms. Read the design guide and measure step 10 before a change.

### 5.2 Why the start chain changed

**SW2 and R307 (ECO-05).** SW2 holds the reset input of U72 low in the manual position. An open pin means automatic. A slide switch can move under vibration, so the switch and its resistor are not fitted.

**R251 (ECO-04).** The enable pin of U75 needs 1.6 V. It is only guaranteed off below 0.4 V (EX [2]). The upstream divider gives 1.07 V at 23.5 V. That works on some parts only. 4.99 kΩ gives 2.14 V. The guaranteed switch-on point is then VCC = 17.6 V.

**R288, R308, C251, C226 (ECO-09).** U72 pulls PWR_BTN low through C251. U70 takes that as a press if PWR_BTN stays below 1.5 V for longer than its debounce time of 40 to 60 ms (EX [7]). Two things can go wrong:

- *The press is too short.* The upstream values (47 kΩ, 1 µF) give 16 to 55 ms.
- *C251 is still charged from the last start.* It has no path to empty when the supply comes back. After a gap of 0.4 or 0.55 s, which the surge stopper of RK-PWR can give after a load dump, there would be no press at all and the compute would stay off.

| Part | Upstream | RK-CAR | Effect |
|---|---|---|---|
| R288 | 47 kΩ | 100 kΩ | longer press |
| C251 | 1 µF | 4.7 µF | longer press |
| R308 | 100 kΩ across C251, not fitted | 10 kΩ from the drain of Q22 to +5V_AON, fitted | empties C251 while U72 waits |
| C226 | 1 µF | 4.7 µF | U72 waits 2.9 s instead of 0.6 s. That gives C251 and both module rails the time to empty |

![Simulated button press](sim/start-chain.png)

Time below 1.5 V from [sim/start_chain.py](sim/start_chain.py) (SIM). "Shortest" has every tolerance at its worst end and ignores D54:

| Gap of the 23.5 V | Only R288 raised to 470 kΩ, shortest / typical | ECO-09, shortest / typical |
|---|---|---|
| shorter than C251 needs to lose anything | 0 / 0 ms | 69 / 155 ms |
| 0.39 s | 0 / 0 ms | 85 / 155 ms |
| 0.55 s | 0 / 4 ms | 86 / 155 ms |
| 5 s | 66 / 104 ms | 87 / 155 ms |
| 30 s | 69 / 109 ms | 87 / 155 ms |

The limit is 60 ms. PWR_BTN is back above 3.5 V after 0.65 s at most. A press of 6 s or more would switch the board off (8 s in other sources, EX [7]), so that is far away.

After a short gap R308 lifts PWR_BTN above 5 V while U72 waits: to 6.6 V with a typical D54, to 9.6 V if D54 does not conduct (SIM). The input of U70 is rated for ±60 V (EX [7]). R308 limits the current into D54 to 0.5 mA. S5 still works by hand. The press ends up to 0.65 s after the finger leaves the button.

### 5.3 Restart rules for the RK-PWR firmware

rk-pwr/DESIGN.md section 12.4 holds these rules now. The source of the firmware is in firmware/rk-pwr. It has not run on a board.

The simulated press comes once each time +5V_AON and +3V3_AON return.

| Event | What the carrier does | What RK-PWR has to do |
|---|---|---|
| The 23.5 V is gone for 0.1 s or longer | It starts again by itself (SIM, +5V_AON taken as 0 V during the gap) | Hold the output off for 10 s all the same, see below |
| The operating system shuts down | It stays off, although 23.5 V is still there | Leave the output on for 5 s, so that Q8 empties SYS_VIN_HV. Then off for 10 s, then on |
| VCC dips, but U72 does not trip | The compute may have stopped while the carrier stays on | Output off for 10 s, then on, when the UART heartbeat is missing |
| U9 stays open after an over-voltage (section 4.2) | It stays off | Same, when the carrier current stays near zero |

**Rule: after every loss of the 23.5 V bus and before every planned restart, CAR_OFF stays high for at least 10 s.** The reasons:

- One user of the T5000 developer kit reports that the module did not start when DC came back within about 5 s. 10 s without power cured it (EX [15]). We found no answer from NVIDIA.
- U72 must see a clean low level. After a dip of a few milliseconds C226 is not empty and the delay gets shorter (EX [6]). Then R308 has less time as well.
- The pause alone does not empty SYS_VIN_HV (section 4.3). The delay of U72 does that.

After switching on, wait 6 s for the module supply. Then wait for the UART heartbeat. Proposed limit: 180 s, then one restart, at most three in a row. A module in recovery mode sends no heartbeat, so flashing needs the service hold of RK-PWR, see the [steps](../../software/linux/README.md#flashing).

S5 on the board also starts it by hand. In the closed pod only RK-PWR can do it.

### 5.4 Power down

An operating system shutdown makes the module drop CARRIER_POWER_ON and MODULE_SHDN. U74 then removes VIN_PWR_ON. NVIDIA asks that the 5 V supply falls below 100 mV before the next start (EX). Q37 and R50 do that, see the table in section 4.3. Measure it at bring-up (step 9).

If RK-PWR cuts the 23.5 V without warning, all rails fall together. The file system can lose data. The supervisor should ask for a shutdown over UART first. RK-PWR section 12.4 does that.

### 5.5 Why the left out parts do not matter for the start

ECO-07a and ECO-07b leave out 64 parts. The netlist was checked for every net that loses a part.

| Group | Nets that lose a driver | Used by power good, enable or boot? |
|---|---|---|
| 20 V converter U65, monitor U66, USB-PD power switches | +20V, USBPD1_HV, USBPD2_HV | No. The power good of U65 is not connected |
| DisplayPort switch U33 and its capacitors | DP0, USB SS1, CTL and FLIP of U30 | No |

U30 (TPS65988) stays fitted. It runs the CC pins of J7 and J9, and the debug port needs them. Its firmware must not offer 20 V. That is an open item. J9 works as USB 2.0 only.

## 6. Module connector map

### 6.1 High-speed lanes

| Module lanes | Function | Goes to | Used in the kit |
|---|---|---|---|
| UPHY0 to 2 | USB 3.2 SS0 | J3 recovery USB-C | service |
| | USB 3.2 SS1 | J9 through U33 | no, U33 not fitted |
| | USB 3.2 SS2 | U21 hub, J5 and J6 | service |
| UPHY3 | PCIe C1 x1 | J14 M.2 key E | free |
| UPHY4 | PCIe C2 x1 | J18, RK-NET I210 | yes |
| UPHY6, 7 | PCIe C3 x2 | J18 | free |
| UPHY8 to 11 | PCIe C5 x4 | J13 M.2 key M | yes, NVMe |
| UPHY12 | MGBE0 | J12 SFP+ cage | yes, 10GBASE-T uplink |
| UPHY13, 14 | MGBE1, 2 | not routed | no |
| UPHY15 | MGBE3, T5000 only | not routed | no |

| CSI block | Camera port | Connector | Kit use |
|---|---|---|---|
| CSI2 + CSI3, clock CSI2 | CAM0 | J11 pins 1 to 11 | RK-CAM4 A, cameras 0 and 1 |
| CSI0 + CSI1, clock CSI0 | CAM1 | J11 pins 19 to 29 | RK-CAM4 A, cameras 2 and 3 |
| CSI4 + CSI5, clock CSI4 | CAM2 | J10 pins 1 to 11 | RK-CAM4 B, cameras 4 and 5 |
| CSI6 + CSI7, clock CSI6 | CAM3 | J10 pins 19 to 29 | RK-CAM4 B, free |

Six cameras use three of the four ports. The two free camera inputs are both on CAM3.

### 6.2 Control and low-speed signals

| Module signal | Pin | Goes to |
|---|---|---|
| CARRIER_POWER_ON | L62 | enables of U7, U8, U12, U13, U69, TP86 |
| MODULE_POWER_ON | L54 | from U74, TP79 |
| VDDIN_PWR_BAD_N | L55 | power good of U11 and U75, TP85 |
| MODULE_SHDN_N | L52 | Q17, TP82 |
| SYS_RESET_N | L60 | S1, TP83 |
| POWER_BTN_N | L61 | from U70, TP121 |
| FORCE_RECOVERY_N | L10 | S6, TP81 |
| PRSNT0 | A3 | Q18, TP84 |
| THERM_ALERT_N, SYSTEM_OC_N, VCOMP_ALERT_N | L56, A61, F61 | TP50, TP51, TP49 |
| I2C2 | J61, K61 | I2C_SYS through U80: EEPROM U54, INA219, TPM U14, GPIO expander U71 |
| I2C3 | F53, E53 | SFP+ module through U1 |
| I2C4 | D61, E60 | camera multiplexer U43, address 0x70 (address pins low) |
| I2C5 | A53, C53 | J16 and J17 |
| I2C7 | E27, E26 | J18, RK-NET |
| UART3 | H62, K60 | debug console, U5, FT230X, J7 |
| UART1 | K53, K54 | TP107, TP108 |
| SPI1, SPI2, SPI3, UART2, UART5 | | J18, RK-NET |
| GPIO45, 46, 47, 48 | B54, A54, C4, D5 | camera frame sync lines on J11 and J10 through U48 and U49 |
| GPIO17, 37, 38, 42 | A62, A39, E59, F59 | not connected, see section 7.2 |
| FAN_PWM, FAN_TACH | K62, E54 | J15, inside fan of the pod |

I2C_SYS devices: EEPROM U54 at 0x50 and its serial number at 0x58, TPM U14 at 0x2E (MEM), expander U71 at 0x20 (MEM), INA219 as in section 4.4, USB-PD controller U30 at 0x23 and 0x27 through R111 and R112 (MEM). The module adds its own power monitor at 0x40 (EX).

## 7. Time sync

### 7.1 PPS input

The main time path does not touch this board: RK-NAV sends PPS to RK-NET, where the I210 controller stamps it in hardware (SDP0).

RK-NET also sends the PPS at 1.8 V to two pins of J18 (rk-net/DESIGN.md section 3.9):

- G13 through 33 Ω: net I2S3.FS, module pin G18, GPIO57, test point TP74.
- H13 through 1 kΩ (R121 on RK-NET): net CAN2.DIN, module pin F58, CAN2_DIN. This net has no test point. Measure at R121.

The software uses one of them. **Set both pins as inputs.**

| Option | Module pin | On J18? | Always-on? | Status |
|---|---|---|---|---|
| GPIO57, wired | G18 | G13 | not confirmed | Works as a normal interrupt. Hardware time stamps not confirmed |
| CAN2_DIN, wired | F58 | H13 | yes, per the public GPIO table (EX [8]) | **First choice.** Confirm that the pin works as a GPIO on a T4000, which has no CAN |
| CAN2_DOUT, CAN3_DIN, CAN3_DOUT | D59, B61, H61 | H14, H16, H17 | yes, same source | Same function, not used |
| GP00, GP01, GP02 | J19, F61, B55 | no | yes, named by NVIDIA staff as time stamp inputs (EX [9]) | J19 is open. F61 ends at TP49, B55 at TP59 |

The kit does not use the native CAN pins, because the T4000 has none. So H13 is free for the PPS.

**Bench fix on this board, only if neither pin gives a hardware time stamp.** A wire from TP74 (102.4, 76.7) to TP59 (137.95, 84.1) on the bottom side joins the PPS to GPIO30. It is about 36 mm long. We did not route it. The track would cross the pin field of J1 with its CSI pairs, and that puts routed high-speed copper at risk.

### 7.2 The four camera sync strap pins

GPIO17, GPIO37, GPIO38 and GPIO42 carry the hardware frame sync outputs of the module. They are also memory strap pins (EX, forum), so nothing may drive them during power-up. On this board all four pins are not connected. **They are safe as routed.** The hardware sync outputs are not available for the same reason.

The camera trigger does not need them. RK-NET sends the frame sync straight to J7 of each RK-CAM4. The software-driven lines GPIO45 to GPIO48 reach the flat cables through U48 and U49 as a fallback. RK-CAM4 has the matching resistor (R10) not fitted.

### 7.3 Clock without power

BT1 (MS621FE-FL11E) is rated for -20 to +60 °C (EX [16]). The kit has to survive -40 to +70 °C in storage. The maker also asks for hand soldering. **BT1 is not fitted (ECO-10).**

- While the board has power, D1 holds PMIC_BBATT at about 3.1 V (CALC).
- Without power the module forgets the time. After each cold start the clock is wrong until GNSS or the network sets it. Software must not trust a time stamp or a certificate date before that.
- The clock cell of the AGX Thor developer kit is optional (EX [16]), so the module should start without one.
- To get a clock back: MS621T-FL11E, -40 to +85 °C, charge voltage 2.8 to 3.3 V (EX [16]). Its pins may fit the pads of BT1. That is not confirmed. Fit it by hand after the reflow. R6 (2.2 kΩ) is in place.

## 8. High-speed layout

### 8.1 Stackup (UP, from the board file, In6 changed)

| Layer | Copper | Use | Dielectric below |
|---|---|---|---|
| F.Cu | 35 µm | parts, signals | PR2116, 0.12 mm, εr 4.1 |
| In1 | 18 µm | ground | FR4 core, 0.20 mm, εr 4.3 |
| In2 | 18 µm | CSI pairs, 3.3 V area | 2 x PR1080, 0.14 mm, εr 3.96 |
| In3 | 18 µm | ground | FR4 core, 0.20 mm |
| In4 | 18 µm | SYS_VIN_HV, VCC, 5 V | 2 x PR1080, 0.14 mm |
| In5 | 18 µm | VCC, signals | FR4 core, 0.20 mm |
| In6 | 18 µm (upstream 35 µm, ECO-18) | ground | 2 x PR1080, 0.14 mm |
| In7 | 18 µm | USB, some PCIe | FR4 core, 0.20 mm |
| In8 | 18 µm | ground | PR2116, 0.12 mm |
| B.Cu | 35 µm | parts, signals | |

Surface ENIG, black mask. Sum 1.69 mm with mask.

**In6 (ECO-18).** In5 and In6 are the two sides of one 0.20 mm core. Upstream asks for 18 µm on In5 and 35 µm on In6. A core with two different copper weights is a special part for most makers. In6 now has 18 µm like all inner layers. It is a ground plane next to three others, so the thinner copper costs nothing that matters. electronics/tests/signal_integrity.py ran on the board file before and after the change: no pair changed its mean, smallest or largest impedance by 0.1 Ω or more.

### 8.2 Impedance classes (UP, rk-car.kicad_dru)

| Class | Nets | Outer layers, width / gap | Inner layers, width / gap |
|---|---|---|---|
| 85 Ω differential | PCIe, SFI, USB SuperSpeed, DisplayPort | 0.19 / 0.18 mm | 0.15 / 0.125 mm |
| 90 Ω differential | CSI, USB 2.0 | 0.17 / 0.18 mm | 0.125 / 0.10 mm |

The nominal stackup gives these values (CALC, electronics/tests/signal_integrity.py): 85 Ω class 88.9 Ω on the outer and 81.8 Ω on the inner layers, 90 Ω class 93.5 Ω outer and 82.8 Ω inner. All are inside 10 %. Order controlled impedance with the target values. The board maker adjusts the widths to his own material.

**Via holes (ECO-12).** Upstream draws 3260 via holes and 23 pad holes of U30 with a 0.10 mm drill. Hardly any maker drills that through 1.7 mm. All of them, and our two new signal vias, are now 0.20 mm holes in the board file and in the drill file, marked as filled and capped. Pads, tracks and planes did not move. [scripts/check_holes.py](scripts/check_holes.py) measured every hole against the copper of all ten layers ([holes.json](verification/holes.json)):

| Check | Result |
|---|---|
| Holes | 3285 of 0.20 mm, 33 of 0.30 mm, no smaller hole |
| Smallest copper ring | 0.125 mm |
| Hole wall to copper of another net, inner layers | 0.17 mm at the closest place. 0.22 mm or more on the outer layers |
| Hole wall to hole wall | 0.29 mm |
| Depth to diameter | 8.5 to 1 |
| Holes that touch copper of another net | none |
| 0.20 mm holes that open into a solder pad | 1059 holes in 968 pads, 366 of them on J1 and 321 on J18 |

The design rules of the project follow: smallest hole 0.20 mm, hole to copper 0.17 mm, hole to hole 0.29 mm. Holes above 0.20 mm keep the upstream distance of 0.22 mm.

**Text for the order.** It is also inside the gerber zip as `rk-car-order-notes.txt`:

```text
RK-CAR rev A, notes for the board maker. Please confirm every point before production.

1. Board: 180 x 100 mm, 10 layers, 1.69 mm with solder mask, tolerance 10 %, ENIG, black mask, white print. Layer order, dielectrics and
   copper weights stand in rk-car-job.gbrjob. Outer copper 35 um finished. All eight inner layers 18 um, In6 as well.
2. 3285 holes of 0.20 mm (T1 and T2 in rk-car-PTH.drl): drill tool 0.20 mm, resin filled, copper capped and plated flat, IPC-4761 type VII.
   1059 of them open into solder pads (968 pads). An open or only tented hole there is not allowed. Pad 0.45 mm, ring in the data
   0.125 mm, aspect ratio 8.5 to 1.
3. 33 holes of 0.30 mm (T3) sit in no solder pad. They may be filled and capped in the same step.
4. Smallest distance on the inner layers from the hole wall to copper of another net: 0.17 mm in the data. This needs a good layer
   registration. Smallest distance from hole wall to hole wall: 0.29 mm. Smallest track and gap: 0.10 mm.
   Do not enlarge the 0.20 mm tool and do not shrink the copper planes without asking.
5. Copper to board edge: 0.30 mm at the four module holes.
6. Controlled impedance, differential, 10 %. The widths and gaps are the ones in the data. The maker may adjust the width to reach the target.
     85 ohm, F.Cu and B.Cu       0.19 mm wide, 0.18 mm gap    reference In1 and In8
     85 ohm, In5 and In7         0.15 mm wide, 0.125 mm gap   reference: the planes above and below
     90 ohm, F.Cu and B.Cu       0.17 mm wide, 0.18 mm gap    reference In1 and In8
     90 ohm, In2 and In7         0.125 mm wide, 0.10 mm gap   reference: the planes above and below
   Send the stackup and the impedance report with the boards.
7. Electrical test of every board against the netlist in the gerber attributes.
8. Panel: a frame with 5 mm rails and tooling holes. The board has four fiducials on each side. Parts and connectors stand close to the
   edges on both sides. Agree the frame with the assembler. Routed edges, no V-cut, no slot under a connector.

If the drawing data or the job file say something else, these notes count. Ask before you change anything.
```

**For the assembly house.** Stencil 0.127 mm or thicker, for the ball connectors J1 and J18. X-ray J18 (and J1 of RK-NET) on the first boards. The placement file holds the fitted parts and the eight fiducials, no test points.

### 8.3 Measured lengths

[scripts/lengths.py](scripts/lengths.py) measures every pair on the released board, from pad to pad or to the series part. The CSI pairs:

<!-- begin CSI lengths -->
| Pair | Plus, mm | Minus, mm | Skew, mm | Vias per line | Length per layer, mm |
|---|---|---|---|---|---|
| CAM0.CSI2_CLK | 109.03 | 109.04 | 0.000 | 2 | In2 107, B 1, F 1 |
| CAM0.CSI2_D0 | 107.74 | 107.77 | 0.033 | 2 | In2 106, B 1, F 1 |
| CAM0.CSI2_D1 | 108.99 | 108.99 | 0.002 | 2 | In2 107, B 1, F 1 |
| CAM0.CSI3_D0 | 110.33 | 110.28 | 0.052 | 2 | In2 102, B 8, F 1 |
| CAM0.CSI3_D1 | 110.61 | 110.61 | 0.000 | 2 | In2 100, B 10, F 1 |
| CAM1.CSI0_CLK | 110.38 | 110.38 | 0.000 | 2 | In2 108, B 2, F 1 |
| CAM1.CSI0_D0 | 106.52 | 106.52 | 0.000 | 2 | In2 104, B 2, F 1 |
| CAM1.CSI0_D1 | 110.37 | 110.45 | 0.077 | 2 | In2 108, B 2, F 1 |
| CAM1.CSI1_D0 | 110.34 | 110.34 | 0.000 | 2 | In2 106, B 3, F 1 |
| CAM1.CSI1_D1 | 110.28 | 110.34 | 0.060 | 2 | In2 105, B 4, F 1 |
| CAM2.CSI4_CLK | 95.74 | 95.74 | 0.000 | 2 | In2 85, B 11 |
| CAM2.CSI4_D0 | 95.74 | 95.74 | 0.000 | 2 | In2 86, B 9 |
| CAM2.CSI4_D1 | 95.74 | 95.74 | 0.000 | 2 | In2 84, B 12 |
| CAM2.CSI5_D0 | 97.43 | 97.43 | 0.000 | 2 | In2 71, B 24, F 2 |
| CAM2.CSI5_D1 | 97.37 | 97.37 | 0.000 | 2 | In2 77, B 19, F 1 |
| CAM3.CSI6_CLK | 97.34 | 97.34 | 0.000 | 2 | In2 96, B 2 |
| CAM3.CSI6_D0 | 97.34 | 97.34 | 0.000 | 2 | In2 96, B 2 |
| CAM3.CSI6_D1 | 97.14 | 97.34 | 0.200 | 2 | In2 92, B 4, F 2 |
| CAM3.CSI7_D0 | 97.32 | 97.34 | 0.021 | 2 | In2 92, B 5 |
| CAM3.CSI7_D1 | 97.37 | 97.37 | 0.001 | 2 | In2 91, B 6 |
<!-- end CSI lengths -->

The largest skew inside a CSI pair is 0.20 mm. All data pairs of a port are within 1.7 mm of their clock, except CSI0_D0 at 3.9 mm. That is about 25 ps, small against a 400 ps bit at 2.5 Gbit/s (CALC, 6.5 ps/mm).

PCIe and SFI:

<!-- begin PCIe and SFI lengths -->
| Pair | Plus, mm | Minus, mm | Skew, mm | Vias per line | Length per layer, mm |
|---|---|---|---|---|---|
| PCIe_C2x1.CLK | 36.17 | 36.17 | 0.000 | 2 | B 22, F 14 |
| PCIe_C2x1.RX0 | 50.35 | 50.35 | 0.000 | 0 | F 50 |
| PCIe_C2x1.TX0 | 58.11 | 58.11 | 0.000 | 3 | F 31, In7 20, B 8 |
| PCIe_C3x2.CLK | 44.08 | 44.01 | 0.079 | 2 | In5 41, B 2, F 1 |
| PCIe_C3x2.RX0 | 45.11 | 45.11 | 0.000 | 1 | B 44, F 1 |
| PCIe_C3x2.RX1 | 52.37 | 52.37 | 0.000 | 1 | B 52, F 1 |
| PCIe_C3x2.TX0 | 75.79 | 75.79 | 0.000 | 3 | F 42, B 33 |
| PCIe_C3x2.TX1 | 62.71 | 62.65 | 0.060 | 3 | F 39, B 24 |
| PER0_C2 | 11.18 | 11.18 | 0.000 | 1 | F 11 |
| PET0_C2 | 10.76 | 10.74 | 0.017 | 0 | B 11 |
| PET0_C3 | 9.22 | 9.22 | 0.000 | 0 | B 9 |
| PET1_C3 | 9.70 | 9.67 | 0.025 | 0 | B 10 |
| M2_E_PET0 | 3.69 | 3.69 | 0.000 | 1 | F 2, B 2 |
| M2_M_PET0 | 3.11 | 3.11 | 0.000 | 0 | B 3 |
| M2_M_PET1 | 3.11 | 3.11 | 0.000 | 0 | B 3 |
| M2_M_PET2 | 3.06 | 3.06 | 0.000 | 0 | B 3 |
| M2_M_PET3 | 3.06 | 3.06 | 0.000 | 0 | B 3 |
| PCIe_C1x1.CLK | 73.86 | 73.86 | 0.000 | 3 | B 50, In7 24 |
| PCIe_C1x1.RX0 | 77.35 | 77.35 | 0.000 | 3 | In7 40, F 35, B 2 |
| PCIe_C1x1.TX0 | 72.98 | 72.98 | 0.000 | 2 | In7 44, F 29 |
| PCIe_C5x4.CLK | 63.70 | 63.70 | 0.000 | 2 | In5 51, B 12, F 1 |
| PCIe_C5x4.RX0 | 43.36 | 43.36 | 0.000 | 1 | B 41, F 2 |
| PCIe_C5x4.RX1 | 29.63 | 29.63 | 0.000 | 1 | B 28, F 1 |
| PCIe_C5x4.RX2 | 25.82 | 25.82 | 0.000 | 1 | B 25, F 1 |
| PCIe_C5x4.RX3 | 13.71 | 13.71 | 0.000 | 1 | B 8, F 5 |
| PCIe_C5x4.TX0 | 45.08 | 45.08 | 0.000 | 1 | B 44, F 1 |
| PCIe_C5x4.TX1 | 42.02 | 42.02 | 0.000 | 1 | B 41, F 1 |
| PCIe_C5x4.TX2 | 31.62 | 31.62 | 0.000 | 1 | B 31, F 1 |
| PCIe_C5x4.TX3 | 31.08 | 31.08 | 0.000 | 1 | B 30, F 1 |
| SFI.RX | 129.92 | 129.92 | 0.000 | 2 | B 128, F 2 |
| SFI.TX | 130.76 | 130.70 | 0.063 | 2 | B 122, F 9 |
| SFI_CONN_RX | 4.20 | 4.20 | 0.000 | 0 | F 4 |
| SFI_CONN_TX | 4.23 | 4.23 | 0.000 | 0 | F 4 |
| C2_REFCLK | 2.02 | 2.01 | 0.002 | 0 | F 2 |
| PCIe_C2x1R_CLK | 95.00 | 95.01 | 0.008 | 4 | F 37, In5 30, In7 28 |
| SFI_CLK | 4.18 | 4.15 | 0.029 | 0 | B 4 |
| SFI_REFCLK | 25.96 | 25.96 | 0.001 | 2 | In5 18, B 5, F 2 |
<!-- end PCIe and SFI lengths -->

USB pairs longer than 40 mm:

<!-- begin USB lengths -->
| Pair | Plus, mm | Minus, mm | Skew, mm | Vias per line | Length per layer, mm |
|---|---|---|---|---|---|
| USB3.D | 74.19 | 74.19 | 0.000 | 2 | In7 72, F 1, B 1 |
| USB0.D | 197.15 | 198.31 | 1.157 | 6 | In7 176, B 14, F 7 |
| USBSS0.RX | 155.65 | 155.65 | 0.000 | 2 | In7 153, F 3 |
| USBSS0.TX | 132.48 | 132.48 | 0.000 | 2 | In7 130, F 3 |
| USB1.D | 186.37 | 185.14 | 1.227 | 5 | In7 160, B 12, F 9, In2 5 |
| USB2.D | 183.66 | 183.66 | 0.000 | 2 | In7 172, F 12 |
| USBSS1.RX | 150.58 | 150.58 | 0.000 | 2 | In7 148, F 3 |
| USBSS1.TX | 131.68 | 131.68 | 0.000 | 2 | In7 130, F 2 |
| USBSS2.RX | 190.71 | 190.71 | 0.000 | 2 | In7 189, F 2 |
| USBSS2.TX | 187.74 | 187.74 | 0.000 | 2 | In7 186, F 2 |
| USBC3_D | 41.75 | 40.56 | 1.196 | 5 | In7 16, F 15, B 6, In2 5 |
| USBC3_RX_2 | 41.74 | 41.74 | 0.000 | 0 | F 42 |
| USBC4_D | 41.74 | 41.28 | 0.460 | 5 | In7 30, F 8, B 5 |
<!-- end USB lengths -->

The debug USB pair USBC0_D has 6.7 mm of skew. It runs at 12 Mbit/s, where that does not matter.

### 8.4 Pair polarity

- J13 lanes 1 and 2 of PCIe C5 are swapped P to N, and so is C3 TX1 on J18. PCIe receivers correct this by themselves.
- C2 receive on J18: net PER0_C2_P (Z28) goes to the minus input of the module. RK-NET is wired to match.

## 9. Connectors the kit uses

The tables are written by [scripts/pin_tables.py](scripts/pin_tables.py) from the netlist of the released schematic. "Through" parts are 0 Ω links or coupling capacitors.

### 9.1 J2, 23.5 V input, Molex Mini-Fit Jr 2x3 (50362462), top side

<!-- begin J2 -->
| Pin | Net | Module pin | Series parts or connected chip |
|---|---|---|---|
| 1 | VCC_IN |  | Q32 Q33 |
| 2 | VCC_IN |  | Q32 Q33 |
| 3 | VCC_IN |  | Q32 Q33 |
| 4 to 6 | GND |  |  |
<!-- end J2 -->

Use 16 AWG. In the pod contacts 2 and 5 stay empty, see W5 in the [harness table](../../mechanical/cable/README.md).

### 9.2 J11, cameras of RK-CAM4 A, Würth 68715014522, 50 way, 0.5 mm, bottom side

<!-- begin J11 -->
| Pin | Net | Module pin | Series parts or connected chip |
|---|---|---|---|
| 1 | CAM0.CSI3_D1- | G45 CSI3_D1_N |  |
| 2 | CAM0.CSI3_D1+ | G44 CSI3_D1_P |  |
| 3 | CAM0.CSI3_D0- | E44 CSI3_D0_N |  |
| 4 | CAM0.CSI3_D0+ | E45 CSI3_D0_P |  |
| 5 | CAM0.CSI2_D1- | C41 CSI2_D1_N |  |
| 6 | CAM0.CSI2_D1+ | C42 CSI2_D1_P |  |
| 7 | CAM0.CSI2_D0- | A42 CSI2_D0_N |  |
| 8 | CAM0.CSI2_D0+ | A41 CSI2_D0_P |  |
| 10 | CAM0.CSI2_CLK- | B42 CSI2_CLK_N |  |
| 11 | CAM0.CSI2_CLK+ | B43 CSI2_CLK_P |  |
| 19 | CAM1.CSI1_D1- | J42 CSI1_D1_N |  |
| 20 | CAM1.CSI1_D1+ | J41 CSI1_D1_P |  |
| 21 | CAM1.CSI1_D0- | G42 CSI1_D0_N |  |
| 22 | CAM1.CSI1_D0+ | G41 CSI1_D0_P |  |
| 23 | CAM1.CSI0_D1- | E38 CSI0_D1_N |  |
| 24 | CAM1.CSI0_D1+ | E39 CSI0_D1_P |  |
| 25 | CAM1.CSI0_D0- | E41 CSI0_D0_N |  |
| 26 | CAM1.CSI0_D0+ | E42 CSI0_D0_P |  |
| 28 | CAM1.CSI0_CLK- | F42 CSI0_CLK_N |  |
| 29 | CAM1.CSI0_CLK+ | F43 CSI0_CLK_P |  |
| 32 | VSYNC_CAM0_3V3 |  | U48 |
| 34 | VSYNC_CAM1_3V3 |  | U48 |
| 39 | SDA_CAM0 |  | R181 U43 |
| 40 | SCL_CAM0 |  | R184 U43 |
| 41 | SDA_CAM1 |  | R399 U43 |
| 42 | SCL_CAM1 |  | R400 U43 |
| 47 | CSIA_3V3 |  | U45 |
| 48 | CSIA_3V3 |  | U45 |
| 49 | CSIA_5V |  | U44 |
| 50 | CSIA_5V |  | U44 |
| 9, 12, 15, 18, 27, 30, MP1, MP2 | GND |  |  |
| 13, 14, 16, 17, 31, 33, 35 to 38, 43 to 46 | not connected |  |  |
<!-- end J11 -->

U44 (5 V) and U45 (3.3 V) limit the current of the flat cable. ISET is 4.7 kΩ. J10 has the same circuit with U46 (5 V) and U47 (3.3 V).

**Supplies without software (ECO-11).** The enable pins of these switches are active high (BOM text of AP22615AWU-7, UP). Upstream only has 100 kΩ to ground on them, so the cables stay dead until software sets the expander U71. RK-CAR fits the 10 kΩ pull-ups that upstream leaves out. RK-CAM4 needs this 3.3 V for its camera power and its I2C.

| | J11, RK-CAM4 A | J10, RK-CAM4 B |
|---|---|---|
| Enable net | CAM_CTRL.CSIA_PEN | CAM_CTRL.CSIB_PEN |
| Pull-up to +3V3, fitted now | R165, 10 kΩ | R174, 10 kΩ |
| Pull-down, still fitted | R166, 100 kΩ | R175, 100 kΩ |
| Enable level with U71 as input | 3.02 V (CALC). The switch needs 1.2 V (UP, sheet 10, and EX [17]) | same |
| Switch off by software | U71 P0 low, through R401 (0 Ω) | U71 P1 low, through R346 (0 Ω) |
| Current that U71 sinks for "off" | 0.33 mA (CALC) | same |
| Fault flag, low is a fault | U71 P2 | U71 P3 |
| LED 3.3 V / 5 V | D28 / D29 | D26 / D27 |

- The 3.3 V and the 5 V of one cable switch together.
- The pins of U71 are inputs after power-on (EX [17]). Its output register starts high (MEM), so making P0 or P1 an output does not switch the cable off by itself.
- The reset pin of U71 is tied to +3V3. **A reset of the module does not reset U71.** If software switched a cable off, it stays off until software switches it on again or +3V3 goes away.
- A device tree regulator on P0 or P1 needs `regulator-boot-on` with `enable-active-high`. Without it the Linux driver starts with the output low and cuts the camera power for a moment (MEM).
- **Rule for software: leave both cables on while the system runs.** The I2C pull-ups R390, R391, R171 and R392 hang on the fixed +3V3 through R158 and R169 (netlist). With a cable off, about 1.2 mA per line flows into the unpowered chips of RK-CAM4 (CALC). Do not use P0 or P1 to restart a camera. Use the enable bits on RK-CAM4 or the 12 V output of RK-PWR.
- The cable now normally has 3.3 V before RK-PWR switches the 12 V of the camera boards on. All cameras of a board then start when the 12 V arrives.

### 9.3 J10, cameras of RK-CAM4 B, same connector, bottom side

<!-- begin J10 -->
| Pin | Net | Module pin | Series parts or connected chip |
|---|---|---|---|
| 1 | CAM2.CSI5_D1- | D45 CSI5_D1_N |  |
| 2 | CAM2.CSI5_D1+ | D46 CSI5_D1_P |  |
| 3 | CAM2.CSI5_D0- | D43 CSI5_D0_N |  |
| 4 | CAM2.CSI5_D0+ | D42 CSI5_D0_P |  |
| 5 | CAM2.CSI4_D1- | E48 CSI4_D1_N |  |
| 6 | CAM2.CSI4_D1+ | E47 CSI4_D1_P |  |
| 7 | CAM2.CSI4_D0- | G47 CSI4_D0_N |  |
| 8 | CAM2.CSI4_D0+ | G48 CSI4_D0_P |  |
| 10 | CAM2.CSI4_CLK- | F49 CSI4_CLK_N |  |
| 11 | CAM2.CSI4_CLK+ | F48 CSI4_CLK_P |  |
| 19 | CAM3.CSI7_D1- | C48 CSI7_D1_N |  |
| 20 | CAM3.CSI7_D1+ | C47 CSI7_D1_P |  |
| 21 | CAM3.CSI7_D0- | A45 CSI7_D0_N |  |
| 22 | CAM3.CSI7_D0+ | A44 CSI7_D0_P |  |
| 23 | CAM3.CSI6_D1- | H45 CSI6_D1_N |  |
| 24 | CAM3.CSI6_D1+ | H46 CSI6_D1_P |  |
| 25 | CAM3.CSI6_D0- | K43 CSI6_D0_N |  |
| 26 | CAM3.CSI6_D0+ | K44 CSI6_D0_P |  |
| 28 | CAM3.CSI6_CLK- | J45 CSI6_CLK_N |  |
| 29 | CAM3.CSI6_CLK+ | J44 CSI6_CLK_P |  |
| 32 | VSYNC_CAM2_3V3 |  | U49 |
| 34 | VSYNC_CAM3_3V3 |  | U49 |
| 39 | SDA_CAM2 |  | R395 U43 |
| 40 | SCL_CAM2 |  | R396 U43 |
| 41 | SDA_CAM3 |  | R397 U43 |
| 42 | SCL_CAM3 |  | R398 U43 |
| 47 | CSIB_3V3 |  | U47 |
| 48 | CSIB_3V3 |  | U47 |
| 49 | CSIB_5V |  | U46 |
| 50 | CSIB_5V |  | U46 |
| 9, 12, 15, 18, 27, 30, MP1, MP2 | GND |  |  |
| 13, 14, 16, 17, 31, 33, 35 to 38, 43 to 46 | not connected |  |  |
<!-- end J10 -->

### 9.4 J18, RK-NET, Samtec ASP-184330-01 (FMC+ carrier side), bottom side

Only the pins that RK-NET uses. The mating part on RK-NET is ASP-184329-01, planned stack 10 mm.

**Order code (ECO-14).** Upstream names ASP-208571-01, which the maker lists as a tin-lead part (EX). RK-NET is lead-free. ASP-184330-01 is the lead-free part, and all 560 pads of its library footprint are identical. Listings call it the plug that mates with ASP-184329-01 (EX), but one distributor calls ASP-208571-01 a socket. **Before the boards are assembled: let the maker confirm gender and the 10 mm stack, buy one pair and mate it by hand.** The footprint keeps its upstream name.

<!-- begin J18 -->
| Pin | Net | Module pin | Series parts or connected chip | Net on RK-NET |
|---|---|---|---|---|
| C14 | PCIe_C2x1./RST | D10 PEX_C2_RST_N |  | PCIE_RST_N |
| C15 | PCIe_C2x1./CLKREQ | E11 PEX_C2_CLKREQ_N |  | PCIE_CLKREQ_N |
| C26 | GPIO.21 | K6 GPIO60 |  | CAN_INT2_1V8 |
| C27 | GPIO.27 | J5 GPIO63 |  | CAN_INT3_1V8 |
| C35 | +12V_FMC |  |  | +12V_FMC |
| C37 | +12V_FMC |  |  | +12V_FMC |
| C39 | +3V3_FMC |  |  | FMC_3V3_UNUSED |
| D11 | UART2.TX | C58 UART2_TX |  | UART2_TX_1V8 |
| D12 | UART2.RX | C56 UART2_RX |  | UART2_RX_1V8 |
| D17 | UART5.TX | J58 UART5_TX |  | UART5_TX_1V8 |
| D18 | UART5.RX | H58 UART5_RX |  | UART5_RX_1V8 |
| D23 | I2C7.SDA | E26 I2C7_DAT |  | I2C7_SDA_1V8 |
| D24 | I2C7.SCL | E27 I2C7_CLK |  | I2C7_SCL_1V8 |
| D36 | +3V3_FMC |  |  | FMC_3V3_UNUSED |
| D38 | +3V3_FMC |  |  | FMC_3V3_UNUSED |
| D40 | +3V3_FMC |  |  | FMC_3V3_UNUSED |
| E39 | +V_ADJ |  |  | V_ADJ |
| F01 | FMC_PG_M2C | J4 GPIO01 |  | PG_M2C |
| F40 | +V_ADJ |  |  | V_ADJ |
| G12 | I2S3.CLK | H16 GPIO61 |  | SW_RST_1V8 |
| G13 | I2S3.FS | G18 GPIO57 |  | PPS_1V8 |
| G15 | I2S3.SDOUT | H17 GPIO62 |  | SW_INT_1V8 |
| G16 | I2S3.SDIN | G19 GPIO58 |  | CAN_INT4_1V8 |
| G18 | SPI1./CS0 | E55 SPI1_CS0_N |  | SPI1_CS0_1V8 |
| G19 | SPI1./CS1 | B56 SPI1_CS1_N |  | SPI1_CS1_1V8 |
| G21 | SPI1.MISO | A56 SPI1_MISO |  | SPI1_MISO_1V8 |
| G22 | SPI1.MOSI | D55 SPI1_MOSI |  | SPI1_MOSI_1V8 |
| G24 | SPI1.SCK | J57 SPI1_CLK |  | SPI1_SCK_1V8 |
| G25 | SPI2./CS0 | D60 SPI2_CS0_N |  | SPI2_CS0_1V8 |
| G27 | SPI2.SCK | E61 SPI2_CLK |  | SPI2_SCK_1V8 |
| G28 | SPI2.MISO | D62 SPI2_MISO |  | SPI2_MISO_1V8 |
| G30 | SPI2.MOSI | F60 SPI2_MOSI |  | SPI2_MOSI_1V8 |
| G31 | SPI3./CS0 | C57 SPI3_CS0_N |  | SPI3_CS0_1V8 |
| G39 | +V_ADJ |  |  | V_ADJ |
| H02 | H02 | H52 GPIO27 | R350 | GND |
| H13 | CAN2.DIN | F58 CAN2_DIN |  | PPS_H13_1V8 |
| H25 | GPIO.18 | J18 GPIO50 |  | CAN_INT0_1V8 |
| H26 | GPIO.20 | H5 GPIO59 |  | CAN_INT1_1V8 |
| H28 | SPI3.MOSI | G56 SPI3_MOSI |  | SPI3_MOSI_1V8 |
| H29 | SPI3.SCK | F55 SPI3_CLK |  | SPI3_SCK_1V8 |
| H31 | SPI3./CS1 | E56 SPI3_CS1_N |  | SPI3_CS1_1V8 |
| H32 | SPI3.MISO | D56 SPI3_MISO |  | SPI3_MISO_1V8 |
| H40 | +V_ADJ |  |  | V_ADJ |
| J39 | J39 |  |  | FMC_VIO_B_UNUSED |
| K40 | K40 |  |  | FMC_VIO_B_UNUSED |
| L36 | +12V_FMC |  |  | +12V_FMC |
| L37 | +12V_FMC |  |  | +12V_FMC |
| L40 | +12V_FMC |  |  | +12V_FMC |
| Z01 | FMC_PRESENT | B58 GPIO21 |  | GND |
| Z28 | PER0_C2_P | B20 UPHY_RX4_N | R49 | PCIE_TXC_N |
| Z29 | PER0_C2_N | B21 UPHY_RX4_P | R351 | PCIE_TXC_P |
| Z32 | PCIe_C2x1.CLK- | E14 UPHY_REFCLK5_N | R202 | PCIE_CLK_N |
| Z33 | PCIe_C2x1.CLK+ | E15 UPHY_REFCLK5_P | R201 | PCIE_CLK_P |
| Z36 | PET0_C2_N | K20 UPHY_TX4_N | C214 | PCIE_RX_N |
| Z37 | PET0_C2_P | K21 UPHY_TX4_P | C213 | PCIE_RX_P |
<!-- end J18 -->

ECO-06 fits R247 (12 V), R248 (1.8 V to V_ADJ), R249 (3.3 V) and R320 (3.3 V AUX). All four are open upstream. RK-NET stays dark without R247 and R248. The FMC I2C pins C30 and C31 have no master, because R436 and R437 are open. RK-NET uses I2C7.

### 9.5 J13, NVMe drive, M.2 key M 2280, bottom side

<!-- begin J13 -->
| Pin | Net | Module pin | Series parts or connected chip |
|---|---|---|---|
| 2 | 3V3_M2 |  |  |
| 4 | 3V3_M2 |  |  |
| 5 | PCIe_C5x4.RX3- | A27 UPHY_RX11_N |  |
| 7 | PCIe_C5x4.RX3+ | A26 UPHY_RX11_P |  |
| 10 | LED |  |  |
| 11 | M2_M_PET3_N | J27 UPHY_TX11_N | C188 |
| 12 | 3V3_M2 |  |  |
| 13 | M2_M_PET3_P | J26 UPHY_TX11_P | C184 |
| 14 | 3V3_M2 |  |  |
| 16 | 3V3_M2 |  |  |
| 17 | PCIe_C5x4.RX2+ | C27 UPHY_RX10_P |  |
| 18 | 3V3_M2 |  |  |
| 19 | PCIe_C5x4.RX2- | C26 UPHY_RX10_N |  |
| 23 | M2_M_PET2_P | G27 UPHY_TX10_P | C183 |
| 25 | M2_M_PET2_N | G26 UPHY_TX10_N | C187 |
| 29 | PCIe_C5x4.RX1+ | B25 UPHY_RX9_P |  |
| 31 | PCIe_C5x4.RX1- | B24 UPHY_RX9_N |  |
| 35 | M2_M_PET1_P | K25 UPHY_TX9_P | C182 |
| 37 | M2_M_PET1_N | K24 UPHY_TX9_N | C186 |
| 40 | M2_M_SMB_CLK |  |  |
| 41 | PCIe_C5x4.RX0- | D25 UPHY_RX8_N |  |
| 42 | M2_M_SMB_DATA |  |  |
| 43 | PCIe_C5x4.RX0+ | D24 UPHY_RX8_P |  |
| 44 | /M2_M_ALERT |  |  |
| 47 | M2_M_PET0_N | H25 UPHY_TX8_N | C185 |
| 49 | M2_M_PET0_P | H24 UPHY_TX8_P | C181 |
| 50 | /PERST_M | L18 PEX_C5_RST_N | R206 |
| 52 | /CLKREQ_M | L19 PEX_C5_CLKREQ_N | R207 |
| 53 | PCIe_C5x4.CLK+ | F32 UPHY_REFCLK3_P |  |
| 54 | /PEWAKE_M | A8 PEX_WAKE_N | R208 |
| 55 | PCIe_C5x4.CLK- | F33 UPHY_REFCLK3_N |  |
| 68 | M2_M_SUSCLK |  |  |
| 70 | 3V3_M2 |  |  |
| 72 | 3V3_M2 |  |  |
| 74 | 3V3_M2 |  |  |
| 1, 3, 9, 15, 21, 27, 33, 39, 45, 51, 57, 71, 73, 75, MP1, MP2 | GND |  |  |
| 6, 8, 20, 22, 24, 26, 28, 30, 32, 34, 36, 38, 46, 48, 56, 58, 67, 69 | not connected |  |  |
<!-- end J13 -->

The drive sits on a 2.5 mm spacer at H9. Section 12 covers its cooling.

### 9.6 J12, SFP+ cage, uplink

<!-- begin J12 -->
| Pin | Net | Module pin | Series parts or connected chip |
|---|---|---|---|
| 2 | TX_FAULT |  |  |
| 3 | TX_DISABLE |  |  |
| 4 | SDA_SFP |  |  |
| 5 | SCL_SFP |  |  |
| 6 | SFP_MOD_ABS | G6 GPIO49 | R187 |
| 7 | RS0 |  |  |
| 8 | RX_LOS |  |  |
| 9 | RS1 |  |  |
| 12 | SFI_CONN_RX_N | D29 UPHY_RX12_N | C65 |
| 13 | SFI_CONN_RX_P | D28 UPHY_RX12_P | C61 |
| 15 | +3V3 |  |  |
| 16 | +3V3 |  |  |
| 18 | SFI_CONN_TX_P | H28 UPHY_TX12_P | C57 |
| 19 | SFI_CONN_TX_N | H29 UPHY_TX12_N | C58 |
| 1, 10, 11, 14, 17, 20 | GND |  |  |
<!-- end J12 -->

TX_DISABLE is tied to ground, so the transmitter is always on. RS0 is high for the full rate. A 10GBASE-T module takes 2.5 to 3 W from the 3.3 V pins (MEM). The port runs at 10 Gbit/s SFI, no 25 Gbit/s at launch.

Pins 15 and 16 sit directly on +3V3, without a filter. Only C168 (22 µF), C171 and C180 (0.1 µF) are near. Upstream does the same. The NVMe drive draws its pulses from the same rail. It is a noise risk, not a fault. Section 14, step 12 has the test. If errors appear, the next layout gets a filter.

### 9.7 J7, debug USB-C

<!-- begin J7 -->
| Pin | Net | Module pin | Series parts or connected chip |
|---|---|---|---|
| A4 | USBC0_VBUS |  | U30 U32 U40 |
| A5 | USBC0_CC1 |  | U30 |
| A6 | USBC0_D_P |  |  |
| A7 | USBC0_D_N |  |  |
| A9 | USBC0_VBUS |  | U30 U32 U40 |
| B4 | USBC0_VBUS |  | U30 U32 U40 |
| B5 | USBC0_CC2 |  | U30 |
| B6 | USBC0_D_P |  |  |
| B7 | USBC0_D_N |  |  |
| B9 | USBC0_VBUS |  | U30 U32 U40 |
| A1, A12, B1, B12, SH | GND |  |  |
| A2, A3, A8, A10, A11, B2, B3, B8, B10, B11 | not connected |  |  |
<!-- end J7 -->

U34 (FT230X) turns the USB port into the console of the module (UART3, 115200 baud, 8N1). It also joins I2C_SYS through CBUS0 and CBUS3.

### 9.8 J3, recovery USB-C

<!-- begin J3 -->
| Pin | Net | Module pin | Series parts or connected chip |
|---|---|---|---|
| A2 | USBC2_CONN_TX1_N |  |  |
| A3 | USBC2_CONN_TX1_P |  |  |
| A4 | USBC2_VBUS |  | Q15 U23 |
| A5 | USBC2_CC1 |  | U56 |
| A6 | USB0.D+ | F12 USB0_P |  |
| A7 | USB0.D- | F13 USB0_N |  |
| A9 | USBC2_VBUS |  | Q15 U23 |
| A10 | USBC2_RX2_P |  | U56 |
| A11 | USBC2_RX2_N |  | U56 |
| B2 | USBC2_CONN_TX2_P |  |  |
| B3 | USBC2_CONN_TX2_N |  |  |
| B4 | USBC2_VBUS |  | Q15 U23 |
| B5 | USBC2_CC2 |  | U56 |
| B6 | USB0.D+ | F12 USB0_P |  |
| B7 | USB0.D- | F13 USB0_N |  |
| B9 | USBC2_VBUS |  | Q15 U23 |
| B10 | USBC2_RX1_N |  | U56 |
| B11 | USBC2_RX1_P |  | U56 |
| A1, A12, B1, B12, SH | GND |  |  |
| A8, B8 | not connected |  |  |
<!-- end J3 -->

J3 is the flash port. USB0 of the module goes straight to it.

### 9.9 Other connectors

| Connector | Function | In the kit |
|---|---|---|
| J5, J6 | USB-C ports of the hub U21 | service only |
| J9 | USB-C, USB 2.0 only (DisplayPort left out) | service only |
| J14 | M.2 key E 2242, PCIe C1 x1, USB 2.0 | free, for a radio card |
| J15 | 4-pin fan, 12 V. Pin 1 ground, 2 +12 V through R25, 3 tachometer, 4 PWM | inside fan of the pod, cable W17. The two outside fans connect to RK-PWR |
| J16, J17 | JST-SH 4-pin, 3.3 V I2C5 | free |
| J8 | Samtec UMPT, 3.3 V, 5 V and VCC for large FMC cards | not used, not fitted (ECO-19) |
| J4, J20 | Tag-Connect pads: flash of the USB-PD controller, JTAG | service only. Bare pads, no part |
| J21 | reset, recovery, power button | not fitted |

Buttons on the top side: S1 reset, S2 and S3 user, S5 power, S6 recovery.

## 10. Differences between T4000 and T5000

| Topic | T4000 | T5000 | What it means here |
|---|---|---|---|
| Native CAN | none (no safety island) | 4 x CAN on J18 | RK-NET has SPI CAN controllers. Both modules work |
| Multi-gigabit Ethernet | MGBE0 to 2 | MGBE0 to 3 | Only MGBE0 is routed |
| CPU cores | 12 | 14 | Software only |
| Power, default / highest mode | 70 / 90 W | 120 / 130 W | Section 4.1 |
| Peak for 1 ms | 200 W | 330 W | Section 4.3 |
| Plate temperature limit | 75 °C | 80 °C | Section 12 |
| SYS_VIN_SV, pin L53 | newer NVIDIA documents list it for T5000 only | 3.3 V | The board always puts +3V3_AON on L53. An older design guide says it must be tied to 3.3 V, without naming a module. Confirm that it may stay on a T4000 (open item) |
| Battery fuse | 40 A | 50 A | Kit level |

The module data come from spec.yaml and from search excerpts of NVIDIA documents (EX). The PDFs could not be opened.

## 11. Device tree and flashing

Target software: JetPack 7.2 (L4T R39.2). The steps below come from public documentation excerpts and forum reports (EX). Nobody has run them on this board.

**ID memory of the carrier: solved in software.** The start software of the module looks for a 256 byte EEPROM at address 0x56 on I2C1 (`i2c@810c640000` in the device tree). On this board I2C1 reaches only the test points TP103 and TP104. U54 (AT24CS01) has 128 byte, address 0x50, and sits on I2C2 (I2C_SYS). So the module will not find it, and a flash can stop with "CVB eeprom not found". A larger EEPROM in the place of U54 would not help. The upstream board has the same parts. NVIDIA describes the way for carriers without this memory (EX):

1. Set `cvb_eeprom_read_size` to `<0x0>` in the MB2 board configuration (`tegra264-mb2-bct-misc` file of this carrier).
2. Set `SKIP_EEPROM_CHECK=1` in the flash configuration of this carrier.
3. Try the flash early, with the first module on the first board. Nobody has done it on this board.

U54 stays fitted. It can hold a serial number of the kit. Nothing depends on it.

**Lane setup.** Use the UPHY setting with C5 x4 and MGBE at 10 Gbit/s (reported as `uphy1-config-7`). Give every unused MGBE port its `mgbeN-speed-del` token: 1 and 2 on a T4000, 1, 2 and 3 on a T5000. A missing token is a known cause of a boot loop. Do not use the 25 Gbit/s setting on a T4000. There is an open report that it cannot be flashed.

| Function | Device tree entry |
|---|---|
| NVMe | PCIe C5, x4, on |
| RK-NET I210 | PCIe C2, x1, on |
| J14 radio card | PCIe C1, x1, on only if fitted |
| C3 | off |
| Uplink | MGBE0, 10GBASE-R, SFP cage on I2C3, module present on GPIO49 (G6) |
| Cameras | I2C4, multiplexer PCA9548 type at 0x70, channel 0 to 3 for CAM0 to CAM3, 3.3 V side |
| Camera ports | two D-PHY lane groups per port as in section 6.1. Check the lane order: CAM0 uses CSI2 and CSI3 with the clock of CSI2 |
| Radar CAN | five MCP251863, see the table below |
| GNSS and IMU | UART2 and UART5 |
| PPS | pps-gpio on CAN2_DIN (J18 H13) if it works as an input on the T4000, else on GPIO57 (J18 G13). Both as inputs |
| Power monitors | four INA219 on I2C2, shunt 1000 µΩ. No device at 0x48 |
| Expander | PCAL6408A on I2C2. P0 and P1 switch the camera cables, high is on (section 9.2) |
| TPM | SLB9673 on I2C2 |
| Fan | inside fan of the pod on J15, 4 pins. Leave the tachometer check on |

Radar CAN controllers on RK-NET (from spec/spec.yaml, traced through the netlists of both boards in the board audit):

| Radar | Controller on RK-NET | Bus and chip select | Interrupt |
|---|---|---|---|
| R0 | U10 | SPI1 CS0 | GPIO50 |
| R1 | U11 | SPI1 CS1 | GPIO59 |
| R2 | U12 | SPI2 CS0 | GPIO60 |
| R3 | U13 | SPI3 CS0 | GPIO63 |
| R4 | U14 | SPI3 CS1 | GPIO58 |

**Boot straps.** Force recovery is the only strap that this board drives. The memory straps GPIO17, 37, 38 and 42 are open.

**Recovery mode.**

1. Connect J3 to the host PC and J7 for the console.
2. Hold S6 (recovery). Press and release S1 (reset). Release S6 after 2 s.
3. `lsusb` on the host must show an NVIDIA device.
4. Flash with the NVIDIA tools and the board configuration of this carrier.

In the closed pod S6 cannot be reached. A running system can go to recovery by software (`reboot --force forced-recovery`, MEM). Plan the first flash before the pod is closed.

## 12. Heat and mechanics

| Item | Value | Origin |
|---|---|---|
| Free height above the board, beside the module | 28 mm | pod notes |
| Free height under the board | 19.6 mm to the pod floor | CALC from spec.yaml, carrier bottom at kit z 65.6, inner floor at z 46 |
| Tallest bottom part | C405, C406, C407: 16.8 mm, 2.8 mm left | CALC |
| Kit position of C405 to C407 | x -25 to -36, y -11 to -24 mm | CALC |
| Gap between C405 and the NVMe drive | 4.6 mm | board file |
| Gap between C406 and the NVMe drive | 0.8 mm sideways. The drive with its spacer is lower than the capacitor | board file |
| Board thickness | 1.69 mm with mask. It was 1.71 mm before ECO-18 | board file |

- **Module.** The heat leaves upward through the module plate into the lid of the pod. RK-CAR only sees the heat that comes down through the connector.
- **U11 is the hottest part and the open point of this board.** Its loss is not known well:

| | T4000, 90 W | T5000, 130 W | Origin |
|---|---|---|---|
| Loss with 5 % assumed | 3.9 W | 5.7 W | CALC |
| Loss, hand estimate from the switch data | | 2.3 to 2.6 W | CALC |
| Junction without a pad on top, 5 % loss | 133 to 147 °C | 164 to 185 °C | CALC, copper model of the board audit |
| Junction with a pad on top, 5 % loss | 114 °C | 136 °C | same |
| Junction without a pad on top, hand estimate | | about 111 °C | same |
| mechanical/pod/cooling.md, 45 °C outside, pad on top | | 122 °C, 137 °C without it | CALC, coarser model |

  The limit is 125 °C.

  1. **Gap pads on both sides of U11 for both modules:** P1 under the board and P14 on top, to the lid (mechanical/pod). Without P14 even a T4000 may pass the limit.
  2. **The module stays at 100 W or less** until the four tests in section 13 of the [system design](../../docs/system-design.md) have passed.
  3. **First bench step after the supplies work: measure the loss and the case temperature of U11** (section 14, step 7).
  4. **More vias need a new routing.** U11 has 4 vias in its ground pads (pads 25 and 27, pin 3) and none in the VCC pad. U12 and U13 have 14 to 16. No free place was found inside pads 25, 26 and 27: tracks on B.Cu, pairs on In7 and parts on the bottom side are in the way. Vias and the top pad together would give about 121 °C at 5.7 W (CALC). That is work for the next layout.
  5. Do not change R20 to lower the switching frequency. The resistor value for 300 kHz is not confirmed, and the current ripple would grow.
- **Capacitors near U11 and U13** see up to 103 °C at 70 °C air (mechanical/pod/board-temperatures.md). X5R parts end at 85 °C. ECO-16 replaces them:

| Parts | Now | Range | Before |
|---|---|---|---|
| 22 µF 0805, 36 fitted | GRM21BC81E226ME44L, 25 V X6S. Listed up to 1.45 mm high, the same height as the part before (EX, MEM) | 105 °C | CL21A226MAYNNNE, X5R |
| 10 µF 0805, 24 on VCC | GRM21BC8YA106KE11L, 35 V X6S | 105 °C | same |
| 0.1 µF 0402, 175 fitted | GRM155R71H104KE14D, 50 V X7R | 125 °C | GRM155R61H104KE14D, X5R |
| 22 µF 0603 on 1.15 to 3.3 V, 19 | GRM188C80J226ME15D, 6.3 V X6S | 105 °C | CL10A226MO7JZNC, 16 V X5R |
| 22 µF 0603 on the 5 V rails, 16 | GRM188C81A226ME01D, 10 V X6S | 105 °C | same |
| 10 µF 0402 on 1.8 and 3.3 V, 7 | GRM155C80J106ME11D, 6.3 V X6S | 105 °C | CC0402MRX5R5BB106, 6.3 V X5R |
| 10 µF 0402 on the 5 V rails, 11 | GRM155R61A106ME11D, 10 V **X5R** | **85 °C** | same |
| 4.7 µF 0402 at the driver supplies, 5 | GRM155D71A475ME15J, 10 V X7T | 125 °C | GRM155C61E475ME15J, X5S |
| U3 | LTC6994HDCB-1#TRMPBF | -40 to 125 °C | C grade, specified 0 to 70 °C |

  All order codes come from distributor listings and maker pages in a web search (EX). The maker data sheets could not be opened. The 10 µF 0402 parts on 5 V stay X5R: no 10 V X6S part was found in that size. They reach 82 °C at 70 °C air and 87 °C at 75 °C air, 2 K over.
- Still rated for 85 °C: C84, C359, C365, C366 and C404 (1 µF 25 V 0402), C30 and C34 (4.7 µF 35 V 0603), C138, C146, C226 and C251 (4.7 µF 25 V 0402), and 16 coupling capacitors of 0.22 µF. At 70 °C air all of them stay inside. At 75 °C air C146 reaches 88 °C and C138 87 °C, the others 86 °C or less (CALC, model of mechanical/pod/board_temperatures.py). This is a known limit of revision A. No 4.7 µF 25 V 0402 part in X6S was found in two searches (EX). C138 and C146 are on USBPD1_HV and USBPD2_HV. Since ECO-07a only U30 and two 0.1 µF capacitors are left on these nets, so they have no supply in the closed pod. Voltage can only come from a charger on a USB-C port on the bench, up to 20 V, so a 10 V part does not fit there either. Look again for warmer types before a test above 70 °C air.
- **NVMe drive.** It hangs under the board and faces the pod floor. Put a 3 to 5 mm gap pad between the drive and the floor boss, and choose an industrial drive.
- **C405 to C407** are 16.8 mm tall and stand on their own pads. The vibration-proof version of this capacitor was not confirmed. Fix them with a bead of silicone at the base, on two sides.
- **No harness may cross under C405 to C407.** The 2.8 mm gap must stay free.

Upstream spacers, all soldered in place (part data from the BOM, positions from the board file):

| Spacers | Side | Type | Use |
|---|---|---|---|
| H5 to H8 | top | 4 mm, M3, 79 x 92 mm pattern | module and its plate |
| H2, H3, H4, H11, H12 | bottom | 8 mm, M2.5 | board mounting. These are the five points in the pod CAD (mechanical/cad/params.py) |
| H1, H13 | bottom | 8 mm, M2.5 | not used. They sit above RK-NET and end 2 mm above it. **No screw may enter there** |
| H9, H10 | bottom | 2.5 mm, M2.5 | M.2 cards in J13 (2280) and J14 (2242) |
| Hole at (75.80, 135.21) | through | 3.2 mm, no plating | 10 mm standoff to RK-NET H5, which holds the middle of RK-NET |

## 13. Test points

Positions in KiCad board coordinates. The upstream row of rail points sits at the top edge, on both sides.

| Rail | Top side | Bottom side | Expected |
|---|---|---|---|
| VCC behind the protection | TP4 (184.3, 57.2) | TP128 (184.3, 58.9) | 23.0 to 24.0 V |
| VCC between the FETs | TP116 (208.3, 62.0) | | 23.0 to 24.0 V |
| +20V | TP61 (182.0, 57.2) | TP127 (182.0, 58.9) | 0 V, not fitted |
| SYS_VIN_HV | TP5 (179.8, 57.2) | TP126 (179.8, 58.9) | 15.6 to 16.2 V |
| +12V | TP98 (177.5, 57.1) | TP125 (177.7, 60.0) | 11.8 to 12.3 V |
| +5V_SOM | TP75 (175.3, 57.2) | TP130 (176.4, 58.0) | 4.9 to 5.1 V |
| +5V_AON | TP9 (173.0, 57.2) | TP131 (174.1, 58.0) | 4.9 to 5.1 V |
| +5V | TP7 (170.8, 57.1) | TP129 (171.9, 58.0) | 4.9 to 5.1 V |
| +3V3_AON | TP63 (168.5, 57.2) | TP133 (169.6, 58.0) | 3.26 to 3.40 V |
| +3V3 | TP41 (166.3, 57.1) | TP132 (167.4, 58.0) | 3.25 to 3.39 V |
| +1V8 | TP42 (164.0, 57.1) | | 1.76 to 1.84 V |
| +1V15 | TP64 (161.7, 57.1) | | 1.12 to 1.18 V |
| GND | TP3 (178.2, 61.5) | TP134 (165.2, 58.0) | |

The ranges are the calculated value with ±2 %. They are limits for a first check, not data sheet limits.

| Signal | Point, bottom side | Running state |
|---|---|---|
| SOM_PRSNT | TP84 (83.5, 59.9) | low with a module |
| PWR_BTN | TP117 (92.1, 60.5) | 5 V, one low pulse at power-up |
| Reset input of U72 | TP118 (90.3, 60.5) | high |
| Output of U70 | TP120 (85.3, 58.6) | high |
| FORCE_SHDN | TP122 (91.2, 62.7) | high |
| VDDIN_PWR_BAD | TP85 (120.4, 65.1) | high |
| MODULE_POWER_ON | TP79 (122.9, 55.3) | high |
| MODULE_SHDN | TP82 (90.1, 67.8) | high |
| CARRIER_POWER_ON | TP86 (140.5, 128.7) | high |
| SYS_RESET | TP83 (234.0, 71.5) | high |
| FORCE_RECOVERY | TP81 (92.6, 69.3) | high |
| I2C_SYS SCL, SDA | TP87 (155.5, 110.0), TP88 (155.5, 113.0) | 3.3 V idle |
| PPS from RK-NET | TP74 (102.4, 76.7) | 1.8 V pulse, 1 Hz |

## 14. Bring-up

Use a lab supply with an adjustable current limit. Do steps 1 to 7 **without a module**. A fault in the supplies can destroy it.

1. **Look.** Check the polarity of C405 to C407 (the bar on the can is minus). Check that SW2, R307, U65, U33 and BT1 are not fitted. Check that R165 and R174 are fitted (10 kΩ). Check that R41 is 499 kΩ, R251 is 4.99 kΩ, R288 is 100 kΩ, R308 is 10 kΩ and **R24 is 2.2 kΩ**. Look at the X-ray pictures of J1 and J18.
2. **Measure resistance to ground** with the supply off: VCC, SYS_VIN_HV, +5V_AON, +3V3, +5V, +12V. Expect more than 50 Ω after the capacitors are charged (assumed). The 5 V and 3.3 V rails can read lower.
3. **Low voltage.** 12.0 V on J2, limit 0.3 A. VCC follows. +5V_AON may be on or off. The guaranteed start is at 17.6 V.
4. **23.5 V, limit 0.5 A.** Expect +5V_AON 4.99 V and +3V3_AON 3.33 V. Expect SYS_VIN_HV, +5V_SOM and all other rails at 0 V, because no module is present. Input current below 50 mA (assumed).
5. **Start chain.** Scope on TP117 and TP120. About 3 s (0.9 to 5 s) after power-on PWR_BTN goes low. It stays below 1.5 V for 0.07 to 0.19 s and is above 3.5 V again after 0.3 to 0.65 s. Then take the 23.5 V away for 0.1, 0.4, 0.55 and 2 s. The press must come again every time. TP120 goes high and falls again after 51 to 77 ms. That is right without a module, because +5V_SOM is missing and clears U70.
6. **Supplies without a module.** Limit 8 A. The start of SYS_VIN_HV takes about 6 A for a moment (CALC). Use a supply that can give that, a small one with 5 A cannot. Pull TP84 (SOM_PRSNT) to ground through 100 Ω. Switch on again. SYS_VIN_HV rises in 6 ms to 15.9 V, +5V_SOM is 5 V, TP85 and TP79 go high. Then pull TP86 to 3.3 V through 1 kΩ. +5V, +3V3, +12V, +1V8 and +1V15 come up. The LEDs D26 to D29 light: J11 and J10 have 3.3 V on pins 47 and 48 and 5 V on pins 49 and 50.
7. **Load step.** Limit 10 A for a T4000 build, 16 A for a T5000 build. The 1 ms pulse takes about 9 or 15 A at 23.5 V (CALC). With an electronic load on SYS_VIN_HV: 5.7 A steady, then 12.6 A for 1 ms (T4000). The rail must stay above 15.5 V. For a T5000 build: 8.2 A steady, 20.8 A for 1 ms, above 14.5 V. Measure the current of L3 with a loop at the same time. **Look at the switch node** at no load, at 5.7 A and during the step: one pulse per period, no double pulses, no slow wave on the rail after the step.
   **Loss of U11, before any module is connected.** With the gap pads P1 and P14 and a metal plate on each, load SYS_VIN_HV with 5.7 A and then 8.2 A at 23.5 V. Measure voltage and current at VCC and at SYS_VIN_HV, take off the loss of L3 and of the 1 mΩ shunt, and measure the case temperature of U11 with a thin thermocouple after 20 minutes. Above 3 W at 5.7 A or above 110 °C in warm air the 100 W limit of the module stays or goes down (section 12).
8. **Over-voltage.** Raise the supply slowly. VCC must switch off between 24.5 and 26.5 V and come back between 23.3 and 25.5 V. Do not go above 26.5 V. D2 conducts from about 28.9 V (MEM).
9. **Off state and discharge.** With 23.5 V on and the system off, VIN_PWR_ON must be below 0.3 V (expected 0.14 V, measure at pad 1 of R24, (94.5, 65.5) on the top side, section 5.1). Repeat it with the board at 60 °C. The light at Q20 must be dark. a) Hold S5 for 10 s and leave the 23.5 V on. SYS_VIN_HV must be below 100 mV after 5 s. b) Start again, then cut the 23.5 V with the rails up. Wait 10 s and switch on. Record SYS_VIN_HV and +5V_SOM at the moment when TP120 goes high. +5V_SOM must be below 100 mV, SYS_VIN_HV below 5 V. The ramp must rise without a dip.
10. **Module.** Power off, wait, mount the module with its plate and cooler. Remove the help wires. Switch on with a limit of 8 A, because the start of SYS_VIN_HV takes about 6 A for a moment (CALC). Watch the console on J7 at 115200 baud. Record SYS_VIN_HV, TP85 and TP79 during the start. The high level on TP85 must be above 2.0 V. Compare the time from a stable SYS_VIN_HV to TP79 high with the NVIDIA design guide (section 5.1).
11. **First flash.** Make the two settings for the missing ID memory first. Then flash. Section 11.
12. **Interfaces.** `lspci` shows the NVMe at x4 and the I210 at x1. `ethtool` shows the uplink at 10 Gbit/s. `i2cdetect` on I2C2 shows 0x20, 0x2E, 0x40 (power monitor on the module), 0x41, 0x42, 0x45, 0x46, 0x50 and 0x58 (the serial number of U54). U30 answers at 0x23 and 0x27 (MEM). **Uplink noise:** send full traffic over the SFP+ port for 10 minutes while the NVMe drive writes without a pause. The error counters in `ethtool -S` must not grow. Compare with a run without drive traffic (section 9.6).
13. **RK-NET and cameras.** TP125 stays above 11.4 V with RK-NET. Switch U71 P0 low: D28 and D29 go dark. P0 high: they light again. The same with P1, D26 and D27. Count the PPS edges on GPIO57 and on CAN2_DIN, one per second on each. Each camera port locks and streams for 1 h without CRC errors.
14. **With RK-PWR.** Repeat the peak load with the real supply at 9.5 V, 10.5 V, 12 V and 13.5 V battery. Watch VCC and the fault flag of U14 on RK-PWR. For a T5000 build the voltage at J2 must stay at 19 V or more. If it falls lower or the bus restarts, add bus capacitance on RK-PWR or limit the module power (section 4.3).
15. **Restart.** Cameras: RK-PWR must switch the 12 V of both RK-CAM4 boards off before it cuts the carrier supply, and on only after the module runs (rk-cam4/DESIGN.md section 4). Shut the system down. The board stays off. RK-PWR switches the output off for 10 s and on again. The board starts. Repeat 50 times at -20 °C, 25 °C and 60 °C. Then interrupt the 23.5 V for 5 ms, 50 ms, 0.1 s, 0.4 s, 0.55 s and 5 s under load, with the firmware rule on and off. Write down each case in which the module does not come back.

## 15. Verification results

All checks run from [scripts/build.sh](scripts/build.sh). They check the files, not a real board.

| Check | Result | Report |
|---|---|---|
| ERC, KiCad 10 | 0 errors | [build-report.json](build-report.json) |
| DRC with schematic parity | 0 errors, 0 unrouted, 0 parity issues | build-report.json |
| Upstream against stripped file, 21 gerber and drill layers | all identical (before the change of the drill) | [copper-comparison.json](verification/copper-comparison.json) |
| File compaction | mask, paste, silkscreen, courtyard, edge, In7 and drill identical. Zone fill on the other layers differs by less than 1 µm | same |
| Tracks | 14 of 22953 upstream segments removed, 34 added, on 7 nets | same |
| Differential pairs | 293 nets compared, 0 changed | same |
| Vias | 35 added, 1 moved by 0.5 mm (PWR_BTN). All 3259 others keep place, pad and net. Their hole is 0.20 instead of 0.10 mm (ECO-12) | same |
| Every hole against the copper of all layers | table in section 8.2, no hole outside the limits | [holes.json](verification/holes.json) |
| Order notes, section 8.2, drill file and job file | agree ([scripts/check_order_notes.py](scripts/check_order_notes.py)) | |
| Zone fill outside the change areas | slivers up to 44 µm on In2, 33 µm on In4, 15 µm on F.Cu, below 4 µm elsewhere. They come from the refill | same |
| Netlist | 1390 nets on both boards. Two pins moved to another net: R41 pin 1 (ECO-03) and R308 pin 2 (ECO-09) | same |
| Board file size | 19.4 MB, 86 MB upstream | |
| Module peak load | section 4.3 | [peak-load.json](sim/peak-load.json) |
| Automatic start after a gap of the supply | section 5.2 | [start-chain.json](sim/start-chain.json) |
| Input ripple of U11 with the new capacitors | section 4.2 | [vcc-input.json](sim/vcc-input.json) |

Findings that are not errors:

- 1657 `lib_symbol_issues`, 1230 `footprint_link_issues` and 199 `lib_footprint_issues` warnings. The symbols and footprints are inside the files, but the Antmicro library tables are not part of this folder.
- The upstream project file excludes 31 DRC findings and 17 ERC warnings. We kept the exclusions. Five of them have error level: four copper-to-edge distances at the module holes H5 to H8 (0.30 mm, the rule says 0.40 mm) and the courtyard overlap of the SFP connector J12 with its cage J19, which is meant to be. Ask the fab to confirm 0.30 mm.

## 16. Open items

| No. | Item | Needed from |
|---|---|---|
| 1 | Connector 203456-0008: price, lead time and the drawing of the three ribs. NVIDIA staff confirm the code: the only difference to -0003 is three ribs on the housing, with the same dimensions and electrical interface (EX [12]). A user could not find the part at Molex | Molex, distributor |
| 2 | SYS_VIN_SV (L53): may 3.3 V stay on a T4000? | NVIDIA T4000 datasheet, design guide |
| 3 | T5000 with a converter at the low end of its current limit: load test on every board, or two more capacitors in rev B | production test, rev B |
| 4 | Peak power figures, pulse shape and the split between SYS_VIN_HV and SYS_VIN_MV | NVIDIA datasheet |
| 5 | Always-on and time stamp function of GPIO57 and CAN2_DIN | NVIDIA pinmux sheet |
| 6 | Pinmux and device tree of this carrier, with the two settings that skip the ID memory (section 11). Try the first flash early | NVIDIA platform guide, bench step 11 |
| 7 | Full SiC437 datasheet: enable levels, MODE2 table, input voltage range (the Vishay pages give 24 V and 28 V), thermal data | Vishay |
| 8 | L3 saturation in the T5000 peak (section 4.3) | Coilcraft data, bench |
| 9 | Firmware of U30: no 20 V offer, correct behaviour without U65 and U33 | TI configuration tool |
| 10 | Vibration rating of EEHZU1E102UP, or a version with side terminals | Panasonic |
| 11 | Full MAX16013, MAX16150 and TPS3840 datasheets: thresholds, debounce, shutdown time (6 s or 8 s, the sources disagree), discharge of the timing capacitor | Analog Devices, TI |
| 12 | Closed on 2026-12-25. RK-NET sends the PPS to J18 G13 and H13 (section 7.1). What is left is item 5 | |
| 13 | Closed on 2026-12-25. The restart rules are in rk-pwr/DESIGN.md section 12.4, and the carrier output has a 27.5 A fault limit (section 4.3). What is left: items 20 and 21 | |
| 14 | Confirmation of the order notes: 0.20 mm holes filled and capped, 0.17 mm hole wall to copper, 0.30 mm copper to edge (section 8.2) | board fab |
| 15 | Loss and temperature of U11. Until then the module stays at 100 W or less (section 12). Gap pads P1, P2, P3, P5, P14 and the pad of the drive are planned in mechanical/pod | bench step 7 |
| 16 | Stability of U11 with 3 mF on its output (section 4.3) | Vishay, bench step 7 |
| 17 | Pull-up voltage of VDDIN_PWR_BAD inside the module (1.8 or 5 V), reaction of the module to a 1 ms low pulse on MODULE_POWER_ON, and the 50 ms from SYS_VIN_HV to MODULE_POWER_ON | NVIDIA design guide, bench |
| 18 | Shortest off time of a T4000 or T5000 (section 5.3) | NVIDIA, bench step 15 |
| 19 | Clock cell for -40 to +85 °C: does MS621T-FL11E fit the pads of BT1? | Seiko drawing |
| 20 | RK-PWR firmware: prove the rules of section 5.3 on the bench | RK-PWR firmware, bench step 15 |
| 21 | T5000 peak in the worst corners of RK-PWR: 18.2 to 19.1 V at the carrier input, and a collapse of the bus below 12 V battery in one corner (section 4.3) | RK-PWR open item 6, bench step 14 |
| 22 | AP22615A enable level and PCAL6408A register defaults (section 9.2) from the full datasheets | Diodes, NXP |
| 23 | J18: gender and 10 mm stack of ASP-184330-01 with ASP-184329-01 (section 9.4) | Samtec, one pair mated by hand |
| 24 | Bias curve of the 24 capacitors on VCC (section 4.2) | Murata |
| 25 | U78 pin 15 (input B6) is open, because R283 is not fitted. The input is not used. Fit R283 only if the U78 data sheet asks for a defined level | U78 data sheet |

## 17. Sources

The numbers match the marks in the text. Only search excerpts were read.

1. Analog Devices, MAX16010 to MAX16014 datasheet, analog.com
2. Vishay, SiC437 and SiC438 datasheet, vishay.com/docs/75921/sic437.pdf
3. Vishay, SiC43x user manual, vishay.com/docs/76801/sic43x_usermanual.pdf
4. Panasonic, EEH-ZU series, industrial.panasonic.com, model EEHZU1E102UP
5. Coilcraft XAL7070 table, through distributor pages: 19.4 A saturation, 15.1 A at 40 °C rise, 8.6 mΩ. The page does not say at which inductance drop
6. Texas Instruments, TPS3840 datasheet, SNVSB03D: delay formula, 350 / 500 / 650 kΩ, largest delay capacitor 10 µF, note on the discharge
7. Analog Devices, MAX16150 datasheet, analog.com and distributor copies: pull-up 1.2 / 1.4 / 2.0 MΩ, levels 30 % and 70 % of the supply, debounce 50 ms ±20 %, input range ±60 V. D54: Texas Instruments TPD1E0B04, SLVSDG9C, 6.7 V typical breakdown, no maximum found
8. Jetson.GPIO pin table for tegra264, github.com/NVIDIA/jetson-gpio
9. NVIDIA developer forum, thread 378772
10. Upstream design: github.com/antmicro/jetson-agx-thor-baseboard, version 1.1.3, read from a local copy
11. TI SN74LVC2G07 input level: 2.0 V at 3.3 V supply (MEM)
12. NVIDIA developer forum, thread 369241, order code of the Molex connector
13. Pull-up of VDDIN_PWR_BAD inside the module: NVIDIA developer forum, thread 385938. Jetson Thor datasheet DS-11945-001 v1.5 (5 V) and design guide DG-12084-001 v1.2 and v1.5 (1.8 V), as excerpts
14. NVIDIA developer forum, threads 352961 and 378250, power-up timing
15. NVIDIA developer forum, thread 385478, restart of a T5000 developer kit within 5 s
16. Seiko Instruments, MS621FE and MS621T pages, sii.co.jp. NVIDIA developer forum, thread 389349, clock cell of the developer kit
17. Diodes AP22615 and NXP PCAL6408A datasheets, enable level and state after power-on
18. Diodes DMG1012T datasheet, gate threshold 0.5 to 1.0 V, as a search excerpt in the board audit
19. Order codes of ECO-13 to ECO-17: distributor listings and maker product pages, read as search results on 2026-12-25
