# RK-PWR design

RK-PWR is the vehicle power board of the RK1 roof kit. It takes the 12 V battery, survives the vehicle supply faults, makes the 23.5 V main bus (300 W), the 12 V camera bus and the 5 V standby supply, switches every sensor output, and carries the supervisor microcontroller with the stop loop.

The document describes the board for the compact pod (about 420 x 400 mm, one lidar, six cameras, no cabin unit). It agrees with spec.yaml, see section 15.

| Item | Value |
|---|---|
| Revision | B, 2026-12-25. Section 17 lists the changes against revision A. **Never built, never tested.** Everything below is calculated, simulated with behavioural models, checked by design rules or read from documents |
| Size | 160 x 90 mm, 4 layers, 70 µm copper on every layer, 1.6 mm |
| Mounting | Eight M3 holes: corners at 4 mm from each edge, plus (49.6, 4.4), (102.4, 4.4), (49.6, 85.9) and (102.4, 85.9) mm |
| Parts | 510 part positions, 489 fitted (346 on top, 143 on the bottom). 21 are not fitted: 20 belong to the lidar B and C option, C301 is a spare place for a bus capacitor |
| Position in the pod | Kit frame x -150 to -60 mm, y -123 to +37 mm. Carrier frame x 120 to 280 mm, y 157 to 247 mm. J1 at about (-104, -115) in the kit frame. Board x runs along kit -y. Free height above the top copper 40 mm |
| Schematic | [rk-pwr-schematic.pdf](rk-pwr-schematic.pdf) |
| Source | [rk_pwr.py](rk_pwr.py). Calculations: [calc.py](calc.py). Simulations: [sim/run_sims.py](sim/run_sims.py). Router: [route.py](route.py) with its result [rk-pwr.ses](rk-pwr.ses). Places of the parts that the toolkit had chosen: [positions.json](positions.json). Copper check: [check_copper.py](check_copper.py). Order codes and ratings: [check_parts.py](check_parts.py) |
| Fabrication files | [gerbers](fab/rk-pwr-gerbers.zip), [BOM](fab/rk-pwr-bom.csv), [placement](fab/rk-pwr-placement.csv), [order notes](order-notes.txt) |

![Top side](rk-pwr-top.jpg)

![Bottom side](rk-pwr-bottom.jpg)

Marks used for the origin of a value:

| Mark | Meaning |
|---|---|
| CALC | Calculated in [calc.py](calc.py) |
| COPPER | Calculated by [check_copper.py](check_copper.py) from the routed board file |
| SIM | Result of an ngspice run, in [sim/results.json](sim/results.json) |
| LIB | Pin table of the KiCad or Antmicro library symbol |
| EX | Read in a web search excerpt of a vendor datasheet or of a distributor page. The full document was not opened |
| MEM | General device knowledge. Not looked up |

The vendor sites could not be opened from the machine this was designed on. Check every EX and MEM value against the full datasheet before ordering. Section 14 lists the ones that matter most.

## 1. Requirements and how they are met

| Requirement (spec.yaml) | Result |
|---|---|
| 9 to 16 V, 300 W from 9.5 V up | Two LM5176 phases. 300 W down to 8.6 V at the board by calculation (9.0 V if the undervoltage lockout is at its high corner), 392 W average current limit (CALC) |
| Main bus 23.5 V ±2 % | 23.47 V nominal, 23.03 to 23.86 V over reference, divider and load (CALC). The lower end meets the 23.03 V limit with no margin |
| Bus must never reach 25.4 V | Hard cut at 24.68 V (24.09 to 25.33 V over temperature) in U9, second cut in the carrier switch U14 at 24.97 V (CALC) |
| Load dump ISO 16750-2 Test A, 101 V | **The main bus shuts off and restarts. The 5 V standby and the supervisor ride through** (SIM) |
| Test B, 35 V clamped load dump | Main bus rides through (SIM) |
| Jump start 26 V, 60 s | Main bus rides through (SIM). No part is above its continuous rating at 26 V |
| Reverse battery -14 V, 60 s | Blocked by Q3. Leakage paths below 7 mA (section 3.1) |
| Camera bus 12 V 5 A | LMR51460-Q1, 11.99 V (CALC) |
| Standby 5 V 1 A, below 5 mA from the battery with the kit off | 1.10 mA without the cabin unit, if the firmware uses Stop mode (CALC). See section 12.5 |
| Switched outputs | 1 carrier, 3 lidar (B and C not fitted in the compact pod), 5 radar, 2 camera, 2 fan. All have a current limit, a current monitor and a fault flag |
| Stop loop | Opening it removes "motion permitted" in hardware and is reported. It does not cut the compute. JP3 makes it cut the sensors too |
| Start without a cabin unit | JP4 (closed as built) pulls PWR_EN high when nothing is on J11. Section 3.10 |
| Run without a stop switch | An open loop never blocks the bus, the compute or the sensors. It only keeps the contact on J14 open. JP5 closes the loop on the board if J14 is used without a stop switch. Section 3.10 |
| Service CAN FD, service UART | J11 and J12 |

## 2. Block diagram

```mermaid
flowchart LR
  BAT["J1 / J101<br/>battery studs"] --> TVS["D101, D102<br/>120 V / 18 V TVS"]
  TVS --> SS["U1 LTC4364-2<br/>Q1 Q2 cut-off, Q3 ideal diode"]
  SS -- VPROT --> LF["L1 input filter"]
  LF -- VIN_PWR --> A["Phase A<br/>U3 LM5176"]
  LF --> P2["Phase B<br/>U4 LM5176"]
  U7["U7 sharing amplifier"] --> P2
  A --> BUS(("+23V5"))
  P2 --> BUS
  BUS --> HS["U14 LM5069<br/>Q19"] --> J2["J2 carrier"]
  BUS --> L["TPS26600, 1 fitted<br/>2 optional"] --> J5["J5 lidar A<br/>J6 J7 optional"]
  LF --- D113["D113 40 V TVS"]
  BUS --> R["5 x TPS26600"] --> J8["J8 radar"]
  BUS --> FN["2 x TPS26600"] --> J9["J9 J10 fans"]
  BUS --> B12["U13 LMR51460-Q1<br/>+12V"] --> C["2 x TPS26631"] --> J3["J3 J4 cameras"]
  SS --> OR["D105, D106"]
  BAT --> Q15["Q15 follower<br/>load dump bypass"] --> OR
  OR --> SB["U10 LMR36510<br/>+5VSB"] --> U12["U12 TPS26600"] --> J11["J11 control lines<br/>to the pod connector"]
  SB --> LDO["U11 TLV75533<br/>+3V3"] --> MCU["U33 STM32G474<br/>supervisor"]
  MCU --- J12["J12 UART to RK-NET"]
  MCU --- CAN["U34 TCAN3413"] --- J11
  OVP["U9 24.7 V cut<br/>U36 load dump cut"] --> A
  OVP --> P2
```

Current flows from right to left across the board: battery studs on the right edge, surge stopper, input filter, the two converter phases one above the other, the 23.5 V bus column, then the output switches and connectors on the left.

## 3. Circuit description

### 3.1 Battery input and surge stopper (sheet 1)

J1 (battery) and J101 (ground) are Wuerth 7466005R M5 press-on SMT studs, rated 70 A (EX). Each stud takes two ring lugs, one above and one below, with 2.2 Nm (EX).

**Battery cable.** The cable outside the pod has two 8 AWG wires per pole. All four wires run as one tight bundle from the pod to the battery posts. Two 8 AWG wires per pole drop 0.07 V per metre of cable at 33.6 A (CALC).

- The loop of plus and minus together must stay at or below **4 µH**. Four wires in one bundle have about 0.36 µH per metre. The cable may be 6.0 m long at most, which gives 2.8 µH with both ends ([cable](../../mechanical/cable/README.md)). Two pole bundles 100 mm apart have about 1.5 µH per metre and reach 4 µH after 2.7 m (CALC with estimated values per metre).
- The minus wires go to the battery post, never to a body point far from the plus wires.
- The fuse sits within 0.2 m of the battery: **40 A for the T4000 kit, 50 A for the T5000 kit**.
- Keep both minus contacts of the pod connector. J11 pin 2 is tied to the ground plane without a fuse. If both minus contacts open, the supply current looks for a way through that pin, the service cable and the screens. So use an isolated USB adapter on the service port, and measure the resistance of the minus path at every service.
- The housing of the pod is supply ground. The eight mounting holes of this board tie the ground plane to it. So the housing must be insulated from the roof and from every other metal part of the car. Swapped battery wires would put the housing at battery plus. A second path from the housing to the car body would then be a short circuit. Two checks with a meter: the polarity at the pod plug, before the first plug on each car and after work on the cable or the battery. The resistance from the housing to the car, at each lift, with the cable unplugged ([installation guide](../../docs/installation-guide.md)).

Why the loop matters: a converter with constant output power is a negative resistance at its input. With too much inductance in the cable the input filter starts to swing. `sim/run_sims.py` runs the converter model at constant load, pushes it by 20 W for 1 ms and looks at VIN_PWR.

| Load on the bus, battery, cable resistance (SIM) | Stable up to | Swings from | Input while it swings |
|---|---|---|---|
| 300 W, 9.5 V, 20 mOhm | 4.5 µH | 5 µH | 5.0 to 13.1 V |
| 263 W, 9.5 V, 20 mOhm | 5 µH | 5.5 µH | 5.4 to 13.5 V |
| 300 W, 9.5 V, 35 mOhm | 6 µH | 6.5 µH | 5.1 to 13.5 V |
| 300 W, 13.5 V, 20 mOhm | 6.5 µH | 7 µH | 13.0 to 13.7 V |

With 4 µH and 20 mOhm the 1 ms module peak of a T4000 and of a T5000 also rides through from 9.5 V in this model. The step of the simulated inductance is 0.5 µH. The bench test is step 13 of section 11.

![Battery cable simulation](sim/cable_inductance.png)

| Kit | Load on the 23.5 V bus | Battery current at 9.5 V | at 13.5 V | Share of the fuse |
|---|---|---|---|---|
| T4000, 90 W module | 221 W | 24.7 A | 17.1 A | 62 % of 40 A |
| T5000, 130 W module | 263 W | 29.5 A | 20.3 A | 59 % of 50 A |
| Board limit | 300 W | 33.6 A | 23.1 A | 67 % of 50 A |

The loads are the budget of the first, larger roof unit (CALC). The budget of the compact pod ([power analysis](../../analysis/README.md)) gives 214 W for the T4000 and 256 W for the T5000 with the inside fan at full speed, so the pod draws less.

**Transients.** D101 (SMCJ120A) and D102 (SMCJ18A) sit back to back. The 120 V stand-off is above the 101 V load dump, so the TVS does not conduct in Test A and does not have to absorb its energy. The 18 V part gives the negative side its own limit, above -14 V reverse battery.

| Event | What happens | Origin |
|---|---|---|
| Load dump Test A, 79 to 101 V | Q1 and Q2 block. See below | SIM |
| Reverse battery -14 V | Q3 blocks, 28 V across a 100 V part. 6 mA through R3 and D103, below 0.1 mA in the dividers | CALC |
| ISO 7637-2 pulse 1, -150 V, 10 ohm | D101 forward plus D102 breakdown: about -29 V at the node, about 12.5 A for 2 ms. Q3 sees 42 V, the LTC4364 SOURCE pin -28 V of its -40 V rating | CALC, MEM for the pulse levels |
| Pulse 2a, +112 V on 13.5 V, 2 ohm, 50 µs | 125.5 V, still below the 133 V breakdown of D101. Q1 and Q2 hold it with 150 V | CALC, MEM |
| Pulses 3a, 3b, -220 and +150 V, 50 ohm, 0.1 µs | C1 and C2 (2 x 100 nF 250 V) absorb the charge, the TVS limits the rest | MEM |
| Crank to 6 V | Main bus stops when VIN_PWR falls to 7.9 V (7.2 to 8.7 V). U1 stays on down to 5.6 V. The 5 V rail drops out slightly, the 3.3 V rail stays in regulation | CALC |

**Surge stopper.** U1 is an LTC4364HMS-2. It drives the cut-off FETs Q1 and Q2 (2 x IPB048N15N5LF, 150 V linear FET, in parallel) and the ideal diode FET Q3 (IPB020N10N5, 100 V).

| Setting | Parts | Value (CALC) |
|---|---|---|
| Under-voltage | R4 187k, R5 44.2k, R6 2.1k, R7 7.87k | 5.57 V |
| Restart blocked above | same divider | 30.2 V |
| Output clamp | R8 140k, R9 4.99k | 36.3 V (34.9 to 37.7 V) |
| Current limit | R201 0.75 mOhm | 67 A (60 to 73 A). Section 3.6 explains why it is that high |
| Fault timer | C6 22 nF | 2.7 to 3.6 ms during a dump, if the load were still on. 0.5 ms in a dead short, 2.0 ms in current limit with 2 V across the FETs |
| Gate slew | C7 6.8 nF, R10 33 ohm | 0.9 A into the 292 µF of input capacitance at power up |
| VCC supply | R3 2.2k 1210, D103 SMAJ58A | VCC never above 67 V, 0.53 W in R3 at 101 V |

**Parts ahead of the cut-off FET.** All of them see 101 V. C1 and C2 are 250 V. R3 is a 1210. R4, R59, R146 and R147 are 1206. D104 is a 200 V diode and Q15 a 200 V FET. Do not replace them with parts of lower voltage rating. They are marked HV in the schematic. R160, R163 and R164 at J11 are 1206 parts marked HV too, because pins 7 and 8 see the same 101 V when they are wired to the ignition.

**Load dump: shut-off, not ride-through.** The surge stopper could carry the load through a dump only by burning (101 - 36) V x 9 A = 580 W in two FETs for up to 400 ms. No D2PAK does that. So the board shuts the main bus off on purpose:

1. The battery passes 38 V (36.5 to 39.6 V over temperature). U36 (LMV331, tap FE_DV of the U1 divider) pulls EN_UVLO low. Both converters stop within microseconds, so Q1 and Q2 have no load current left when they start to block.
2. The output clamps at 36.3 V. The input capacitors hold it there.
3. The U1 timer runs out after 2 to 3 ms and turns the gate off.
4. The battery falls below 30 V and the U1 cool-down ends. U1 turns on again, the converters soft start and the supervisor turns the outputs on in order.

The compute reboots. RK-PWR logs the event because the supervisor never loses its supply.

| Case (SIM) | Battery peak | VPROT peak | Q1/Q2 VDS | Peak power, all in one FET | Energy | Allowed at 100 °C case | Main bus |
|---|---|---|---|---|---|---|---|
| Test A 101 V, 0.5 ohm, 5 ms rise | 100.9 V | 36.7 V | 65 V | 95 W for 0.5 ms | 0.05 J | 1424 W | off, back after 0.39 s |
| Test A 101 V, 0.5 ohm, 10 ms rise | 101.0 V | 36.7 V | 66 V | 57 W for 0.5 ms | 0.04 J | 1358 W | off, back after 0.55 s |
| Test A 79 V, 4 ohm, 40 ms, kit at 60 W | 79.0 V | 36.5 V | 43 V | 28 W for 0.3 ms | 0.01 J | 1684 W | off |
| Test A 101 V with U36 failed | 101.0 V | 36.5 V | 93 V | 431 W for 2.6 ms | 0.62 J | 591 W | off |
| Test B 35 V clamped, 400 ms | 34.6 V | 34.5 V | 0 V | 2 W | - | - | rides through |
| Jump start 26 V | 25.4 V | 25.3 V | 0 V | 1 W | - | - | rides through |

SOA basis: 10.8 A at 56 V for 10 ms at 25 °C case (EX, Infineon product brief). Shorter times are scaled with the square root of time, 100 °C case takes half (MEM). The sharing of Q1 and Q2 is assumed to be zero in the linear region, because parallel FETs do not share there. The fourth row shows that one failed comparator does not destroy the front end. A short behind Q1 and Q2 costs one FET up to 807 W for 0.66 ms, against 1181 W allowed on the same basis (CALC, timer law EX). The restart delay of U1 is a simplification in the model (370 ms) and must be measured.

![Load dump simulation](sim/load_dump.png)

![Test B and jump start](sim/ride_through.png)

**Current measurement.** U2 (INA290A2, 50 V/V) reads R201 and gives 37.5 mV/A. NT1 and NT2 are bare copper net ties at the inner edges of R201. They force the sense lines to start at the resistor. In revision B a notch in the pour and a 0.25 mm track take each tap from the inner corner of the pad. In revision A the taps sat in the pour 0.7 mm outside the pads, so the copper added 4 % and the shunt acted like 0.782 mOhm (grid calculation in the hardware audit). `check_copper.py` gives 0.752 mOhm for revision B and 0.778 mOhm for revision A, so 37.5 mV/A now holds within 0.5 % before the tolerance of the shunt.

**Input filter.** L1 (XAL1010-451, 0.45 µH) with C9 to C11 on the battery side and the converter input capacitors on the other side. Its corner is about 38 kHz with the ceramics alone.

**D113, TVS on VIN_PWR.** Both converters run in forced continuous conduction. If they restart while the bus capacitors are still charged, they may push that charge back into VIN_PWR. At a light load nothing takes it there. It is not known whether the LM5176 really does this. The excerpts contradict each other. D113 (SMCJ40A, SMC) is the insurance.

| Check of D113 | Value |
|---|---|
| Stand-off 40 V (EX) | Above the highest clamp level of U1, 37.7 V (CALC). So D113 stays off in every load dump case |
| Breakdown 44.4 to 49.1 V at 1 mA (EX) | Above the 38 V cut of U36 |
| Voltage at 1 to 4 A | 50 to 52 V (CALC, straight line between 49.1 V and 64.5 V at 23.3 A). Below the 55 V operating limit of the LM5176 (MEM), the 60 V of the FETs, the 63 V of the hybrids and the 100 V of the ceramics on VIN_PWR. C9 to C11 on VPROT are 50 V parts and would then be up to 2 V above their rating for a short time |
| Full pulse, 23.3 A | 64.5 V. That is above the rating of the FETs. D113 does not protect against a fault with more than about 10 A |

The restart test in section 11, step 9, shows if D113 ever conducts.

### 3.2 Main converter (sheets 2 and 3)

Two identical LM5176 four-switch buck-boost phases, 260 kHz, 180 degrees apart. Phase A sets the voltage. Phase B is trimmed to carry the same current.

| Vin | Mode | Duty | Inductor average | Peak | Loss per phase | Worst FET | Efficiency |
|---|---|---|---|---|---|---|---|
| 8.6 V | boost | 0.64 | 18.0 A | 20.4 A | 9.9 W | 4.1 W | 93.8 % |
| 9.5 V | boost | 0.61 | 16.3 A | 18.8 A | 8.7 W | 3.7 W | 94.5 % |
| 12.0 V | boost | 0.50 | 12.9 A | 15.5 A | 6.6 W | 3.0 W | 95.8 % |
| 13.5 V | boost | 0.44 | 11.4 A | 14.0 A | 5.8 W | 2.7 W | 96.3 % |
| 16.0 V | boost | 0.34 | 9.7 A | 12.0 A | 4.9 W | 2.4 W | 96.8 % |
| 26.0 V | buck | 0.90 | 6.4 A | 7.4 A | 3.8 W | 2.1 W | 97.5 % |

All rows are for 300 W at the output (CALC). The switching loss uses an assumed 22 ns edge and 100 nC recovery charge, so treat the efficiency as ±1.5 points.

Design steps, each with its number in `calc.py`:

1. **Frequency.** RT 32.4k gives 245 kHz free running, from a straight line through two table points, 40k for 200 kHz and 20k for 390 kHz (EX). The supervisor locks both phases to 260 kHz through C38 and C65.
2. **Inductor.** Coilcraft XAL1510-472, 4.7 µH. The ripple is 5.0 A at 9.5 V, 31 % of the average. Isat 39 A, 21 A for 20 °C rise (EX).
3. **Current sense.** R202 and R203, 4 mOhm. The boost peak limit is 100 / 120 / 140 mV (EX), so 25 / 30 / 35 A. The highest normal peak is 20.4 A. The inductor saturates at 39 A. The limit is specified without slope ramp. Whether the ramp lowers it is not known (section 3.6).
4. **Average output current limit.** R204 and R205, 6 mOhm, 50 mV threshold (EX): 8.33 A per phase, 392 W for the pair.
5. **FETs.** CSD18540Q5B, 60 V, 2.2 mOhm maximum at 10 V (EX). VIN_PWR never passes 37.7 V. Gate resistors are 2.2 ohm.
6. **Output capacitors.** Per phase 2 x EEHZU1V471UP (470 µF 35 V, 11 mOhm, 5 A rms at 125 °C, EX) and 4 x 10 µF 50 V 1210. The boost phase puts 7.9 A rms into them at 9.5 V. Each hybrid takes 3.9 A.
7. **Input capacitors.** Per phase 2 x EEHZC1J560P (56 µF 63 V, EX) and 4 x 4.7 µF 100 V. The worst case is 26 V in, 0.95 A rms per hybrid against 1.4 A.
8. **Slope compensation.** 470 pF from L, the sense resistor and the 2 µS slope amplifier.
9. **Feedback.** 102k and 3.6k, 0.1 %: 23.47 V.
10. **Compensation.** 27k with 100 nF, 180 pF in parallel. The 100 nF keeps COMP from winding up during a module peak, so the bus does not overshoot into the 24.7 V cut afterwards. The table below has the loop.
11. **UVLO.** R49 71.5k and R50 11.8k. Both EN pins share the divider, so the standby and the hysteresis current of both controllers count. C70 (100 nF) carries the pin over the 1 ms module peak. The levels are at VIN_PWR:

    | Corner of the LM5176 (EX) | On | Off |
    |---|---|---|
    | Typical: 1.22 V, 2 µA, 3.15 µA | 8.33 V | 7.88 V |
    | Low: 1.17 V, 3 µA, 4.25 µA | 7.83 V | 7.22 V |
    | High: 1.29 V, 1 µA, 2.15 µA | 8.96 V | 8.66 V |

    The 1 % resistors add up to ±2 %. At 7.22 V and 300 W the battery current is 44 A, below the lowest limit of U1 (60 A). So the converters stop first.
12. **Soft start.** One 220 nF capacitor on both SS pins: 18 ms.
13. **Mode.** R19 and R35, 200k: forced continuous conduction without hiccup (EX). With 93.1k the controller would stop after 128 cycles in current limit, 0.49 ms, and a 1 ms module peak can last longer than that. Section 3.6.

| Vin | Crossover | Phase margin | Right half plane zero |
|---|---|---|---|
| 9.5 V | 4.1 kHz | 78° | 20 kHz |
| 13.5 V | 5.7 kHz | 81° | 41 kHz |
| 16.0 V | 6.8 kHz | 82° | 58 kHz |
| 26.0 V | 9.9 kHz | 87° | none |

The gm of the error amplifier is 1.31 mS (EX). The current sense gain of 5 is from memory. Measure the loop on the first board.

**Load step (SIM).** 4.7 to 11 A on the bus: 149 mV dip at 9.5 V, 111 mV at 13.5 V, 71 mV at 26 V. The bus never leaves a ±1 % band. The highest voltage at load release is 23.58 V, 0.5 V below the lowest overvoltage trip.

![Converter load step](sim/converter_step.png)

**Current sharing.** U5 and U6 (INA290A2) read both output shunts, 0.30 V/A. U7 integrates the difference (R46, R47, C68, C69) and moves the set point of phase B through R48 by +1.03 to -0.96 V. R45 centres the range at SHARE = 1.70 V. The crossover is about 480 Hz, a tenth of the voltage loop. In the simulation the phases differ by 0.12 A at most during the step. It also covers opposite reference errors, 0.788 and 0.812 V. TI describes the same idea in SNVA826 (EX).

If the sharing amplifier fails with its output at 0 V, the set point of phase B moves to 24.49 V, or 24.86 V with the LM5176 reference at its upper limit. That is inside the window of the overvoltage cut (24.09 to 25.33 V). So this single fault can trip the cut and restart the bus again and again. It cannot lift the bus to 25.4 V.

### 3.3 Enable and the two hardware cuts (sheet 4)

EN_UVLO feeds both controllers. It is high only if VIN_PWR is above about 8.3 V and none of these pulls it low:

| Pull-down | Acts when |
|---|---|
| Q12 | EN_HOLD is low. This is the default: with a blank or dead microcontroller the converters stay off |
| Q14 | U9 sees the bus above 24.68 V (R56 189k, R57 10k). U8 (LMV431B) is the reference |
| U36 | The battery is above 38.0 V (36.5 to 39.6 V over temperature) |

The window of U9, 24.09 to 25.33 V, uses the LMV431B reference from -40 to 85 °C (1.224 to 1.259 V, EX), the LMV331 offset over temperature (9 mV, MEM), its input current (0.25 µA, MEM) and the 0.1 % divider. It stays above the highest regulation point (23.86 V) and below the 25.4 V of the carrier.

EN_HOLD is charged by EN_MAIN (PB6) through D6 and holds for about 1 s (C71, R53). A watchdog reset of the supervisor does not drop the bus. JP1 forces the converters on for bench work.

**Order at switch-off.** U7, U9 and U36 run from +3V3S, so +3V3S must outlast the converters. EN_HOLD drives two separate FETs, Q13 for the converters and Q17 for +3V3S. In the worst threshold pair (0.8 and 1.5 V, MEM) Q13 switches 0.73 s after Q17. R62 (1M) and C86 (2.2 µF) hold Q16 on for 0.93 s at least and about 1.5 s typically, so the cuts always keep their supply. After that +3V3S fades out, at the latest 4.5 s after Q17. At switch-on R63 (1k) brings +3V3S up in 1.2 ms, while the bus is still below 2 V (CALC). C86 sits between +3V3 and the gate, so +3V3S stays off when the battery is connected.

**EN_UVLO at the clamp level.** With VIN_PWR at 37.7 V the divider R49 and R50 would lift EN_UVLO to 5.45 V, or 5.59 V with 1 % resistors and the highest EN currents (CALC). The open outputs of U9 and U36 on this net stand 5.5 V (MEM), so the margin was gone. A change of the divider would move the undervoltage lockout. So D114 (BAS416, a low leakage diode) ties EN_UVLO to +3V3S and holds it below 4.3 V (CALC with 0.9 V forward voltage, MEM). It carries 0.23 mA then, and R55 alone draws 0.9 mA from +3V3S, so the rail does not rise. The diode does not conduct below about 3.7 V, far above the 1.22 V threshold. Its leakage of 5 nA (EX) moves the levels by less than 1 mV. When the converters are off, Q12 holds EN_UVLO low and D114 feeds nothing into +3V3S.

U9 and U36 need no firmware. After a cut the converters soft start again when the fault is gone. The supervisor sees OVP on PC15 and must stop retrying after three events.

### 3.4 Standby supply (sheet 5)

U10 (LMR36510ADDA, 65 V buck) makes +5VSB, 5.02 V. D105 and D106 feed it from two sources:

- D106 from VPROT, the normal path.
- D105 from Q15, a 200 V source follower (IRFR220N) with a 27 V gate zener. It takes over when VPROT collapses in a load dump. Its output stays near 23.5 V. It loses 4.7 W at 101 V, or 7 W with the full 0.35 A standby load, for less than 0.4 s.

U11 (TLV75533) makes the always-on 3.3 V. Q16 switches +3V3S, which feeds the monitors, pull-ups and comparators only while the converters are on. U12 (TPS26600) protects the 5 V to the cabin unit with a 0.50 A limit.

### 3.5 Camera bus (sheet 6)

U13 (LMR51460-Q1, 400 kHz) with L5 (XAL1010-103) makes 11.99 V, 5 A from the 23.5 V bus. It starts at 17.6 V. It runs whenever the main bus is up, because the LM5176 BIAS pins also take their gate supply from it. OFF_12V turns it off.

### 3.6 Carrier output (sheet 7)

U14 (LM5069-2) with Q19 (IPB048N15N5LF) and R206 (2 mOhm).

| Setting | Value (CALC) |
|---|---|
| Current limit | 27.5 A (24.2 to 30.8 A). It is a fault limit. The continuous limit of 11 A is a firmware rule, section 12.4 |
| FET power limit | about 100 W. The equation is from memory |
| Fault timer | 10.4 ms, insertion delay 160 ms |
| UVLO | on 18.9 V, off 16.9 V |
| OVLO | 24.97 V (24.5 to 25.5 V) |
| Largest load capacitance it can start | 2635 µF |

CAR_OFF is pulled up, so the carrier is off until the supervisor drives it low. U15 measures the current, 0.10 V/A.

**Module peak load.** NVIDIA allows the module 200 W (T4000) or 330 W (T5000) for 1 ms. The carrier then draws up to 383 W with its other loads, 16.3 A at 23.5 V. The first version of this output had a 4 mOhm shunt and a 13.75 A limit. It would have starved a T5000. The shunt is now 2 mOhm and R_PWR is 26.1k, so the power limit of Q19 stays at 100 W.

**What limits the peak.** With the full load of the other outputs the bus must give 472 W for 1 ms with a T5000 and 335 W with a T4000. Four limits act on the way:

| Limit | Value | Effect in the peak |
|---|---|---|
| Boost peak current of each phase | 25 / 30 / 35 A (EX) | At 9.5 V both phases give 378 W at 25 A and 461 W at 30 A (CALC). The bus capacitors give the rest |
| Hiccup counter | 128 cycles, 0.49 ms | Switched off with R19 and R35 = 200k |
| U1 input current | 67 A (60 to 73 A) | With the former 1 mOhm shunt (50 A) the input voltage collapsed, because constant power needs more current as the voltage falls |
| Undervoltage lockout | off at 7.9 V | VIN_PWR dips to 7.2 V for part of the peak. C70 carries the EN pins over it |

`sim/module_peak.cir` holds all four, the soft start pin and the 24.7 V cut. The source is a battery behind 15 mOhm and 2 µH (assumed). The grid of battery voltages is 9.5, 10, 10.5, 11, 12 and 13.5 V at the board before the peak.

| Case (SIM) | Rides through from | Bus in that run |
|---|---|---|
| T4000, typical | 9.5 V | 23.3 to 23.5 V |
| T4000, EN threshold high and U1 limit low | 9.5 V | 23.3 to 23.5 V |
| T4000, peak limit 100 mV less the slope ramp, capacitors -20 % | 9.5 V | 21.9 to 23.9 V |
| T5000, typical | 9.5 V | 22.9 to 23.6 V |
| T5000, peak limit 100 mV | 9.5 V | 21.5 to 24.0 V |
| T5000, peak limit 100 mV, capacitors -20 % | 9.5 V | 21.0 to 24.1 V |
| T5000, U1 limit 45 mV | 9.5 V | 22.9 to 23.6 V |
| T5000, EN threshold high | 9.5 V | 22.9 to 23.6 V |
| T5000, U1 limit 45 mV and peak limit 140 mV | 10.5 V | 23.1 to 23.5 V |
| T5000, peak limit 100 mV less the slope ramp | 9.5 V | 19.4 to 24.3 V |
| T5000, the same with the overvoltage trip at 24.08 V | 12 V | 21.7 to 23.9 V |
| T5000, former values (hiccup on, R201 1 mOhm) | 13.5 V | 23.2 to 23.6 V |
| T5000, former values with only the hiccup off | 13.5 V | 23.2 to 23.6 V |

The last two rows show why more than the MODE resistor had to change.

![Module peak simulation](sim/module_peak.png)

Limits of this result:

- The model is behavioural and the source is assumed. A second model with other simplifications gave start voltages up to about 0.75 V higher in some T5000 corners. Read the table as "about 9.5 to 10.5 V", not as a guarantee.
- In the two slope ramp rows the ramp is taken off the peak limit. If the real LM5176 does this, a low part can restart the bus below 12 V with a T5000.
- When the bus does fail, the converters stop and soft start again. The compute reboots, nothing is overloaded.

A T5000 kit needs the bench test of section 11, step 14. **Until it has passed, limit the T5000 module to about 100 W.** It is one of four tests that must pass first, see section 13 of the [system design](../../docs/system-design.md). If it fails there, add bus capacitance. Four 470 µF capacitors are fitted now, C301 is the place for a fifth one.

**No hiccup in a short.** A short on the 23.5 V bus itself is now held at the current limits (8.3 A average per phase) and not switched off. Every output has its own limit, so only a fault on the board can cause it. The firmware must drop EN_MAIN, see section 12.4.

### 3.7 Sensor and fan outputs (sheets 8 to 11)

| Outputs | Switch | RILIM | Limit | Monitor resistor | Monitor gain |
|---|---|---|---|---|---|
| Lidar, 3 (1 fitted) | TPS26600 | 5.62k | 2.14 A | 15k | 1.17 V/A |
| Radar, 5 | TPS26600 | 11k | 1.09 A | 30.1k | 2.36 V/A |
| Fans, 2 | TPS26600 | 11k | 1.09 A | 30.1k | 2.36 V/A |
| Cameras, 2 | TPS26631 | 6.81k | 2.64 A | 33.2k | 0.93 V/A |

An overload holds the current at the limit until the part gets hot, then it turns off and tries again (MODE to ground, EX). Every enable has a 22k pull-down. Every output has a TVS (SMF26A, or SMF15A on the cameras). The outputs start only when their bus is above 17.8 V (23.5 V channels) or 9.9 V (12 V channels).

The fan connectors have an open-drain PWM output (BSS138 behind 100 ohm) and a tachometer input with a 10k pull-up to 3.3 V. The fan must accept an open-drain PWM line with its own pull-up of at most 24 V.

### 3.8 Supervisor and telemetry (sheets 12 and 13)

U33 is an STM32G474CET6 with a 24 MHz crystal. Three I2C expanders carry the slow signals: U28 (0x20) the enables, U29 (0x21) the fault flags, U30 (0x22) the system signals. Two TMUX1208 multiplexers (U31, U32) bring 16 current monitors to two ADC inputs. Three thermistors sit at phase A, phase B and the front end FETs.

### 3.9 Control interface and stop loop (sheet 14)

J11 was planned for the cabin unit RK-CAB. RK-CAB is paused, so J11 now goes to the control pins of the pod connector.

The loop runs from +5VSB through Q24, D110 and R171 (150 ohm) to J11 pin 5, through the stop switch, back on J11 pin 6, through R172 (470 ohm) and the LED of the photo relay U35 to Q26.

- Q26 conducts only while the supervisor drives SUP_OK high.
- U35 closes the contact on J14 only while the loop is closed **and** SUP_OK is high. That contact is "motion permitted".
- An open loop opens the contact without any firmware. STOP_STATE reports it to PB1.
- The compute keeps running in every case.
- With JP3 closed, an open loop also pulls the turn-on threshold of the lidar, radar and camera switches low. They turn off. The carrier and the fans stay on.

The loop current is 5.4 mA with a plain switch or with JP5, and 3.1 mA through the 470 ohm of RK-CAB (CALC).

| State | ESTOP_RET | STOP_STATE (PB1) |
|---|---|---|
| Closed by a plain switch or JP5, SUP_OK high | 3.8 V | 0.68 V |
| Closed through RK-CAB, SUP_OK high | 2.7 V | 0.48 V |
| Loop closed, SUP_OK low | 4.5 V | 0.80 V |
| Loop open | 0 V | 0 V |

This is one channel with no redundancy. It is an engineering stop, not a certified safety function. J14 must open the enable of the drive-by-wire system through a circuit with its own safety analysis.

### 3.10 Operation without a cabin unit

**Start.** The PWR_EN input has 15k in series (R160), 1M to ground (R161), a 5.1 V clamp (D28) and 47k to +3V3 through JP4 (R162). JP4 is a solder jumper, closed as built.

| JP4 | J11 pin 7 | PB9 sees | Meaning |
|---|---|---|---|
| closed | nothing connected | 3.15 V | run |
| closed | switched to ground | 0.79 V | off |
| closed or open | 12 V ignition wire | clamped at about 5.1 V | run |
| open | nothing connected | 0 V | off |
| open | 4.5 V from RK-CAB | 4.4 V | run |

PB9 reads low below 0.99 V and high above 2.31 V (CALC from 0.3 and 0.7 of VDD, MEM). The pin must be a 5 V tolerant type, see section 14. With nothing on pin 7, up to 18 µA may leak out of this net before the level falls below 2.31 V (CALC, tolerances included). With the 100k of revision A it was 7.6 µA, and the leakage of the protection diode on pin 7 is only specified up to 2 V. At 101 V the input takes 6.4 mA, 0.61 W in R160 for 0.4 s. R160 is a 1206 pulse type for 0.75 W and 200 V. Even a plain 0.25 W resistor of this size takes 1.56 W for 5 s in its overload test (MEM).

The converters still need EN_MAIN from the supervisor. So the board starts by itself only with firmware in U33. The firmware rule is in section 12.4. For bench work without firmware use JP1.

**Ways to wire the pod connector:**

| Wiring | Behaviour |
|---|---|
| Battery only, no control wire | Runs as long as the battery voltage is good. The firmware must stop it before the battery is flat |
| Battery and ignition on J11 pin 8 (IGN_SENSE) | Follows the ignition, with a delay for the shutdown of the module |
| Battery and a switch from J11 pin 7 to ground | Off while the switch is closed |
| RK-CAB, if it comes back | Cut JP4. The cabin unit then drives PWR_EN |

**Stop loop.** With no stop switch the loop is open. The board then starts and runs everything: carrier, sensors, cameras, fans. Two things differ:

- The contact on J14 ("motion permitted") stays open. That is the safe default for a kit without a stop switch.
- STOP_STATE reads 0 V. The firmware must report "no stop switch" and not a fault, until it has seen the loop closed once.

JP5 connects J11 pins 5 and 6 on the board. Close it only if J14 is in use and no stop switch is fitted. **With JP5 closed a stop switch on J11 does nothing.** Leave JP3 open when no stop switch is fitted, or the open loop holds the sensors off.

### 3.11 Service interfaces (sheet 14)

The service UART on J12 and the CAN FD transceiver U34 (TCAN3413) connect to the supervisor. JP2 connects the split 120 ohm termination.

## 4. Connectors

All pinouts follow `interfaces` in spec.yaml.

### J1 and J101, battery

| Terminal | Net | Note |
|---|---|---|
| J1 | BAT_IN | M5 stud terminal, two ring lugs. Fuse at the battery: 40 A (T4000) or 50 A (T5000). Cable: section 3.1 |
| J101 | GND | M5 stud terminal, two ring lugs |

### J2, carrier: Molex Mini-Fit Jr 2x3, 39-30-1060

| Pin | Net |
|---|---|
| 1, 2, 3 | +23V5 switched (VCAR), 11 A |
| 4, 5, 6 | GND |

**No carrier may be plugged into J2 while JP1 is used.** Only the electronic load of section 11, step 14, may be there. JP1 forces the converters on without firmware. The carrier rules of section 12.4 are then missing.

### J3 and J4, camera boards A and B: Molex Nano-Fit 1x2, 105313-1102

The pod has six cameras on two camera boards, so two camera ports stay free. Both outputs are fitted.

| Pin | Net |
|---|---|
| 1 | +12V switched, 2.5 A |
| 2 | GND |

### J5, J6, J7, lidar A, B, C: Molex Nano-Fit 2x2, right angle, 105314-1104

| Pin | Net |
|---|---|
| 1 | GND |
| 2 | +V_LIDAR0, 1, 2 (23.5 V, 2 A) |
| 3 | open |
| 4 | open |

The plug is a 2x2 plug (105308-1204) like the one of the fans. Pins 1 and 2 have the same use as on J9 and J10, so a swap of a lidar and a fan plug does no damage. The cameras use the 1x2 housing with +12 V on pin 1, so a lidar plug no longer fits on J3 or J4.

J6 and J7 with U17 and U18 are not fitted in the compact pod. The pads are on the board.

### J8, radar: Molex Nano-Fit 2x6, right angle, black, 105314-1112

| Pin | Net | Pin | Net |
|---|---|---|---|
| 1 | +V_RADAR0 | 7 | GND |
| 2 | +V_RADAR1 | 8 | GND |
| 3 | +V_RADAR2 | 9 | GND |
| 4 | +V_RADAR3 | 10 | GND |
| 5 | +V_RADAR4 | 11 | GND |
| 6 | GND | 12 | GND |

In revision A this was a 2x5 header, the same as J6 and J7 on RK-NET and J1 on RK-NAV. A swapped plug would have put 23.5 V on their signal pins. No other board of the kit may use a black 2x6 Nano-Fit header. The order code 105314-1112 (right angle, two rows, 12 pins, black, tin) was read in distributor listings (EX).

### Outline of J5 and J8

J5 and J8 grew inward only. The mating faces at the board edge did not move. The body is the outline in the footprint. The clearance outline (courtyard) also holds the pins.

| | J5, board | J5, carrier frame | J8, board | J8, carrier frame |
|---|---|---|---|---|
| Body x | 8.68 to 14.62 | 128.68 to 134.62 | 1.32 to 9.78 | 121.32 to 129.78 |
| Body y | 80.82 to 89.28 | 237.82 to 246.28 | 48.98 to 64.92 | 205.98 to 221.92 |
| Clearance outline x | 8.14 to 15.17 | 128.14 to 135.17 | 0.78 to 15.60 | 120.78 to 135.60 |
| Clearance outline y | 75.01 to 89.83 | 232.01 to 246.83 | 48.44 to 65.47 | 205.44 to 222.47 |
| Mating face | y 89.28, opens towards +y | y 246.28 | x 1.32, opens towards -x | x 121.32 |

The carrier frame is the board frame plus 120 mm in x and 157 mm in y. In revision A the clearance outline of J5 began at y 77.26 and that of J8 at y 50.94 (board frame).

### J9 and J10, fans 1 and 2: Molex Nano-Fit 2x2, 105314-1104

| Pin | Net |
|---|---|
| 1 | GND |
| 2 | +V_FAN (23.5 V, 1 A) |
| 3 | TACH |
| 4 | PWM, open drain |

### J11, control lines (cabin unit): Molex Micro-Fit 3.0 2x4, 43045-0800

| Pin | Net | Level |
|---|---|---|
| 1 | VSTBY | 5 V, 0.5 A limit |
| 2 | GND | |
| 3 | SVC_CAN_H | CAN FD |
| 4 | SVC_CAN_L | CAN FD |
| 5 | ESTOP_OUT | 5 V through 150 ohm |
| 6 | ESTOP_RET | |
| 7 | PWR_EN | Open or high: run. To ground: off (JP4 closed). 15k input, takes 3.3 to 16 V, 101 V in a load dump |
| 8 | IGN_SENSE | Ignition directly (300k), or 0.2 V/V from RK-CAB |

### J12, service UART to RK-NET: JST SH 1x4

| Pin | Net |
|---|---|
| 1 | +3V3 through 100 ohm, reference only. Always on. RK-NET leaves this pin open |
| 2 | SUP_TX, RK-PWR to module |
| 3 | SUP_RX, module to RK-PWR |
| 4 | GND |

### J13, SWD: 2x5 1.27 mm header, ARM Cortex pinout

1 +3V3, 2 SWDIO, 3 GND, 4 SWCLK, 5 GND, 9 GND, 10 NRST. The others are open.

### J14, motion permitted contact: Molex Micro-Fit 3.0 2x1, 43045-0200

| Pin | Net |
|---|---|
| 1 | Contact A, floating, 60 V 0.1 A (MEM) |
| 2 | Contact B |

### Jumpers

| Jumper | As built | Function |
|---|---|---|
| JP1 | open | Converters forced on for bench work. No carrier on J2 while it is closed. Never leave it fitted in a vehicle |
| JP2 | closed | 120 ohm CAN termination |
| JP3 | open | Stop loop also turns the sensors off |
| JP4 | closed | Auto start: PWR_EN is high when J11 pin 7 is open. Cut it for a cabin unit that drives PWR_EN |
| JP5 | open | Loop link: closes the stop loop on the board. Only for a kit without a stop switch that uses J14 |

The list is also printed on the back of the board.

## 5. Stack-up and impedance

| Layer | Copper | Use |
|---|---|---|
| F.Cu | 70 µm | Parts, power pours, gate drive |
| prepreg | 0.18 mm | |
| In1.Cu | 70 µm | Ground plane over the whole board. No tracks, no other nets |
| core | 0.93 mm | |
| In2.Cu | 70 µm | VIN_PWR pour under both phases, +23V5 pour under the outputs, +3V3 pour under the supervisor, ground elsewhere. Signal tracks outside the three areas below |
| prepreg | 0.18 mm | |
| B.Cu | 70 µm | Ground, VBAT_RAW, VSRC and VCAR pours, small parts |

Three areas of In2 are closed to tracks, because the pours there carry the main current:

- x 84.6 to 109.4 mm, y 14 to 77 mm (VIN_PWR)
- x 38 to 50.5 mm, y 12 to 65 mm (+23V5)
- x 11 to 44 mm, y 64.8 to 67.6 mm (+23V5 to the lidar, radar and fan switches)

With signals on the outer layers only, the autorouter left 202 of 327 connections open after its first pass, so In2 was opened for signals. The ground plane that the converters need is In1, and it stays whole. The only holes in it are the clearances of vias and pins.

There is no controlled impedance net, and the job file does not ask for it. The service CAN pair is short and runs at 2 Mbit/s or less in the data phase. Tracks and gaps are 0.16 mm at least, which is close to the usual limit for 70 µm copper (MEM). The board maker must confirm it, see the order notes.

**Order notes.** The gerber zip holds these notes for the board maker as plain text. They are the file [order-notes.txt](order-notes.txt). [order_notes.py](order_notes.py) compares them with the drill file, the job file and this section, and then puts them into the zip:

```text
RK-PWR rev B, notes for the board maker. Please confirm every point before production.

1. Board: 160 x 90 mm, 4 layers, 1.6 mm, tolerance 10 %, ENIG, green mask, white print. Layer order and dielectrics stand in
   rk-pwr-job.gbrjob. Finished copper 70 um on all four layers, inner layers too.
2. Smallest track 0.16 mm, smallest gap 0.16 mm, both on 70 um copper and also on In2. Tell us if you need more. Do not change the
   copper weight and do not move tracks without asking.
3. Vias: 887 holes of 0.25 mm (T2 in rk-pwr-PTH.drl), 718 of 0.30 mm (T3) and 19 of 0.35 mm (T6). None of them opens into a solder pad.
   They are covered with solder mask on both sides. 90 of the 0.30 mm holes have a pad of 0.50 mm, so the ring is 0.10 mm.
4. Fill these holes: 138 holes of 0.20 mm (T1), 66 of 0.30 mm (T4) and 6 of 0.33 mm (T5). They sit in the large solder pads of
   17 parts. Resin filled, copper capped and plated flat, IPC-4761 type VII. An open or only tented hole there is not allowed.
5. Do not fill the holes of T7 to T13 (0.50, 1.00, 1.02, 1.20, 1.80, 3.20 and 6.20 mm) and the holes in rk-pwr-NPTH.drl.
6. No controlled impedance.
7. Panel: a frame with conveyor rails, tooling holes and three fiducials on both sides. The bottom side has parts but no fiducials of
   its own. Agree the frame with the assembler. Connectors stand at the board edges, so cut no slot under them.
8. Electrical test of every board against the netlist in the gerber attributes.
9. For the assembler: solder the through-hole pins of J2 to J5, J8 to J11, J14 and JP1 by hand or with a selective machine. No wave and no
   solder bath. Parts on the bottom side stand as close as 0.4 mm to these pins.

If the drawing data or the job file say something else, these notes count. Ask before you change anything.
```

## 6. Placement and layout rules used

- Each phase has its hot loops on the top side: ceramic capacitors, high-side FET, low-side FET and the 4 mOhm shunt lie within 20 mm. The return runs in In1 directly below, 0.18 mm away.
- The switch nodes are only as large as the FET pads and the inductor pads need.
- Ground pours are solid (no thermal spokes) at the shunts, the ceramic capacitors and the J101 stud.
- Every phase has its own analogue ground net (AGND_A, AGND_B) with a small pour on B.Cu under the controller. It meets GND at one net tie, NT3 and NT4.
- The sense lines of R201 and R206 start at net ties. Those of R201 begin at the inner corners of its pads. The filter resistors of R202 to R205 sit at the shunt pads.
- Nets that see the full battery voltage keep 0.5 mm clearance, the VBAT_RAW pours 0.6 mm.
- Vias that share a pour with a part stay out of its solder pads. The thermal pads of the ICs have small vias in the footprint: the order notes in section 5 ask for filled and capped holes there.

### Routing

The board has 295 nets with at least two pins. The external autorouter was too slow for it (one pass took longer than 16 minutes), so the board has its own router, [route.py](route.py). It works on a 0.1 mm grid on F.Cu, In2.Cu and B.Cu. Nets may cross at first. The price of every contested spot rises until no two nets share copper or clearance. A second step shortens the nets that matter: current sense, feedback, compensation, gate drive, crystal and Kelvin lines.

Rules it follows:

| Net class | Track | Narrow track at a pin | Via |
|---|---|---|---|
| Signals | 0.16 mm | - | 0.5 / 0.25 mm |
| +3V3, +3V3S, GND | 0.25 mm | 0.16 mm | 0.5 / 0.25 mm |
| Gate drive | 0.4 mm | 0.2 mm | 0.5 / 0.25 mm |
| Power | 0.4 mm | 0.2 mm | 0.6 / 0.3 mm |
| Sensor, camera and fan outputs | 0.5 mm | 0.25 mm | 0.7 / 0.35 mm |
| Battery voltage | 0.5 mm, 0.5 mm clearance | 0.25 mm | 0.7 / 0.35 mm |

Branches of a power net that only feed a divider, a sense pin or a test point may be 0.16 or 0.2 mm wide. The high currents run in the pours, not in tracks.

`rk-pwr.ses` is the result, a Specctra session file. The build toolkit reads it as `kigen/rk-pwr/b.ses` below the folder named in `KIGEN_SCRATCH`. Copy it there and run the build with `--to out --reuse-route`.

`positions.json` holds the place of every part that the placement program of the toolkit had chosen in revision A. The source reads it, so a small change of the circuit no longer moves the other parts.

The router is only needed after a change of parts, nets or positions. For revision B it did not start from zero: `python route.py rk-pwr.kicad_pcb new.ses --revise old.ses` takes the stored session, cuts out what no longer fits, closes the gaps, puts a second via beside every via that carries a sensor or fan output alone, lets the small signals around them make room and shortens those again. All other copper stays. The search is random and stops by the clock, so a new run gives other tracks for the small signals. One run may leave an open net or a single via. It lists them at the end, and the next run starts from its result. `rk-pwr.ses` was made with the functions of this file in several runs, each starting from the result of the one before. A run from zero is `python route.py rk-pwr.kicad_pcb rk-pwr.ses`.

**Two vias per output.** In revision A most lidar, radar and fan outputs passed through a single 0.35 mm via, some through several in a row. The current was never the problem, but one bad via would have cut off a sensor. In revision B every lidar, radar and fan output runs either on one layer or through at least two vias at each change of layer. `check_copper.py` checks it on the finished board: it takes away one via after the other, and the switch must still be joined to its connector. Vias that only lead to a capacitor are not doubled. +V_RADAR1 has its second via as a 0.5 / 0.25 mm via in [rk_pwr.py](rk_pwr.py), because only this size fits between D14 and D15.

### High-current paths

Calculated with IPC-2221, 70 µm copper, 20 °C rise, without help from the ground plane (CALC). "Rise" is for the current shown.

| Path | Net | Current | Copper | Carries at 20 °C | Rise |
|---|---|---|---|---|---|
| J1 to Q1 and Q2 | VBAT_RAW | 33.6 A | 10 mm on F.Cu and B.Cu | 56.9 A | 6 °C |
| Q1 and Q2 to Q3 | VSRC | 33.6 A | 9 mm on F.Cu and B.Cu | 52.8 A | 7 °C |
| R201 to L1 | VPROT | 33.6 A | 15 mm on F.Cu | 38.2 A | 15 °C |
| L1 to one phase | VIN_PWR | 17.8 A | 24.8 mm on In2 | 27.5 A | 7 °C |
| Battery return | GND | 33.6 A | In1, In2 and B.Cu planes | 102 A | 2 °C |
| Switch nodes | SW1, SW2 | 16.3 A | 4.65 mm on F.Cu | 16.3 A | 20 °C |
| Phase output | VO_A, VO_B | 6.4 A | 7 mm on F.Cu | 22.0 A | 1 °C |
| Bus to the carrier switch | +23V5 | 12.8 A | 30 mm on In2 | 31.6 A | 3 °C |
| Carrier output | VCAR | 11 A | 4.2 mm on F.Cu and B.Cu | 30.4 A | 2 °C |
| Lidar output | +V_LIDAR | 2.1 A | 0.5 mm track on F.Cu or B.Cu | 3.2 A | 8 °C |
| Radar output | +V_RADAR | 1.1 A | 0.5 mm track, in part on In2, short pieces 0.25 mm | 1.6 A | 8 °C |
| Camera output | +V_CAM | 2.6 A | 1.7 mm on F.Cu | 7.9 A | 2 °C |
| Camera bus | +12V | 5 A | 4.3 mm on F.Cu | 15.4 A | 2 °C |

The width of the switch nodes in this table is the 4.65 mm neck beside the shunt. It is not the tightest copper on the board. The routed board has two tighter places, see below the next table.

The table uses the width of the pour as drawn. Pads, vias and tracks cut into a pour, so the routed board is checked again by `check_copper.py`. It cuts the copper of one net into 0.2 mm squares (0.1 mm for the sensor outputs) on all four layers, joins the layers at every via and pad hole, and solves the direct current from the source pads to the load pads (copper at 75 °C, 25 µm in the vias).

| Path | Net | Current | Voltage drop | Loss | Highest current in one via | Highest current per mm |
|---|---|---|---|---|---|---|
| Battery to Q1, Q2 | VBAT_RAW | 33.6 A | 1.7 mV | 0.05 W | 0.27 A | 2.7 A/mm |
| Q1, Q2 to Q3 | VSRC | 33.6 A | 9.9 mV | 0.24 W | 1.46 A | 5.7 A/mm |
| Q3 to R201 | VSNS_FE | 33.6 A | 1.5 mV | 0.05 W | - | 3.2 A/mm |
| R201 to L1 | VPROT | 33.6 A | 3.3 mV | 0.11 W | - | 5.7 A/mm |
| L1 to both phases | VIN_PWR | 33.6 A | 14.8 mV | 0.46 W | 1.70 A | 4.2 A/mm |
| Q4 to L2, on all the time | SW1_A | 16.3 A | 5.3 mV | 0.09 W | - | 4.5 A/mm |
| L2 to Q6, charge | SW2_A | 12.7 A | 1.8 mV | 0.02 W | - | 2.8 A/mm |
| L2 to Q7, deliver | SW2_A | 10.2 A | 7.5 mV | 0.08 W | - | 7.0 A/mm |
| Q6 to R202, charge | CS_A | 12.7 A | 4.6 mV | 0.06 W | - | 7.0 A/mm |
| Q5 to L2, buck at 26 V | SW1_A | 2.0 A | 0.3 mV | 0.00 W | - | 0.4 A/mm |
| Q5 to R202, buck at 26 V | CS_A | 2.0 A | 2.1 mV | 0.00 W | - | 2.2 A/mm |
| Q8 to L3, on all the time | SW1_B | 16.3 A | 5.3 mV | 0.09 W | - | 4.5 A/mm |
| L3 to Q10, charge | SW2_B | 12.7 A | 1.8 mV | 0.02 W | - | 2.8 A/mm |
| L3 to Q11, deliver | SW2_B | 10.2 A | 7.4 mV | 0.08 W | - | 7.0 A/mm |
| Q10 to R203, charge | CS_B | 12.7 A | 3.8 mV | 0.05 W | - | 5.3 A/mm |
| Q9 to L3, buck at 26 V | SW1_B | 2.0 A | 0.3 mV | 0.00 W | - | 0.4 A/mm |
| Q9 to R203, buck at 26 V | CS_B | 2.0 A | 2.0 mV | 0.00 W | - | 2.2 A/mm |
| Phase A output | VO_A | 6.4 A | 2.4 mV | 0.02 W | - | 1.5 A/mm |
| Phase B output | VO_B | 6.4 A | 2.4 mV | 0.02 W | - | 1.5 A/mm |
| Bus, both phases at their limit | +23V5 | 16.6 A | 7.0 mV | 0.09 W | 1.01 A | 1.8 A/mm |
| 12 V converter to its inductor | SW_12 | 5.0 A | 1.1 mV | 0.01 W | - | 2.6 A/mm |
| R206 to Q19 | VCAR_S | 11.0 A | 1.5 mV | 0.02 W | - | 3.7 A/mm |
| Q19 to J2 | VCAR | 11.0 A | 9.7 mV | 0.11 W | 1.06 A | 2.3 A/mm |
| 12 V inductor to camera switches | +12V | 5.0 A | 10.2 mV | 0.04 W | - | 4.1 A/mm |
| Shunts back to J101 | GND | 33.6 A | 10.0 mV | 0.31 W | 1.95 A | 2.8 A/mm |
| Bus to all output switches | +23V5 | 14.0 A | 13.1 mV | 0.12 W | 1.67 A | 1.9 A/mm |
| Lidar A switch to J5 | +V_LIDAR0 | 2.1 A | 16.9 mV | 0.04 W | 1.02 A | 5.0 A/mm |
| Lidar B switch to J6 | +V_LIDAR1 | 2.1 A | 9.8 mV | 0.02 W | - | 6.4 A/mm |
| Lidar C switch to J7 | +V_LIDAR2 | 2.1 A | 8.8 mV | 0.02 W | - | 5.4 A/mm |
| Radar 0 switch to J8 | +V_RADAR0 | 1.1 A | 2.9 mV | 0.00 W | 0.51 A | 1.6 A/mm |
| Radar 1 switch to J8 | +V_RADAR1 | 1.1 A | 4.8 mV | 0.01 W | 0.57 A | 2.4 A/mm |
| Radar 2 switch to J8 | +V_RADAR2 | 1.1 A | 18.1 mV | 0.02 W | 0.56 A | 3.0 A/mm |
| Radar 3 switch to J8 | +V_RADAR3 | 1.1 A | 27.5 mV | 0.03 W | - | 3.2 A/mm |
| Radar 4 switch to J8 | +V_RADAR4 | 1.1 A | 22.7 mV | 0.02 W | 0.56 A | 2.7 A/mm |
| Fan 1 switch to J9 | +V_FAN0 | 1.1 A | 8.0 mV | 0.01 W | - | 2.8 A/mm |
| Fan 2 switch to J10 | +V_FAN1 | 1.1 A | 7.1 mV | 0.01 W | 0.50 A | 2.4 A/mm |
| Camera A switch to J3 | +V_CAM0 | 2.6 A | 1.5 mV | 0.00 W | 0.41 A | 2.0 A/mm |
| Camera B switch to J4 | +V_CAM1 | 2.6 A | 0.9 mV | 0.00 W | - | 1.4 A/mm |

The first 25 rows are the main path at 9.5 V and 300 W. In revision A the table counted both transistors of a switch node at once, which hid the tightest copper. Now every path has the one transistor that conducts in its state, with the rms current of that state (16.3 A in the inductor, 61 % duty). The four buck rows are the case of 26 V. Without them the main path loses 2.0 W. The rows after it take every sensor, camera and fan switch at its current limit at the same time, with lidar B and C fitted. A real load is lower.

**The tightest copper** is at two places in each phase: from the inductor to the output transistor (L2 to Q7 at x 67.0, y 27.6 and L3 to Q11 at x 67.0, y 71.6) and from the low-side transistor to its shunt (Q6 to R202 at x 72.4, y 19.0). There the current runs at 7.0 A per mm over 2 to 3 mm, because the tracks of a gate resistor and a sense line cut into the pour. The whole path loses less than 0.1 W, and the wide copper on both sides takes the heat. Moving R16 and R32 would have meant a new route for the gate lines, so they stayed.

Limits set for this board: 2.0 A in a 0.3 mm via and 6.0 A per mm of width on one layer. A path that loses less than 0.1 W in total may have a short neck with up to 8.0 A per mm. IPC-2221 gives 1.3 A for one 0.3 mm via alone at 20 °C rise (CALC). The vias here sit in solid 70 µm copper on two or more layers, which takes the heat away. A thermal test must confirm it.

## 7. Power and thermal budget

Losses at full load (CALC unless marked):

| Part | 9.5 V in, 300 W | 13.5 V in, 300 W |
|---|---|---|
| Q1 + Q2 | 4.3 W | 2.1 W |
| Q3 | 3.6 W | 1.8 W |
| R201 | 0.8 W | 0.4 W |
| L1 (below 1 mOhm, MEM) | 1.0 W | 0.5 W |
| Both converter phases | 17.4 W | 11.6 W |
| Q19 and R206 at 11 A | 1.1 W | 1.1 W |
| 12 V converter at 17 W, 93 % | 1.3 W | 1.3 W |
| Output switches | 0.3 W | 0.3 W |
| Standby | 0.5 W | 0.5 W |
| **Total** | **about 31 W** | **about 20 W** |

The middle of the bottom side, x 48 to 112 mm over the full height, has no parts. The build enforces it. A gap pad of 60 x 80 mm, 2 mm thick, 3 W/mK must connect it to the box floor. That pad drops about 4 °C at 27 W. The hottest FET loses 4 W. With an estimated 8 °C/W from its pad through the board to the floor it sits about 32 °C above the floor. At a floor of 65 °C that is about 100 °C at the junction. The 8 °C/W is an estimate, not a simulation. The front end FETs Q1 to Q3 at x 110 to 146 mm, y 38 to 62 mm need the same pad. A third pad of 24 x 15 mm sits under U13, L5, U28 and U29 at x 2 to 26 mm, y 28.5 to 43.5 mm. No part and no pin is on the bottom side in the three areas.

In the pod the board sits 6 mm above the floor (underside of the board at z 52 mm, floor at z 46 mm, kit frame). The floor is raised by 4 mm under the three areas, so a 2 mm gap pad fits. The highest part on the bottom side is C101 at (31.8, 32.8) with about 2.7 mm. C147 and C151 at (6.0, 15.2) and (15.5, 9.2) have up to 1.8 mm, the others up to about 1.4 mm (MEM). Beside the raised areas the floor must stay flat.

The temperatures of the parts in the closed pod are calculated in [board-temperatures.md](../../mechanical/pod/board-temperatures.md). With the three pads this board holds up to 78 °C air in the pod with a T4000 and 77 °C with a T5000. The 85 °C types U8, U28, U29 and U30 set that limit.

Firmware limits: reduce the load at 95 °C on any thermistor, shut the bus off at 110 °C.

## 8. Test points

| Point | Net | Position x, y (mm, top side) | Expected |
|---|---|---|---|
| TP1 | VBAT_RAW | 157.0, 51.5 | battery voltage |
| TP2 | HGATE | 124.8, 41.2 | VPROT + 10 to 14 V when on |
| TP3 | VSRC | 128.0, 44.5 | battery voltage when on |
| TP4 | VPROT | 100.0, 57.5 | battery voltage - 0.1 V |
| TP5 | VIN_PWR | 84.8, 45.8 | as VPROT |
| TP6 | SHARE | 63.8, 49.0 | 0.5 to 2.9 V, 1.70 V centre |
| TP7 | EN_UVLO | 85.2, 41.8 | above 1.3 V with the converters on |
| TP8 | OVP | 107.5, 62.2 | 0 V, 3.3 V while the 24.7 V cut acts |
| TP9 | +5VSB | 136.8, 74.0 | 5.02 V |
| TP10 | +3V3 | 145.2, 35.2 | 3.30 V |
| TP11 | +3V3S | 121.0, 27.0 | 3.30 V with the bus on |
| TP12 | VST_IMON | 138.8, 31.0 | current monitor of the 5 V output |
| TP13 | +12V | 2.5, 12.0 | 11.99 V |
| TP14 | VCAR | 23.5, 36.0 | 23.5 V with the carrier on |
| TP15 | +23V5 | 43.0, 50.0 | 23.47 V |
| TP16 | GND | 43.0, 53.0 | 0 V |
| TP17 | GND | 107.8, 42.2 | 0 V |
| TP18 | GND | 119.8, 9.0 | 0 V |

## 9. LEDs

| LED | Meaning |
|---|---|
| D21 | VPROT present |
| D22 | 23.5 V bus |
| D23 | 12 V bus |
| D24 | 5 V standby |
| D25 | 3.3 V |
| D26 green | RUN, driven by firmware |
| D27 red | ERROR, driven by firmware |

All LEDs are off while the kit is off, because Q23 cuts their return with +3V3S.

## 10. Assembly notes and options

- Both sides have SMT parts. The heavy parts (inductors, D2PAKs, electrolytics) are all on the top side. Solder the bottom side first.
- J1 and J101 are SMT terminals on 15 mm pads. They need a full solder joint and 2.2 Nm on the screw. Support the lugs, the solder joint must not carry the cable.
- Coat the battery side (x above 110 mm) after test. It has 0.5 mm gaps at up to 101 V.
- R201 to R206 are 2512 metal strip shunts. Do not change their footprint size, the net ties and filter resistors depend on it.
- D113 (SMCJ40A) is a one-way TVS. Its cathode mark points to the VIN_PWR side, to x 95.6 mm.
- C301 is a place for one more 470 µF 35 V bus capacitor (same type as C24). It is not fitted. Fit it if the T5000 bench test in section 11 fails. It stands 26 mm from the nearest pin of J2, the nearest free place on the bus pour.
- Assembly option "lidar B and C": U17, U18, J6, J7, D10, D11 and the resistors and capacitors of their blocks. Not fitted (DNP) in the compact pod. The BOM marks them.
- R153, the LED resistor on VPROT, is the 0.2 W type. It takes 58 mW during the 26 V jump start (CALC).
- The BOM gives an order code for every fitted part. The codes of the resistors and capacitors come from [passives.csv](../tools/kigen/passives.csv), chosen by value, size and grade. Do not change them by value alone: [check_parts.py](check_parts.py) compares voltage, dielectric and loss with the place of each part.
- The build lists every part in the placement file, also those that are not fitted. [placement.py](placement.py) writes the file again without them and compares it with the BOM. Run it after every build.
- JP4 is a closed solder jumper in copper. JP5 is open. Change them only for the cases in section 3.10.

## 11. Bring-up

Use a laboratory supply with an adjustable current limit. The board has never been powered. Stop at the first reading that does not fit.

1. **No power.** Measure J1 to J101: more than 50 kohm after the capacitors have charged. Measure +23V5, +12V, +5VSB and +3V3 to GND: no short.
2. **12 V, limit 0.1 A, JP1 open.** VPROT (TP4) 11.9 V. +5VSB (TP9) 4.9 to 5.1 V. +3V3 (TP10) 3.25 to 3.35 V. Battery current below 10 mA with a blank microcontroller (it runs from its internal oscillator).
3. **Reverse.** Set the supply to -12 V, limit 0.1 A. The current must stay below 10 mA and VPROT at 0 V.
4. **Program U33** through J13 with the bring-up program of [firmware/rk-pwr](../../firmware/rk-pwr/README.md). Its console is on J12. Check that the supervisor reads 12 V on V_BAT. The thermistors need +3V3S, so check them in step 6.
5. **Start input.** Measure PB9 (cathode of D28, bottom side, x 140.7, y 21.5): 3.1 to 3.2 V with J11 open, 0.8 V with pin 7 to ground. Repeat it at 70 °C: with J11 open it must stay above 2.6 V. If it does not, the leakage of the protection diode on pin 7 is too high.
6. **Main bus.** 12 V, limit 8 A, no load. The start charges the bus with up to 59 W for 18 ms (CALC). A small supply with a low limit breaks down there, and the converters then start again into a charged bus, the open case of step 9. So use a supply that can give 8 A at 12 V. Scope on VIN_PWR (TP5) and on the bus (TP15). **Unplug the carrier from J2 before JP1 is closed, and keep it off as long as JP1 is used.** Close JP1. The bus must start once. **More than one start, or VIN_PWR above 45 V: stop and see step 9.** +3V3S (TP11) 3.3 V. The bus (TP15) ramps in about 18 ms to 23.0 to 23.9 V. +12V (TP13) 11.8 to 12.2 V. SHARE (TP6) settles between 0.5 and 2.9 V. No-load input current: expect 0.3 to 0.6 A (estimate).
7. **UVLO.** Limit 12 A, because a start near 8 V takes about 8.5 A for a moment (CALC). Keep the scope of step 6: the bus is still charged when the converters start again, so the limit of 45 V on VIN_PWR counts here too. Turn the supply down. The bus stops with VIN_PWR (TP5) at 7.1 to 8.8 V, typically 7.9 V, and starts again 0.3 to 0.6 V higher, typically at 8.3 V.
8. **Load.** Raise the limit. Load the bus with 2, 5, 10 and 12.8 A at 12 V, then at 9.5 V. The two phase monitors must agree within 0.3 A above 2 A. Check the temperatures after 20 minutes on the gap pad.
9. **Restart.** Do this before any computer module is connected. 13 V supply, 5 W load on the bus, scope on VIN_PWR (TP5) and on the bus (TP15). Pull EN_UVLO (TP7) to ground for 2 ms and release it. VIN_PWR must stay below 45 V. If it goes higher or stops flat near 50 V, the converters push the charge of the bus back into the input and D113 takes it. Then stop, and solve it before the next step. Repeat with 60 W.
10. **Loop.** Step 4.7 to 11 A. Expect a dip below 0.25 V without ringing. Measure the loop gain across R22 if the equipment is there.
11. **Overvoltage cut.** Turn the battery supply up to 12 V and then down to 7.0 V with JP1 closed. The converters are now off by UVLO and +3V3S is on. Feed +23V5 at TP15 from a second supply with a 0.5 A limit. Raise it slowly from 20 V. OVP (TP8) goes high between 24.1 and 25.3 V. Do not pass 26 V.
12. **Battery cut.** Converters on, 100 W load. Raise the battery slowly. They must run at 34 V and stop between 34.9 and 37.7 V (CALC). This is U1: it clamps VPROT and its timer cuts after 2 to 3 ms. In a slow rise U36 is normally not reached, so this step does not test it. VPROT must never pass 38 V. Do not stay above 36 V for more than a second.
13. **Battery cable.** Put 5 µH and 20 mOhm in series with the supply, 9.5 V behind them, 263 W on the bus. VIN_PWR (TP5) must not swing. The simulation puts the limit at 5 to 5.5 µH, so this test has no reserve. If it swings, find the inductance at which it stops and shorten the cable loop to less than that.
14. **Carrier output.** Drive CAR_OFF low. It has a pull-up, so an open line keeps the carrier off. Without firmware: remove everything from J2 except the electronic load, close JP1 and tie CAR_OFF to ground with a wire at R81 (top side, the pad at x 26.5, y 36.0. The other pad is +3V3S). Load J2 with 11 A. For a T5000 kit: 7 A steady, then 16.3 A for 1 ms, with 4 A on the bus beside it. Repeat at 10.5 V and at 9.5 V, with the leads of the vehicle and a scope on TP15, TP5 and TP7. The bus must stay above 18 V and must not restart. **A T5000 stays limited to about 100 W until this test is passed on the bench, together with the three other tests in section 13 of the system design.** Short J2 once through a 10 mohm lead: U14 must limit, then turn off within about 10 ms.
15. **Other outputs.** Turn each on, load it to its limit, read the monitor and the fault flag.
16. **Stop loop.** Loop open: the bus and all outputs must run, J14 is open. Bridge J11 pins 5 and 6 with a wire: STOP_STATE about 0.68 V, J14 closes when SUP_OK is high. Open the loop: J14 opens within 10 ms and the bus stays up.
17. **Start without a control cable.** With firmware in U33 and nothing on J11, connect the battery. The kit must start by itself. Connect J11 pin 7 to ground: it must shut down.
18. **Off-state current.** J11 pin 7 to ground, firmware in Stop mode: about 1.1 mA at 12 V.
19. **Load dump and ISO 7637-2** on a pulse generator, with a scope on TP1, TP2, TP3, TP4 and TP7 (EN_UVLO). TP7 must go low when the battery passes 36.5 to 39.6 V. That is U36, and only this step tests it. This is the test that decides whether the front end is right.

## 12. Firmware interface

This is the contract for the firmware. A first version is in [firmware/rk-pwr](../../firmware/rk-pwr/README.md). It was tested on a computer and in a processor emulator, with the scripts named there. It has never run on a chip.

### 12.1 Microcontroller pins

| Pin | Net | Peripheral | Function |
|---|---|---|---|
| PA0 | MUX_A | ADC | Current monitors, multiplexer U31 |
| PA1 | MUX_B | ADC | Current monitors, multiplexer U32 |
| PA2 | V_BAT | ADC | Battery, x 31 |
| PA3 | V_PROT | ADC | Protected battery, x 16 |
| PA4 | V_23 | ADC | Main bus, x 11 |
| PA5 | V_12 | ADC | Camera bus, x 5.7 |
| PA6, PA7, PB0 | T_A, T_B, T_FE | ADC | Thermistors, 10k at 25 °C, B 3435, 10k to +3V3S |
| PB1 | STOP_STATE | ADC | Stop loop, sections 3.9 and 3.10 |
| PB2 | IGN_ADC | ADC | Ignition. 0.05 V per volt through RK-CAB, 0.25 V per volt direct |
| PB3, PB10 | TACH0, TACH1 | TIM2_CH2, CH3 | Fan tachometers |
| PB4, PB5 | PWM0, PWM1 | TIM3_CH1, CH2 | Fan PWM, inverted by Q21 and Q22 |
| PA8, PB13 | SYNC_A, SYNC_B | TIM1_CH1, CH1N | 260 kHz, 50 % duty, complementary |
| PB6 | EN_MAIN | GPIO | High runs the converters. Held 1 s after it goes low |
| PB9 | PWR_EN | GPIO input | Power request, wake-up source. High when J11 pin 7 is open and JP4 is closed |
| PB11 | SUP_OK | GPIO | High allows "motion permitted" |
| PB12, PB14, PB15 | MUX_S0, S1, S2 | GPIO | Multiplexer channel |
| PC13 | EXP_INT | EXTI | Expander interrupt, active low |
| PC14 | FE_FLT | GPIO input | LTC4364 fault, active low |
| PC15 | OVP | GPIO input | High while the 24.7 V cut acts |
| PA9, PA10 | UART_TX, UART_RX | USART1 | Service UART to the module |
| PA11, PA12 | CAN_RX, CAN_TX | FDCAN1 | Service CAN FD |
| PA15, PB7 | SCL, SDA | I2C1 | Expanders, 400 kHz |
| PA13, PA14, PG10 | SWDIO, SWCLK, NRST | SWD | J13 |
| PF0, PF1 | XTAL | HSE | 24 MHz |
| PB8 | BOOT0 | - | 10k to ground |

### 12.2 Expanders

| Bit | U28, 0x20 (outputs) | U29, 0x21 (inputs, active low except the PG bits) | U30, 0x22 |
|---|---|---|---|
| P0.0 | EN_LID0 | FLT_LID0 | P0 FE_PG, input |
| P0.1 | EN_LID1 | FLT_LID1 | P1 VST_EN, output, low turns the cabin supply off |
| P0.2 | EN_LID2 | FLT_LID2 | P2 CAN_STB, output, low for normal mode |
| P0.3 to P0.7 | EN_RAD0 to EN_RAD4 | FLT_RAD0 to FLT_RAD4 | P3 LOOP_DRV, output, high feeds the stop loop |
| P1.0, P1.1 | EN_CAM0, EN_CAM1 | FLT_CAM0, FLT_CAM1 | P4 OFF_12V, output, high turns the 12 V bus off |
| P1.2, P1.3 | EN_FAN0, EN_FAN1 | FLT_FAN0, FLT_FAN1 | P5 PG_A, P6 PG_B, inputs |
| P1.4 | CAR_OFF, low turns the carrier on | VST_FLT | P7 STOP_DROP, leave as input unless JP3 is open |
| P1.5 | LED_RUN, low is on | CAR_PG | |
| P1.6 | LED_ERR, low is on | PG_12V | |

U29 has no pull-ups for the fault lines of the switches. Turn on the internal pull-ups of the PCAL6416A for P0.0 to P1.4.

### 12.3 Multiplexer channels

| Channel | U31 (PA0) | Scale | U32 (PA1) | Scale |
|---|---|---|---|---|
| 0 | Lidar 0 | 1.17 V/A | Camera 0 | 0.93 V/A |
| 1 | Lidar 1 | 1.17 V/A | Camera 1 | 0.93 V/A |
| 2 | Lidar 2 | 1.17 V/A | Fan 0 | 2.36 V/A |
| 3 | Radar 0 | 2.36 V/A | Fan 1 | 2.36 V/A |
| 4 | Radar 1 | 2.36 V/A | Carrier | 0.10 V/A |
| 5 | Radar 2 | 2.36 V/A | Phase A | 0.30 V/A |
| 6 | Radar 3 | 2.36 V/A | Phase B | 0.30 V/A |
| 7 | Radar 4 | 2.36 V/A | Battery | 0.0375 V/A |

The gains of the TPS2660 and TPS2663 monitors have a tolerance of about ±10 % (EX for the TPS2663). Calibrate each channel at end of line test.

### 12.4 Power sequence

The start condition covers a kit without a cabin unit (section 3.10). The voltages and times marked "proposed" are starting values, not requirements.

| Condition | Action |
|---|---|
| PWR_EN low for 1 s | Off |
| PWR_EN high, IGN_SENSE never seen above 8 V since the battery was connected | No ignition wire is fitted. Run while the battery is good: stop when V_BAT is below 11.5 V for 60 s, start again above 12.8 V (proposed) |
| PWR_EN high, IGN_SENSE seen above 8 V at least once | Follow the ignition. Stop 60 s after it goes low (proposed) |
| STOP_STATE never seen closed | Report "no stop switch". Run normally, keep SUP_OK high or low as the module asks |
| STOP_STATE closed once, now open | Report "stop pressed". Keep the compute running |

The measured V_BAT is lower than the voltage at the battery by the drop of the cable. Set the limits for the cable of the vehicle.

1. Start condition true for 50 ms and V_BAT above 9.0 V: start SYNC_A and SYNC_B, then set EN_MAIN.
2. Wait for V_23 above 23.0 V and PG_A, PG_B, PG_12V. Give up after 200 ms.
3. EN_CAM0 and EN_CAM1 low. Then CAR_OFF low. Wait for CAR_PG, up to 400 ms. Then allow 6 s for the module supply (it takes 3.1 s, at most 5.2 s).
4. Lidar and radar one after the other, 50 ms apart. Cameras only after the module has reported ready. Fans follow the module temperature.
5. LOOP_DRV high, then SUP_OK high when the module reports ready over the UART.

Power off: ask the module to shut down over the UART, wait for its answer or 60 s, then the cameras, the other outputs, the carrier and EN_MAIN, in this order. The 1 s hold time follows.

**Cameras never run without the carrier.** The camera boards sit on the flat cables of the carrier. With the cameras on and the carrier off, their signals feed current into unpowered inputs. So EN_CAM0 and EN_CAM1 go low before CAR_OFF goes high, they go high only after the module is ready, and they go low at once when CAR_PG is lost.

If V_23 stays below 18 V for 20 ms while EN_MAIN is high, set EN_MAIN low and report a bus fault (proposed). The converters have no hiccup, so they do not stop by themselves. EN_HOLD delays the stop by about 1 s.

Carrier rules. They come from [rk-car/DESIGN.md](../rk-car/DESIGN.md), section 5.3:

| Event | Action |
|---|---|
| Loss of the 23.5 V bus or of J2, and before every planned restart | Hold CAR_OFF high for at least 10 s |
| Operating system has shut down | Leave the output on for 5 s, then turn it off for at least 10 s |
| No UART heartbeat 180 s after the start (proposed) | Turn the output off for 10 s, then on. At most three restarts in a row. Not during a service hold, which keeps the carrier on for [flashing](../../software/linux/README.md#flashing) |
| Carrier current stays near zero while the output is on | Same as a missing heartbeat |
| Carrier current above 12.5 A for 100 ms (proposed) | Turn the output off and report it. U14 itself only trips above 24 A |

The load dump cut (section 3.1) is a loss of the bus. So the compute stays off for at least 10 s after it.

Set SUP_OK low on any fault, on loss of the UART heartbeat and before every planned reset.

**Boot loader, needed before the first pod is closed.** The boot loader in the ROM of U33 can be reached by UART, I2C, SPI and USB, but not by CAN (MEM), and BOOT0 is tied to ground through 10k. In a closed pod a broken program could therefore only be repaired by opening it. The own boot loader must have:

- a write protected start area, loaded once through J13 while the pod is open,
- an update over CAN (J11) and over the UART (J12),
- two program images, and a return to the old one if the new one does not start or does not serve the watchdog,
- EN_MAIN set high as its first action, in less than 0.6 s after a reset, so that the bus stays up. EN_HOLD bridges about 1 s.

Test it with a broken image and with a power cut during the update. A first version is in `firmware/rk-pwr/loader`. It was tried only in the emulator.

### 12.5 Off state

The 5 mA target holds only if the firmware does this with the kit off: Stop mode with wake-up from PB9 (PWR_EN), from FDCAN and from a timer that reads IGN_ADC and V_BAT once a second (IGN_ADC on PB2 is an analogue level of 3 V at 12 V, so its EXTI line can also wake the part), CAN_STB high, LOOP_DRV low, UART_TX as input (RK-NET is unpowered), all expander outputs at their off level.

| Draw from 12 V, kit off (CALC with EX and MEM inputs) | µA |
|---|---|
| LTC4364 | 370 |
| Dividers on VBAT_RAW and VPROT | 441 |
| LMR36510 | 26 |
| U11, U12 and expanders | 192 |
| CAN transceiver, LM5176 in shutdown, follower gate | 17 |
| STM32 in Stop mode | 52 |
| **Total** | **1098** |

JP4 adds 53 µA on the 3.3 V rail while J11 pin 7 is held to ground, 28 µA from the battery (CALC, not in the table). The LTC4364 may draw up to 750 µA (EX), which gives 1.48 mA. A cabin unit would add its own standby current times 0.52. This is the state "off". A kit without an ignition wire and without a switch on pin 7 is not off, it runs.

## 13. Verification

Nothing here was measured on a real board.

From [build-report.json](build-report.json), written by the build:

| Check | Result |
|---|---|
| Netlist against the source | 295 nets match |
| Electrical rule check | 0 errors, 0 warnings, no overrides |
| Design rule check with schematic parity | 0 errors, 0 warnings, no overrides |
| Unrouted connections | 0 |
| Parts on the board, with holes, fiducials, test points and net ties | 549 |
| Track segments, vias | 4675, 1624 |
| Build result | ok |

The toolkit leaves some KiCad checks off for all boards of this kit. In the ERC these are pins off the grid and three library and footprint link checks. In the DRC they are the silkscreen, text size, missing courtyard and library comparison checks. Look at the silkscreen in the gerber viewer before ordering. The build also prints a warning that bottom parts near J5 to J10 and J11 overlap earlier fixed parts. It counts the outline of a through-hole connector on both sides of the board. The DRC compares the courtyards of each side and finds no overlap. But the pads of some bottom parts are only 0.4 mm away from the pins of the connectors. Point 9 of the order notes tells the assembler how to solder them.

Other scripts:

| Script | Result |
|---|---|
| [calc.py](calc.py) | 62 checks pass |
| [order_notes.py](order_notes.py) | All checks pass. DESIGN.md, order notes, drill file, job file and board file agree |
| [check_parts.py](check_parts.py) | Every fitted BOM line has an order code. 178 capacitors, 182 resistors and 15 hybrid capacitors and shunts fit their footprint, their value text and the voltage and loss at their place |
| [check_copper.py](check_copper.py) on the routed board | All 38 paths inside the limits. Highest: 7.0 A/mm in SW2 and CS_A, 5.7 A/mm in VSRC, 1.95 A in one via in GND. No lidar, radar or fan output hangs on a single via. R201 with its taps acts like 0.752 mOhm |
| [sim/run_sims.py](sim/run_sims.py) (ngspice, behavioural models) | All checks pass. 6 supply pulses in section 3.1, 4 load steps in section 3.2, 15 cases of the module peak at 6 battery voltages each in section 3.6, 4 load cases with a rising cable inductance and 6 module peaks with 4 µH in section 3.1 |
| [placement.py](placement.py) | 489 fitted parts, 21 not fitted. The placement file holds the fitted parts only |

Repeat the build and the checks. The Python needs numpy, scipy, numba, matplotlib and Pillow. KiCad 10 and ngspice must be installed:

```bash
cd hardware/roof_kit/electronics/tools
python -m kigen.build ../rk-pwr/rk_pwr.py --to out --reuse-route
cd ../rk-pwr
python placement.py
python order_notes.py          # after every build, because the build writes a new zip
python check_parts.py
python check_copper.py
python calc.py
python sim/run_sims.py
# only after a change of parts, nets or positions: build with --to place, route, then copy the new session to b.ses in the work folder
python route.py rk-pwr.kicad_pcb new.ses --revise rk-pwr.ses
```

## 14. Open items and assumptions

No full vendor datasheet could be opened during the design. Check these before boards are ordered, in this order:

| # | Item | Why it matters | What to check |
|---|---|---|---|
| 1 | Q1, Q2 IPB048N15N5LF safe operating area | The load dump result depends on it. Only one point (10.8 A at 56 V, 10 ms) was read | The full SOA chart at 1 ms and 10 ms, the hot derating, the behaviour of two linear FETs in parallel |
| 2 | U1 LTC4364-2 retry and timer | The restart delay is a simplification in the simulation | Timer currents over VDS, the cool-down count, the restart rule on the OV pin, the VCC, SOURCE and SENSE ratings against 67 V and -29 V |
| 3 | U3, U4 LM5176 | Main converter | The gain of the current sense amplifier (5, from memory), whether slope compensation lowers the peak current limit, the EN threshold and currents, the MODE table for 200k, the coupling of a 260 kHz clock into RT/SYNC through 220 pF |
| 4 | Loop stability | The loop is calculated with the values of item 3 | Vendor design tool or a loop measurement on the first board |
| 5 | U14 LM5069 power limit | The equation is from memory. With the 2 mOhm shunt the limiter works at 8.6 mV | The equation, the offset error at 8.6 mV, and the SOA of Q19 at 100 W for 10 ms |
| 6 | T5000 peak load | In the worst corners the bus restarts below 10.5 V, or below 12 V if the slope ramp lowers the peak limit (section 3.6) | Load step on the first board. T4000 kits pass every simulated corner from 9.5 V |
| 7 | 23.03 V lower limit of the bus | No margin at full load with all tolerances added | Accept, or trim R23 and R39 |
| 8 | PB9 and PB2 of U33 | PWR_EN is clamped at 5.1 V, above VDD | That PB9 is 5 V tolerant with the pull-ups off. PB2 has a Schottky clamp to +3V3 (D29) |
| 9 | U28, U29, U30 pull-ups and power-up state | The fault lines have no resistor pull-ups | Internal pull-ups of the PCAL6416A. All ports are inputs after power up, so the 22k pull-downs hold the switches off |
| 10 | U12, U16 to U25 TPS26600, U26 and U27 TPS26631 | Limits and monitor gains | Current limit equation, monitor gain, shutdown threshold with 3.3 V drive |
| 11 | U35 CPC1017N | Contact on J14 | LED current at temperature, contact rating against the circuit that uses it |
| 12 | Hybrid capacitors | Life at 85 °C inside the pod | Ripple derating and life for 3.9 A rms |
| 13 | J1, J101 stud terminals | 34 A at 9.5 V, two lugs on one stud | Current rating with two lugs, torque, vibration |
| 14 | D113 SMCJ40A and the restart of U3 and U4 | It is not known if the converters push the charge of the bus back into VIN_PWR when they restart. D113 is the insurance | The start into a charged output in the LM5176 datasheet, the clamp curve of D113 at 1 to 5 A, and the restart test in section 11, step 9 |
| 15 | D114 BAS416 | It keeps EN_UVLO below the 5.5 V of the LMV331 (MEM) and must not move the lockout | Leakage at 3.3 V and 85 °C, forward voltage at 0.2 to 0.4 mA |
| 16 | J8 105314-1112 | The code comes from distributor listings (EX) | The drawing of the 12-pin type: black, tin, pin 1, pegs |
| 17 | Board maker limits | 0.16 mm tracks and gaps on 70 µm copper, 0.5 / 0.25 mm vias | Ask the board maker before ordering. Some want 0.2 mm for this copper weight (MEM) |
| 18 | C12 to C15 and C40 to C43, CL32B475KCVZW6E, 4.7 µF 100 V X7R 1210 | One shop lists the code as obsolete, others as in stock (EX). The eight parts carry the ripple current of the converter inputs | Stock before the order. Second source: Murata GRM32DC72A475KE01L, 4.7 µF 100 V 1210, X7S (EX). X7S loses up to 22 % over temperature, X7R 15 %. Third: TDK C3225X7S2A475K200AB, X7S. The part may be 2.8 mm high at most |
| 19 | Order codes of the passives | Most resistor codes follow the coding rule of the maker and were not seen in a listing (column Origin of passives.csv) | Stock and exact code before ordering. First the parts for high voltage: C1, C2, C3, C7, R3, R4, R59, R146, R147, R160, R163, R164 |
| 20 | U36, the cut at 36.5 to 39.6 V | There is no simple test of U36 for every board yet. In a slow rise U1 acts first (section 11, step 12), so only the load dump test of step 19 shows U36 | A test for every board, for example a fast step of the battery voltage with TP7 on the scope |

Not done in this revision:

- No detailed thermal simulation of the FETs. Their temperatures in section 7 use an estimated 8 °C/W. The model of the whole board in the pod is coarse, about 5 °C.
- No EMC prediction. The input filter is sized by its corner frequency only. A common mode choke is not on the board.
- The firmware has not run on a chip.
- No bulk capacitor with 50 to 100 mOhm in series on VIN_PWR. It would damp the input filter and allow a longer battery cable. The free area beside the converters is 11.0 x 12.4 mm. A 10 mm capacitor needs 11.0 x 13.3 mm, and D113 stands there now. So the 4 µH limit of the cable in section 3.1 is a hard rule.
- No check of what is left of the ceramic capacitors at their voltage and temperature, beyond the values used in calc.py.
- The stop loop has one channel. It is not a safety function.

## 15. Differences from spec.yaml

None known. spec.yaml was brought in line with revision B on 2026-12-25: lidar connector 2x2, radar connector 2x6, position x 120 to 280 mm in the carrier frame, and two 8 AWG wires per pole all the way to the battery.

## 16. Changes after the design review

Only values changed in this step. Placement, nets and routing stayed the same. It was still revision A.

| Finding | Check | Change |
|---|---|---|
| Hiccup mode can stop the bus in a T5000 peak | Confirmed, and it was worse: with the hiccup off the 50 A limit of U1 still collapsed the input below 13.5 V | R19, R35 93.1k to 200k. R201 1 to 0.75 mOhm. C34, C61 10 to 100 nF. C70 10 to 100 nF |
| Overvoltage cut above 25.4 V over temperature | Confirmed | R56 191k to 189k. Statement about the sharing amplifier corrected |
| Undervoltage lockout lower than documented | Confirmed | R49 84.5k to 71.5k, R50 13.7k to 11.8k. All corners in section 3.2 |
| Cuts can lose their supply before the converters stop | Confirmed by calculation | R62 100k to 1M, R63 4.7k to 1k, C86 10 nF to 2.2 µF |
| calc.py printed twice the carrier monitor scale | Confirmed | calc.py corrected to 0.10 V/A |

The scale of the battery current monitor changed with R201, from 50 to 37.5 mV/A.

## 17. Revision B

Revision A was never ordered. Revision B follows the hardware audit. Every value below that is not marked comes from the board files.

| Finding | Revision A | Revision B |
|---|---|---|
| SYS-1, plugs that fit in the wrong place | J8 2x5 (105314-1110), the same as on RK-NET and RK-NAV. J5 to J7 1x2, the same as the cameras | J8 2x6 black (105314-1112), pins 1 to 5 supplies, 6 to 12 ground. J5 to J7 2x2 (105314-1104), pin 1 ground, pin 2 supply, 3 and 4 open. J6 and J7 stay unfitted |
| PWR-2, restart into a charged bus | nothing on VIN_PWR | D113 SMCJ40A at (92.25, 6.0), top. Restart test in section 11, step 9 |
| PWR-3, start input and leakage | R162 100k, R160 33k | R162 47k, R160 15k 1206 for high voltage. Levels in section 3.10 |
| EN_UVLO at the 37.7 V clamp level | up to 5.59 V on outputs rated 5.5 V | D114 BAS416 from EN_UVLO to +3V3S at (107.3, 65.0), top. The lockout levels stay |
| PI-3, single vias | 8 of 10 lidar, radar and fan outputs hung on one via | none. +V_LIDAR1 and 2 have no via in the way, +V_RADAR3 runs on F.Cu only (34 instead of 64 mm) |
| PI-1, sense taps of R201 | in the pour, 0.7 mm outside the pads, 0.782 mOhm (audit), 0.778 mOhm (check_copper.py) | at the inner pad corners, 0.752 mOhm (check_copper.py) |
| PI-4, tightest copper | hidden in the check | shown in section 6. The copper itself is unchanged |
| PWR-1, cable inductance | not looked at | limit of 4 µH, simulation in section 3.1, test in section 11, step 13. C301 is an unfitted place for one more bus capacitor at (59.95, 5.9) |
| PWR-4, PWR-5, PWR-7, SYS-3, SYS-4, SYS-10 | - | text only, sections 3.1, 4, 11 and 12.4 |

Compared with revision A, part by part and track by track:

- Added parts: C301 (not fitted), D113, D114. Removed parts: none.
- New type or value: J5, J6, J7, J8, R160, R162.
- Moved by the larger J5 to J7: C105, C108, C109, D9, Q21, R89 and R112, all on the bottom side. Every other part and all holes keep their place. Pin 1 of J5 to J7 is 2.5 mm further from the board edge. The mating faces are the same.
- Nets: none added, none removed, except the open pins 3 and 4 of J5 to J7. No other pin has changed its net.
- Copper: 59 of the 294 routed nets have a changed track or via. 85 % of the old track length and 1469 of 1594 vias are the same. Most changes are small signals around U16 to U25 that made room for the second vias.
- Pours: VIN_PWR (F.Cu and In2.Cu) has a new tab for D113, +23V5 (F.Cu and In2.Cu) a new tab for C301, with two small GND pours on their other pins. VPROT and VSNS_FE have a notch at the taps of R201. All other pours have the same outline.
- VBAT_RAW, VSRC, VCAR, SW, CS, VO, the feedback, compensation, gate drive and crystal nets are unchanged.
- Silkscreen: revision, the J8 text, and four labels moved to make room for the larger connectors.
- After the last check of revision B: the job file no longer asks for controlled impedance, and the order notes have point 9 for the assembler. Parts, nets, tracks, vias, holes and areas are the same as before, compared with a script.
