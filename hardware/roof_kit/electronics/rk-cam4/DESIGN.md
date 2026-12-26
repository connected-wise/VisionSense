# RK-CAM4 rev A: quad GMSL2 camera deserializer and the camera link

RK-CAM4 takes four automotive cameras over coax, powers them through the same coax and hands the video to the Jetson carrier as two
four-lane CSI-2 ports. Each kit has two identical boards. Board A serves cameras C0 to C3. Board B serves C4 and C5 and has two free inputs.

This document describes the board in the compact pod with six cameras. Positions, camera names and cables agree with `spec.yaml`.

Status: engineering release for a prototype. The board has not been built. The rule checks in section 14 passed. No electrical test has been done.

How to read the numbers. Each value has one of these marks where the origin matters:

| Mark | Meaning |
|---|---|
| D | From the design files of this board, of RK-CAR or of the Antmicro originals |
| S | Read in Linux source code, tag v7.4 unless noted |
| E | From a search excerpt of a datasheet or web page. The document itself was not opened. Check it before you rely on it |
| C | Calculated here |
| A | Assumed |

Source numbers in square brackets point to section 16.

## 1. Purpose and main data

| Item | Value | Mark |
|---|---|---|
| Camera inputs | 4 x GMSL2 on FAKRA code Z, 50 ohm, 3 or 6 Gbit/s | D |
| Video output | 2 x CSI-2 D-PHY, four lanes each, on one 50-way 0.5 mm FFC | D |
| Deserializer | U7, MAX96724GTN/VY+ | D |
| Camera supply | 12 V on each coax, four separate switches with a 362 mA limit, U9 MAX20087ATPA/VY+ | D, C |
| Board supply | 9 to 15 V on J1. The kit feeds 12 V from RK-PWR J3 (board A) or J4 (board B) | D |
| Board current at 12 V | Board A: 0.95 A with four 2.4 W cameras. Board B: 0.55 A with two. 1.71 A if all four outputs sit at the highest limit | C |
| Frame sync | 3.3 V logic on J7, 30 Hz, from RK-NET J8 (board A) or J9 (board B) | D |
| I2C | 3.3 V on the FFC. MAX96724 at 0x27, MAX20087 at 0x28 (7 bit) | D, E |
| Size | 75.0 x 60.0 mm outline, 4 layers, 1.6 mm, ENIG, 227 footprints, 184 parts fitted | D |

The PoC input range ends at 15 V, not at the 16 V that some cameras accept. The MAX20087 is specified for 3 to 15 V at its input [6] (E). The kit bus is regulated to 12 V, so this has no effect in the kit.

### Operation without a cabin unit

RK-CAM4 has no input from a cabin unit, the ignition or a stop loop (D, from the netlist). It runs when two things are present: 12 V on J1 from RK-PWR and the two FFC supplies from RK-CAR. Neither needs a cabin unit. An open stop loop
takes the 12 V away only if jumper JP3 on RK-PWR is closed. JP3 is open as built.

### What is ours and what is Antmicro's

| Block | Origin |
|---|---|
| MAX96724 circuit, straps, crystal, decoupling, GMSL2 inputs, ESD arrays, CSI-2 routing, FFC pinout | Antmicro, unchanged |
| PoC filters, buck converters, reverse polarity protection, I2C level shifter, buffers U1 and U2 | Antmicro. Three LED resistors, two enable divider resistors and four I2C resistors have new values. Four I2C resistors and the four spacers are not fitted. J1 and most capacitors have another order code, same value and size |
| Camera power protector U9 with its parts, four separate feeds, frame sync input J7 | Ours |
| Removed: 12 V boost converter, FFC 5 V limiter | Ours |

The upstream board is `gmsl-deserializer` 1.0.4 under Apache License 2.0. See [CHANGES.md](CHANGES.md) and [NOTICE](NOTICE).

## 2. Block diagram

```mermaid
flowchart LR
  CAM["4 x ISX031 camera<br/>MAX96717F or MAX9295"]
  subgraph B["RK-CAM4"]
    J2["J2 to J5<br/>FAKRA Z"]
    F["4 x PoC filter<br/>22 uH + 6.8 uH + 2 x 0.47 uH"]
    U9["U9 MAX20087<br/>4 x 362 mA, I2C 0x28"]
    U7["U7 MAX96724<br/>I2C 0x27"]
    U2["U2 buffer 1.8 V"]
    BK["U4 1.8 V, U5 1.2 V"]
    ID["F1, D1, Q2 + Q3<br/>fuse, clamp, ideal diode"]
    J6["J6 FFC 50"]
  end
  CAM -- "coax: video down, control up, 12 V up" --- J2
  J2 -- "100 nF" --> U7
  F -- "12 V" --> J2
  U9 --> F
  PWR["RK-PWR J3 or J4, 12 V"] --> ID
  ID --> U9
  ID --> BK
  BK --> U7
  U7 -- "2 x CSI-2, 4 lanes" --> J6
  J6 -- "I2C, 3.3 V, 5 V" --- U7
  J6 -- "3.3 V, I2C" --> U9
  NET["RK-NET J8 or J9, FSYNC"] --> U2
  U2 -- "MFP2, MFP3" --> U7
  J6 --> CAR["RK-CAR J11 (A) or J10 (B)<br/>3.3 V and 5 V come up with the carrier"]
```

## 3. Connectors

### J1, camera supply, Molex Nano-Fit 105430-1102

| Pin | Signal |
|---|---|
| 1 | +12 V, 9 to 15 V |
| 2 | GND |

Mating housing 105307-1202, rated 6.5 A per contact (E). The connector matches `cam_power` in the spec.

The contacts are **tin**. Upstream orders 105430-1202, the same header with gold contacts and the same dimensions (E, [19]). J3 and J4 of RK-PWR have tin contacts, and one cable has one kind of crimp contact. Use **tin crimp contacts** at both ends. Gold against tin wears under vibration. The name of the footprint in the board file still ends in 1202, its pads are the same.

### J2 to J5, cameras, TE 7-2287906-0, FAKRA code Z, 50 ohm

| Connector | Channel | MAX96724 link | MAX20087 output | Board A | Board B |
|---|---|---|---|---|---|
| J2 | A | A | OUT1 | C0 front wide | C4 rear wide |
| J3 | B | B | OUT2 | C1 front long range | C5 rear long range |
| J4 | C | C | OUT3 | C2 left | free |
| J5 | D | D | OUT4 | C3 right | free |

J4 and J5 of board B carry 12 V after power-up like every other output. Switch OUT3 and OUT4 of board B off in software and put caps on the two jacks.

Code Z and 50 ohm agree with excerpts from TE and a distributor [10].

### J6, carrier, Wuerth 68715014522, 50 ways, 0.5 mm, contacts on the bottom

Pin N of J6 goes to pin N of the carrier connector. The table was read from the netlists of this board and of RK-CAR (D). In each lane name the module lanes appear as RK-CAR names them.

| J6 pin | Signal here | J11 on RK-CAR (board A) | J10 on RK-CAR (board B) |
|---|---|---|---|
| 1, 2 | CSI0.D3 N, P | CAM0, CSI3_D1 | CAM2, CSI5_D1 |
| 3, 4 | CSI0.D2 N, P | CAM0, CSI3_D0 | CAM2, CSI5_D0 |
| 5, 6 | CSI0.D1 N, P | CAM0, CSI2_D1 | CAM2, CSI4_D1 |
| 7, 8 | CSI0.D0 N, P | CAM0, CSI2_D0 | CAM2, CSI4_D0 |
| 10, 11 | CSI0.CLK N, P | CAM0, CSI2_CLK | CAM2, CSI4_CLK |
| 19, 20 | CSI1.D3 N, P | CAM1, CSI1_D1 | CAM3, CSI7_D1 |
| 21, 22 | CSI1.D2 N, P | CAM1, CSI1_D0 | CAM3, CSI7_D0 |
| 23, 24 | CSI1.D1 N, P | CAM1, CSI0_D1 | CAM3, CSI6_D1 |
| 25, 26 | CSI1.D0 N, P | CAM1, CSI0_D0 | CAM3, CSI6_D0 |
| 28, 29 | CSI1.CLK N, P | CAM1, CSI0_CLK | CAM3, CSI6_CLK |
| 32 | Trigger to MFP0 and MFP1 | VSYNC_CAM0, GPIO45 | VSYNC_CAM2, GPIO47 |
| 34 | Open, R10 not fitted | VSYNC_CAM1, GPIO46 | VSYNC_CAM3, GPIO48 |
| 39, 40 | SDA, SCL through R11, R13 (0 ohm) | Mux U43 channel 0 | Mux U43 channel 2 |
| 41, 42 | Open, R12 and R14 not fitted | Mux U43 channel 1 | Mux U43 channel 3 |
| 47, 48 | 3.3 V in, switched on RK-CAR | CSIA_3V3 from U45 | CSIB_3V3 from U47 |
| 49, 50 | 5 V in, switched on RK-CAR | CSIA_5V from U44 | CSIB_5V from U46 |
| 9, 12, 15, 18, 27, 30, MP1, MP2 | GND | GND | GND |
| 13, 14, 16, 17, 31, 33, 35 to 38, 43 to 46 | Not connected | | |

The 3.3 V feeds U8, the logic of U9 and one LED. The 5 V only feeds LEDs. The FFC carries no camera power. Both supplies come up with the 3.3 V and 5 V of the carrier, without software (section 4).

Board B uses only CSI0 on carrier port CAM2. CSI1 on carrier port CAM3 has no camera in the pod.

### J7, frame sync input, JST SM04B-SRSS-TB

| Pin | Signal |
|---|---|
| 1 | FSYNC, 3.3 V logic |
| 2 | GND |
| 3 | GND |
| 4 | Not connected |

The same pinout is on RK-NET J8 and J9. The cable is one to one.

### FFC and board position in the pod

The two FFC connectors have the contacts on the board side. J6 is on the top face of RK-CAM4. J10 and J11 are on the bottom face of RK-CAR. The
cable must therefore have its **contacts on opposite sides** at the two ends. A cable with contacts on the same side does not make contact at one end.

The two boards need these positions, so that the connectors face each other. All numbers are carrier coordinates (C, from the board files of RK-CAM4 and RK-CAR).

| | Board A | Board B |
|---|---|---|
| Board x | -24 to 51 | 179.9 to 239.9 |
| Board y | 69.7 to 129.7 | -29 to 46 |
| Turned, seen from the top | no | 90 degrees clockwise |
| Centre of J6 | y = 103.72 | x = 205.88 |
| Centre of the carrier connector | J11, y = 103.71 | J10, x = 205.91 |
| Pin 1 of J6 and of the carrier connector | y = 115.97 and 115.96 | x = 193.63 and 193.66 |
| Gap between the two connectors | about 8.8 mm | about 7.6 mm |
| FAKRA jacks face | front of the car | right side of the car |

`board_layout_in_carrier_coords` in `spec.yaml` has the same positions, and the pod model reads them from there.

Cable: 50 ways, 0.5 mm pitch, contacts on opposite sides. Wuerth 687750050002 is a stock part of this kind, 50 mm long (E, [18]). About 42 mm of it stay outside the connectors (A). In the gap they form an arc about 19 mm high (C). The pod leaves 28 mm above
the board. A 30 mm cable made to order gives a flatter arc. The cable is not on this board's parts list. It belongs on the list of the kit, twice.

## 4. Power

```mermaid
flowchart LR
  J1["J1 12 V"] --> D1["D1 SMF4L15A clamp"] --> F1["F1 4 A"] --> Q["Q2 + Q3 ideal diode"] --> P12["+12V"]
  P12 --> U9["U9 MAX20087"] --> PoC["4 x PoC filter"]
  P12 --> U4["U4 AP62301"] --> V18["1.8 V: VDD18, VDDIO, U1, U2, U8"]
  P12 --> U5["U5 AP62301"] --> V12["1.2 V: VDD, VTERM"]
  U71["RK-CAR load switches, on with its 3.3 V. U71 P0 (A) or P1 (B) can switch them off"] -.-> FFC["FFC 3.3 V"] --> LOG["U9 logic and enable, U8 B side"]
  U71 -.-> FFC5["FFC 5 V"] --> LED["LEDs"]
```

| Load at 12 V | Current | Basis |
|---|---|---|
| Four cameras at 2.4 W | 0.80 A | C, camera power from the spec |
| U4 and U5 | 0.14 A | C: 0.725 A at 1.2 V and 0.325 A at 1.8 V (highest values, E), 85 % efficiency (A) |
| Three LEDs | 0.006 A | C |
| Sum, board A | 0.95 A, 11.4 W | C |
| Sum, board B with two cameras | 0.55 A, 6.6 W | C |
| All four outputs at the highest limit | 1.71 A | C: 4 x 391 mA + 0.14 A |

Coordination: the electronic fuse on RK-PWR limits at 2.64 A (D). It acts before F1 (4 A). F1 is the backup for a supply without a limiter.

Input faults:

- **Overvoltage.** D1 stands off 15 V, breaks down from 16.7 V and clamps at up to 24.4 V at full pulse current (E, [11]). U9 switches its outputs off above 16.5 V (E, [6]). Its absolute maximum at
  the input is 20 V in older datasheet copies and 26 V in a later one (E). Older U4 and U5 data end at 18 V recommended. A long surge above 18 V can damage the board. RK-PWR must keep the bus at 12 V.
- **Reverse polarity.** Q2 blocks. D1 conducts and the limiter on RK-PWR trips.
- **Undervoltage.** U4 and U5 stop at about 3.6 V (E). A 2.4 W camera draws 267 mA at 9 V, still below the lowest current limit (section 5).

### Switching the board on

Two supplies must be there: 12 V on J1 and the 3.3 V of the FFC. U9 needs the 3.3 V for its logic and its enable pin. U8 needs it for the carrier side of the I2C bus.

RK-CAR passes 3.3 V and 5 V to the FFC as soon as its own 3.3 V and 5 V are up. **No software is needed.** R165 and R174 (10 kohm to 3.3 V) are fitted on RK-CAR for this (change ECO-11 there). Software can still switch the supplies off.

| | Board A on J11 | Board B on J10 |
|---|---|---|
| Switches on RK-CAR | U45 (3.3 V), U44 (5 V) | U47 (3.3 V), U46 (5 V) |
| What holds them on | R165, 10 kohm to 3.3 V, against R166, 100 kohm to GND | R174, 10 kohm, against R175, 100 kohm |
| Output of the GPIO expander U71 on RK-CAR that can switch them off with a low | P0, net CSIA_PEN | P1, net CSIB_PEN |
| Fault flag, low is a fault | P2, net CSIA_FLG | P3, net CSIB_FLG |

The table was read from the RK-CAR netlist (D). U71 is a PCAL6408A on module bus I2C2 at address 0x20 (from rk-car/DESIGN.md). Its pins are inputs after reset (E, [17]), so it does not fight R165 and R174. The switches AP22615A turn on with a high level (E).
An unchanged Antmicro Thor baseboard has neither resistor. There P0 or P1 must be driven high first.

All four camera outputs switch on as soon as 12 V and 3.3 V are both there, because the enable bits of U9 are set after reset (E, [6]: CONFIG resets to 0x1F).

### Order of the supplies at start and shutdown

U7 is not switched by the 3.3 V of the FFC. R55 pulls its PWDNB pin up to the 1.8 V made on this board, so U7 runs whenever 12 V is on J1 (D). Its 20 CSI lines go straight to the module. A running RK-CAM4 can therefore drive the inputs of a module that has no supply.

| Rule | Who | Where |
|---|---|---|
| 12 V to J1 only after the module runs | RK-PWR firmware, EN_CAM0 and EN_CAM1 | `firmware/rk-pwr/src/pwr.c` waits for "ready" from the computer (read, not run on a board) |
| 12 V off before the carrier supply goes off, before CAR_OFF goes high | RK-PWR firmware | the same file, state CAR_CAM_OFF |
| 12 V off at once when CAR_PG is lost | RK-PWR firmware | the same file, `cameras_allowed` |
| CSI outputs off when streaming stops: clear bit 1 of register 0x040B | Driver | section 10 |
| 3.3 V of the FFC on before any access to U7 or U9, and on as long as the system runs | Driver, device tree | next paragraph |

**Leave the FFC supplies on.** The I2C pull-ups R390, R391, R171 and R392 on RK-CAR go to its fixed 3.3 V, not to the switched one (D, through R158 and R169). With the switch off, about 1.2 mA per line flows through them into the unpowered U8 and U9 (C). So do not use P0 and P1 to restart a camera. Clear the enable bit of that camera in U9, or let RK-PWR switch the 12 V of the board off and on.

On the bench without RK-PWR firmware: switch the 12 V of this board on after the module has started, and off before the module goes down.

### Capacitors

Beside U7 the board reaches about 79 °C at 70 °C air (C, `mechanical/pod/board_temperatures.py`). X5R parts end at 85 °C. The parts below end at 105 or 125 °C. Value and size are the same as upstream.

| Parts | Order code | Rated voltage, highest voltage | Upstream |
|---|---|---|---|
| C1, C17, C18, C61, C62, 10 µF 0603 on 12 V | KYOCERA AVX 06033W106MAT2A, X6S (E, [19]) | 25 V, 12 V. 24.4 V for the time of a surge | C1608X5R1E106M080AC, X5R |
| C21, C22, C24, C25, 22 µF 0402 at the outputs of U4 and U5 | GRM158C80G226ME01D, X6S (E, [19]) | 4 V, 1.8 V | GRM158R60J226ME01D. The upstream text said X6S, the R6 in the code means X5R |
| C36, C37, C38, C44, C54, C55, 10 µF 0402 at U7 | GRM155C80J106ME11D, X6S (E, [19]) | 6.3 V, 1.8 V | CC0402MRX5R5BB106, X5R |
| 29 x 0.1 µF 0402 | GRM155R71H104KE14D, X7R, 125 °C (E, [19]) | 50 V, 12 V | GRM155R61H104KE14D, X5R |

## 5. Power over coax

### Protector U9

| Property | Value | Mark |
|---|---|---|
| Limit setting | R88 = 60.4 kohm to ground. The table gives 25 kohm = 150 mA, 50 kohm = 300 mA, 100 kohm = 600 mA | D, E |
| Current limit | 362 mA nominal, 333 to 391 mA with the 8 % tolerance | C |
| Camera current | 200 mA at 12 V, 267 mA at 9 V, for 2.4 W | C |
| Margin | Lowest limit is 1.67 times the camera current at 12 V, 1.25 times at 9 V | C |
| Switch drop | 110 mV at 300 mA typical, about 0.37 ohm | E, C |
| Soft start | 0.5 ms | E |
| Output isolation | Up to 26 V short to battery | E |
| Fault behaviour | Output off, automatic retry | E |

The current limit covers cameras up to 4.0 W at 12 V. For a larger camera change R88. The upper end is 600 mA per output.

The switch-on current of a camera with large input capacitors can reach the limit during the soft start. The current limit then stretches the ramp. Check it with the chosen camera (section 13, step 5).

### Filter

Each feed runs through 22 uH, 6.8 uH and 2 x 0.47 uH in series. The three sizes cover the band from the control channel to 3 GHz one after the other. The parts are Antmicro's selection. 5.1 kohm resistors across the two large inductors damp the resonances.

| Inductor | Part | Saturation current | Highest DC resistance |
|---|---|---|---|
| 22 uH | Coilcraft MSS6132T-223MLC | 1.12 A (D) | 0.16 ohm (E) |
| 6.8 uH | Coilcraft 1210POC-682MRC | 1.0 A (D), 0.8 A at 125 C (E) | 0.24 ohm (E) |
| 0.47 uH, two in series | Coilcraft PFL1609-471MEW | 0.99 A (D) | 0.10 ohm each (E) |

These are the full order codes with tolerance and packing (E, [19]). Upstream gives only the first part of each code.

- **Current.** The highest limit of U9 is 391 mA. That is 49 % of the weakest saturation rating (C). The inductors stay in range even during a fault.
- **Voltage drop.** Filter 0.60 ohm plus switch 0.37 ohm give 0.97 ohm. The drop is 0.19 V at 200 mA and 0.26 V at 267 mA (C). The coax resistance comes on top.
- **Loading at low frequency.** 29.7 uH gives 374 ohm at 2 MHz. Across a 50 ohm line this costs 0.02 dB (C, without the parallel resistors and without DC bias).
- **Loading at 1.5 and 3 GHz.** No data was found for the whole chain. Measure it (section 15).

### ESD

D4 and D5 (PESD4USB5U-TTS) sit on the chip side of the 100 nF coupling capacitors (D). They never see the 12 V and carry no camera current. The coax side has no ESD clamp. Only the coupling capacitor,
the PoC chain, C64 to C67 and D21 to D24 stand between the jack and the board. Antmicro made that choice. A low-capacitance clamp for 12 V lines at the jack is an option for rev B.

## 6. Camera link

### Serializer side

| Camera family | Serializer | Link rate | PoC | Mark |
|---|---|---|---|---|
| Sensing SG3S-ISX031C-GMSL2F (baseline) | MAX96717F, address 0x40 | 3 Gbit/s only | 9 to 16 V, below 200 mA at 12 V | E [8] |
| Leopard LI-VENUS-ISX031 | MAX9295A or B | 6 Gbit/s | 8 to 17 V, 97 mA at 12 V | E |
| oToBrite oToCAM223 | MAX9295 | 6 Gbit/s | 6 to 12 V | E |

All three send 1920 x 1536 YUV422, 8 bit, processed inside the camera. The MAX96724 accepts both serializers.

**Rate trap.** Strap CFG1 starts the links at 6 Gbit/s. A camera with the MAX96717F only runs at 3 Gbit/s. It cannot lock until software sets the rate registers. So "no lock LED" right after power-up is normal with the baseline camera.

Straps on this board (D, meaning from the notes in the upstream schematic):

| Pin | Resistor | Result |
|---|---|---|
| CFG0 | R49, 10 kohm to GND | I2C address 0x4E in 8-bit form, 0x27 in 7-bit form |
| CFG1 | R51, 10 kohm to GND | Coax, GMSL2, 6 Gbit/s |

### Link budget

Analog Devices sets the highest insertion loss between the chips to 19.5 dB at 1.5 GHz for 3 Gbit/s and to 21 dB at 3 GHz for 6 Gbit/s (E, [3], [4]). Its hardware guide lists two complete coax links with connectors: 7 m with
7.58 dB and 11.31 dB, and 15.5 m with 13.13 dB and 18.79 dB, at 1.5 and 3 GHz (E, [4]). The cable type is not in the excerpt.

A straight line through these two points gives (C):

| | 1.5 GHz | 3 GHz |
|---|---|---|
| Loss per metre | 0.65 dB | 0.88 dB |
| Fixed part, boards and connectors | 3.0 dB | 5.2 dB |

The table adds 0.5 dB at 1.5 GHz and 1.0 dB at 3 GHz for one more connector pair, in case a camera lead needs a feed-through at its pocket in the pod (A).

| Coax length | Loss at 1.5 GHz | Margin at 3 Gbit/s | Loss at 3 GHz | Margin at 6 Gbit/s |
|---|---|---|---|---|
| 1 m | 4.2 dB | 15.3 dB | 7.0 dB | 14.0 dB |
| 2 m | 4.8 dB | 14.7 dB | 7.9 dB | 13.1 dB |
| 3 m | 5.5 dB | 14.0 dB | 8.8 dB | 12.2 dB |
| 5 m | 6.8 dB | 12.7 dB | 10.6 dB | 10.4 dB |
| 10 m | 10.0 dB | 9.5 dB | 15.0 dB | 6.0 dB |
| 15 m | 13.3 dB | 6.2 dB | 19.4 dB | 1.6 dB |

All six cameras sit in the pod with the boards. The straight distance from a jack to its camera is 87 mm (C2) to 366 mm (C4) (C, from the camera positions in `mechanical/pod/pod.py` and the board positions of section 3), so a routed lead stays below 1 m (A). Even a thin cable with
twice the loss per metre keeps 13 dB at 1 m and 6 Gbit/s (C). Loss is not the limit in this kit. Bad crimps, kinks and
water in a connector are. Analog Devices quotes a reach of 15 m at 6 Gbit/s and 20 m at 3 Gbit/s on 3.2 mm foam coax (E, [5]).

Rules for the harness:

- 50 ohm automotive coax specified to 3 GHz or more, FAKRA code Z on both ends.
- No splice. One panel feed-through at most.
- Bend radius as the cable maker asks, and never below 10 times the diameter for moving parts (A).

Part of the budget on this board, from the field simulation that Antmicro ships with the upstream project (`assets/si`, read here, not repeated):

| Net | Copper length | Return loss at 1.5 GHz | Return loss at 3 GHz |
|---|---|---|---|
| PoCA, jack J2 to capacitor | 38.9 mm | 21.9 dB | 19.7 dB |
| PoCB, J3 | 32.5 mm | 25.6 dB | 16.9 dB |
| PoCC, J4 | 32.7 mm | 19.2 dB | 23.0 dB |
| PoCD, J5 | 38.9 mm | 22.6 dB | 17.6 dB |

The simulated insertion loss scatters around 0 dB and even goes positive, so it says nothing about copper and laminate loss. Take the fixed part of the table above instead.

### Rate on the link

One camera: 1920 x 1536 x 30 x 16 bit = 1.416 Gbit/s of active video (C). Analog Devices advises to use no more than 5.2 Gbit/s of a 6 Gbit/s link (E, [5]). Scaled to 3 Gbit/s this is 2.6 Gbit/s (A), so one camera uses 54 % of it.

## 7. CSI-2 output

Two cameras share a four-lane port. They are told apart by the virtual channel. The six cameras use three of the four ports.

| Board | Links | Port | Carrier | Virtual channels |
|---|---|---|---|---|
| A | A, B: C0, C1 | CSI0 (MAX96724 port A) | J11 CAM0, module CSI2 + CSI3 | 0, 1 |
| A | C, D: C2, C3 | CSI1 (port B) | J11 CAM1, module CSI0 + CSI1 | 0, 1 |
| B | A, B: C4, C5 | CSI0 (port A) | J10 CAM2, module CSI4 + CSI5 | 0, 1 |
| B | C, D: free | CSI1 (port B), not used | J10 CAM3, module CSI6 + CSI7 | none |

Lane order and polarity are straight from the chip to the module on all 40 lines. Lane map 0xE4, no polarity inversion. Note that CAM0 lands on module bricks CSI2 and CSI3, and CAM1 on CSI0 and CSI1. The device tree must follow this order.

Data rate per port (C):

| | 1.5 Gbit/s per lane | 1.2 Gbit/s per lane |
|---|---|---|
| Raw rate, four lanes | 6.0 Gbit/s | 4.8 Gbit/s |
| Two cameras, active video | 2.831 Gbit/s, 0.708 Gbit/s per lane | same |
| Share of the raw rate | 47 % | 59 % |
| One line of 3840 bytes | 5.1 us | 6.4 us |
| 3072 lines of both cameras per frame time | 15.7 ms | 19.7 ms |
| Plus 1 us per line for low-power transitions and packet overhead (A) | 18.8 ms | 22.7 ms |
| Share of the 33.3 ms frame time | 56 % | 68 % |

Start at 1.2 Gbit/s and do not go above 1.5 Gbit/s per lane:

- Above 1.5 Gbit/s D-PHY needs deskew bursts. The Linux driver switches them on only above that rate (S, [1]).
- Developers report time-outs on Jetson Thor at 2.0 Gbit/s per lane with a MAX96724 that puts four of these cameras on one port. At 1.5 Gbit/s that setup lacks bandwidth (E, [9]). The two-plus-two split here avoids both problems.

Synchronous cameras send their lines at the same moment. The port must send two lines in the time of one camera line, so keep the port rate well above the sum of the camera rates.

Trace lengths, unchanged from upstream (C, from the board file):

| Port | Length of all ten lines | Spread in the port | Largest P to N difference |
|---|---|---|---|
| CSI0 | 64.21 to 64.32 mm | 0.11 mm | 0.08 mm |
| CSI1 | 52.11 to 52.28 mm | 0.17 mm | 0.13 mm |

0.17 mm is about 1 ps. The unit interval at 1.5 Gbit/s is 667 ps.

## 8. I2C addresses

The module bus I2C4 goes to the multiplexer U43 on RK-CAR (PI4MSD5V9548A, 0x70). Board A hangs on channel 0, board B on channel 2 (D). Both boards have the
same addresses and do **not** clash, because they are on different mux channels. The two boards can be built and stocked as one item.

**Rule:** use channel 0 for board A and channel 2 for board B, and never enable both at the same time. Channels 1 and 3 end at R12 and R14 of RK-CAM4, which are not fitted. Put no device nodes on them.

| Device | 7-bit address | Where |
|---|---|---|
| MAX96724, U7 | 0x27 | Behind level shifter U8 (1.8 V side) |
| MAX20087, U9 | 0x28 | On the 3.3 V side. ADDR to GND (E for the value) |
| Multiplexer U43 | 0x70 | RK-CAR |
| Serializer, native | 0x40 | In each camera, all four the same (E) |
| Camera control, native | 0x5D in the Sensing overlay for Thor, 0x1A in the Sensing datasheet | E. Read it from the camera you buy |
| Camera EEPROM, native | 0x51 | E |

The cameras answer at the same native addresses. The driver gives each one an alias. The device tree [rk-cam4.dtsi](../../software/linux/dt/rk-cam4.dtsi) uses the values for C0 to C5:

| Camera | Board, link | Serializer | Camera control | EEPROM |
|---|---|---|---|---|
| C0 | A, A | 0x41 | 0x11 | 0x61 |
| C1 | A, B | 0x42 | 0x12 | 0x62 |
| C2 | A, C | 0x43 | 0x13 | 0x63 |
| C3 | A, D | 0x44 | 0x14 | 0x64 |
| C4 | B, A | 0x45 | 0x15 | 0x65 |
| C5 | B, B | 0x46 | 0x16 | 0x66 |
| free | B, C | 0x47 | 0x17 | 0x67 |
| free | B, D | 0x48 | 0x18 | 0x68 |

No alias collides with 0x27, 0x28, 0x40 or 0x70 (C).

How an alias is made: enable one link only, write the new address to serializer register 0x0000, then set the translation pairs of the serializer: source (alias) in 0x0042 and 0x0044, destination (native) in 0x0043 and 0x0045 (S, [2]). Then enable the next link.

### Levels on the bus

There is no buffer between the module and U7:

U7, R66, U8, R11, FFC, U43 on RK-CAR, module (SDA; for SCL read R67 and R13)

U8 and U43 are switches. A chip that pulls the line low must sink the current of every pull-up on the line, and every resistor in the path lifts the low level at the far end. The module accepts up to 0.36 V as low (0.2 x 1.8 V, E [14]).

| Pull-up | Value | Fitted | Mark |
|---|---|---|---|
| On the module, I2C4 to 1.8 V | 1 kohm | | E [14], sources do not agree |
| RK-CAR, each mux channel to 3.3 V: R391, R390 (board A), R171, R392 (board B) | 2.2 kohm | yes | D |
| Inside U8, on each side to its own supply | 10 kohm | | E [15] |
| Inside U7, to 1.8 V | 40 kohm | | E [3] |
| R58, R59 on this board to 1.8 V | 2.2 kohm | **no** | D |
| R61, R63 on this board to 3.3 V | 2.2 kohm | no, as upstream | D |

`scripts/check_i2c_level.py` solves the bus as a resistor network with the fitted values of the netlist (C):

| | As built | With the upstream values |
|---|---|---|
| U7 pulls low, level at the module | **0.22 V** | 0.86 V |
| Same, if the module has no pull-up | 0.10 V | 0.64 V |
| U9 pulls low, level at the module | 0.14 V | 0.45 V |
| Module pulls low, level at U7 (limit 0.54 V, A) | 0.15 V | 0.48 V |
| Current that U7 sinks | 3.5 mA | 4.2 mA |
| U7 pulls low, every part at its limit at the same time | 0.53 V | 1.10 V |

The first five rows use 30 ohm in the chip that pulls (A), 25 ohm in U8 (A) and 20 ohm in U43. The last row uses 100 ohm, 50 ohm (A) and 70 ohm. 100 ohm follows from 0.4 V at 4 mA (E, [3]). 20 and 70 ohm are the 1.8 V row of the sister part PI4MSD5V9544A (E, [16]).

What was changed against upstream:

- R11, R13, R66 and R67 are 0 ohm. They were 100 ohm.
- R12 and R14 are not fitted. They tied the second mux channel to the same bus, and its pull-up added 1.5 mA.
- R58 and R59 are not fitted. With them U7 would have to sink up to 4.7 mA, more than the 4 mA at which its datasheet promises 0.4 V. Without them it is at most 3.9 mA. U7 needs a pull-up outside the chip (E, [3]), and the 10 kohm in U8 is one.

The typical case meets the limit with 0.14 V to spare. The case with every part at its limit does not. No part on this board can change that, because 1.8 mA come from the module and 1.5 mA from RK-CAR. If the scope shows more than 0.30 V in step 4 of section 13, take R391 and R390 (board A) or R171 and R392 (board B)
off RK-CAR. That gives 0.15 V in the typical case and 0.38 V with every part at its limit (C).

Rise time, 30 % to 70 %: 0.23 us on the 3.3 V side with 150 pF, 0.20 us on the 1.8 V side with 30 pF (C, capacitance A, without the edge boosters of U8). The I2C limit is 1 us at 100 kHz and 0.3 us at 400 kHz. Run the bus at 100 kHz first, and at 400 kHz only after a check of levels and edges.

## 9. Frame sync

Path: RK-NAV timer, RS-422, RK-NET buffer, J7, R83, U2 (3.3 V in, 1.8 V out), MFP2 and MFP3 of the MAX96724, GMSL2 reverse channel, serializer pin MFP7, sensor trigger.

| Item | Value | Mark |
|---|---|---|
| Rate | 30 Hz, 33.33 ms, locked to PPS | spec |
| Input level at J7 | 3.3 V. R83 with R84 gives 3.27 V at U2 | C |
| Threshold of U2 at 1.8 V supply | High from 1.1 V, low below 0.5 V, input tolerant to 5.5 V | E [12] |
| Idle state | Low, R84 10 kohm | D |
| Delay from deserializer to serializer | 15 us fixed with compensation, 6 us and variable without | E [3], [7] |
| Pulse | Active high, 1 ms wide | A. The camera datasheet decides |
| Allowed error camera to UTC | 50 us | spec |

Use delay compensation on both ends. The delay is then the same on all links and constant, and the timestamp code can subtract 15 us. RK-NAV and RK-NET add well below 1 us (A). One excerpt gives 350 us for a GPIO delay in another mode. Measure the delay on the bench (section 13, step 8).

The image sensor has a rolling shutter. The trigger fixes the start of the frame. Each row has its own exposure time, and the time model must include it.

Alternatives on the board: the carrier line J6 pin 32 still reaches MFP0 and MFP1 through R9 and U1. Leave the carrier GPIO as an input. Fit R8 (200 ohm) to feed the J7 signal to MFP0 and MFP1 as well, and **remove R9 first**. Fit R10 only if J7 is not in use.

MFP pins:

| Pin | Use |
|---|---|
| MFP0, MFP1 | Carrier trigger, J6 pin 32, through U1 and R2, R3 |
| MFP2, MFP3 | Frame sync from J7 through U2 and R5, R6 |
| MFP4 | Lock output, drives LED D14 through Q6, TP1 |
| MFP5 | TP2 |
| MFP6 | Strap CFG1 at power-up |
| MFP7, MFP8 | Second I2C port, TP3 and TP4. R68 and R69 not fitted |

## 10. Driver situation

| Option | State | Fit for RK-CAM4 |
|---|---|---|
| Mainline Linux, `drivers/media/i2c/maxim-serdes` | In v7.4, not in v7.3 (S). Supports MAX96712 and MAX96724, and as serializers MAX9295A, MAX96717, MAX96717F and MAX96793 | Right chips, I2C aliases, one supply per port. Needs a backport to the kernel of JetPack 7.2 and a connection to NVIDIA's capture driver |
| Sensing package for Jetson Thor | Has a binary driver for the ISX031 cameras | Supports only the MAX96712 on Sensing's own board (project research). Needs source code from Sensing, or a register table for the MAX96724 |
| NVIDIA | A forum answer says there is no MAX96724 driver from NVIDIA (E) | None |

Gaps to close in either case:

1. **Frame sync.** The mainline deserializer driver has no GPIO forwarding (S). The serializer driver has it. A patch or a register table is needed.
2. **Camera power.** The mainline `max20086` driver supports the MAX20087 only as four on/off regulators. It turns the interrupts off and reads neither current nor faults (S). Read the registers from user space or extend the driver.
3. **Camera control.** The ISX031 module needs its own driver for trigger mode and start.

### Supplies in the device tree

The FFC supplies of section 4 are on without software. Put them in the device tree all the same. Then nothing else can switch them off, and U9 and U7 find their supply. Outline for board A. It has not been compiled or run:

```dts
csia_3v3: regulator-csia {
    compatible = "regulator-fixed";
    regulator-name = "csia_3v3";
    regulator-min-microvolt = <3300000>;
    regulator-max-microvolt = <3300000>;
    gpio = <&u71 0 GPIO_ACTIVE_HIGH>;    /* PCAL6408A on RK-CAR, P0. Board B: P1 */
    enable-active-high;
    startup-delay-us = <20000>;
    regulator-boot-on;
    regulator-always-on;
};
```

- The MAX20087 node takes `vdd-supply = <&csia_3v3>` and the 12 V bus as `in-supply`.
- The MAX96724 node takes the four outputs of the MAX20087 as `port0-poc-supply` to `port3-poc-supply`. It has no property for its own supply, so these links are what puts it after the 3.3 V.
- `regulator-boot-on` tells the driver that the supply is on already. Without it the driver drives the pin low for a moment when it starts, and the cameras lose their power (A).
- `regulator-always-on` is needed, because the MAX20087 driver only asks for its 12 V input and never for the 3.3 V (S, [2]).
- A vendor driver without regulator support still works, because the 3.3 V is on without U71.

### Register outline for the MAX96724

Addresses and bits come from the mainline driver [1] unless marked E. The values for this board are worked out from those definitions (C). They have **not** run on hardware. Check them against the user guide [3].

| Step | Register | Value | Meaning |
|---|---|---|---|
| 1 | 0x0013 | set bit 6 | Reset all, then poll until 0x0000 answers |
| 2 | 0x040B | clear bit 1 | CSI-2 output off during set-up |
| 3 | 0x0010, 0x0011 | 0x11, 0x11 | Links A to D at 3 Gbit/s. 0x22 for 6 Gbit/s |
| 4 | 0x0006 [3:0] | one bit at a time | Enable one link for the address change of section 8, at the end 0xF |
| 5 | 0x0018 [3:0] | bit per link | One-shot link reset after a rate change |
| 6 | 0x001A, 0x000A, 0x000B, 0x000C | read bit 3 | Lock of links A, B, C, D |
| 7 | 0x00F0, 0x00F1 | 0x40, 0xC8 | Pipes 0 to 3 take links A to D |
| 8 | 0x00F4 | 0x1F | Pipes 0 to 3 on, any stream |
| 9 | 0x08A0 | 0x04 | Two ports with four lanes |
| 10 | 0x08A3, 0x08A4 | 0xE4, 0xE4 | Straight lane order |
| 11 | 0x08A5, 0x08A6 | 0x00, 0x00 | No polarity inversion |
| 12 | 0x094A, 0x098A | bits [7:6] = 11 | Four data lanes on controllers 1 and 2 |
| 13 | 0x1D00, 0x1E00 | clear reset bit | DPLL of PHY 1 and 2 in reset |
| 14 | 0x0418, 0x041B | 0x2F, or 0x2C | 1.5 Gbit/s, or 1.2 Gbit/s per lane |
| 15 | 0x1D00, 0x1E00 | set reset bit | DPLL running |
| 16 | table below | | Virtual channels |
| 17 | 0x08A2 [7:4] | 0xF | PHYs on |
| 18 | 0x040B | set bit 1 | CSI-2 output on, only while the module receives |

**When streaming stops**, clear bit 1 of 0x040B again, on both boards, and before the module goes to sleep or shuts down (section 4). Check that the driver does it.

Virtual channel map, YUV422 8 bit (data type 0x1E) plus frame start and frame end:

| Pipe | Enable | Source and destination pairs from | Pairs | Controller |
|---|---|---|---|---|
| 0, link A | 0x090B = 0x07 | 0x090D | 1E to 1E, 00 to 00, 01 to 01 | 0x092D = 0x15, port A |
| 1, link B | 0x094B = 0x07 | 0x094D | 1E to 5E, 00 to 40, 01 to 41 | 0x096D = 0x15, port A |
| 2, link C | 0x098B = 0x07 | 0x098D | 1E to 1E, 00 to 00, 01 to 01 | 0x09AD = 0x2A, port B |
| 3, link D | 0x09CB = 0x07 | 0x09CD | 1E to 5E, 00 to 40, 01 to 41 | 0x09ED = 0x2A, port B |

Frame sync forwarding:

| Side | Register | Value | Meaning |
|---|---|---|---|
| Serializer first | 0x02D3 (pin MFP7) | bit 2 = 1, bit 0 = 0 | Receive from the link, output driver on (S, [2]) |
| Serializer | 0x02D5 [4:0] | 1 | Receive ID 1 (S) |
| Serializer | 0x0031 | same value as in the deserializer | Reverse delay compensation (E, [7]) |
| Deserializer | 0x04A0 | 0x08 | Internal sync generator off, external pin (E, [3]) |
| Deserializer | 0x0306 (pin MFP2) | 0x83, with compensation 0xA3 | Send the pin over the links. 0x83 is E [3]. Bit 5 as compensation is taken from the same layout in the serializer (S), so check it |
| Deserializer | 0x0307 | 0xA1 | Transmit ID 1, links A to D (E, [3]) |

**Board B in the pod** has only links A and B. End step 4 with 0x3, write 0x13 in step 8, set only pipes 0 and 1 in the table above and leave port B off (C, from the definitions in the tables). Set CONFIG of U9 to 0x23 instead of 0x2F.

Test pattern without a camera: the generator starts at 0x1050 (S). Use it to prove the CSI-2 path first.

### Registers of the MAX20087

| Register | Content | Mark |
|---|---|---|
| 0x00 MASK | Interrupt mask | S |
| 0x01 CONFIG | [3:0] outputs 1 to 4 on, [4] CLR, [5] continuous conversion, [7:6] ADC input. Reset value 0x1F | S, E |
| 0x02 ID | Bits [5:4] = 10 for the MAX20087 | S, E |
| 0x03 STAT1, 0x04 STAT2_L, 0x05 STAT2_H | Input too low or too high, limit resistor fault, overcurrent and output faults per channel | S, E |
| 0x06 to 0x09 ADC1 to ADC4 | Currents with 3 mA per step, or voltages with 70 mV per step for the outputs and the input | S, E |

- 0x2F in CONFIG: all outputs on, faults latched until read, current of every channel converted all the time (C from E).
- 0x6F: the same with output voltages.
- The interrupt pin only goes to TP30. Poll the status registers, for example once per second.

A healthy 2.4 W camera at 12 V reads about 67 steps (C). An open coax reads 0 to 1 step.

## 11. Layout rules

| Net class | Track | Gap | Target | Layers |
|---|---|---|---|---|
| 50Ohm-se_GMSL | 0.187 mm | 0.125 mm clearance | 50 ohm | Outer layer over ground |
| 90Ohm-diff_CSI | 0.155 mm | 0.125 mm | 90 ohm differential | Outer layers over ground |
| Default | 0.125 mm minimum | 0.125 mm | | |

Stackup, from the board file (D): 35 um copper, 0.12 mm prepreg, 1.2 mm core, 0.12 mm prepreg, relative permittivity 4.5, 1.6 mm total. A 0.187 mm line over 0.12 mm gives 48.6 ohm with the IPC formula (C).
Do **not** use the file `assets/stackup.csv` of the upstream project. It lists 0.474 mm dielectrics and does not match the board.

**Holes in solder pads.** 32 of the 376 vias sit in the solder pads of U7, U9, J1, J6 and U4 (D). Upstream leaves them open. The 14 holes under U7 hold 2.2 mm³, and the paste on that pad leaves about 0.6 mm³ of solder with a 0.12 mm stencil (C). Open holes could take the solder away from the chip. So the order asks for filled and capped holes. Copper, holes and mask are the ones of upstream.

**Order notes.** The gerber zip holds these notes for the board maker as plain text. They are the file [order-notes.txt](order-notes.txt). [scripts/order_notes.py](scripts/order_notes.py) compares them with the board file, the drill file and the job file:

```text
RK-CAM4 rev A, notes for the board maker. Please confirm every point before production.

1. Board: 75 x 60 mm, 4 layers, 1.6 mm, tolerance 10 %, ENIG, black mask, white print. Layer order and dielectrics stand in
   rk-cam4-job.gbrjob. Finished copper 35 um on all four layers, inner layers too.
2. Fill all 376 holes of 0.35 mm (T1 in rk-cam4-PTH.drl): resin filled, copper capped and plated flat, IPC-4761 type VII. 32 of them open
   into solder pads: 14 under U7, 8 under J6, 5 under U9, 4 under J1 and 1 at U4. An open or only tented hole there is not allowed.
   Pad 0.60 mm, ring 0.125 mm.
3. Do not fill the plated holes of 1.45 mm (T2, 16 holes) and 3.70 mm (T3, 4 holes). There are no other holes.
4. Smallest track 0.125 mm, smallest gap 0.125 mm.
5. Controlled impedance, 10 %. The widths and gaps are the ones in the data. The maker may adjust the width to reach the target.
     50 ohm single, F.Cu               0.187 to 0.20 mm wide              reference In1
     90 ohm differential, F.Cu, B.Cu   0.155 mm wide, 0.125 mm gap        reference In1 and In2
   Keep the planes under these lines whole. Send the stackup and the impedance report with the boards.
6. The planes on In1 and In2 end 0.125 mm from the board edge, some ground vias 0.18 mm. You may cut the planes back to 0.2 mm.
7. Panel: a frame of 5 mm with tooling holes and three fiducials on both sides. The board has parts on both sides and no fiducials of its
   own. Agree the frame with the assembler. Routed edges, no V-cut.
8. Electrical test of every board against the netlist in the gerber attributes.

If the drawing data or the job file say something else, these notes count. Ask before you change anything.
```

Rules for later changes:

- The GMSL2 and CSI-2 copper, its vias and keepouts are locked. `scripts/verify_copper.py` fails if they differ from upstream.
- No new copper within 0.5 mm of these lines, and no cut in the planes within 1 mm to each side.
- PoC inductors stay in the order 0.47 uH, 0.47 uH, 6.8 uH, 22 uH from the jack. The first pad sits on the coax line without a stub.
- The feed from U9 to each filter is 0.5 mm wide or more on outer layers, with short 0.3 mm necks at the chip. It carries at most 0.39 A.

## 12. Mechanical data and test points

Origin is the top left corner of the board seen from the top, x to the right, y down. FAKRA jacks are at the top edge, the FFC is at the right edge.

| Feature | x, mm | y, mm |
|---|---|---|
| H1 | 68.87 | 53.91 |
| H2 | 68.87 | 6.91 |
| H3 | 5.00 | 5.00 |
| H4 | 7.87 | 53.91 |
| J2, J3, J4, J5 centre lines | 13.79, 25.28, 36.78, 48.28 | top edge |
| J1 centre | 60.01 | top edge |
| J7 centre | right edge | 13.69 |
| J6 centre | right edge | 34.02 |

The holes are 3.7 mm wide with a bare ground pad of 6.0 mm on both faces. Upstream solders steel spacers to the bottom (H1 to H4, Wuerth 9774060151R, 6 mm high). **They are not fitted here.** They do not work for board A: H1 and H2 sit above the edge of RK-NET, and the top of RK-NET is only 10.1 mm
below the bottom of RK-CAM4. After 6 mm of spacer and a 2 mm shelf, 2.1 mm are left for a screw head from below. RK-NET also blocks a post from the floor of the pod.

Mounting in the pod, the same for both boards:

| Item | Value | Mark |
|---|---|---|
| Screw | M3 x 6 from the top, through the board | A |
| Head or washer | 7.0 mm wide at most. The nearest pad is 4.34 mm from the centre of H1 (GND), the nearest pad on another net 4.95 mm from H4 | C |
| Support | 4 mm standoff with M3 thread, 6 mm wide, on a 2 mm shelf | A |
| Room between shelf and RK-NET, board A | 10.1 - 4 - 2 = 4.1 mm | C |
| RK-NET parts below H1 and H2 of board A | Chips and small capacitors, and the mounting screw H1 of RK-NET 4.6 mm beside H2. Its head must be lower than 4 mm | C |

- Fit RK-NET before the shelf of board A. The shelf covers its screw.
- An M3 x 6 screw reaches 4.4 mm into standoff and shelf and does not come out below. M3 x 8 would stick out by 0.4 mm (C).
- The solder pins of J2 to J5 stick out at the bottom. Keep the shelf open there, or check their length against the 4 mm.
- The solder paste openings of the spacers are removed, so that the pads stay flat under the standoffs.

Position of the holes in the pod, from the board positions of section 3 (C). Kit frame: x forward, y left, `x_kit = 97 - y_carrier`, `y_kit = 157 - x_carrier`.

| Hole | Board A, kit x, y | Board B, kit x, y |
|---|---|---|
| H1 | -26.6, 112.1 | 57.1, -29.0 |
| H2 | 20.4, 112.1 | 57.1, -76.0 |
| H3 | 22.3, 176.0 | 121.0, -77.9 |
| H4 | -26.6, 173.1 | 118.1, -29.0 |

All mounting holes connect to GND.

Test points:

| Point | Signal | Expected |
|---|---|---|
| TP6, TP22 | Input before the fuse | 12 V |
| TP9, TP21 | After the fuse | 12 V |
| TP10, TP20 | +12V after the ideal diode | 12 V |
| TP13, TP17 | Output of U4 | 1.79 V (C) |
| TP14, TP16 | Output of U5 | 1.20 V (C) |
| TP28, TP27 | 1.8 V and 1.2 V after the 0 ohm links R40 and R41 | same |
| TP8 | FFC 3.3 V | 3.3 V |
| TP7, TP23 | FFC 5 V | 5 V |
| TP24, TP25 | SDA, SCL at the MAX96724 | 1.8 V idle |
| TP29 | Enable of U9. At GND all cameras are off | 3.3 V |
| TP30 | Interrupt of U9, active low | 3.3 V |
| TP1 | MFP4, lock | 1.8 V when locked (A) |
| TP2, TP3, TP4 | MFP5, MFP7, MFP8 | |
| TP5, TP15, TP26 | GND | |

LEDs at the bottom edge: DC_UNF (D2), DC_IN (D15), 12V (D17), 1V8_OUT (D20), 1V2_OUT (D19), 5V_FFC (D13), 3V3_FFC (D12), LOCK (D14). D14, D19 and D20 need the 5 V of the FFC. Without the FFC, or with the carrier off, only the three 12 V LEDs light.

## 13. Bring-up

Needed: bench supply with current limit, multimeter, 200 MHz oscilloscope, one camera with a 1 m coax, RK-CAR or an Antmicro Thor baseboard, FFC with contacts on opposite sides.

1. **Look.** The label on the reel or bag of J1 must read 105430-1102 (tin). Check pin 1 of U7, U9, U8, Q2 and the direction of D1 and D21 to D24. H1 to H4, R8, R10, R12, R14, R18, R48, R50, R58, R59, R61, R63, R68 and R69 must be empty.
2. **Resistance, power off.** TP10, TP13, TP14 and TP8 to GND: no short. Centre pin of J2 to J5 to GND: no short.
3. **12 V only.** J1, limit 0.2 A, no FFC, no camera. LEDs DC_UNF, DC_IN and 12V light. Measure 1.79 V at TP13 and 1.20 V at TP14, both within 3 %. The jacks J2 to J5 carry no voltage, because U9 has no logic supply.
4. **Carrier, no camera.** Power off. Fit the FFC. Start the carrier first, then switch the 12 V of J1 on (section 4).
   - **FFC supplies.** All eight LEDs except LOCK light without any command. TP8 shows 3.3 V, TP7 5 V. If only the three 12 V LEDs light, check R165 (board A) or R174 (board B) on RK-CAR and the fault flag of the switches.
     On an unchanged Antmicro baseboard switch them on by hand, on module bus I2C2: `i2cset -y <bus> 0x20 0x01 0x03`, then `i2cset -y <bus> 0x20 0x03 0xFC` for both boards. The first command writes the output register, the second makes P0 and P1 outputs (register numbers A, the common layout of this chip family).
   - **Find the chips.** Enable mux channel 0 (J11) or 2 (J10). `i2cdetect` must show 0x27 and 0x28. Read register 0x02 of U9 and check the ID bits. If 0x27 is missing, look at TP24, TP25 and at the 1.8 V.
   - **I2C levels.** Read a register of U7 in a loop at 100 kHz. Put the scope on pad 2 of R162 (SDA) and R163 (SCL) on RK-CAR, the module side of the mux. The low of the ACK bit and of the read data comes from U7. It must be below 0.36 V, the target is below 0.30 V. Repeat with a read from U9.
     At TP24 and TP25 the low that the module drives must be below 0.54 V. The rise time must be below 1 us, and below 0.3 us before you go to 400 kHz. If a low is too high, see section 8.
   - **Camera outputs.** The four jacks now carry 12 V, because the outputs are on after reset. Hold TP29 at GND: all four go to 0 V.
5. **Camera power.** Limit 0.6 A on J1. Set CONFIG of U9 to 0x20 (all off). Check for 0 V at J2, then fit one camera there. Set CONFIG to 0x21. Record the current at switch-on with a probe, then the ADC1 reading. Below 200 mA at 12 V is right for the baseline camera.
6. **Short test, without a camera.** Limit 0.6 A: the board takes 0.14 A and the shorted output up to 0.39 A (C). Put 10 ohm, 20 W across the centre and shield of a FAKRA lead on one port at a time. The output must limit at 333 to 391 mA, report overcurrent for that channel only, and the other three stay at 12 V. Repeat with a hard short.
7. **Link and video.** Limit 1.2 A, enough for four cameras (0.95 A, C). Set 3 Gbit/s, reset the link, read the lock bit. Then run the pattern generator and prove the CSI-2 path. Then the camera. Read the error counters of the link and the capture driver for 10 minutes: zero errors. Then two cameras per port, then four.
8. **Frame sync.** Feed 30 Hz at J7. Compare J7 pin 1 with the serializer pin or with the frame start on CSI-2. Record delay and jitter on all links. Enter the delay in the time model.
9. **Heat.** Run four cameras for one hour in the closed pod at the highest inside temperature. Measure the case of U7, U9, U4 and L1 to L4.
10. **Second board.** Repeat 4 to 8 on J10 with C4 and C5. Then run both boards.
11. **Stop and shutdown.** Stop the stream and read 0x040B: bit 1 must be 0, and the CSI lines must be quiet. Then shut the system down with RK-PWR. A scope on TP10 of RK-CAM4 and on the carrier supply must show the 12 V go off first. Pull the FFC only with everything off.

If a link does not lock: check the rate first (3 or 6 Gbit/s), then the coax with a second cable, then the 12 V at the camera end.

## 14. Verification

These are checks by scripts on the design files. They replace no measurement. Command:

`python3 scripts/build.py`

It rebuilds the whole board from the untouched upstream files, runs all checks and writes the fabrication files. It takes about a minute. Results are in [build-report.json](build-report.json).

| Check | Result |
|---|---|
| Electrical rule check | 0 errors, 5 warnings: 4 x two names on one net (`PoCx` and `SIOxP`), 1 x local and global label with one name. All five are in the upstream drawing |
| Design rule check | 0 errors, 5 warnings: silkscreen overlaps in the LED legend. Upstream has the same five and excluded them |
| Unrouted connections | 0 |
| Schematic parity | 0 differences |
| Netlist against upstream | 205 kept parts, 548 pins compared, 16 pins on new nets, all expected. 54 parts with another value text or value, 41 of them from the order codes of 2026-12-25, 9 parts not fitted any more, all expected |
| I2C low level at the module (`scripts/check_i2c_level.py`) | 0.22 V when U7 pulls, 0.14 V when U9 pulls, typical, limit 0.36 V. The build fails above the limit. With every part at its limit 0.53 V, reported only |
| Placement file against BOM | 184 parts in the placement file, the same 184 fitted parts in the BOM, no unfitted part and no test point. The build fails if they differ |
| GMSL2 and CSI-2 copper against upstream | 1162 tracks, 40 vias, 84 pads, 72 keepouts: 0 lost, 0 new |
| Reference planes under these tracks | 946.89 mm2 on In1 and 468.45 mm2 on In2, both unchanged |
| New copper within 0.5 mm of these tracks | None |
| Net classes, assignments, rules | 3, 32 and 19, all equal to upstream |
| Board of 2026-12-25 against the board of 2026-12-23, checked once with a separate script | 2760 tracks and vias, 646 pads, 227 positions and 15 copper areas identical. Copper, mask, paste, silkscreen and drill files have the same content |
| Marking of the vias as filled and capped, checked once with a separate script against the board before it | All parts, pads, tracks, vias and copper areas identical, and every line, flash and area in the gerber files too |
| Order notes (`scripts/order_notes.py`) | All 10 checks pass. DESIGN.md, order notes, board file, drill file and job file agree |
| Board file | 2.3 MB |

Rules that are switched off. The upstream project ignores these, and we kept that:

- Design rule check: footprint filter mismatch, footprint type mismatch.
- Electrical rule check: footprint filter, four-way junction, pin to pin, missing simulation model, single global label.

A separate run of the electrical rule check with every rule switched on found no pin-to-pin conflict. It added only notes on four-way junctions, footprint filters and library links. That run was made by hand on a copy and is not part of the script.

Fabrication files in `fab/`: `rk-cam4-gerbers.zip` (gerbers, drill files and order notes), `rk-cam4-order-notes.txt`, `rk-cam4-placement.csv`, `rk-cam4-bom.csv` (49 lines, each with manufacturer and part number, column "Fitted" says no for H1 to H4, R10, R12, R14, R58 and R59). The eight parts that Antmicro leaves off (R8, R18, R48, R50, R61, R63, R68, R69) are in neither file. Drawings: `rk-cam4-schematic.pdf`, `rk-cam4-top.jpg`, `rk-cam4-bottom.jpg`. The FAKRA jacks in the pictures are plain shapes with an assumed height.

## 15. Open items

| No. | Item | Who |
|---|---|---|
| 1 | Open the current datasheets of the MAX96724, MAX20087, MAX96717F and AP62301 and confirm every value marked E. First: current limit table, absolute maximum input of U9, address 0x28, enable pin limit of U4 and U5. For the I2C levels: input limit and pull-up of I2C4 in the Thor datasheet, switch resistance of U43 at 1.8 V and of U8 | Electronics |
| 2 | Driver: backport or vendor source, frame sync forwarding, telemetry of U9, CSI outputs off when streaming stops, FFC supplies stay on (sections 4 and 10) | Software |
| 3 | Two FFC with opposite-side contacts must go on the kit parts list. Try the bend of the cable with a real one before the housing is closed | Mechanical |
| 4 | The pod model has the 4 mm standoffs and 2 mm shelves of section 12. Check the screw heads and the solder pins of J2 to J5 on the first sample | Mechanical |
| 5 | Native addresses and trigger pulse of the camera that is bought | Software |
| 6 | Measure the loading of the PoC chain at 1.5 and 3 GHz, and the return loss at the jack | Electronics |
| 7 | Decide on an ESD clamp at the 12 V side of the coax for rev B, together with the immunity tests of the kit | Electronics |
| 8 | D1 clamps at up to 24.4 V, above the ratings of U4, U5 and maybe U9. Accept because RK-PWR regulates the bus, or add a cut-off | Electronics |
| 9 | Clearance of mated FAKRA plugs. Use the real model of the TE part | Mechanical |
| 10 | RK-CAR: leave R390, R391, R171 and R392 off if the measured I2C low level is above 0.30 V | RK-CAR |
| 11 | Software for this board: addresses 0x27 and 0x28, cameras C0 to C5, channels 0 and 2 of the mux | Done in the device tree and the driver in software/linux. Not tried on a board |
| 12 | The LED and test point branch of the input before the fuse is a 0.187 mm track of 114 mm on an inner layer (from upstream). A short on it is only covered by the limiter on RK-PWR | Electronics, rev B |

## 16. Sources

| No. | Source | How used |
|---|---|---|
| 1 | [Linux v7.4, max96724.c](https://github.com/torvalds/linux/blob/v7.4/drivers/media/i2c/maxim-serdes/max96724.c) | Read |
| 2 | [Linux v7.4, max96717.c](https://github.com/torvalds/linux/blob/v7.4/drivers/media/i2c/maxim-serdes/max96717.c) and [max20086-regulator.c](https://github.com/torvalds/linux/blob/v7.4/drivers/regulator/max20086-regulator.c) | Read |
| 3 | [MAX96724 datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/max96724.pdf), [MAX96724F/R user guide](https://www.analog.com/media/en/technical-documentation/user-guides/max96724fr-user-guide.pdf) | Excerpt |
| 4 | [GMSL2 channel specification](https://www.analog.com/media/en/technical-documentation/user-guides/gmsl2-channel-specification-user-guide.pdf), [GMSL2 hardware design and validation guide](https://www.analog.com/media/en/technical-documentation/user-guides/public-gmsl2-hardware-design-and-validation-guide.pdf) | Excerpt |
| 5 | Analog Devices article on gigabit multimedia links and MAX9295D datasheet, entry CAM-54 of the [source register](../../docs/source-register.csv) | Excerpt |
| 6 | [MAX20086 to MAX20089 datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/max20086-max20089.pdf) | Excerpt |
| 7 | [MAX96717F/R user guide](https://www.analog.com/media/en/technical-documentation/user-guides/max96717fr-user-guide.pdf), [MAX96717R datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/max96717r.pdf) | Excerpt |
| 8 | [SG3S-ISX031C-GMSL2F datasheet](https://files.seeedstudio.com/wiki/robotics/Sensor/Camera/Sensing_GMSL_Cameras/datasheet/SG3S-ISX031C-GMSL2F_Datasheet.pdf) | Excerpt |
| 9 | [Forum: MAX96724, four cameras on one port, Thor](https://forums.developer.nvidia.com/t/max96724-4-lane-csi-4x1920x1536-yuv422-30-on-jetson-thor-r38-4-1-5-gbps-too-small-2-0-gbps-times-out/386056) | Excerpt |
| 10 | [TE 7-2287906-0](https://www.te.com/en/product-7-2287906-0.html) | Excerpt |
| 11 | [SMF4L15A listing](https://www.arrow.com/en/products/smf4l15a/littelfuse), [AP62301 datasheet](https://www.diodes.com/assets/Datasheets/AP62300_AP62301_AP62300T.pdf) | Excerpt |
| 12 | [SN74LV1T125 datasheet](https://www.ti.com/lit/ds/symlink/sn74lv1t125.pdf) | Excerpt |
| 13 | [Antmicro GMSL deserializer](https://github.com/antmicro/gmsl-deserializer), [Antmicro Jetson AGX Thor baseboard](https://github.com/antmicro/jetson-agx-thor-baseboard) | Read |
| 14 | [Jetson Thor modules datasheet DS-11945-001 v1.5](https://developer.nvidia.com/downloads/assets/embedded/secure/jetson/thor/docs/jetson-thor-series-modules-datasheet_ds-11945-001.pdf), [carrier board specification SP-12533-001](https://developer.nvidia.com/downloads/assets/embedded/secure/jetson/thor/docs/jetson-thor-developer-kit-carrier-board-specification.pdf) | Excerpt |
| 15 | [NTS0102 datasheet](https://www.nxp.com/docs/en/data-sheet/NTS0102.pdf) | Excerpt |
| 16 | [PI4MSD5V9548A datasheet](https://www.diodes.com/assets/Datasheets/PI4MSD5V9548A.pdf) and the datasheet of its four-channel sister PI4MSD5V9544A. A distributor lists 70 ohm as the highest value of the 9548A | Excerpt |
| 17 | [PCAL6408A datasheet](https://www.nxp.com/docs/en/data-sheet/PCAL6408A.pdf), [AP22615 product page](https://www.digikey.ca/en/product-highlight/d/diodes/ap22815-and-ap22615-power-switches) | Excerpt |
| 18 | [Wuerth 687750050002](https://www.we-online.com/components/products/datasheet/687750050002.pdf) | Excerpt |
| 19 | Distributor listings and maker product pages of the order codes 105430-1102, MSS6132T-223MLC, 1210POC-682MRC, PFL1609-471MEW, 06033W106MAT2A, GRM158C80G226ME01D, GRM155C80J106ME11D and GRM155R71H104KE14D, read as search results | Excerpt |
