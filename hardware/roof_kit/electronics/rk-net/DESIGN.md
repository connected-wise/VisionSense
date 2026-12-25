# RK-NET design

RK-NET is the network, radar and time board of the RK1 roof kit. It plugs into the FMC+ connector on the underside of the compute carrier. It gives the module a PTP Ethernet controller with a five port switch, five CAN FD channels for the radars, the link to the navigation board, and the camera trigger fan-out.

| Item | Value |
|---|---|
| Revision | A, 2026-12-23. **Never built.** Everything below is calculated, checked by design rules or read from documents |
| Size | 64 x 150 mm, 6 layers, 1.6 mm |
| Position | Carrier coordinate = RK-NET coordinate + (46, 72). The top side faces the carrier, 10 mm below it |
| Position in the kit frame | x = 25 - y, y = 111 - x, with x and y of RK-NET on the right side. The jack edge is at kit x = -125 mm |
| Mounting | Four M2.5 holes in the corners, one M2.5 standoff to the carrier at (29.80, 63.21) |
| Supply | 12 V from the carrier, 7.6 W worst case for the board, 9.6 W with RK-NAV (calculated) |
| Parts | 382 including holes and test points. The BOM has 356 parts, 316 fitted in the compact pod and 40 not fitted |
| Schematic | [rk-net-schematic.pdf](rk-net-schematic.pdf) |
| Source | [rk_net.py](rk_net.py), [j1_signals.py](j1_signals.py), [routes.json](routes.json) made by [route.py](route.py) |
| Checks | [check_mating.py](check_mating.py), [check_isolation.py](check_isolation.py), [placement.py](placement.py), [impedance.py](impedance.py), [pair_lengths.py](pair_lengths.py), [calc.py](calc.py), [ir_drop.py](ir_drop.py) |
| Fabrication files | [gerbers](fab/rk-net-gerbers.zip), [BOM](fab/rk-net-bom.csv), [placement](fab/rk-net-placement.csv) |

![Top side](rk-net-top.jpg)

![Bottom side](rk-net-bottom.jpg)

Marks used for the origin of a value:

| Mark | Meaning |
|---|---|
| LIB | Pin table of the KiCad or Antmicro library symbol |
| CAR | Read from the Antmicro Jetson AGX Thor baseboard files (netlist and board file) |
| EX | Read in a web search excerpt of a datasheet or a distributor page. The full document was not opened |
| MEM | General knowledge. Not looked up |
| CALC | Calculated in [rk_net.py](rk_net.py), [calc.py](calc.py), [impedance.py](impedance.py), [pair_lengths.py](pair_lengths.py) or [ir_drop.py](ir_drop.py) |

Check every EX and MEM value against the full datasheet before ordering. Section 14 lists the ones that matter.

## 1. Requirements

| Requirement | Source | Result |
|---|---|---|
| 64 x 150 mm, mates with carrier J18 at 10 mm | spec.yaml, brief | Pad positions checked by script, see section 13 |
| PTP Ethernet controller on PCIe C2 x1 | brief | I210-IT, the -40 to 85 °C version of the I210-AT in the brief |
| Ambient -25 to 50 °C | spec.yaml | Parts with a known rating reach -40 to 85 °C (EX for U1, Y1 to Y3, T1 and T5). The others are not checked, see section 14 |
| Gigabit switch with IEEE 1588, ports for three lidars and AUX | spec.yaml `lidar_eth`, `aux_eth` | KSZ9567S. The compact pod fits only the LIDAR-A port |
| Five CAN FD channels | spec.yaml `radar_can` | Five MCP251863 on SPI1, SPI2 and SPI3 |
| UART, PPS and FSYNC from RK-NAV | spec.yaml `nav` | RS-422 receivers, terminated |
| Two FSYNC outputs, 3.3 V | spec.yaml `fsync` | Two separate drivers, J8 and J9 |
| Service UART to RK-PWR | spec.yaml `service_uart` | J12, module UART5 |
| Below 5 mm part height under the carrier (y below 81.8 mm) | working notes | Highest part there is 2.1 mm, except J1 |
| Below 40 mm part height outside the carrier edge | working notes | Met. The angled Ethernet plug needs a check in the CAD |
| 2 A total from the carrier 12 V rail | brief | 0.80 A worst case (CALC) |
| 8 W power budget | spec.yaml | 7.6 W worst case with all ports, about 6.0 W in the compact pod (CALC) |

**Start without a cabin unit.** RK-NET has no control input. It starts when the carrier gives 12 V and V_ADJ on J1. Nothing on this board waits for RK-CAB. The switch forwards frames before any software runs.

## 2. Block diagram

```mermaid
flowchart LR
  C["J1 FMC+<br/>carrier J18"] -- "PCIe C2 x1" --- E["U1 I210-IT"]
  E -- "1000BASE-T" --- T5["T5 magnetics"] --- S["U2 KSZ9567S switch"]
  S --- T1["T1 magnetics"] --- J2["J2 LIDAR-A"]
  S --- T2["T2, T3, T4<br/>not fitted"] --- J3["J3 LIDAR-B, J4 LIDAR-C, J5 AUX<br/>not fitted"]
  C -- "SPI1, SPI2, SPI3" --- L["U21 to U25<br/>1.8 V to 3.3 V"] --- K["U10 to U14<br/>MCP251863"]
  K --- F["chokes, termination, ESD"] --- J6["J6 radar CAN"]
  J7["J7 from RK-NAV"] -- "UART, PPS, FSYNC" --> R["U28 RS-422 receiver"]
  R -- "PPS" --> E
  R -- "PPS through U27" --> C
  R -- "UART through U26" --> C
  C -- "UART2" --> D["U29 RS-422 driver"] --> J7
  R -- "FSYNC" --> B["U30 buffer"] --> J8["J8, J9 to RK-CAM4"]
  C -- "UART5 through U26" --- J12["J12 service UART"]
  C -- "I2C7 through U9" --- S
  C -- "12 V" --> P["U3 3.3 V, U4 5 V<br/>U5 1.2 V, U6 2.5 V"]
  C -- "12 V through F1" --> J7
```

## 3. Circuit

Sheet 1 is the file `rk-net-01-*.kicad_sch` and page 2 of the PDF. Page 1 of the PDF is the overview.

### 3.1 FMC connector (sheet 1)

J1 is a Samtec ASP-184329-01. The brief asked for ASP-184330-01. That part has the same gender as the carrier's ASP-208571-01 and cannot mate with it: its pad pattern in the Antmicro library is the mirror image, and the Samtec names agree (EX). ASP-184329-01 is the other half. Its pads meet the carrier pads name by name at rotation 90 degrees.

J1 uses 47 signal and supply pins: 38 signals, 5 for 12 V and 4 for V_ADJ. Two more pins show the carrier that a card is present, and 239 pins are ground. The six FMC 3.3 V and VIO_B contacts are joined in two groups and not used. All other 266 pins stay open. Section 4 has the table.

Three details of the carrier (CAR):

- The carrier needs R247 (12 V to the FMC+ connector) and R248 (V_ADJ = 1.8 V). They are not fitted on the original board. RK-CAR change ECO-06 fits them. Without them RK-NET stays dark.
- The carrier crosses P and N of the receive pair. The I210 transmitter is therefore wired with minus on Z28 and plus on Z29. PCIe receivers also correct a swapped pair, so this is a second line of defence.
- H02 and Z01 are the two "card present" pins. RK-NET ties both to ground. PG_M2C (F01) is the power-good output of the 1.2 V converter.

### 3.2 Power (sheet 2)

| Rail | Part | Set value | Range with tolerances | Load, worst case |
|---|---|---:|---:|---:|
| +3V3 | U3 TPS62130 | 3.328 V | 3.219 to 3.440 V | 1.00 A |
| +5V | U4 TPS62130 | 4.984 V | 4.813 to 5.160 V | 0.35 A |
| +1V2 | U5 TPS62130 | 1.199 V | 1.170 to 1.229 V | 1.40 A |
| +1V2A | FB1 and FB2 from +1V2 | 1.2 V | | 0.50 A, part of the 1.40 A |
| +2V5 | U6 TLV75725 from +3V3 | 2.5 V | | 0.40 A |
| +12V_NAV | F1 from +12V_FMC | 12 V | | 0.30 A |
| V_ADJ | carrier | 1.8 V | | below 0.05 A |
| +1V5_I210, +0V9_I210 | inside U1 | | | |

**Bucks.** Output voltage = 0.8 V x (1 + Rtop / Rbottom). The resistors are 316k/100k, 523k/100k and 49.9k/100k. The switching frequency is set to 1.25 MHz by FSW high (EX). With the 2.2 µH inductors the ripple current is 0.87 A, 1.06 A and 0.39 A peak to peak. The peak inductor current of U5 is 1.4 + 0.2 = 1.6 A, well below the 3 A rating. The soft start is 1.65 ms with 3.3 nF.

**Start level.** R1 (470k) and R2 (75k) hold U3 off until the 12 V input passes 7.6 V at the latest.

**Sequence.** U3 starts with 12 V. U6 follows U3 directly. The power-good of U3 then starts U5 and U4. This gives 3.3 V and 2.5 V before 1.2 V, which is one of the two orders the switch allows (EX, Microchip hardware checklist DS00004151). PG_5V goes only to a test point. The power-good of U5 is PG_M2C to the carrier.

**Fuse.** F1 is a resettable fuse with 0.5 A hold current at room temperature. RK-NAV takes 0.163 A typical and 0.290 A peak (from its design document). Hold current drops with temperature. At 70 °C such parts hold about 0.3 A (EX), so a long peak on a hot day could trip it.

### 3.3 PCIe Ethernet controller (sheet 3)

U1 is the I210-IT, one PCIe 2.1 lane at 2.5 GT/s. The brief named I210-AT. That version is rated for 0 to 70 °C, and the kit must work from -25 °C ambient. Intel lists I210-IT for -40 to 85 °C with the same schematic and pinout (EX). The library symbol is the one of WGI210AT. One forum report describes packet loss of an I210-IT above 65 °C (EX), so test this point hot.

| Function | Circuit |
|---|---|
| Transmit pair | 100 nF series capacitors C901 and C902 at U1 |
| Receive pair | Series capacitors are on the carrier (220 nF, CAR). None on RK-NET |
| Reference clock | Straight from the carrier, one layer change |
| PERST# | From the carrier at 3.3 V level, direct |
| CLKREQ# | R23 (1k) pulls it low, so the clock always runs |
| WAKE# | Pulled up on the board, not connected to the carrier |
| Supplies | 3.3 V only. The internal switched capacitor regulator makes 0.9 V with 39 nF between CTOP and CBOT. The internal linear regulator makes 1.5 V |
| Clock | Y1, 25 MHz, 18 pF load. Two 27 pF capacitors and about 4.5 pF of pins and tracks give 18 pF |
| Flash | U7, 16 Mbit. R26 pulls NVM_SI low at start, which turns off the flash security check so that an empty flash can be written (EX) |
| SDP0 | PPS input through R28 (33 ohm) |
| SDP1 | Free output for a 1 PPS or a trigger, TP9 through R29 (33 ohm) |
| D1 | Link light |

SDP1 is also read as a strap at start (EX). It has no external pull resistor. Its internal pull decides. **The flash is empty after assembly.** Without an image the chip has no MAC address and may use another device ID (section 11, step 7).

The local PTP clock of U1 is the time master of the lidar network. ts2phc sets it from the PPS on SDP0.

### 3.4 Ethernet switch (sheet 4)

U2 is a KSZ9567S. Port 1 is the uplink to U1. Ports 2 to 5 go to the connectors. Port 6 (RGMII/MII) and port 7 (SGMII) are not used.

| Strap or pin | Circuit | Effect |
|---|---|---|
| LED4_1 | R32, 1k to ground | With LED3_1 at its internal pull-up this selects I2C management (EX) |
| IBA | R33, 1k to ground | In-band management off |
| Port start | default | All ports forward frames without software |
| ISET | R30, 6.04k 1 % | Reference current |
| S_REXT | R31, 191 ohm 1 % | SGMII reference, needed even when port 7 is not used (EX) |
| SGMII lines | open | EX |
| INTRP# | R35, U25 | To module GPIO62 |
| PME#, SYNCLKO, GPIO_1 | open, open, TP17 | |

**Reset.** U8 (TPS3808G01) watches the 1.2 V rail. It releases the reset 58 ms after 1.2 V passes 1.11 V. The threshold is 0.405 V x 27.4 / 10. By then all rails are up. Software can also hold the switch in reset: module GPIO61 high turns Q1 on, which pulls MR# of U8 low. Q1 must sink about 40 µA from the pull-up inside U8. A BSS138 carries 1 mA at 1.5 V gate voltage at the latest (MEM), so 1.8 V is enough. R39 (10k) keeps Q1 off while the module starts.

**I2C.** U9 (PCA9306) joins module I2C7 at 1.8 V to 3.3 V. The pull-ups on the 3.3 V side are R46 and R47, 2.2k. Those on the 1.8 V side are R48 and R49, also 2.2k. The carrier has no pull-up on I2C7: only the module and J18 are on these two nets (CAR). Its other module I2C buses have 2.2k to 1.8 V on the carrier. A chip that pulls the bus low sinks 0.8 mA from the 1.8 V side and 1.5 mA from the 3.3 V side, 2.3 mA in total (CALC). If the module has its own pull-ups on I2C7 (1k on some buses of the Orin module, EX, not confirmed for Thor), the current is about 4.1 mA. Then remove R48 and R49. The bus also carries U20.

| Device | 7 bit address |
|---|---|
| U2 KSZ9567S | 0x5F (MEM) |
| U20 AT24CS02 data | 0x50 |
| U20 serial number | 0x58 |

Check these three addresses against the other devices of the carrier on I2C7 with `i2cdetect` before writing to any of them.

**Board memory.** U20 is on I2C7 and not on the FMC I2C pins. The carrier leaves the FMC I2C bus without a master (R436 and R437 are not fitted, CAR). R50 write protects the memory. To write it, connect TP18 to ground.

### 3.5 Ethernet links (sheet 5)

**Port 1.** U1 and U2 are about 36 mm apart on the same ground. They are joined through T5, an HX5120NL gigabit module like T1. Isolation is not needed on one board. The transformer is there for these reasons:

- Both chips are specified with a 1:1 transformer at the line interface (EX for the KSZ9567 family). T5 gives each driver the load it was made for, and keeps the common mode voltages of the two chips apart.
- The first version of this board used one 100 nF capacitor per wire. No document was found that allows this at 1 Gbit/s for these two chips. A Texas Instruments support answer calls capacitive coupling between two gigabit PHYs not fully characterized and advises at least one transformer (EX, [thread](https://e2e.ti.com/support/interface-group/interface/f/interface-forum/791896/dp83869hm-phy-to-phy-capacitive-coupling)). Microchip application note AN-120 describes capacitors only for 10/100 Mbit/s (EX).
- The lower corner frequency is 22.7 kHz with 350 µH and 100 ohm on both sides (CALC). This is the normal case for 1000BASE-T.

Each of the eight centre taps has its own 100 nF to ground (C85 to C92). Neither chip feeds current into a centre tap: both have voltage mode drivers (EX for U1, the same circuit as T1 for U2). Intel support threads show 100 nF per tap for the I210 and advise not to join the taps (EX, [thread](https://community.intel.com/t5/Embedded-Connectivity/i210-Center-tap/td-p/1541365)). Pair A of U1 goes to pair A of U2, B to B, C to C and D to D, with the polarity kept. Both chips can swap pairs by themselves (MEM).

T5 is 2.08 mm high (EX). A 5.85 mm high connector of the carrier (J8, height from the Antmicro 3D model) hangs over a part of it. That leaves about 2.0 mm of the 10 mm between the boards (CALC).

**Ports 2 to 5.** T1 to T4 are HX5120NL gigabit modules, rated for -40 to 85 °C (EX). Each chip side centre tap has its own 100 nF to ground, as voltage mode PHYs need. The cable side centre taps go through 75 ohm each to one 1 nF, 2 kV capacitor to CHASSIS. J2 to J5 are HARTING ix Industrial type A jacks.

**Chassis.** The cable side of the magnetics has its own CHASSIS copper on four layers. R67 (1M) and C113 (1 nF, 2 kV) join it to GND. The two rear holes (H3, H4) are CHASSIS, the two front holes (H1, H2) are GND. In the pod all four screws reach the same aluminium. CHASSIS and GND are then joined by the housing and the 1M and 1 nF have no effect. This is accepted for a 24 V kit. If the EMC test asks for a separate chassis, insulate H1, H2 and H5.

### 3.6 CAN FD controllers (sheet 6)

Each radar has its own MCP251863, a controller and transceiver in one package.

| Channel | Radar pins on J6 | Chip | SPI bus | Chip select | Interrupt GPIO |
|---:|---|---|---|---|---|
| 0 | 1, 6 | U10 | SPI1 | CS0 | GPIO50 |
| 1 | 2, 7 | U11 | SPI1 | CS1 | GPIO59 |
| 2 | 3, 8 | U12 | SPI2 | CS0 | GPIO60 |
| 3 | 4, 9 | U13 | SPI3 | CS0 | GPIO63 |
| 4 | 5, 10 | U14 | SPI3 | CS1 | GPIO58 |

Clock: Y3 (40 MHz, ±25 ppm, -40 to 85 °C, EX) drives U15, a 5PB1108 buffer. Five outputs go through 33 ohm to the five OSC1 pins. The three free outputs are open.

STBY is tied low, so the transceivers are always active. INT0# and INT1# have pull-ups only. The interrupt on pin 3 is a push-pull output (EX) and goes to the translator without a pull-up.

**SPI speed.** The return path is translator out 15 ns, chip 20 ns, translator back 15 ns, controller set-up 3 ns (first three EX, last assumed). That is 53 ns, against half a clock period. Without a delayed sample point the limit is 9.4 MHz. The NVIDIA controller has an adjustable receive delay (`nvidia,rx-clk-tap-delay`, MEM). Start at 8 MHz and raise it only after a test.

**Bus load.** Five radars together send far less than one SPI bus can carry at 8 MHz. The numbers are in [software-integration.md](../../docs/software-integration.md).

### 3.7 CAN FD bus side (sheet 7)

Each channel has a common mode choke (ACT1210D-131-2P), a split termination of 2 x 60.4 ohm with 4.7 nF to ground, and an ESD clamp (ESD2CAN24-Q1). RK-NET is one end of each bus. The radar end needs its own 120 ohm termination, in the cable or in the radar.

### 3.8 Level shifting (sheet 8)

| Part | Direction | Signals |
|---|---|---|
| U21, U22, U23 TXU0304 | 3 out, 1 in | SPI1, SPI2, SPI3 with CS0 |
| U24 TXU0304 | 3 in, 1 out | INT0, INT1, INT2, SPI1 CS1 |
| U25 TXU0304 | 3 in, 1 out | INT3, INT4, switch interrupt, SPI3 CS1 |
| U26 TXU0204 | 2 out, 2 in | UART2, UART5 |
| U27 SN74LVC1T45 | in | PPS to module GPIO57 and CAN2_DIN |

"Out" means from the module. If V_ADJ or 3.3 V is missing, the outputs float (EX). Pull-ups then hold every chip select and both UART lines high.

### 3.9 Navigation link and time (sheet 9)

U28 (AM26LV32E) receives UART, PPS and FSYNC from RK-NAV. Each pair has 120 ohm. Two 680 ohm resistors give 268 mV of idle bias, above the 200 mV threshold, so an unplugged cable gives fixed levels: UART high, PPS low, FSYNC low. U29 (THVD1450) sends the module's UART2 to RK-NAV. Its driver is always on and its receiver is off.

| Signal | Path | Delay, estimated |
|---|---|---:|
| PPS to I210 SDP0 | U28, 33 ohm | about 20 ns |
| PPS to module GPIO57 (J1 pin G13) | U28, U27, R104 33 ohm | about 25 ns |
| PPS to module CAN2_DIN (J1 pin H13) | U28, U27, R121 1k | about 35 ns |
| FSYNC to J8, J9 | U28, U30, 33 ohm | about 25 ns |

The delays are MEM values for these logic families. They are far below the 10 µs and 50 µs limits of the spec. The rising edge of P marks the second.

**Two module pins for the PPS.** GPIO57 is not confirmed as a pin of the always-on controller, which has the hardware time stamps. The RK-CAR document (section 7.1 there) names CAN2_DIN, pin F58 of the module, as the best choice and asks for the PPS on J1 pin H13. RK-NET now sends it to both. The kit does not use the native CAN pins. R121 is 1k and not 33 ohm, so that a wrong pin setting on H13 can load the GPIO57 path with 1.8 mA at most. The software selects one pin. Whether CAN2_DIN works as a GPIO on a T4000 is open, see section 14.

J12 is the service UART to RK-PWR. RK-PWR stays on when the kit is off, and its own J12 has 3.3 V on pin 1 through 100 ohm. RK-NET therefore leaves pin 1 open: R120 is not fitted. With R120 the two 3.3 V rails would be joined through 200 ohm, and RK-PWR would push up to 16.5 mA into the switched off rail of this board (CALC). The UART does not need this wire. The pull-up R119 on pin 2 is 100k for the same reason. It passes 33 µA at most.

### 3.10 Mechanical and test (sheet 10)

Four M2.5 holes, one M2.5 clearance hole for the carrier standoff, three fiducials and 18 test points.

## 4. Connectors

### J1, FMC+ to carrier J18

Samtec ASP-184329-01 on the top side. Pins not listed are ground on both boards or open on RK-NET. "Through" names the carrier part in series.

| J1 pin | RK-NET net | Carrier net | Module pin and name (CAR) |
|---|---|---|---|
| C14 | PCIE_RST_N | PCIe_C2x1.RST# | D10, PEX_C2_RST_N |
| C15 | PCIE_CLKREQ_N | PCIe_C2x1.CLKREQ# | E11, PEX_C2_CLKREQ_N |
| Z28 | PCIE_TXC_N | PER0_C2_P | B20, UPHY_RX4_N (through R49) |
| Z29 | PCIE_TXC_P | PER0_C2_N | B21, UPHY_RX4_P (through R351) |
| Z32 | PCIE_CLK_N | PCIe_C2x1.CLK- | E14, UPHY_REFCLK5_N (through R202) |
| Z33 | PCIE_CLK_P | PCIe_C2x1.CLK+ | E15, UPHY_REFCLK5_P (through R201) |
| Z36 | PCIE_RX_N | PET0_C2_N | K20, UPHY_TX4_N (through C214) |
| Z37 | PCIE_RX_P | PET0_C2_P | K21, UPHY_TX4_P (through C213) |
| G18 | SPI1_CS0_1V8 | SPI1.CS0# | E55, SPI1_CS0_N |
| G19 | SPI1_CS1_1V8 | SPI1.CS1# | B56, SPI1_CS1_N |
| G21 | SPI1_MISO_1V8 | SPI1.MISO | A56, SPI1_MISO |
| G22 | SPI1_MOSI_1V8 | SPI1.MOSI | D55, SPI1_MOSI |
| G24 | SPI1_SCK_1V8 | SPI1.SCK | J57, SPI1_CLK |
| G25 | SPI2_CS0_1V8 | SPI2.CS0# | D60, SPI2_CS0_N |
| G27 | SPI2_SCK_1V8 | SPI2.SCK | E61, SPI2_CLK |
| G28 | SPI2_MISO_1V8 | SPI2.MISO | D62, SPI2_MISO |
| G30 | SPI2_MOSI_1V8 | SPI2.MOSI | F60, SPI2_MOSI |
| G31 | SPI3_CS0_1V8 | SPI3.CS0# | C57, SPI3_CS0_N |
| H31 | SPI3_CS1_1V8 | SPI3.CS1# | E56, SPI3_CS1_N |
| H28 | SPI3_MOSI_1V8 | SPI3.MOSI | G56, SPI3_MOSI |
| H29 | SPI3_SCK_1V8 | SPI3.SCK | F55, SPI3_CLK |
| H32 | SPI3_MISO_1V8 | SPI3.MISO | D56, SPI3_MISO |
| D11 | UART2_TX_1V8 | UART2.TX | C58, UART2_TX |
| D12 | UART2_RX_1V8 | UART2.RX | C56, UART2_RX |
| D17 | UART5_TX_1V8 | UART5.TX | J58, UART5_TX |
| D18 | UART5_RX_1V8 | UART5.RX | H58, UART5_RX |
| D23 | I2C7_SDA_1V8 | I2C7.SDA | E26, I2C7_DAT |
| D24 | I2C7_SCL_1V8 | I2C7.SCL | E27, I2C7_CLK |
| H25 | CAN_INT0_1V8 | GPIO.18 | J18, GPIO50 |
| H26 | CAN_INT1_1V8 | GPIO.20 | H5, GPIO59 |
| C26 | CAN_INT2_1V8 | GPIO.21 | K6, GPIO60 |
| C27 | CAN_INT3_1V8 | GPIO.27 | J5, GPIO63 |
| G16 | CAN_INT4_1V8 | I2S3.SDIN | G19, GPIO58 |
| G13 | PPS_1V8 | I2S3.FS | G18, GPIO57 |
| H13 | PPS_H13_1V8 | CAN2.DIN | F58, CAN2_DIN. Used as a GPIO input for the PPS |
| G15 | SW_INT_1V8 | I2S3.SDOUT | H17, GPIO62 |
| G12 | SW_RST_1V8 | I2S3.CLK | H16, GPIO61 |
| F01 | PG_M2C | FMC_PG_M2C | J4, GPIO01 |
| H02 | GND | card present, no name | card present, tied to ground on RK-NET |
| Z01 | GND | FMC_PRESENT | card present, tied to ground on RK-NET |
| C35, C37, L36, L37, L40 | +12V_FMC | +12V_FMC | carrier supply |
| E39, F40, G39, H40 | V_ADJ | +V_ADJ | carrier supply |
| C39, D36, D38, D40 | FMC_3V3_UNUSED | +3V3_FMC | not used, only joined |
| J39, K40 | FMC_VIO_B_UNUSED | no name | not used, only joined |

UART and SPI names are seen from the module: TX and MOSI leave the module.

### J2 to J5, Ethernet

HARTING 09 45 281 2561, ix Industrial type A jack, 1000BASE-T. J2 is LIDAR-A. J3 (LIDAR-B), J4 (LIDAR-C) and J5 (AUX) are not fitted in the compact pod.

| Pin | Signal | Pin | Signal |
|---:|---|---:|---|
| 1 | BI_DA+ | 6 | BI_DB+ |
| 2 | BI_DA- | 7 | BI_DB- |
| 3 | CHASSIS | 8 | CHASSIS |
| 4 | BI_DC+ | 9 | BI_DD+ |
| 5 | BI_DC- | 10 | BI_DD- |
| Shell | CHASSIS | | |

Matching plugs (EX): straight 09 45 181 2560 XL, 28.6 mm deep, or 90 degree 09 45 181 2580. The board edge is at kit x = -125 mm and the pod wall at about -160 mm. Only 35 mm are left for plug and cable, so use the 90 degree plug.

### J6, radar CAN FD

Molex Nano-Fit 105310-1110, 2 x 5.

| Pin | Net | Pin | Net |
|---:|---|---:|---|
| 1 | R0 CAN_H | 6 | R0 CAN_L |
| 2 | R1 CAN_H | 7 | R1 CAN_L |
| 3 | R2 CAN_H | 8 | R2 CAN_L |
| 4 | R3 CAN_H | 9 | R3 CAN_L |
| 5 | R4 CAN_H | 10 | R4 CAN_L |

There is no ground pin. The signal ground runs in the radar power cable from RK-PWR.

### J7, RK-NAV

Molex Nano-Fit 105310-1110, 2 x 5.

| Pin | Net | Direction |
|---:|---|---|
| 1 | +12 V through F1 | out |
| 2 | GND | |
| 3, 4 | TX_P, TX_N | in, UART from RK-NAV |
| 5, 6 | RX_P, RX_N | out, UART to RK-NAV |
| 7, 8 | PPS_P, PPS_N | in |
| 9, 10 | FSYNC_P, FSYNC_N | in |

### J8 and J9, FSYNC to RK-CAM4

JST BM04B-SRSS-TB, 1 x 4.

| Pin | Net |
|---:|---|
| 1 | FSYNC, 3.3 V, 33 ohm in series |
| 2, 3 | GND |
| 4 | not connected |

### J12, service UART to RK-PWR

JST BM04B-SRSS-TB, 1 x 4. 3.3 V level.

| Pin | Net |
|---:|---|
| 1 | open. R120 (100 ohm to +3V3) is not fitted, because RK-PWR has its own always-on 3.3 V on this wire |
| 2 | SUP_TX, RK-PWR to module |
| 3 | SUP_RX, module to RK-PWR, 100 ohm in series |
| 4 | GND |

J8, J9 and J12 have the same housing. A swapped cable puts 3.3 V logic against 3.3 V logic through at least 33 ohm. It does not work but should not damage anything. Mark the cables.

## 5. Stack-up and impedance

| Layer | Copper | Use |
|---|---|---|
| F.Cu | 35 µm | Parts, all differential pairs, ground fill |
| prepreg | 0.0994 mm, er 4.1 | |
| In1.Cu | 15.2 µm | Ground, CHASSIS at the rear |
| core | 0.55 mm, er 4.6 | |
| In2.Cu | 15.2 µm | +12V_FMC, +5V, +1V2 areas and signals |
| prepreg | 0.1088 mm, er 4.16 | |
| In3.Cu | 15.2 µm | +3V3, +1V2A areas and signals |
| core | 0.55 mm, er 4.6 | |
| In4.Cu | 15.2 µm | Ground, CHASSIS at the rear |
| prepreg | 0.0994 mm, er 4.1 | |
| B.Cu | 35 µm | CAN pairs, signals, decoupling, +2V5 area, ground fill |

Finish is ENIG. [impedance.py](impedance.py) solves the field of the pair cross section with 35 µm copper and 15 µm solder mask:

| Pair | Track / gap | Calculated | Target | Where |
|---|---|---:|---:|---|
| Ethernet | 0.12 / 0.17 mm | 100.1 ohm | 100 ohm | all MDI and cable side pairs |
| PCIe | 0.17 / 0.15 mm | 84.3 ohm | 85 ohm | from the connector to U1 |
| PCIe between the J1 pads | 0.10 / 0.13 mm | 101.4 ohm | 85 ohm | about 4 mm, does not fit wider |

The 4 mm PCIe neck is 19 % too high. At 2.5 GT/s a 4 mm piece is about 25 ps long, against 400 ps per bit. This is accepted.

Order with controlled impedance: 100 ohm ±10 % on 0.12/0.17 mm and 85 ohm ±10 % on 0.17/0.15 mm, layers F.Cu and B.Cu.

| Group | Length | Largest difference between P and N |
|---|---:|---:|
| PCIe TX | 7.7 + 1.5 mm | below 0.01 mm |
| PCIe RX | 10.0 mm | below 0.01 mm |
| PCIe clock | 10.2 to 10.7 mm | 0.44 mm |
| Port 1, U1 to T5 | 13.5 to 21.6 mm | 0.48 mm |
| Port 1, T5 to U2 | 7.1 to 17.4 mm | below 0.01 mm |
| Port 2 | 60.0 to 81.6 mm | 0.96 mm |
| Port 3 | 54.9 to 75.1 mm | 0.96 mm |
| Port 4 | 50.5 to 54.5 mm | 0.48 mm |
| Port 5 | 23.3 to 31.2 mm | 0.48 mm |
| Cable side | 10.8 to 38.2 mm | 4.30 mm |

[pair_lengths.py](pair_lengths.py) reads the lengths from the board file (CALC). A net that uses the bottom layer counts its two vias with 1.6 mm each. The 4.30 mm are in pair A of each cable side: the P wire has to cross the N wire at the jack and takes two vias, which are 3.2 mm of the difference. 4.3 mm is about 24 ps. 1000BASE-T runs at 125 MBd with 8 ns per symbol. The pairs of a port differ by up to 22 mm (0.12 ns). The receiver corrects 50 ns or more between pairs.

## 6. Placement and layout rules used

- The I210 sits beside J1. T5 is between it and the switch, which is in the middle. The magnetics are between the switch and the rear edge, the jacks at the rear edge. The pairs run in one direction.
- J1 carries the board. Its position comes from the carrier board file. The carrier covers y below 81.8 mm. Tall parts (J6, J7, J2 to J5) are behind that line.
- **No screw may enter from the carrier at (34.4, 71.7) and (62.9, 40.7).** The carrier has two 8 mm high SMT spacers there (carrier H1 and H13). They leave 2 mm above RK-NET.
- All differential pairs, the converter loops and the via fields are drawn by [rk_net.py](rk_net.py) with fixed geometry.
- The other tracks come from [route.py](route.py), a grid router written for this board. The general autorouter of the tool chain did not finish it. The result is stored in [routes.json](routes.json), so every build gives the same board. Run route.py again after a change of parts, nets or positions. As a test, `route.py --fresh` was run once without the stored tracks, on the version before T5 was added. It connected all nets, and the build from that result passed the same rule checks. It was not repeated for this version. The fabrication files use the stored tracks.
- 118 ground vias sit in the exposed pads of chips. 13 of them are in the small pads of the level translators. Have all of them plugged and capped, or accept some solder loss.
- Cable side copper (LINE class) keeps 1.5 mm to everything else. The design rule check tests this on each layer. [check_isolation.py](check_isolation.py) tests it across all layers in the top view, filled areas included, because the dielectric between two layers is as thin as 0.1 mm. All cable side pairs run over CHASSIS copper only, and no layer has a filled area in the 1.5 mm gap.
- No signal runs on the top layer under T5. The ground areas below it are not cut, because both sides of T5 are on the same ground.
- CAN pairs run on the bottom layer, 0.15 mm wide with a 0.25 mm gap.
- The hot loop of each converter is on the top layer. The input capacitor is 3 mm from the chip.
- Each supply pin of U1, U2 and the CAN chips has its own 100 nF, most of them on the bottom side under the pin.
- Ground vias every 4 mm where there is room.

Copper for 20 °C rise after IPC-2221, and the result of [ir_drop.py](ir_drop.py). The script reads the finished board file and solves the direct current in the real copper of each rail (CALC):

| Net | Current | Needed, outer 35 µm | Needed, inner 15 µm | Drawn as | Largest voltage drop | Busiest via | Busiest track, share of its 20 °C current |
|---|---:|---:|---:|---|---:|---:|---:|
| +3V3 | 0.97 A | 0.20 mm | 1.18 mm | In3 area, top areas at L1 | 2.9 mV (0.09 %) at U6.4 | 0.40 A | 35 % |
| +5V | 0.35 A | 0.05 mm | 0.28 mm | In2 area | 2.0 mV (0.04 %) at U13.13 | 0.07 A | 9 % |
| +1V2 | 1.40 A | 0.31 mm | 1.88 mm | In2 area under U2 | 3.5 mV (0.30 %) at U2.110 | 0.37 A | 11 % |
| +1V2A | 0.50 A | 0.08 mm | 0.45 mm | In3 area under U2 | 1.6 mV (0.13 %) at U2.71 | 0.21 A | 5 % |
| +2V5 | 0.40 A | 0.06 mm | 0.33 mm | B.Cu area around U2 | 11.4 mV (0.45 %) at U2.72 | 0.40 A | 33 % |
| +12V_FMC | 0.80 A | 0.15 mm | 0.87 mm | In2 area | 6.6 mV (0.05 %) at U3.10 | 0.31 A | 34 % |
| +12V_NAV | 0.50 A | 0.08 mm | 0.45 mm | track, 0.4 to 0.8 mm | 12.1 mV (0.10 %) at J7.1 | 0.50 A | 82 % |

The limits in the script are 2 % drop, 1.0 A per via and 100 % track current. The return current in the ground planes and the higher resistance of hot copper are not included. The carrier link is specified for 2 A. RK-NET draws 0.80 A at most, and its 12 V copper is sized for that current, not for 2 A.

## 7. Power and thermal budget

Worst case with all five switch ports at 1 Gbit/s ([calc.py](calc.py)):

| Load | Rail | Current | Source |
|---|---|---:|---|
| KSZ9567S core | +1V2 | 900 mA | EX, Microchip checklist |
| KSZ9567S analog 1.2 V | +1V2A | 500 mA | EX, Microchip checklist |
| KSZ9567S analog 2.5 V | +2V5 | 400 mA | EX, Microchip checklist |
| KSZ9567S I/O | +3V3 | 45 mA | EX, KSZ9897S datasheet |
| I210-IT | +3V3 | 250 mA | EX, 0.81 W active for I210-AT |
| Five CAN controllers | +3V3 | 100 mA | assumed |
| Five CAN transceivers | +5V | 350 mA | assumed, all buses dominant |
| Clock, buffers, translators, flash | +3V3 | 100 mA | assumed |
| RS-422 | +3V3 | 75 mA | CALC |
| Lights and pull-ups | +3V3 | 30 mA | CALC |

| Total | Load power | From 12 V |
|---|---:|---:|
| +1V2 | 1.68 W | 2.05 W |
| +5V | 1.74 W | 1.90 W |
| +3V3 with +2V5 | 3.33 W | 3.70 W |
| Board | | **7.6 W** |
| With RK-NAV at 2 W | | **9.6 W, 0.80 A** |

Assumed efficiencies are 82, 92 and 90 %. In the compact pod only two ports run. The estimate is then 6.0 W.

| Heat source | Power |
|---|---:|
| U2 switch | about 2.8 W with five ports |
| U1 | about 0.8 W |
| U6 | 0.33 W |
| U3 with L1 | 0.37 W |
| U5 with L3 | 0.37 W |
| CAN chips | about 0.4 W each at full load |

U2 has 49 ground vias under its exposed pad and four layers of ground copper. With an assumed 20 °C/W from junction to the air in the pod, it runs 56 °C above that air at full load. At 65 °C inside air this gives 121 °C, close to the 125 °C limit (MEM). With one lidar the power of U2 is about 1.6 W and the rise 32 °C. If ports 3 to 5 are fitted, put a thermal pad between the bottom of the board under U2 and the pod floor. The area under U2 on the bottom has only 0402 and 0805 parts.

## 8. Test points

| Point | Label | Net | Position mm | Expected |
|---|---|---|---|---|
| TP1 | 12V | +12V_FMC | 62.2, 15.6 | 11.4 to 12.6 V |
| TP2 | 3V3 | +3V3 | 62.2, 17.9 | 3.22 to 3.44 V |
| TP3 | VADJ | V_ADJ | 62.2, 20.2 | 1.71 to 1.89 V |
| TP4, TP10 | GND | GND | 62.2, 22.5 and 3.0, 58.4 | 0 V |
| TP5 | PG3V3 | PG_3V3 | 62.2, 24.8 | 3.3 V |
| TP6 | PPS | PPS_3V3 | 62.2, 27.1 | 1 Hz pulse, 100 ms wide |
| TP7 | NAV TX | UART2_TX_3V3 | 55.6, 20.2 | high when idle |
| TP8 | NAV RX | NAV_RXD_3V3 | 55.6, 22.5 | high when idle |
| TP9 | SDP1 | I210_1PPS_OUT | 61.8, 46.0 | set by software |
| TP11 | 5V | +5V | 6.4, 58.4 | 4.81 to 5.16 V |
| TP12 | PG5V | PG_5V | 9.8, 58.4 | 3.3 V |
| TP13 | 1V2 | +1V2 | 31.4, 67.2 | 1.17 to 1.23 V |
| TP14 | 2V5 | +2V5 | 20.9, 68.3 | 2.45 to 2.55 V |
| TP15 | RST | SW_RST_N | 35.6, 114.3 | 3.3 V, 58 ms after start |
| TP16 | FSYNC | FSYNC_RX | 39.4, 114.3 | 30 Hz pulse |
| TP17 | GPIO | SW_GPIO1 | 43.2, 114.3 | set by software |
| TP18 | WP | EE_WP | 57.3, 80.9 | 3.3 V. Ground it to write U20 |

TP1 to TP14 and TP18 are under the carrier when the board is plugged in. Use the bench set-up in section 11 to reach them.

## 9. Lights

| Light | Mark | Meaning |
|---|---|---|
| D1 | | I210 link or activity, set by the flash image |
| D2 | PWR | All rails are good and the switch is out of reset |
| D3 | A | LIDAR-A link and activity |
| D4, D5, D6 | B, C, X | LIDAR-B, LIDAR-C, AUX. Not fitted in the compact pod |

## 10. Assembly notes and options

- Parts are on both sides. Two reflow passes. Do the bottom side first. It has only small parts.
- J1 has 560 solder balls (MEM). Inspect it with X-ray.
- U1, U2, U3 to U6, U10 to U14 and U21 to U26 have exposed pads. Print the paste in windows, about 60 % coverage.
- Fit J1 before J2 to J7. J2 to J7 have through hole pins.
- The [placement file](fab/rk-net-placement.csv) leaves out the parts that are not fitted. The lines FID1 to FID3 and H5 in it are not parts. The BOM lists every part and has a column "Fitted"
- Generic resistors and capacitors have a value, a voltage and a dielectric in the BOM, but no part number. Choose parts for -40 to 85 °C or more.
- Mount RK-NET first with loose screws, press the carrier straight down onto J1, then fit the 10 mm standoff screw at H5 and tighten. J1 needs a high mating force. Press over the connector, never at the board corners.

| Option | Change |
|---|---|
| Compact pod (default) | T2 to T4, J3 to J5 and their capacitors, resistors and lights are marked "do not populate" (39 parts) |
| LIDAR-B, LIDAR-C or AUX | Fit the parts of that port from the BOM. The pod has no panel connector for them |
| R48, R49 | 2.2k pull-ups on I2C7 at 1.8 V, fitted. Remove them if the module has its own |
| R120 | 100 ohm from +3V3 to J12 pin 1, not fitted. Fit it only if the other side has no supply on this wire |
| R121 | 1k from the PPS to J1 pin H13, fitted. Remove it if CAN2_DIN gets another use |

**Standoff at H5.** A simple beam estimate of the bare board gives 62 Hz between the end screws and 182 Hz with the H5 standoff (CALC). Road vibration is strongest below 100 Hz. Do not leave the standoff out. J1 must not carry this load.

## 11. Bring-up

You need a supply with current limit, a multimeter, an oscilloscope with 200 MHz or more, a USB to CAN FD adapter, a second computer with PTP, and an FMC+ breakout or thin wires at J1. All readings below are calculated. Replace them with measured values after the first board.

1. **Before power.** Measure from TP1, TP2, TP3, TP11, TP13 and TP14 to GND. None may be below 20 ohm after the capacitors have charged. Measure CHASSIS to GND: 1 Mohm. Check pin 1 of all chips and the polarity of the lights.
2. **First power on the bench, without carrier.** Feed 12.0 V with a 0.3 A limit at TP1 and TP4. Leave V_ADJ off. Expect 0.05 to 0.25 A. PWR lights after about 60 ms.
3. **Rails.** Compare TP2, TP11, TP13 and TP14 with section 8. On the oscilloscope +3V3 must rise first, +1V2 about 2 ms later, and TP15 must go high 58 ms after +1V2. If +1V2 comes before +2V5, stop.
4. **Start level.** Lower the input to 6.5 V. All rails go off. Raise it. They return at 7.6 V or below.
5. **Clocks.** Y3 must give 40 MHz ±25 ppm on the five CLK nets with clean edges. Measure with an active probe at the 33 ohm resistors.
6. **On the carrier.** Check that R247 and R248 are fitted on RK-CAR. Mate the boards. Measure 12 V and 1.8 V on the carrier first, with the module removed. Then start the module. `lspci` must show an Intel device on PCIe C2 at 2.5 GT/s x1.
7. **I210 flash.** Write the Intel copper image for the I210-IT with the vendor tool and a unique MAC address. Restart. `ip link` shows the port with the igb driver.
8. **Port 1.** `ethtool` must show 1000 Mb/s full duplex without a cable on J2. Run traffic for one hour and read the error counters. Expect zero CRC errors. This is the first test of the link through T5. If it fails, set 100 Mb/s to see if two or four pairs are at fault, then check the solder joints of T5 and its eight capacitors.
9. **LIDAR-A.** Connect a computer to J2 with a 5 m cable. The A light comes on. Expect 940 Mb/s with `iperf3`.
10. **I2C7.** `i2cdetect` must show 0x50, 0x58 and the switch. Look at SDA and SCL at R48 and R49: the low level must stay below 0.4 V. Read the chip ID registers of the switch.
11. **CAN.** Connect the CAN FD adapter with 120 ohm to J6 pins 1 and 6. The resistance between them with power off is 60 ohm with the adapter and 121 ohm without. Send at 500 kbit/s and 2 Mbit/s. Repeat for all five channels. Start with SPI at 8 MHz.
12. **RK-NAV.** Connect J7. TP6 shows a pulse of 100 ms each second, TP16 shows 30 Hz. UART2 receives frames at 921600 baud. Both J1 PPS pins must follow TP6: count the edges on GPIO57 and on CAN2_DIN.
13. **PTP.** Run ts2phc on SDP0. The offset must settle below 1 µs. Then read the offset at the lidar.
14. **FSYNC.** J8 pin 1 and J9 pin 1 show 0 to 3.3 V. The edge is within 100 ns of the PPS edge on TP6.
15. **Service UART.** Turn the kit off and leave RK-PWR on. With J12 connected, TP2 must stay below 0.5 V (estimate). Then turn the kit on and read the status of RK-PWR over UART5.
16. **Hot test.** Run the board for two hours at 65 °C air with traffic on all fitted ports. Record the case temperature of U2 (below 105 °C), U5 and L3.

## 12. Software interface

There is no microcontroller on this board. The device tree, drivers and services are described in [software-integration.md](../../docs/software-integration.md).

| Function | Module resource | Active level | Note |
|---|---|---|---|
| I210 | PCIe C2 x1 | | igb driver, PHC on SDP0 |
| Radar 0 to 4 | SPI1 CS0, SPI1 CS1, SPI2 CS0, SPI3 CS0, SPI3 CS1 | low | mcp251xfd driver, 40 MHz clock, 8 MHz SPI to start with |
| Radar interrupts 0 to 4 | GPIO50, GPIO59, GPIO60, GPIO63, GPIO58 | low | push-pull, no pull-up needed |
| PPS | GPIO57 (J1 G13) or CAN2_DIN (J1 H13) | rising edge | second time path beside SDP0. Use CAN2_DIN if it gives hardware time stamps. Set both pins as inputs |
| Switch interrupt | GPIO62 | low | |
| Switch reset | GPIO61 | **high holds the switch in reset** | Leave it as input or low |
| Switch and memory | I2C7 | | 3.3 V side at 400 kHz or below |
| RK-NAV | UART2 | | 921600 baud, 8N1 |
| RK-PWR | UART5 | | |

- Radar number and chip select follow the table in section 3.6. The software document proposed another map (R3 on SPI3 CS0, R4 on SPI3 CS1). For R1 to R4 numbering use this table: J6 pin pairs decide.
- Use the switch as a plain switch. Turn off ports 6 and 7 at start. Set the PTP mode of the switch over I2C.
- The clock of the I210 is the master. The switch must run as a transparent clock, or the lidar sees its queue delay.

## 13. Verification results

Nothing here was measured on a real board. No signal simulation was done.

From [build-report.json](build-report.json), written by the build:

| Check | Result |
|---|---|
| Netlist against the source | 341 nets match |
| Electrical rule check | 0 errors, 0 warnings, no overrides |
| Design rule check with schematic parity | 0 errors, 0 warnings, no overrides |
| Unrouted connections | 0 |
| Parts, track segments, vias | 382, 3481, 1090 |

The build leaves some KiCad checks off for all boards of this kit. In the ERC these are single global labels, pins off the grid, four way junctions, simulation models and three library and footprint link checks. In the DRC they are the silkscreen, text size, missing courtyard and library comparison checks. Look at the silkscreen in the gerber viewer before ordering. The build also prints a warning that C21 and C162 are close. Their courtyards do not overlap in the DRC.

Other scripts, run on the same board file:

| Script | Result |
|---|---|
| [check_mating.py](check_mating.py) | PASS. 560 pads of J1 against J18 of the original carrier file, largest offset 0.00 µm (limit 50 µm). 55 signal and supply pins and 239 ground pins have the expected carrier net |
| [check_mating.py](check_mating.py) with the RK-CAR board file | PASS, same numbers |
| [check_isolation.py](check_isolation.py) | PASS. 53 cable side nets. No other copper closer than 1.49 mm in the top view, for all 36 pairs of layers |
| [pair_lengths.py](pair_lengths.py) | Table in section 5 |
| [impedance.py](impedance.py) | Ethernet 100.1 ohm, PCIe 84.3 ohm, PCIe neck 101.4 ohm. With ground copper 0.2 mm beside the pair: 99.3, 83.7 and 100.7 ohm |
| [ir_drop.py](ir_drop.py) | All seven rails inside the limits, table in section 6 |
| [calc.py](calc.py) | Rail voltages, power, timing and coupling values used in this document |
| [placement.py](placement.py) | 316 fitted parts are all in the placement file, 40 unfitted parts are not |

Run check_mating.py again after every change of the RK-CAR board file.

Repeat the build and the checks. The Python needs numpy, scipy, numba, matplotlib and Pillow, and KiCad 10:

```bash
cd hardware/roof_kit/electronics/tools
python -m kigen.build ../rk-net/rk_net.py --to out --reuse-route
cd ../rk-net
python placement.py
python check_mating.py
CARRIER_PCB=../rk-car/rk-car.kicad_pcb python check_mating.py
python check_isolation.py
python impedance.py
python pair_lengths.py
python calc.py
python ir_drop.py
# only after a change of parts, nets or positions, before the build:
python route.py
```

## 14. Open items before ordering

| # | Item | Why it matters |
|---:|---|---|
| 1 | Link between I210 and KSZ9567S through T5. Join two evaluation boards with a cable and check the link, then ask both vendors about one transformer with 20 mm of track on each side | One transformer between two chips on one board is common practice (MEM), but this pair of chips has not been tried. The board is useless without it |
| 2 | Order one ASP-184329-01 and one ASP-208571-01 and mate them. Confirm the 10 mm height | One distributor lists the gender the other way round. The spec names ASP-184330-01 and must change |
| 3 | All EX values against full datasheets: straps and rails of KSZ9567S, I210 power and straps, TPS62130, MCP251863 pins | The documents were not opened |
| 4 | I210 flash image and MAC addresses | The controller does not work without them. Needs an Intel tool and an address block |
| 5 | State of GPIO61 while the module starts | If the module pulls it up strongly, the switch stays in reset. R39 is 10k for this reason |
| 6 | Which of GPIO57 and CAN2_DIN has a hardware time stamp, and if CAN2_DIN is an input at 1.8 V on a T4000, which has no CAN | The second PPS path is less exact without it. Both pins get the PPS, so no board change follows |
| 7 | Space behind J2 for the plug | 35 mm to the pod wall |
| 8 | Hole pattern in the CAD: `HOLES['RK-NET']` has M3 at (4, 146), (60, 146), (4, 78), (60, 78). The board has M2.5 at (3.3, 3.3), (60.7, 3.3), (3.1, 146.8), (60.9, 146.8) and H5 at (29.80, 63.21) | The boss positions in the pod are wrong until this is changed |
| 9 | A ferrite bead in the core supply of the switch | The Microchip checklist recommends one (EX). The board has beads only on the analog 1.2 V |
| 10 | SPI at more than 8 MHz | Depends on the receive delay setting of the module |
| 11 | Nano-Fit suffix: 105310-1110 here, 105310-1210 on RK-NAV | Distributors list 105310-1110 as tin plated (EX). The other may have another plating or key. Choose one before the cable order |
| 12 | F1 hold current at 75 °C | Little margin at the peak current of RK-NAV |
| 13 | Temperature of U2 with all ports | 121 °C estimated with an assumed thermal resistance |
| 14 | EMC and ESD tests | Not done |
| 15 | HX5120NL supply | One distributor marks HX5120NLT "not recommended for new designs", others list it as active (EX). Ask the maker |
| 16 | Temperature range of the parts without a mark in section 1 | Only U1, Y1 to Y3, T1 and T5 were looked up |
| 17 | RK-NAV document gives 100 ohm for the line termination on RK-NET | The board has 120 ohm. Change the RK-NAV text |
| 18 | Radar to chip select map in software-integration.md | It differs from section 3.6. The board decides |
| 19 | Lead time of the CAN controllers | One distributor lists 36 weeks for MCP251863 (EX) |
| 20 | Pull-ups of the module on I2C7 | Not known. R48 and R49 are fitted. With module pull-ups of 1k the chips must sink about 4.1 mA |
