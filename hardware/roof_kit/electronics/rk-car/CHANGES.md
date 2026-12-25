# RK-CAR rev A: changes against the Antmicro Jetson AGX Thor baseboard

Base: `jetson-agx-thor-baseboard` 1.1.3, copyright 2025 to 2026 Antmicro, Apache License 2.0, commit 507847a5f806. Date of the changes: 2026-12-23, ECO-11 to ECO-19 on 2026-12-25.

The scripts in `scripts/` make every change from the untouched upstream files. Nobody has built or tested this board. The reasons are in short here and in full in [DESIGN.md](DESIGN.md).

## 1. Summary

| | Upstream | RK-CAR rev A |
|---|---|---|
| Outline, mounting holes, connectors | 180 x 100 mm | same place, same parts, except the order codes of J1 and J18 |
| Layers, dielectrics, net classes | 10 layers | same. In6 has 18 instead of 35 µm copper |
| Design rules | smallest hole 0.10 mm, hole to copper 0.22 mm, hole to hole 0.25 mm | 0.20 mm, 0.17 mm, 0.29 mm. Holes above 0.20 mm keep 0.22 mm to copper |
| Differential pairs | 293 nets | same copper, checked by `scripts/verify_copper.py` |
| Parts on the board | | 3 added, none removed |
| Parts fitted in the RK1 build | | 68 left out, 7 added to the build, 7 values changed. 341 parts with another order code or value text, 297 of them in the build |
| Tracks | 22953 segments | 14 removed, 34 added, on 7 nets |
| Vias | 3260 with 0.10 mm hole | 35 added, 1 moved by 0.5 mm. All small holes are 0.20 mm, filled and capped |
| Size of the board file | 86 MB | 19.4 MB |

## 2. Engineering changes

| No. | Change | Parts | Reason |
|---|---|---|---|
| ECO-01 | Module connector order code 203456-0008 (was 203456-0003) | J1 | Kit specification. Same footprint. NVIDIA staff confirm the code in a public forum thread: three ribs more on the housing, nothing else (DESIGN.md source 12) |
| ECO-02 | Three 1000 µF, 25 V polymer hybrid capacitors on SYS_VIN_HV, bottom side | In: C405, C406, C407 (Panasonic EEHZU1E102UP) | Module peak power of 200 W or 330 W for 1 ms. DESIGN.md section 4.3 |
| ECO-03 | R41 from 200 kΩ to ground to 499 kΩ to 16V_VDD (`/DCDC/16V_VDD`) | R41 | Soft start 6 ms instead of 3 ms for the new capacitors, and the highest current limit of U11 (18 A valley instead of 14 A) |
| ECO-04 | R251 from 2.37 kΩ to 4.99 kΩ | R251 | The enable pin of U75 got 1.07 V at 23.5 V. The datasheet asks for 1.6 V |
| ECO-05 | Automatic start is fixed | Out: R307, SW2 | A slide switch can move under vibration. An open pin is the automatic position |
| ECO-06 | Power for RK-NET on the FMC+ connector | Now fitted: R247, R248, R249, R320 | 12 V, 1.8 V and 3.3 V links are open upstream |
| ECO-07a | 20 V USB-PD source left out | Out: C263, C264, C265, C266, C279, C280, C281, C283, C284, C285, C287, C288, C289, C291, C292, C293, C295, C296, C297, C301, C302, C303, C304, C386, D6, D56, L4, Q24, Q25, Q39, R29, R30, R94, R125, R217, R284, R365, R371, R424, R425, R427, U63, U64, U65, U66 | The kit has no use for it. Less heat and cost |
| ECO-07b | DisplayPort switch left out | Out: C127, C128, C129, C130, C141, C142, C144, C145, C314, C315, C316, C317, C318, C319, C320, C321, C322, C323, U33 | No display in the kit. J9 stays a USB 2.0 port |
| ECO-08 | Antmicro logo removed, new marking | 15 pictures on the schematic sheets, one mask footprint and its text on the board | The license gives no right to the trademark |
| ECO-09 | Start chain: R288 from 47 kΩ to 100 kΩ, C251 and C226 from 1 µF to 4.7 µF. R308 from 100 kΩ (not fitted, across C251) to 10 kΩ (fitted, drain of Q22 to `+5V_AON`) | R288, R308, C251, C226 | The simulated button press must outlast the debounce time of U70, also after a gap of the 23.5 V of less than one second. DESIGN.md section 5.2 |
| ECO-10 | Clock cell left out | Out: BT1 | Rated for -20 to +60 °C only. DESIGN.md section 7.3 |
| ECO-11 | Camera supplies on J11 and J10 come up without software | Now fitted: R165, R174 (10 kΩ, value as upstream) | Upstream leaves the enable of U44 to U47 low until software sets the expander U71. RK-CAM4 has no camera power and no I2C before that. U71 can still switch the supplies off. DESIGN.md section 9.2 |
| ECO-12 | Via holes 0.20 mm instead of 0.10 mm, resin filled and copper capped | 3260 upstream vias, 23 thermal holes of U30, 2 signal vias of ours | Hardly any maker drills 0.10 mm through 1.7 mm. Now the drill file can be ordered as it is. Pads, tracks and planes are the same. Checked by `scripts/check_holes.py`. DESIGN.md section 8.2 |
| ECO-13 | R24 from 10 kΩ to 2.2 kΩ | R24 | The off level of VIN_PWR_ON was 0.556 V, inside the threshold range of the transistors on that net. Now 0.14 V. DESIGN.md section 5.1 |
| ECO-14 | J18 order code ASP-184330-01 (was ASP-208571-01) | J18 | The upstream code is a tin-lead part. Same 560 pads. **The maker has to confirm gender and the 10 mm stack. Buy one pair and mate it by hand first.** DESIGN.md section 9.4 |
| ECO-15 | Capacitors on the 23.5 V bus: 10 µF 35 V X6S (was 22 µF 25 V X5R) | C28, C29, C42, C43, C45, C46, C241, C242, C267, C268, C269, C270, C271, C273, C274, C275, C276, C277, C308, C309, C370, C371, C372, C373 | The bus reaches 24 V and is cut at up to 25.5 V. No margin for a 25 V part. DESIGN.md section 4.2 |
| ECO-16 | Order codes for 105 or 125 °C | All other 22 µF 0805, all 0.1 µF 0402, all 22 µF 0603, all 10 µF 0402, six 4.7 µF 0402 at the driver supplies, U3 (H grade). List in DESIGN.md section 12 | X5R ends at 85 °C, the board gets warmer beside the converters. Capacitors on 5 V rails are rated for 10 V. The eleven 10 µF 0402 on 5 V changed to a 10 V part, which is still X5R |
| ECO-17 | Value text only: C30 and C34 read `C_4u7_35V_X5R_0603` | C30, C34 | Upstream writes 2.2 µF on C30 and orders 4.7 µF, 35 V. The order code was right |
| ECO-18 | In6 with 18 µm copper (was 35 µm). Job file asks for controlled impedance | stackup | In5 and In6 are the two sides of one core. No impedance changed. DESIGN.md section 8.1 |
| ECO-19 | Power connector for large FMC cards left out. J4 and J20 are no longer in the BOM and in the placement file | Out: J8 | RK-NET does not reach J8, and the connector is hard to buy. J4 and J20 are bare pads for a Tag-Connect cable |

"Out" means the DNP attribute in the schematic and in the board. The footprints and the copper stay, so any of these parts can be fitted by hand.

## 3. Layout changes

- One SYS_VIN_HV area and three ground areas on B.Cu for C405 to C407.
- 12 vias (0.6 / 0.3 mm) from that area into the SYS_VIN_HV plane on In4, and 21 ground vias.
- Three slow tracks moved out of the way: `+3V3_AON` (0.3 mm), `+12V` (0.1 mm, small current), `~USBC2_INT` (with 2 signal vias, short piece on In5).
- R41 pin 1 cut from ground and joined to pin 15 of U11 (F.Cu, 0.15 mm).
- R308 pin 2 cut from `~PWR_BTN` and joined to `+5V_AON` (F.Cu, 0.1 mm). `~PWR_BTN` goes round R308 on the left, its via moved by 0.5 mm, and a short piece on In5 follows.
- Zones that touch a change are filled again. Outside the areas above the fill differs from upstream by slivers of at most 44 µm.
- No differential pair and no reference plane under a pair was changed.
- ECO-12 to ECO-19 move no copper. Against the version before them all 22973 track segments, 3295 vias and 5067 pads have the same place, size and net, and the zone fills are the same to less than 1 µm. Only the holes changed.

## 4. Marking and files

| Item | Change |
|---|---|
| Names | Project, board and root sheet renamed to `rk-car` |
| Title blocks | "RK-CAR compute carrier for Jetson T4000/T5000", rev A, with the origin and the Antmicro copyright |
| Silkscreen | "RK-CAR rev A", "Derived from Antmicro jetson-agx-thor-baseboard 1.1.3", "Apache-2.0, see LICENSE and NOTICE" |
| Silkscreen at J2 | "23.5 V DC 11 A, Max 24 V DC" instead of "24 V DC 15 A, Peak 20 A" |
| Silkscreen at SW2 | "ON / OFF Auto-startup" removed |
| Fields | New reasons in the field "RK-CAR change" of the BOM |
| Placement file | The 134 test points are taken out. They are copper, not parts |
| Order notes | `scripts/order-notes.txt`, copied into the gerber zip and into `fab/` |
| Board file | Footprint artwork on the fab, user and overlay layers removed, zone outlines rounded to 0.1 µm. Copper, mask, paste, courtyard, edge and silkscreen are the same, see `verification/copper-comparison.json` |
| Not copied | Pictures and documents of the upstream repository, the Antmicro library tables |

## 5. Tools of this folder

| Script | Task |
|---|---|
| `scripts/build.sh` | Runs everything: schematic, board, DRC, comparison, fabrication files, simulation, tables |
| `scripts/config.py` | The change list as data |
| `scripts/eco_sch.py`, `scripts/eco_pcb.py` | Apply the changes to the schematic and to the board |
| `scripts/shrink.py` | Removes artwork and shortens the board file |
| `scripts/verify_copper.py`, `scripts/dump_geometry.py` | Compare copper, drill and netlist with upstream |
| `scripts/check_holes.py` | Ring, distance to copper and distance between holes for every hole of the board (ECO-12) |
| `scripts/order-notes.txt`, `scripts/check_order_notes.py` | Text for the board maker, and the check that DESIGN.md, the drill file and the job file agree with it |
| `scripts/lengths.py` | Measures the differential pairs |
| `scripts/bom.py`, `scripts/report.py`, `scripts/pin_tables.py` | BOM, build report, tables of DESIGN.md |
| `sim/peak_load.py` | ngspice simulation of the module peak load |
| `sim/start_chain.py` | ngspice simulation of the automatic start after a gap of the supply |
| `sim/vcc_input.py` | Input ripple of U11 with the capacitors of ECO-15, by formula |
