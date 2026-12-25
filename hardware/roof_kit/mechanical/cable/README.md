# Connector, cable and inside wiring

This folder defines the one plug on the pod, the one cable to the car and every harness inside the pod.

**Status: paper design.** Nothing was bought, built or tested. No maker drawing could be opened from this workspace. All connector data comes from search excerpts or from memory and must be checked in the drawings before an order.

| Mark | Meaning |
|---|---|
| EX | read in a search excerpt of a maker or dealer page. The page itself was not opened |
| MEM | from memory, no source seen |
| EST | estimate |
| CALC | calculated in [cable.py](cable.py) |

| File | Content |
|---|---|
| [cable.py](cable.py) | Lengths, voltage drop, drawings. `python3 cable.py`. With `--cad` it also measures gaps against [pod.py](../pod/pod.py) |
| [cable.json](cable.json), [cad_check.json](cad_check.json) | Results |
| [cutout.svg](cutout.svg) | Cut-out for the housing |
| [cable.svg](cable.svg) | Cable with its branches |
| [position.svg](position.svg) | Old and new position of the connector |

## 1. Result

- **One connector is enough.** A MIL-DTL-38999 series III connector, shell 25, insert 25-17. It has 6 contacts of size 8 and 36 contacts of size 22D (EX).
- Four size 8 contacts carry the battery, two for each pole. One carries 10GBASE-T as an octaxial contact. One is spare.
- The pod has the pins, the cable has the sockets. The live side is the cable.
- **The connector must move.** It does not fit at the rear right corner of the spec (x -210, y -100, z 72). The space between the pocket of radar R4 and the fan bay is 9 mm wide. The 31 mm hole in `pod.py` cuts into both.
- **New position: right side wall, x -80, y -200, z 70, axis to the right.** The cable leaves the plug to the rear and down.
- With 4.5 m of cable the drop is 0.44 V at the 33.6 A limit of RK-PWR and 0.65 V at 50 A (CALC).
- RK-PWR brings out **one** CAN FD pair, not two. The five radar buses stay inside the pod.

![Position](position.svg)

## 2. Connector families

Need: 50 A for each pole through two contacts, 10GBASE-T, 16 small contacts, IP67, one hand, 46 x 50 mm of wall between floor and lid.

"At 60 °C" is my estimate from the rated current and the highest contact temperature, I x sqrt((Tmax - 60) / (Tmax - Tref)), with Tmax 175 °C and Tref 25 °C for 38999, 125 °C and 25 or 40 °C for the others (MEM). It is not read from a derating curve. Two contacts never share evenly. The check uses 60 to 40, so 30 A in the worse contact.

| Family | Power contacts | Ethernet | Small contacts | Size and depth | Sealing | Mating cycles | Verdict |
|---|---|---|---|---|---|---|---|
| **38999 series III, shell 25, insert 25-17** | 6 x size 8, 46 A each (EX). About 40 A at 60 °C (EST) | Octaxial contact in a size 8 cavity, 10GBASE-T, Cat 6A (EX) | 36 x 22D, 5 A (EX) | Flange 46 x 46, plug Ø 48, 65 mm free behind the wall (EST) | IP66 in a dealer listing (EX). Contacts sealed on both sides | 500 (EX) | **Chosen.** Everything in one round plug. Most costly option |
| Harting Han-Modular 6B: CC module, Domino RJ45 cube, Domino HD cube | 4 x 40 A, 1.5 to 6 mm² (EX). About 35 A at 60 °C (EST) | RJ45 cube, 10 Gbit/s, Cat 6A, -40 to +70 °C (EX) | 16 x 4 A (EX) | Housing 85 x 48.4 x 31.3 (EX), cable hood about 73 x 43 x 75 (MEM) | IP65, IP67 with special housings (EX) | 500 (EX) | **Fallback.** All parts are catalogue parts. The insert is open to the inside of the pod when the plug is off and the cap is missing |
| M40 hybrid, round (Sealcon, Hummel, Phoenix Contact, Conec) | 55 to 70 A (EX) | 100 Mbit/s (Sealcon), Cat 5 (Conec) (EX) | a few | about Ø 40 | IP67, IP69K (EX) | not found | No. No part with 10GBASE-T found |
| ecomate RM and Aquarius, Amphenol Sine | up to 45 A (EX). About 36 A at 60 °C (EST) | none | mixed layouts | shell 8 to 18 (EX) | IP67, IP69K (EX) | not found | No. Needs a second plug for the network |
| Deutsch DTP, TE | 25 A for each size 12 contact (EX) | none | none | small | IP68 (EX) | not found | No. Two contacts give 50 A with no margin and there is no network |
| Han Q 4/2, Harting | 4 x 40 A (EX) | none | 2 x 10 A (EX) | one lever | IP65 or IP67 with the housing | 500 (MEM) | Only as half of a two plug solution |
| M12 X-coded, Phoenix Contact 1404549 or 1408645 | none | 10 Gbit/s (EX) | none | Ø 16 thread | IP65, IP67 (EX) | not found | Only as the other half of a two plug solution |

**Why not two plugs:** Han Q 4/2 plus M12 X-coded has two contacts for signals. The kit needs at least eleven. A third plug would follow. One connector fits, so the exception in the project notes is not needed.

**Other 38999 inserts checked:** 19-18 has 4 size 8 contacts. With one for the network three are left, so one pole has a single 46 A contact behind a 50 A fuse. 25-20 mixes contact sizes in one pole. 25-8 has no small contacts (all EX).

**Sources (excerpts):** [38999 high power, 46 A](https://amphenol-aerospace.com/products/high-power-38999), [insert 25-17 and size 8 contacts](https://www.glenair.com/supernine/high-speed/pdf/signal-power-and-rf-contacts-plus-insert-arrangements.pdf), [octaxial contacts](https://www.amphenol-aerospace.com/resources/literature/view/octonet-catalog-section.pdf), [plug listing with 500 cycles and IP66](https://www.peigenesis.com/en/shop/part-information/TV06QDT2517SE/APH/EACH/4399367.html), [shell dimensions](https://www.amphenol.co.uk/wp-content/uploads/2024/07/D38999.pdf), [Han IP67 housing](https://www.harting.com/en-US/p/Han-6B-IP67-housing-SL-C-09300061308), [Han CC](https://www.harting.com/en-AR/p/Han-CC-Protected-module-crimp-male-09140043041), [Domino RJ45](https://www.harting.com/en-RO/p/Han-Domino-RJ45-cube-gender-changer-F-1-09149451101), [Domino HD](https://www.harting.com/en-US/p/Han-Domino-HD-cube-crimp-M-1-09149161001), [M40 hybrid](https://www.sealconusa.com/products/circular-connectors/m40-hybrid). [M40, Hummel](https://www.hummel.com/fileadmin/user_upload/hummel_com/Rundsteckverbinder/Print/Fly-M40-en.pdf), [ecomate RM](https://www.mouser.com/datasheet/2/18/1/CAT_ECOMATE_RM-1150158.pdf), [ecomate Aquarius](https://www.mouser.com/pdfDocs/ecomate-Aquarius-Flyer-2018-6.pdf), [Han Q 4/2](https://b2b.harting.com/ebusiness/1x/Han-Q-4-2-F-c/09120063141). The rows for DTP and M12 rest on search excerpts without a kept link.

### What the choice does not prove

- **IP67.** The dealer listing says IP66. Series III is known for water immersion (MEM). A statement of the maker for the mated pair and for the caps is missing.
- **Power contacts in quadrax cavities.** One maker says that high speed contacts replace size 8 power contacts in the same cavity (EX). The other direction, for the shells below, is not confirmed.
- **Sealing on 8 AWG wire.** The wire range of the rear seal for size 8 was not found. Sealing boots D38999/62 exist for size 8 contacts (EX).
- **Coupling by hand.** Triple start thread, about one turn, self locking (MEM). The torque for shell 25 was not found.

## 3. Order list

"Seen" means that the code stands in a dealer or maker excerpt for this part. It does not mean that the part was confirmed as right for this use.

| Part | Side | Order code | Qty | Code seen |
|---|---|---|---|---|
| Receptacle, wall mount, pins, key A, nickel-PTFE finish, less contacts | pod | TVP00QDT-25-17PA-LC | 1 | yes, [dealer](https://pcxco.com/product/amphenol-aerospace-tvp00qdt-25-17pa-lc/) |
| Plug, sockets, key A, nickel-PTFE finish | cable | TV06QDT-25-17SA | 1 | yes, [dealer](https://www.trustedparts.com/en/search/TV06) |
| Power pin, size 8, for 8 AWG | pod | 10-497448-075 | 4 | yes, [dealer](https://www.digikey.com/en/products/detail/amphenol-aerospace-operations/10-497448-075/5471852) |
| Power socket, size 8, for 8 AWG | cable | 10-497446-075 | 4 | yes, [dealer](https://www.mouser.com/ProductDetail/Amphenol-Aerospace/10-497446-075) |
| Octaxial pin for cable PIC E6A3826 | pod | 21-032904-051 | 1 | yes, [maker](https://www.amphenol-aerospace.com/resources/literature/view/octonet-catalog-section.pdf). Which of -904 and -905 is the pin: from -905 listed as socket |
| Octaxial socket for cable PIC E6A3826 | cable | 21-032905-051 | 1 | yes, same page |
| Pin 22D | pod | M39029/58-360 | 16 | no, MEM. Skip if they come with the shell |
| Socket 22D | cable | M39029/56-348 | 15 | no, MEM. Same |
| Sealing plug, size 8, power cavity | both | MS27488-8-3 | 2 | yes, [maker](https://www.mouser.com/datasheet/2/18/1/38999_contacts_sealplug_finish-1153361.pdf) |
| Sealing plug, 22D | both | 10-405996-022 | 41 | yes, same page |
| Boot for size 8 | both | D38999/62 | 10 | yes, without the full code |
| Backshell, 90 degrees, shell 25, sealed, with band | cable | 443HN042 with shell code 25 | 1 | pattern only, [maker](https://www.glenair.com/circular-connector-backshells-and-accessories/series-44-banding-backshell/pdf/443h-042.pdf) |
| Cap for the receptacle, with cord | pod | D38999/33Z25N | 1 | yes, [dealer](https://www.digikey.ie/en/products/detail/amphenol-pcd/D38999-33Z25N/11619380). IP rating not stated |
| Cap for the plug, with cord | cable | D38999/32Z25N | 1 | no. The same cap with finish W was seen |
| Flange gasket, shell 25, conductive | pod | 930-2599-844 | 1 | yes, [dealer](https://www.newark.com/spacecraft-components/930-2599-844/flange-gasket-size-25-silicone/dp/68Y4409) |
| Fuse 40 A for T4000 or 50 A for T5000, M5 | cable | 0498040.M or 0498050.M | 1 | the second yes, the first in the [table](https://www.littelfuse.com/assetdocs/littelfuse-datasheet-0498-midi-32v-ih?assetguid=ed14a21c-ef2b-4146-a5d2-8c2bc53ddfec) without the suffix |
| Closed fuse holder for this fuse | cable | open | 1 | no |
| Crimp tool, size 8 power | tool | M22520/23-01, die M22520/23-02, positioner M22520/23-09 | 1 | yes, [tool maker](https://www.mouser.com/datasheet/2/697/WA23_ds-971438.pdf). Match with this contact not confirmed |
| Crimp tool, 22D | tool | M22520/2-01, positioner 2-09 for pins, 2-07 for sockets | 1 | tool yes, positioners MEM |
| Crimp tool, octaxial contact | tool | inner M22520/2-01. Outer GS206 with G2P1907 | 1 | seen for the -121 version of the contact. Take the tool from the sheet for -051 |

- **Key.** Both halves must have the same key letter. A plug TV06QDT-25-17S without letter does not fit a receptacle with key A.
- **All parts of the octaxial pair must come from one maker.**
- **Second source:** Glenair Series 23 SuperNine with insert 25-17. Its RJ45 lead [8571-0004](https://www.glenair.com/el-ochito-octaxial-contacts/pdf/white/8571-0004.pdf) comes finished and tested, 305 mm or longer, plug rated -40 to +85 °C (EX). That saves the hardest crimp. The full shell code with 25-17 was not found in any listing. Ask the maker first.
- **Do not use 8571-0003.** It is limited to -10 to +60 °C (EX).

**Fallback, Han 6B:** pod: housing 09 30 006 1308, frame 09 14 006 0313, module 09 14 004 3041 with contacts 09 32 000 6108, cubes 09 14 945 1001 and 09 14 916 2001. Cable: hood 19 30 006 0547, frame 09 14 006 0361, module 09 14 004 3141 with contacts 09 32 000 6208, cube 09 14 945 1101 and the matching HD cube (code not seen). All others were seen (EX). The cut-out is 48 x 35 mm in one excerpt and 52 x 35 mm from memory, screws at 70 x 32 mm. The housing is 85 mm wide, so its middle must lie at about x -62 or further forward (not checked in the CAD). With 6 mm² wires the drop is 40 % higher.

## 4. Pins

The real cavity letters and numbers of insert 25-17 were not found. The names below belong to this project. **Before the build, give each name a cavity from the maker drawing.** Put L1 and L2 next to each other, the same for L3 and L4, and keep L5 away from them if the layout allows it. S1 and S2 must be neighbours, also S13 and S14.

| Name | Size | Signal | Pod side goes to | Car side goes to |
|---|---|---|---|---|
| L1, L2 | 8 | Battery + | RK-PWR J1 | Fuse, battery + |
| L3, L4 | 8 | Battery - | RK-PWR J101 | Battery - |
| L5 | 8 octaxial | 10GBASE-T, 4 pairs, own screens | RJ45 of the SFP+ module in RK-CAR J12 | RJ45 plug |
| L6 | 8 | spare | sealing plug | sealing plug |
| S1 | 22D | SVC_CAN_H | J11 pin 3 | CAN plug pin 7 |
| S2 | 22D | SVC_CAN_L | J11 pin 4 | CAN plug pin 2 |
| S3 | 22D | CAN screen and ground | J11 pin 2 | CAN plug pin 3 |
| S4 | 22D | ESTOP_OUT | J11 pin 5 | Stop switch |
| S5 | 22D | ESTOP_RET | J11 pin 6 | Stop switch |
| S6 | 22D | IGN_SENSE | J11 pin 8 | Ignition tap, 1 A fuse |
| S7 | 22D | PWR_EN, to ground = off | J11 pin 7 | Off switch |
| S8 | 22D | Ground for S7 | J11 pin 2 | Off switch |
| S9 | 22D | VSTBY, 5 V, 0.5 A | J11 pin 1 | sealing plug, no wire |
| S10, S11 | 22D | Motion permitted contact, 60 V, 0.1 A | J14 | Two way plug |
| S12 | 22D | Console VBUS | RK-CAR J7 | USB-A plug pin 1 |
| S13, S14 | 22D | Console D-, D+ | RK-CAR J7 | USB-A plug pins 2, 3 |
| S15 | 22D | Console ground | RK-CAR J7 | USB-A plug pin 4 |
| S16 | 22D | Screen of the console cable | cable screen | cable screen |
| S17 to S36 | 22D | spare, 20 cavities | sealing plugs | sealing plugs |

- S3 and S8 share J11 pin 2. Join them in the pod with one crimp splice.
- **The console is the service serial port.** RK-CAR J7 is a USB serial converter on UART3, 115200 baud. The service UART of RK-PWR (J12) is an inside link to RK-NET and does not leave the pod.
- Use a finished USB-A to USB-C cable (USB 2.0) in the pod and cut off the A end. Its C plug already contains the resistor that J7 needs.
- **Stop loop.** It is one channel and not a safety function. See [RK-PWR](../../electronics/rk-pwr/DESIGN.md), section 3.10.
- **If both battery negative contacts open,** the supply current looks for another way through S3, S8, S15 and the screens. Use an isolated USB adapter and keep both contacts.
- **Plug and unplug with the kit off.** The contacts are not made to break 20 to 30 A.

## 5. Cable from the pod to the car

![Cable](cable.svg)

| Item | Value |
|---|---|
| Pod to split in the car | 2.5 m. The way on the reference vehicle is 1.6 m to the inside of the tailgate (CALC), the rest is a loop for other cars |
| Split to battery | 2.0 m in the trunk (total 4.5 m), or 5.5 m to the front (total 8.0 m) |
| Split to computer or switch | 3.0 m (total 5.5 m), one piece from contact to RJ45 |
| Battery wires | 4 x 8 AWG (8.4 mm²), tinned copper, cross-linked or ETFE insulation, 125 °C or more, about 5.3 mm outside (MEM) |
| Front battery | after the split one 25 mm² wire for each pole, crimped and sealed splice |
| Network | Cat 6A, 4 x 2 x 26 AWG, each pair screened, type PIC E6A3826 (EX) |
| CAN FD | 1 pair 24 AWG, 120 ohm, screened |
| Stop, contact, ignition, off switch | 8 x 22 AWG with one screen, 7 used |
| Console | USB 2.0 cable. Pod to USB-A plug no more than 3.0 m. The limit of USB 2.0 is 5 m (MEM) |
| Bundle | about 18 mm, 21 mm with copper braid and jacket (CALC from EST wires) |
| Jacket | heat shrink that resists fuel and sunlight over the braid, type DR-25 (MEM). Bonded to the backshell |
| Screen | braid clamped all round in the backshell. In the car connected to battery - at the split |
| Bend radius | 90 mm fixed, 180 mm when moved (EST, four and nine times the diameter) |
| Mass | about 0.55 kg/m (EST) |

### Voltage drop

Copper at 60 °C, two wires and two contacts for each pole, fuse at 65 mV at its rated current (EX), 26 mV for a contact at 46 A (EX), 0.5 mohm for all lugs and crimps (EST). The last column gives the battery voltage for the three cables in the same order.

<!-- begin drop -->
| Load | Current (A) | Fuse (A) | Battery in the trunk: drop (V) | Battery in front, 8 AWG all the way: drop (V) | Battery in front, 25 mm2 after the split: drop (V) | Battery voltage needed for 9.5 V at the pod (V) |
|---|---|---|---|---|---|---|
| T4000, 9.5 V, all loads (CALC in RK-PWR) | 24.7 | 40 | 0.33 | 0.54 | 0.45 | 9.8 / 10.0 / 9.9 |
| T5000, 9.5 V, all loads (CALC in RK-PWR) | 29.5 | 50 | 0.39 | 0.63 | 0.52 | 9.9 / 10.1 / 10.0 |
| Limit of RK-PWR | 33.6 | 50 | 0.44 | 0.72 | 0.60 | 9.9 / 10.2 / 10.1 |
| 40 A, fuse rating T4000 | 40.0 | 40 | 0.54 | 0.87 | 0.72 | 10.0 / 10.4 / 10.2 |
| 50 A, fuse rating T5000 | 50.0 | 50 | 0.65 | 1.07 | 0.89 | 10.2 / 10.6 / 10.4 |
<!-- end drop -->

- Two 8 AWG wires for each pole make 6 W of heat per metre at 50 A and 2.7 W at 33.6 A (CALC). That is fine in free air. Do not put the bundle into closed foam.
- RK-PWR switches off at 7.88 V and starts at 8.33 V. The T5000 peak of 1 ms is not in this table. It needs 9.5 to 10.5 V at the pod (simulated in RK-PWR).
- RK-PWR assumed 15 mohm and 2 µH for battery and cable. The 4.5 m cable alone has 13 mohm with its fuse. With 8 m it has 21 mohm. **Run the T5000 peak simulation again for a battery in front.**

### Way on the car

| Point | Kit x, y, z (mm) | Fixing |
|---|---|---|
| Plug | -80, -200, 70 | Backshell turned 45 degrees: the cable leaves to the rear and down |
| Below the pod corner | -160, -242, 8 | none. The cable must be lower than z 42 from x -120 on, or it stands in front of radar R4 |
| Beside the lever | -265, -204, 2 | none. 10 mm free to the closed lever, which ends at y -179 |
| **Clamp A** | -320, -180, 12 | Cushioned clamp for 21 mm on an angle at the outer side of the rail. **Takes all pull.** Stays on the car |
| Over the rear crossbar | -380, -178, 12 | none. 4 mm beside the foot of the rail |
| **Clamp B** | -460, -178, 10 | second clamp on the same rail |
| Roof | -540 to -1150, z -74 | three flat clips with tape, 250 mm apart |
| Rear edge of the roof | about -1200, -520 | flat section 45 x 7 mm, 0.6 m long, cables side by side |
| Tailgate | lower corner of the opening | through the seal where it is widest, then a drip loop before the split |

- Between plug and clamp A leave 40 mm of slack. The plug then comes off by hand and the pod lifts off without tools at the cable.
- Without the pod the plug gets its cap and hangs in a clip on the rail.
- **The rear edge is the weak point.** The seal must close over 6 mm thick cables and nothing may cut them. Check with paper strips and a water hose on every car type. A fixed roof gland is the better way for cars that keep the kit.
- The view of sensors was checked by angle:

<!-- begin view -->
| Angle | Degrees |
|---|---|
| R4, angle from its axis, middle of the radar | 73.4 |
| R4, angle from its axis, near edge of the radar | 64.7 |
| R4, half field of view | 65 |
| R4, highest point of the cable up to clamp B inside its horizontal view, elevation | -14.0 |
| C3, angle of the plug from its axis | 61.1 |
| C3, half field of view | 59 |
<!-- end view -->

Radar R4 measures ±7.5 degrees up and down in its main modes and ±14 degrees at very short range. The cable stays at the edge of the ±14 degrees. The plug stands right at the edge of the view of the near half of the antenna. Its effect on the radar is not known. **Test R4 with and without the cable.**

### Branches in the car

| Branch | Length after the split | End |
|---|---|---|
| Battery + | 2.0 or 5.5 m | Ring lug at the fuse holder. Fuse within 0.2 m of the battery, 4.5 Nm on its M5 studs (EX) |
| Battery - | 2.0 or 5.5 m | Ring lug at the battery post, not at the body |
| Ignition tap | 3.0 m | 22 AWG, 1 A fuse at the tap. May stay open: the kit then runs by battery voltage |
| Network | 3.0 m | Screened RJ45, Cat 6A, for 26 AWG stranded wire. Code open |
| CAN FD | 0.5 m | 9 way D-sub socket, 2 = L, 7 = H, 3 = ground. RK-PWR has 120 ohm on board (JP2). The other end needs 120 ohm too |
| Stop and off switch | 0.5 m | 4 way sealed automotive plug, code open. Without a stop switch fit a link between the two loop pins only if J14 is in use |
| Motion permitted | 0.5 m | 2 way sealed automotive plug, code open |
| Console | 0.5 m | USB-A plug |

## 6. Wiring inside the pod

The way is measured between the plugs on points in the CAD frame. The cut length adds 5 % for curves and 40 mm to work with, rounded up to 10 mm. "Smallest gap" is the distance from the surface of the cable to the next part, without the first and last piece at the plugs. The points are in `W` in [cable.py](cable.py). A gap below zero means that the housing has no opening there yet (findings 7 and 8).

<!-- begin wires -->
| ID | From | To | Wires | Plug at the start | Plug at the end | Way in the CAD (mm) | Cut length (mm) | Smallest gap (mm) |
|---|---|---|---|---|---|---|---|---|
| W1a | Connector L1, L2 | RK-PWR J1 (battery +) | 2 x 8 AWG | pin 10-497448-075, two | two ring lugs 8 AWG, M5 | 85 | 130 | 3.8 to rk_pwr_parts_steel |
| W1b | Connector L3, L4 | RK-PWR J101 (battery -) | 2 x 8 AWG | pin 10-497448-075, two | two ring lugs 8 AWG, M5 | 93 | 140 | 5.8 to rk_pwr_parts_steel |
| W2 | Connector L5 | RJ45 of the SFP+ module in RK-CAR J12 | 4 pairs 26 AWG, S/FTP | pin 21-032904-051 | shielded RJ45 plug, Cat 6A | 100 | 300 | 19.0 to pod_lid |
| W3a | Connector S1 to S9 | RK-PWR J11 | 8 x 22 AWG, S1 and S2 as twisted pair with screen | pins size 22D | 43025-0800 with 43030-0007 | 73 | 120 | 7.0 to pod_body |
| W3b | Connector S10, S11 | RK-PWR J14 | 2 x 22 AWG, twisted | pins size 22D | 43025-0200 with 43030-0007 | 119 | 170 | 7.2 to rk_car_parts_black |
| W4 | Connector S12 to S16 | RK-CAR J7 (console) | USB 2.0 cable, 28/24 AWG, screened | pins size 22D | USB-C plug, moulded | 168 | 220 | 17.8 to pod_body |
| W5 | RK-PWR J2 | RK-CAR J2 | 6 x 16 AWG | 39-01-2060, terminals for 16 AWG | 39-01-2060, terminals for 16 AWG | 247 | 300 | 4.1 to rk_car |
| W6a | RK-PWR J3 | RK-CAM4-A J1 | 2 x 20 AWG, twisted | 105307-1202 | 105307-1202 | 222 | 280 | 6.0 to pod_body |
| W6b | RK-PWR J4 | RK-CAM4-B J1 | 2 x 20 AWG, twisted | 105307-1202 | 105307-1202 | 291 | 350 | 6.0 to pod_body |
| W7 | RK-PWR J5 | Lidar L0, power | 2 x 20 AWG in the lidar cable | 105307-1202 | plug of the lidar cable | 438 | 510 | -4.0 to pod_dome |
| W8 | RK-NET J2 | Lidar L0, data | 4 pairs, screened, in the lidar cable | ix type A plug 90 degrees, 09 45 181 2580 | plug of the lidar cable | 383 | 450 | -4.0 to pod_dome |
| W9p | RK-PWR J8 | Radar branch point | 10 x 22 AWG, five twisted pairs | 105308-1210 | branch | 103 | 150 | 2.4 to rk_net |
| W9c | RK-NET J6 | Radar branch point | 5 pairs 24 AWG 120 ohm, screened | 105308-1210 | branch | 19 | 60 | 3.5 to pod_lid |
| W9.0 | Radar branch point | Radar R0 | 1 power pair, 1 CAN pair | branch | 8 way radar plug, MX series | 292 | 350 | 10.3 to rk_cam4_a_parts_black |
| W9.1 | Radar branch point | Radar R1 | 1 power pair, 1 CAN pair | branch | 8 way radar plug, TE | 275 | 330 | 3.8 to radar_r1_housing |
| W9.2 | Radar branch point | Radar R2 | 1 power pair, 1 CAN pair | branch | 8 way radar plug, TE | 541 | 610 | 3.8 to radar_r2_housing |
| W9.3 | Radar branch point | Radar R3 | 1 power pair, 1 CAN pair | branch | 8 way radar plug, TE | 149 | 200 | 3.8 to radar_r3_housing |
| W9.4 | Radar branch point | Radar R4 | 1 power pair, 1 CAN pair | branch | 8 way radar plug, TE | 400 | 470 | 3.8 to radar_r4_housing |
| W10a | RK-PWR J9 | Left fan | 4 x 24 AWG, leads of the fan | 105308-1204 | wired to the fan | 106 | 160 | 2.9 to rk_pwr_parts_black |
| W10b | RK-PWR J10 | Right fan | 4 x 24 AWG, leads of the fan | 105308-1204 | wired to the fan | 121 | 170 | 3.5 to fan_shroud |
| W11 | RK-NET J7 | RK-NAV J1 | 5 pairs 24 AWG, screened | 105308-1210 | 105308-1210 | 295 | 350 | 1.0 to pod_lid_cover |
| W12a | RK-NET J8 | RK-CAM4-A J7 | 1 pair 28 AWG, screened | SHR-04V-S | SHR-04V-S | 163 | 220 | 8.0 to rk_car |
| W12b | RK-NET J9 | RK-CAM4-B J7 | 1 pair 28 AWG, screened | SHR-04V-S | SHR-04V-S | 347 | 410 | 3.8 to jetson_module |
| W13 | RK-PWR J12 | RK-NET J12 | 3 x 28 AWG | SHR-04V-S | SHR-04V-S | 152 | 200 | 3.5 to rk_net_parts_grey |
| W15.0 | RK-CAM4-A J2 | Camera C0 | coax 50 ohm | FAKRA jack code Z | FAKRA jack code Z | 213 | 270 | 14.7 to camera_c0 |
| W15.1 | RK-CAM4-A J3 | Camera C1 | coax 50 ohm | FAKRA jack code Z | FAKRA jack code Z | 321 | 380 | 17.4 to pod_fins |
| W15.2 | RK-CAM4-A J4 | Camera C2 | coax 50 ohm | FAKRA jack code Z | FAKRA jack code Z | 271 | 330 | 7.3 to pod_fins |
| W15.3 | RK-CAM4-A J5 | Camera C3 | coax 50 ohm | FAKRA jack code Z | FAKRA jack code Z | 373 | 440 | 14.0 to camera_c3 |
| W15.4 | RK-CAM4-B J2 | Camera C4 | coax 50 ohm | FAKRA jack code Z | FAKRA jack code Z | 608 | 680 | -1.6 to pod_lid_side_left |
| W15.5 | RK-CAM4-B J3 | Camera C5 | coax 50 ohm | FAKRA jack code Z | FAKRA jack code Z | 326 | 390 | 12.4 to camera_c5 |
| W16a | RK-NAV J2 (main) | Antenna A0, rear | antenna cable, 50 ohm | SMA plug | fixed to the antenna | 105 | 160 | 7.5 to lidar_post_3 |
| W16b | RK-NAV J3 (heading) | Antenna A1, front | antenna cable, 50 ohm | SMA plug | fixed to the antenna | 47 | 90 | 12.5 to pod_lid_cover |
| W17 | RK-CAR J15 | Inside fan, 60 x 60 x 20 mm | 4 x 26 AWG, leads of the fan | 51021-0400 with 50058 terminals | wired to the fan | 382 | 450 | 4.0 to pod_lid |
<!-- end wires -->

W14 is missing above on purpose: the two flat cables from RK-CAM4 J6 to RK-CAR J11 and J10. 50 way, 0.5 mm, contacts on opposite sides, 50 mm, Würth 687750050002 (from the board files).

| Topic | Rule |
|---|---|
| W1 | Two lugs on each stud, one above and one below. RK-PWR was drawn for 10 AWG lugs. 8 AWG lugs are wider: no more than 14 mm, the studs are 17.5 mm apart. Hold the wires with a clamp 30 mm before the studs. The solder joint must not carry the cable. 2.2 Nm (EX) |
| W2 | 300 mm for a 100 mm way. The rest lies as one loop of 30 mm radius in the free space at x -40 to 60, y -190 to -130 |
| W3, W4, W12, W9c | Screen on one side only: at the connector for W3 and W4, at RK-NET for W12 and W9c |
| W5 | Below RK-CAR, never below C405 to C407 (x -25 to -36, y -11 to -24). Plug it in before RK-CAR goes in |
| W7 and W8 | One cable of the lidar maker with a bayonet plug. Inside the lid it divides into two wires and an ix plug. Order the version with open ends. Code open |
| W9 | One harness: two plugs on the boards, five branches. In each branch one power pair and one CAN pair with its screen. **120 ohm at the radar end.** Radar pins differ between sources. Read them in the radar manual |
| W10 | The leads of the fans go through G4 and G5. Fan pins: 1 ground, 2 supply, 3 tacho, 4 PWM |
| W11 | Pairs 3/4, 5/6, 7/8, 9/10. Tin plated terminals on both ends |
| W15 | No joint in a coax. Bend radius 30 mm or more |
| W16 | The antennas come with 5 m of cable. Order a short version or cut the cable and fit a new SMA plug |
| W17 | Fan 9GA0612P6G001, 60 x 60 x 20 mm, 12 V, 0.26 A, -20 to +70 °C, PWM and tacho ([EX](https://products.sanyodenki.com/en/sanace/dc/dc-fan/9GA0612P6G001/)). It lies flat at about x 95, y 40, z 50 to 70 (free space in the CAD, EST for the air). RK-PWR has no free fan output, so it runs from the fan connector of RK-CAR |

**Terminals:** Micro-Fit 43030-0007 for 20 to 24 AWG (EX). Mini-Fit Jr housing 39-01-2060 with terminals for 16 AWG (MEM). Nano-Fit housings 105307-1202, 105308-1204, 105308-1210 (EX) with tin plated 105300 terminals, the suffix is open. JST SHR-04V-S (MEM). PicoBlade 51021-0400 with 50058 (MEM).

**Fixing:** a cable tie on a screwed base at each point of a way where the direction changes, no more than 100 mm apart. Bases on blind M3 threads in the floor, walls and lid. No glued bases: the air reaches 70 °C.

## 7. Holes for the housing

![Cut-out](cutout.svg)

### Connector

| Item | Value | Source |
|---|---|---|
| Middle of the hole | x -80, y -200, z 70, axis along y | chosen |
| Hole | Ø 40.0 +0.2, right through | proposal. Above the M37 rear thread and below the 40.64 bore of the gasket (EX) |
| Screws | 4 x M3 x 10, A4-70, in blind threads 6.5 deep | proposal. The flange holes are made for 3.5 mm screws, gasket holes 3.86 (EX) |
| Screw square | 38.10 x 38.10 | EX |
| Bosses inside | 4 x Ø 9, 4 mm high | CALC, 2.5 mm below the lid |
| Wall | 4 mm, flange outside | from pod.py |
| Flange | 46.02 x 46.02 | EX |
| Gasket | 0.64 mm, between flange and wall | EX |
| Face | flat within 0.1, Ra 1.6, bare metal inside 46 x 46 | proposal |
| Torque | 1.0 Nm with thread lock | MEM for M3 A4-70. Check against the gasket |
| Free space inside | Ø 46 x 65 mm from the inner face, y -196 to -131 | EST. The CAD has 3 mm to the lid and nothing else inside |
| Free space outside | Ø 60 x 80 mm for plug, backshell and fingers | EST |

- The plug makes the pod 80 mm wider on the right side while the cable is on. The pod alone grows by about 24 mm (receptacle and cap, EST).
- The right word mark now ends at x -76 and lies below the flange. Move it forward by 30 mm or more.
- Close the old hole at x -210, y -100.

### Passages for the inside cables

`pod.py` has no openings for these cables. The positions are proposals. They were checked for distance to other parts, not drawn into the housing.

<!-- begin pass -->
| Hole | Middle x, y, z | Axis | Thread | For |
|---|---|---|---|---|
| G1 | 141, 60, 101 | vertical | M25x1.5 | coax of C0, C1, C2, C3 |
| G2 | -75, 156, 101 | vertical | M32x1.5 | lidar cable, RK-NAV cable, coax of C4 |
| G3 | 20, -150, 101 | vertical | M16x1.5 | coax of C5 |
| G4 | -162, 72, 78 | along x | M12x1.5 | left fan |
| G5 | -162, -72, 78 | along x | M12x1.5 | right fan |
| G6 | 163, 45, 72 | along x | M12x1.5 | radar R0 |
| G7 | 115.4, 178.3, 72 | 45 degrees, along the pocket | M12x1.5 | radar R1 |
| G8 | 115.4, -178.3, 72 | 45 degrees, along the pocket | M12x1.5 | radar R2 |
| G9 | -115.4, 178.3, 72 | 45 degrees, along the pocket | M12x1.5 | radar R3 |
| G10 | -115.4, -178.3, 72 | 45 degrees, along the pocket | M12x1.5 | radar R4 |
<!-- end pass -->

- Gland codes are open. Glands with several holes lose their IP rating if a hole does not match its cable. For finished plugs a split insert is needed.
- M12 glands take cables up to about 6.5 mm (MEM). If the radar cable is thicker, the pocket must get deeper.
- G7 to G10: from the pocket wall to the outer wall there are 27 mm along the hole (CALC). A gland and a bend need about 31 mm (EST). Use a short gland or a bonded boot.

## 8. Findings for other files

These need a decision. Nothing was changed outside this folder.

| No. | Finding | Basis | Proposal |
|---|---|---|---|
| 1 | The connector position in `spec.yaml` cannot work | CAD, section at z 70 | New position in section 7 |
| 2 | **RK-PWR J8 (radar supply) opens towards RK-NET.** The plug hits the edge of RK-NET: 119 mm³ overlap with a plug 0.7 mm above the board | CAD, plug size EST | Move RK-PWR 8 mm to the right (y). RK-NET cannot move, it hangs on RK-CAR. Then check J11 against the space of the connector |
| 3 | **RK-PWR J5, J9 and J10 open towards the rear wall.** 10.6 mm are free, plug and wire bend need about 18 mm | CAD, plug size EST | Cut the wall back at this place or move RK-PWR 8 mm forward. Forward brings its front edge below RK-CAR: check the tall parts first |
| 4 | RK-PWR J2: the plug sits 0.6 mm below RK-CAR | CAD, plug 11 mm high EST | Plug in before RK-CAR. Check the height with the latch |
| 5 | **No space for the radar plugs.** The pocket is 14 mm deep behind the corner radars and 18 mm behind R0. The plug in the CAD alone is 17 mm long | CAD | Deepen the pocket behind the plug to about 35 mm (EST) or use an angled plug. The real plugs were not measured |
| 6 | Camera C2 has 19 mm to the fins behind it. A FAKRA plug with its bend needs about 35 mm (EST). The other cameras have 36 mm or more | CAD | Cut the fins back at x 80 to 116 or use an angled plug |
| 7 | The dome has no opening for the lidar cable | CAD | Ø 14 with a grommet at x -73, y 0. The cable must stay below z 234 at 60 mm from the axis, or it stands in the lowest beam |
| 8 | The left side sheet of the fan duct crosses the coax of C4 | CAD | Hole Ø 8 with a grommet |
| 9 | The spec speaks of 5 V, stop loop and CAN on eight control contacts. With J14 and the console it is sixteen | section 4 | Take over the pin table |

## 9. Not done

- No maker drawing was opened. Hole size, depth, cavity names, wire seal, tool settings and screw torque need it.
- No derating curve was read.
- The 10GBASE-T link through the octaxial contact, 5.5 m of 26 AWG and an SFP+ copper module was not simulated or tested.
- Glands, fuse holder, sealed car plugs, RJ45 plugs, lidar cable and radar cables have no order codes.
- The mass of the inside wiring is not in the mass table of the spec.
- The connector was not drawn into `pod.py`.
