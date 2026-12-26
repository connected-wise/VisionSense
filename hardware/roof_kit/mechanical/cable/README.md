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
| [cable.py](cable.py) | Wire table, contact table, lengths, voltage drop, inductance, drawings. `python3 cable.py` writes all tables of this file. With `--cad` it also compares plug, passages and ways with [pod.py](../pod/pod.py) and measures the gaps |
| [check_wires.py](check_wires.py) | Compares every wire with the nets of the boards at both ends. `--test` puts known mistakes in and shows that they are found |
| [cable.json](cable.json), [cad_check.json](cad_check.json) | Results |
| [cutout.svg](cutout.svg) | Cut-out for the housing |
| [cable.svg](cable.svg) | Cable with its branches |
| [position.svg](position.svg) | Position of the connector in the pod |

## 1. Result

- **One connector is enough.** A MIL-DTL-38999 series III connector, shell 25, insert 25-17. It has 6 contacts of size 8 and 36 contacts of size 22D (EX).
- Four size 8 contacts carry the battery, two for each pole. One carries 10GBASE-T as an octaxial contact. One is spare.
- The pod has the pins, the cable has the sockets. The live side is the cable.
- **Place: right side wall, x -80, y -200, z 70, axis to the right.** The cable leaves the plug to the rear and down. The first place at the rear right corner (x -210, y -100, z 72) was given up. The space between the pocket of radar R4 and the fan bay is only 9 mm wide there.
- **The cable from the plug to the battery posts is 6.0 m long at most.** The loop of plus and minus must stay at or below 4 µH, or the input of RK-PWR swings. Section 5 has the numbers and says where the battery may be.
- With 4.5 m of cable the drop is 0.44 V at the 33.6 A limit of RK-PWR and 0.65 V at 50 A (CALC). With 6.0 m it is 0.56 V and 0.83 V.
- **The plug of the lidar supply has ground on contact 1 and +23.5 V on contact 2.** Older lists named a 1 x 2 plug with plus on contact 1, like the camera plugs. A cable made from them would reverse the supply of the lidar. Section 6 has every contact.
- RK-PWR brings out **one** CAN FD pair, not two. The five radar buses stay inside the pod.

![Position](position.svg)

## 2. Connector families

Need: 50 A for each pole through two contacts, 10GBASE-T, 16 small contacts, IP67, one hand, 46 x 50 mm of wall between floor and lid.

"At 60 °C" is an estimate from the rated current and the highest contact temperature, I x sqrt((Tmax - 60) / (Tmax - Tref)), with Tmax 175 °C and Tref 25 °C for 38999, 125 °C and 25 or 40 °C for the others (MEM). It is not read from a derating curve. Two contacts never share evenly. The check uses 60 to 40, so 30 A in the worse contact.

| Family | Power contacts | Ethernet | Small contacts | Size and depth | Sealing | Mating cycles | Verdict |
|---|---|---|---|---|---|---|---|
| **38999 series III, shell 25, insert 25-17** | 6 x size 8, 46 A each (EX). About 40 A at 60 °C (EST) | Octaxial contact in a size 8 cavity, 10GBASE-T, Cat 6A (EX) | 36 x 22D, 5 A (EX) | Flange 46 x 46, plug Ø 48, 65 mm free behind the wall (EST) | IP66 in a dealer listing (EX). Contacts sealed on both sides | 500 (EX) | **Chosen.** Everything in one round plug |
| Harting Han-Modular 6B: CC module, Domino RJ45 cube, Domino HD cube | 4 x 40 A, 1.5 to 6 mm² (EX). About 35 A at 60 °C (EST) | RJ45 cube, 10 Gbit/s, Cat 6A, -40 to +70 °C (EX) | 16 x 4 A (EX) | Housing 85 x 48.4 x 31.3 (EX), cable hood about 73 x 43 x 75 (MEM) | IP65, IP67 with special housings (EX) | 500 (EX) | **Fallback.** All parts are catalogue parts. The insert is open to the inside of the pod when the plug is off and the cap is missing |
| M40 hybrid, round (Sealcon, Hummel, Phoenix Contact, Conec) | 55 to 70 A (EX) | 100 Mbit/s (Sealcon), Cat 5 (Conec) (EX) | a few | about Ø 40 | IP67, IP69K (EX) | not found | No. No part with 10GBASE-T found |
| ecomate RM and Aquarius, Amphenol Sine | up to 45 A (EX). About 36 A at 60 °C (EST) | none | mixed layouts | shell 8 to 18 (EX) | IP67, IP69K (EX) | not found | No. Needs a second plug for the network |
| Deutsch DTP, TE | 25 A for each size 12 contact (EX) | none | none | small | IP68 (EX) | not found | No. Two contacts give 50 A with no margin and there is no network |
| Han Q 4/2, Harting | 4 x 40 A (EX) | none | 2 x 10 A (EX) | one lever | IP65 or IP67 with the housing | 500 (MEM) | Only as half of a two plug solution |
| M12 X-coded, Phoenix Contact 1404549 or 1408645 | none | 10 Gbit/s (EX) | none | Ø 16 thread | IP65, IP67 (EX) | not found | Only as the other half of a two plug solution |

**Why not two plugs:** Han Q 4/2 plus M12 X-coded has two contacts for signals. The kit needs at least eleven. A third plug would follow. One connector fits.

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
| Fuse holder with cover for this fuse, not sealed | cable | 04980900ZXT, Littelfuse | 1 | yes, dealer listing. Place it dry |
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

### Where the battery may be

**Rule: the way of the cable from the plug of the pod to the battery posts is 6.0 m at most, and all four battery wires stay in one tight bundle over the whole way.**

| Place of the battery | Way of the cable | Result |
|---|---|---|
| Trunk, below the trunk floor, below the rear seats | 2.5 m to the split and up to 2.0 m more, 4.5 m in total | **Allowed. This is the cable of this file** |
| Other places behind or below the front seats | measure the way. Up to 6.0 m in total | Allowed. Make the part after the split up to 3.5 m long |
| Engine bay, way through the tailgate | 6 to 7.6 m on the reference vehicle (EST) | **Not allowed as it stands.** Only if the measured way is 6.0 m or less |
| Engine bay, 8.0 m cable of the earlier version | 8.0 m | **Not allowed.** The drop of 0.72 V at 33.6 A is not the problem. The loop has 3.5 µH in a tight bundle and 5.5 µH with other cables between the poles, so one mistake in laying makes the input swing |
| Engine bay, 25 mm² wires after the split | 8.0 m | **Not allowed.** 4.5 µH, because the two thick wires lie further apart (CALC) |

A car with its 12 V battery in the engine bay and no way of 6.0 m or less needs a second battery in the trunk with its own charger. That is not designed. **This limits the cars that the pod fits.** The decision is open.

Rules for the battery wires:

- Two 8 AWG wires for each pole from the pins of the plug to the battery. No change of the wire size and no splice on the way.
- Tie the four wires every 100 mm, plus and minus side by side, best crosswise in a square. All other cables lie outside of this square.
- **Minus goes to the battery post.** The body as return would open the loop to several 100 mm.
- Fuse in plus: 40 A for T4000, 50 A for T5000, within 0.2 m of the battery post. The four wires part only for this last piece.
- Never lay plus and minus on different sides of the car.

| Item | Value |
|---|---|
| Pod to split in the car | 2.5 m. The way on the reference vehicle is 1.6 m to the inside of the tailgate (CALC), the rest is a loop for other cars |
| Split to battery | 2.0 m (total 4.5 m). For another car up to 3.5 m (total 6.0 m) |
| Split to computer or switch | 3.0 m (total 5.5 m), one piece from contact to RJ45 |
| Battery wires | 4 x 8 AWG (8.4 mm²), tinned copper, cross-linked or ETFE insulation, 125 °C or more, about 5.3 mm outside (MEM). One tight bundle from the plug to the battery |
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

Copper at 60 °C, two wires and two contacts for each pole, fuse at 65 mV at its rated current (EX), 26 mV for a contact at 46 A (EX), 0.5 mohm for all lugs and crimps (EST). The last column gives the battery voltage for the two cables in the same order.

<!-- begin drop -->
| Load | Current (A) | Fuse (A) | Battery in the trunk, 4.5 m: drop (V) | Longest cable, 6.0 m: drop (V) | Battery voltage needed for 9.5 V at the pod (V) |
|---|---|---|---|---|---|
| T4000, 9.5 V, all loads (CALC in RK-PWR) | 24.7 | 40 | 0.33 | 0.42 | 9.8 / 9.9 |
| T5000, 9.5 V, all loads (CALC in RK-PWR) | 29.5 | 50 | 0.39 | 0.49 | 9.9 / 10.0 |
| Limit of RK-PWR | 33.6 | 50 | 0.44 | 0.56 | 9.9 / 10.1 |
| 40 A, fuse rating T4000 | 40.0 | 40 | 0.54 | 0.68 | 10.0 / 10.2 |
| 50 A, fuse rating T5000 | 50.0 | 50 | 0.65 | 0.83 | 10.2 / 10.3 |
<!-- end drop -->

- Two 8 AWG wires for each pole make 6 W of heat per metre at 50 A and 2.7 W at 33.6 A (CALC). That is fine in free air. Do not put the bundle into closed foam.
- RK-PWR switches off at 7.88 V. Its input releases again at 8.33 V, but the firmware starts the kit only above 9.0 V. The T5000 peak of 1 ms is not in this table. It needs 9.5 to 10.5 V at the pod (simulated in RK-PWR).
- The simulation of the T5000 peak in RK-PWR takes 15 mohm for battery and cable. The 4.5 m cable alone has 13 mohm with its fuse, the 6.0 m cable has 17 mohm (CALC). The battery comes on top. A second simulation in RK-PWR, section 3.1, has 20 mohm and 4 µH and also rides through the peak from 9.5 V.

### Inductance of the battery loop

RK-PWR is a converter with constant power. With too much inductance in front of it the input swings. RK-PWR, [section 3.1](../../electronics/rk-pwr/DESIGN.md), gives the limit for plus and minus together: **4 µH**. In that simulation the input is quiet up to 4.5 µH and swings from 5 µH at 300 W and 9.5 V. So the reserve is small.

The table is calculated with the textbook formula for long parallel round wires, 0.4 µH/m x ln(D / r'), with the mean distance D between plus and minus and r' = 0.78 r for the inside of the copper. A search excerpt gave the same form. The formula is not exact for wires that touch. Both totals contain 0.1 µH for the wires in the pod and 0.5 µH for the last 0.3 m where the wires part to the battery posts (EST for the geometry). The inductance inside the battery is not in it.

<!-- begin loop -->
| How the wires lie | Loop (µH per m) | 4.5 m (µH) | 6.0 m (µH) | Length that reaches 4 µH (m) | Allowed |
|---|---|---|---|---|---|
| Four 8 AWG in a square, plus and minus crosswise | 0.19 | 1.5 | 1.8 | 17.7 | yes, best |
| Four 8 AWG in a square, plus beside minus | 0.33 | 2.1 | 2.6 | 10.2 | yes |
| Flat, order + - + - | 0.23 | 1.7 | 2.0 | 14.6 | yes, for the 0.6 m under the tailgate seal |
| Flat, order + + - - | 0.51 | 2.9 | 3.7 | 6.6 | no, use the order above |
| Same bundle, but the other cables lie between the poles, 12 mm | 0.61 | 3.3 | 4.3 | 5.6 | no |
| One 25 mm2 wire for each pole, touching | 0.54 | 3.0 | 3.8 | 6.3 | no |
| Two pole bundles 100 mm apart | 1.44 | 7.1 | 9.2 | 2.4 | no |
| Two pole bundles 300 mm apart, or minus to the body near the pod | 1.87 | 9.1 | 11.9 | 1.8 | no |
| **Value used for the design** | 0.36 | 2.2 | 2.8 | 9.4 | yes, up to 6.0 m |
<!-- end loop -->

- **Why 6.0 m.** A tight bundle has 2.8 µH there and keeps 1.2 µH of reserve. If somebody ties other cables between the poles, the loop has 4.3 µH. That is over the rule, but the simulated input is still quiet. The same mistake at 8.0 m gives 5.5 µH and the input swings.
- Nothing here was measured. **Measure the loop of the first cable** before it goes to a car: short the lugs of plus and minus at the battery end with the fuse in place, then measure at the pins of the plug with an LCR meter at 10 kHz. Pass: 3.4 µH or less, so that 0.5 µH remain for the last piece at the posts and 0.1 µH for the pod.
- The bench test of RK-PWR with 5 µH in front of the board is step 13 in section 11 of its DESIGN.md.

### Way on the car

| Point | Kit x, y, z (mm) | Fixing |
|---|---|---|
| Plug | -80, -200, 70 | Backshell turned 45 degrees: the cable leaves to the rear and down |
| Below the pod corner | -160, -250, 14 | none. The cable must be lower than z 42 from x -120 on, or it stands in front of radar R4 |
| Beside the lever | -262, -208, 10.5 | none |
| **Clamp A** | -322, -179.5, 13.5 | Cushioned clamp for 21 mm on the outer side of the rail, one M5 in a rivet nut. **Takes all pull.** Stays on the car |
| Beside the clamp of the rear crossbar | -390, -179.5, 13.5 | none, the rivet nut there is covered |
| **Clamp B** | -458, -179.5, 13.5 | second clamp on the same rail |
| Roof | -548 to -1150, z -66 to -72 | three flat clips with tape, 250 mm apart |
| Rear edge of the roof | about -1210, -520 | flat section 45 x 7 mm, 0.6 m long, cables side by side. **The four battery wires lie side by side in the order + - + -** |
| Tailgate | lower corner of the opening | through the seal where it is widest, then a drip loop before the split |

- The table is for crossbars 760 mm apart. Each rail has three rivet nuts at x -322, -390 and -458. Use the two that stay free beside the clamp of the rear crossbar: at 600 mm -390 and -458, at 760 mm -322 and -458, at 940 mm -322 and -390. The first one behind the pod is clamp A.
- Between plug and clamp A leave 40 mm of slack. The plug then comes off by hand and the pod lifts off without tools at the cable.
- Without the pod the plug gets its cap and hangs in a clip on the rail.
- Put a wear sleeve on the cable where it passes the edge of the roof and the tailgate (proposal, no part chosen).
- **The rear edge is the weak point.** The seal must close over 6 mm thick cables and nothing may cut them. Check with paper strips and a water hose on every car type. A fixed roof gland is the better way for cars that keep the kit.
- The view of sensors was checked by angle:

<!-- begin view -->
| Angle | Degrees |
|---|---|
| R4, angle from its axis, middle of the radar | 73.4 |
| R4, angle from its axis, near edge of the radar | 64.7 |
| R4, half field of view | 65 |
| R4, highest point of the cable up to clamp B inside its horizontal view, elevation | -13.4 |
| C3, angle of the plug from its axis | 61.1 |
| C3, half field of view | 59 |
<!-- end view -->

Radar R4 measures ±7.5 degrees up and down in its main modes and ±14 degrees at very short range. The cable stays at the edge of the ±14 degrees. The plug stands right at the edge of the view of the near half of the antenna. Its effect on the radar is not known. **Test R4 with and without the cable.**

### Branches in the car

| Branch | Length after the split | End |
|---|---|---|
| Battery + | 2.0 m, 3.5 m at most | Ring lug at the fuse holder. Fuse within 0.2 m of the battery, 4.5 Nm on its M5 studs (EX) |
| Battery - | same as battery +, tied to it | Ring lug at the battery post, not at the body |
| Ignition tap | 3.0 m | 22 AWG, 1 A fuse at the tap. The circuit works with an open wire: the kit then runs until the battery is at 11.5 V. **Then nobody can switch it off at the car, so fit the ignition wire or an off switch** ([installation guide](../../docs/installation-guide.md), section 6) |
| Network | 3.0 m | Screened RJ45, Cat 6A, for 26 AWG stranded wire. Code open |
| CAN FD | 0.5 m | 9 way D-sub socket, 2 = L, 7 = H, 3 = ground. RK-PWR has 120 ohm on board (JP2). The other end needs 120 ohm too |
| Stop and off switch | 0.5 m | 4 way sealed automotive plug, code open. Without a stop switch fit a link between the two loop pins only if J14 is in use. A stop switch does nothing while jumper JP5 on RK-PWR is closed |
| Motion permitted | 0.5 m | 2 way sealed automotive plug, code open |
| Console | 0.5 m | USB-A plug |

## 6. Wiring inside the pod

The way is measured between the plugs on points in the CAD frame. The cut length adds 5 % for curves and 40 mm to work with, rounded up to 10 mm. "Smallest gap" is the distance from the surface of the cable to the next part, without the first and last piece at the plugs. The points are in `W` in [cable.py](cable.py). Where the pod CAD draws a cable, its way and this way are the same line (compared by `cable.py --cad`). The gap is measured with straight lines between the points. Real wires are softer and lie on walls. W7, W8 and W11 are 150 mm longer than the way needs, see the row on the lid harness.

<!-- begin wires -->
| ID | From | To | Wires | Plug at the start | Plug at the end | Way in the CAD (mm) | Cut length (mm) | Smallest gap (mm) |
|---|---|---|---|---|---|---|---|---|
| W1a | Connector L1, L2 | RK-PWR J1 (battery +) | 2 x 8 AWG | pin 10-497448-075, two | two ring lugs 8 AWG, M5 | 78 | 130 | 3.8 to rk_pwr_parts_steel |
| W1b | Connector L3, L4 | RK-PWR J101 (battery -) | 2 x 8 AWG | pin 10-497448-075, two | two ring lugs 8 AWG, M5 | 86 | 140 | 3.8 to rk_pwr_parts_steel |
| W2 | Connector L5 | RJ45 of the SFP+ module in RK-CAR J12 | 4 pairs 26 AWG, S/FTP | pin 21-032904-051 | shielded RJ45 plug, Cat 6A | 100 | 300 | 14.0 to ground_stud |
| W3a | Connector S1 to S9 | RK-PWR J11 | 8 x 22 AWG, S1 and S2 as twisted pair with screen | pins size 22D | 43025-0800 with 43030-0007 | 64 | 110 | 8.3 to rk_pwr_parts_black |
| W3b | Connector S10, S11 | RK-PWR J14 | 2 x 22 AWG, twisted | pins size 22D | 43025-0200 with 43030-0007 | 111 | 160 | 8.1 to rk_car_parts_black |
| W4 | Connector S12 to S16 | RK-CAR J7 (console) | USB 2.0 cable, 28/24 AWG, screened | pins size 22D | USB-C plug, moulded | 168 | 220 | 17.1 to ground_stud |
| W5 | RK-PWR J2 | RK-CAR J2 | 4 x 16 AWG, contacts 2 and 5 stay empty | 39-01-2060 with 45750-3111 | 39-01-2060 with 45750-3111 | 285 | 340 | 0.5 to pod_body |
| W6a | RK-PWR J3 | RK-CAM4-A J1 | 2 x 20 AWG, twisted | 105307-1202 with 105300-2100 | 105307-1202 with 105300-2100 | 196 | 250 | 3.0 to pod_body |
| W6b | RK-PWR J4 | RK-CAM4-B J1 | 2 x 20 AWG, twisted | 105307-1202 with 105300-2100 | 105307-1202 with 105300-2100 | 265 | 320 | 1.0 to pod_body |
| W7 | RK-PWR J5 | Lidar L0, power | 2 x 20 AWG in the lidar cable | 105308-1204 with 105300-2100 | plug of the lidar cable | 452 | 670 | 1.8 to pod_body |
| W8 | RK-NET J2 | Lidar L0, data | 4 pairs, screened, in the lidar cable | ix type A plug 90 degrees, 09451812580XL, soldered | plug of the lidar cable | 372 | 590 | 4.0 to pod_lid |
| W9p | RK-PWR J8 | Radar branch point | 10 x 22 AWG, five twisted pairs | 105308-1212 with 105300-2100 | branch | 102 | 150 | 4.3 to rk_pwr_parts_black |
| W9c | RK-NET J6 | Radar branch point | 5 pairs 24 AWG 120 ohm, screened | 105308-1210 with 105300-1100 | branch | 18 | 60 | 4.5 to pod_lid |
| W9.0 | Radar branch point | Radar R0 | 1 power pair, 1 CAN pair | branch | 8 way radar plug, MX series | 363 | 430 | 4.8 to pod_lid |
| W9.1 | Radar branch point | Radar R1 | 1 power pair, 1 CAN pair | branch | 8 way radar plug, TE | 326 | 390 | 2.7 to pod_body |
| W9.2 | Radar branch point | Radar R2 | 1 power pair, 1 CAN pair | branch | 8 way radar plug, TE | 555 | 630 | 2.7 to pod_body |
| W9.3 | Radar branch point | Radar R3 | 1 power pair, 1 CAN pair | branch | 8 way radar plug, TE | 181 | 230 | 2.7 to pod_body |
| W9.4 | Radar branch point | Radar R4 | 1 power pair, 1 CAN pair | branch | 8 way radar plug, TE | 422 | 490 | 1.7 to rk_pwr_parts_steel |
| W10a | RK-PWR J9 | Plug of the left fan | 4 x 24 AWG, both fans in one jacket of at most 8 mm in the gland | 105308-1204 with 105300-1100 | sealed M8 plug, 4 ways, code open | 145 | 200 | 1.2 to pod_body |
| W10b | RK-PWR J10 | Plug of the right fan | 4 x 24 AWG, both fans in one jacket of at most 8 mm in the gland | 105308-1204 with 105300-1100 | sealed M8 plug, 4 ways, code open | 214 | 270 | 0.8 to rk_pwr_parts_black |
| W11 | RK-NET J7 | RK-NAV J1 | 5 pairs 24 to 26 AWG, screened, 6.5 mm outside at most | 105308-2210 with 105300-1200, gold | 105308-2210 with 105300-1200, gold | 332 | 540 | 1.4 to pod_lid |
| W12a | RK-NET J8 | RK-CAM4-A J7 | 1 pair 28 AWG, screened | SHR-04V-S with SSH-003T-P0.2-H | SHR-04V-S with SSH-003T-P0.2-H | 163 | 220 | 8.0 to rk_car |
| W12b | RK-NET J9 | RK-CAM4-B J7 | 1 pair 28 AWG, screened | SHR-04V-S with SSH-003T-P0.2-H | SHR-04V-S with SSH-003T-P0.2-H | 347 | 410 | 3.8 to jetson_module |
| W13 | RK-PWR J12 | RK-NET J12 | 3 x 28 AWG | SHR-04V-S with SSH-003T-P0.2-H | SHR-04V-S with SSH-003T-P0.2-H | 166 | 220 | 1.4 to rk_pwr_parts_grey |
| W15.0 | RK-CAM4-A J2 | Camera C0 | coax 50 ohm | FAKRA jack code Z | FAKRA jack code Z, angled | 201 | 260 | 10.3 to pod_body |
| W15.1 | RK-CAM4-A J3 | Camera C1 | coax 50 ohm | FAKRA jack code Z | FAKRA jack code Z, angled | 355 | 420 | 2.8 to pod_body |
| W15.2 | RK-CAM4-A J4 | Camera C2 | coax 50 ohm | FAKRA jack code Z | FAKRA jack code Z, angled | 93 | 140 | 5.3 to pod_body |
| W15.3 | RK-CAM4-A J5 | Camera C3 | coax 50 ohm | FAKRA jack code Z | FAKRA jack code Z, angled | 390 | 450 | 1.6 to fan_inside |
| W15.4 | RK-CAM4-B J2 | Camera C4 | coax 50 ohm | FAKRA jack code Z | FAKRA jack code Z, angled | 547 | 620 | 3.8 to pod_body |
| W15.5 | RK-CAM4-B J3 | Camera C5 | coax 50 ohm | FAKRA jack code Z | FAKRA jack code Z, angled | 336 | 400 | 3.3 to rk_pwr_parts_steel |
| W16a | RK-NAV J2 (main) | Antenna A0, rear | antenna cable, 50 ohm | SMA plug | fixed to the antenna | 100 | 150 | 3.3 to nav_sma_plugs |
| W16b | RK-NAV J3 (heading) | Antenna A1, front | antenna cable, 50 ohm | SMA plug | fixed to the antenna | 76 | 130 | 5.1 to nav_sma_plugs |
| W17 | RK-CAR J15 | Inside fan 9GT0612P4G001, 60 x 60 x 25 mm | 4 x 26 AWG, leads of the fan | 51021-0400 with 50079-8000 | wired to the fan | 176 | 230 | 4.1 to jetson_module |
<!-- end wires -->

W14 is missing above on purpose: the two flat cables from RK-CAM4 J6 to RK-CAR J11 and J10. 50 way, 0.5 mm, contacts on opposite sides, 50 mm, Würth 687750050002 (from the board files).

| Topic | Rule |
|---|---|
| W1 | Two lugs on each stud, one above and one below. The lug may be 14 mm wide at most, the studs are 17.5 mm apart. TE 160013 is 11.9 mm wide (EX). Hold the wires with a clamp 30 mm before the studs. The solder joint must not carry the cable. 2.2 Nm (EX) |
| W2 | 300 mm for a 100 mm way. The rest lies as one loop of 30 mm radius in the free space at x -40 to 60, y -190 to -130 |
| W3, W4, W12 | Screen on one side only: at the connector for W3 and W4, at contact 3 of RK-NET for W12 |
| W5 | **Four wires, not six.** Since RK-PWR stands 8 mm further to the right, a post of RK-CAR stands in front of contacts 2 and 5 of RK-PWR J2, 0.4 mm behind the plug (CAD, plug size EST). A wire there would rub on the post at 23.5 V. Contacts 1, 3, 4 and 6 get wires. At the 11 A limit of RK-PWR each contact carries 5.5 A. The contact is rated for 13 A at most ([EX](https://www.farnell.com/datasheets/2696785.pdf), derating sheet not read). In a short circuit of 27.5 A it is 13.8 A for a short time. Plug it in before RK-CAR goes in. No wire may pass below C405 to C407 of RK-CAR (x -25 to -36, y -11 to -24). **Measure the real plug at the post before the wires are cut.** The post cannot give way: it holds RK-CAR with a screw M2. At the smallest useful diameter of 4.4 mm it would leave 1.8 mm behind the plug, not enough to bend a 2.4 mm wire |
| W6 | Contact 1 is +12 V, contact 2 is ground. This is the other way round than on W7 and W10 |
| W7 and W8 | One cable of the lidar maker with a bayonet plug. In the box it divides into two wires and an ix plug. Order the version with open ends. Code open. **W7: contact 1 is ground, contact 2 is +23.5 V, 3 and 4 stay empty.** Measure the voltage at the open end of the cable before the lidar is plugged in. The wires of W8 are soldered into the ix plug, there is no crimp contact |
| **W7, W8 and W11, the lid harness** | The three pass the glands of the lid. **Lead them through the loose glands before their lower plugs are fitted**, on the bench. During the assembly the lid lies beside the housing on the left. J5 of RK-PWR goes in before RK-CAR, J2 and J7 of RK-NET after RK-NET. When the lid goes down, pull the cables up through the loose glands, then tighten the gland nuts from above. The 150 mm of extra length lie as a loop above the lid. To lift the lid, loosen the gland nuts first and push the cables down |
| W9 | One harness: two plugs on the boards, five branches. In each branch one power pair and one CAN pair with its screen. **120 ohm at the radar end.** Radar pins differ between sources. Read them in the radar manual. Contacts 11 and 12 of the 2 x 6 plug are spare grounds without a wire. **Behind the gland the sheath ends.** Close its end tight, for example with glue lined shrink tube, or water runs through the cable into the box. Four single wires, 4 mm as a bundle, go on to the plug with a bend radius of 6 mm. The CAD keeps 40 mm of slack there, so that a radar comes out before its plug is opened. In the table the gap of W9.0 to W9.4 is counted with 6.5 mm for the whole way |
| W10 | Both cables go through **one** M16 gland. Put the eight wires into one jacket of at most 8 mm there, or take an insert with two holes (open). Outside each fan has a sealed plug, code open. Fan leads: black ground, red supply, yellow tacho, brown PWM (EX for this family, MEM for the large fans, check at the fan) |
| W11 | Pairs 3/4, 5/6, 7/8, 9/10. **Gold contacts and the natural coloured plug on both ends.** The header is gold. Gold and tin must not be mixed, and the black plug of W9c does not fit. 6.5 mm outside at most, it passes a M12 gland |
| W9c and W11, screens | RK-NET J6 and J7 have no contact for a screen. The only place in the CAD is the earth stud at x -45, y -172, about 300 mm away. That is long for a screen. **Open: a nearer point at RK-NET** |
| W12, W13 | W12: contact 1 signal, 2 ground, 3 screen at RK-NET only, 4 empty. W13: contacts 2, 3 and 4. Contact 1 has 3.3 V standby on RK-PWR and gets no wire |
| W15 | No joint in a coax. Bend radius 30 mm or more. The jack at the camera is the angled type |
| W16 | The antennas come with 5 m of cable. Order a short version or cut the cable and fit a new SMA plug. **Take the angled plug, at most 13 mm high above the jack.** A straight plug needs 44.6 mm below RK-NAV (jack 9.6, plug 20, bend of the cable 15, EST), the cup has 31.4 mm |
| W17 | Fan 9GT0612P4G001, 60 x 60 x 25 mm, 12 V, 6.72 W, 0.56 A at most, PWM and tacho ([EX](https://uk.rs-online.com/web/p/axial-fans/1854529)). RK-PWR has no free fan output, so it runs from the fan connector of RK-CAR. Its 12 V rail is made for 2 A, RK-NET and RK-NAV take about 0.8 A of it (CALC in RK-CAR), so 0.56 A fits. Leads AWG 26 (EX), so the contact is 50079-8000 for 26 to 28 AWG and not 50058-8000 for 28 to 32 AWG ([EX](https://uk.rs-online.com/web/p/crimp-contacts/6706423)) |

### Contact by contact

Every plug is drawn here with every contact. "Start" and "end" are the two ends in the table above. "Start feeds end" means that the start puts the voltage on the wire. [check_wires.py](check_wires.py) compares both ends of each line with the net in the board file. It finds no difference. That is a comparison of files, no cable was made.

<!-- begin pins -->
| ID | Contact at the start | Contact at the end | Signal | Volts | Direction |
|---|---|---|---|---|---|
| W1a | L1 | 1 | battery + | 12 | start feeds end |
| W1a | L2 | 1 | battery + | 12 | start feeds end |
| W1b | L3 | 1 | ground | 0 | return |
| W1b | L4 | 1 | ground | 0 | return |
| W3a | S9 | 1 | VSTBY | 5 | end feeds start |
| W3a | S3 and S8 | 2 | ground | 0 | return |
| W3a | S1 | 3 | SVC_CAN_H | 5 | both ways |
| W3a | S2 | 4 | SVC_CAN_L | 5 | both ways |
| W3a | S4 | 5 | ESTOP_OUT | 5 | end feeds start |
| W3a | S5 | 6 | ESTOP_RET | 5 | start feeds end |
| W3a | S7 | 7 | PWR_EN | 5 | start feeds end |
| W3a | S6 | 8 | IGN_SENSE | 12 | start feeds end |
| W3b | S10 | 1 | motion permitted A | 60 | both ways |
| W3b | S11 | 2 | motion permitted B | 60 | both ways |
| W4 | S12 | A4 B9 | USB VBUS | 5 | start feeds end |
| W4 | S13 | A7 | USB D- | 3.3 | both ways |
| W4 | S14 | A6 | USB D+ | 3.3 | both ways |
| W4 | S15 | A1 | ground | 0 | return |
| W4 | S16 | shell | screen | 0 | return |
| W5 | 1 | 1 | 23.5 V bus | 23.5 | start feeds end |
| W5 | 2 | 2 | no wire |  |  |
| W5 | 3 | 3 | 23.5 V bus | 23.5 | start feeds end |
| W5 | 4 | 4 | ground | 0 | return |
| W5 | 5 | 5 | no wire |  |  |
| W5 | 6 | 6 | ground | 0 | return |
| W6a | 1 | 1 | 12 V cameras A | 12 | start feeds end |
| W6a | 2 | 2 | ground | 0 | return |
| W6b | 1 | 1 | 12 V cameras B | 12 | start feeds end |
| W6b | 2 | 2 | ground | 0 | return |
| W7 | 1 | lidar supply - | ground | 0 | return |
| W7 | 2 | lidar supply + | lidar supply | 23.5 | start feeds end |
| W7 | 3 | - | no wire |  |  |
| W7 | 4 | - | no wire |  |  |
| W8 | 1 | lidar DA+ | DA+ |  | both ways |
| W8 | 2 | lidar DA- | DA- |  | both ways |
| W8 | 3 | screen | screen |  | return |
| W8 | 4 | lidar DC+ | DC+ |  | both ways |
| W8 | 5 | lidar DC- | DC- |  | both ways |
| W8 | 6 | lidar DB+ | DB+ |  | both ways |
| W8 | 7 | lidar DB- | DB- |  | both ways |
| W8 | 8 | screen | screen |  | return |
| W8 | 9 | lidar DD+ | DD+ |  | both ways |
| W8 | 10 | lidar DD- | DD- |  | both ways |
| W9p | 1 | R0 supply + | supply R0 | 23.5 | start feeds end |
| W9p | 2 | R1 supply + | supply R1 | 23.5 | start feeds end |
| W9p | 3 | R2 supply + | supply R2 | 23.5 | start feeds end |
| W9p | 4 | R3 supply + | supply R3 | 23.5 | start feeds end |
| W9p | 5 | R4 supply + | supply R4 | 23.5 | start feeds end |
| W9p | 6 | R0 supply - | ground | 0 | return |
| W9p | 7 | R1 supply - | ground | 0 | return |
| W9p | 8 | R2 supply - | ground | 0 | return |
| W9p | 9 | R3 supply - | ground | 0 | return |
| W9p | 10 | R4 supply - | ground | 0 | return |
| W9p | 11 | - | no wire |  |  |
| W9p | 12 | - | no wire |  |  |
| W9c | 1 | R0 CAN_H | R0 CAN_H | 5 | both ways |
| W9c | 2 | R1 CAN_H | R1 CAN_H | 5 | both ways |
| W9c | 3 | R2 CAN_H | R2 CAN_H | 5 | both ways |
| W9c | 4 | R3 CAN_H | R3 CAN_H | 5 | both ways |
| W9c | 5 | R4 CAN_H | R4 CAN_H | 5 | both ways |
| W9c | 6 | R0 CAN_L | R0 CAN_L | 5 | both ways |
| W9c | 7 | R1 CAN_L | R1 CAN_L | 5 | both ways |
| W9c | 8 | R2 CAN_L | R2 CAN_L | 5 | both ways |
| W9c | 9 | R3 CAN_L | R3 CAN_L | 5 | both ways |
| W9c | 10 | R4 CAN_L | R4 CAN_L | 5 | both ways |
| W10a | 1 | black | ground | 0 | return |
| W10a | 2 | red | fan supply | 23.5 | start feeds end |
| W10a | 3 | yellow | tacho | 5 | end feeds start |
| W10a | 4 | brown | PWM | 5 | start feeds end |
| W10b | 1 | black | ground | 0 | return |
| W10b | 2 | red | fan supply | 23.5 | start feeds end |
| W10b | 3 | yellow | tacho | 5 | end feeds start |
| W10b | 4 | brown | PWM | 5 | start feeds end |
| W11 | 1 | 1 | 12 V RK-NAV | 12 | start feeds end |
| W11 | 2 | 2 | ground | 0 | return |
| W11 | 3 | 3 | TX_P | 5 | end feeds start |
| W11 | 4 | 4 | TX_N | 5 | end feeds start |
| W11 | 5 | 5 | RX_P | 5 | start feeds end |
| W11 | 6 | 6 | RX_N | 5 | start feeds end |
| W11 | 7 | 7 | PPS_P | 5 | end feeds start |
| W11 | 8 | 8 | PPS_N | 5 | end feeds start |
| W11 | 9 | 9 | FSYNC_P | 5 | end feeds start |
| W11 | 10 | 10 | FSYNC_N | 5 | end feeds start |
| W12a | 1 | 1 | FSYNC | 3.3 | start feeds end |
| W12a | 2 | 2 | ground | 0 | return |
| W12a | 3 | 3, not connected | screen | 0 | return |
| W12a | 4 | 4 | no wire |  |  |
| W12b | 1 | 1 | FSYNC | 3.3 | start feeds end |
| W12b | 2 | 2 | ground | 0 | return |
| W12b | 3 | 3, not connected | screen | 0 | return |
| W12b | 4 | 4 | no wire |  |  |
| W13 | 1 | 1 | no wire |  |  |
| W13 | 2 | 2 | SUP_TX | 3.3 | start feeds end |
| W13 | 3 | 3 | SUP_RX | 3.3 | end feeds start |
| W13 | 4 | 4 | ground | 0 | return |
| W15.0 | centre | centre | video and camera supply | 12 | start feeds end |
| W15.0 | screen | screen | ground | 0 | return |
| W15.1 | centre | centre | video and camera supply | 12 | start feeds end |
| W15.1 | screen | screen | ground | 0 | return |
| W15.2 | centre | centre | video and camera supply | 12 | start feeds end |
| W15.2 | screen | screen | ground | 0 | return |
| W15.3 | centre | centre | video and camera supply | 12 | start feeds end |
| W15.3 | screen | screen | ground | 0 | return |
| W15.4 | centre | centre | video and camera supply | 12 | start feeds end |
| W15.4 | screen | screen | ground | 0 | return |
| W15.5 | centre | centre | video and camera supply | 12 | start feeds end |
| W15.5 | screen | screen | ground | 0 | return |
| W16a | centre | centre | GNSS and antenna supply | 3.3 | start feeds end |
| W16a | screen | screen | ground | 0 | return |
| W16b | centre | centre | GNSS and antenna supply | 3.3 | start feeds end |
| W16b | screen | screen | ground | 0 | return |
| W17 | 1 | black | ground | 0 | return |
| W17 | 2 | red | fan supply | 12 | start feeds end |
| W17 | 3 | yellow | tacho | 5 | end feeds start |
| W17 | 4 | brown | PWM | 5 | start feeds end |
<!-- end pins -->

W2 is a RJ45 plug wired by T568B on both ends. W9.0 to W9.4 are the branches of W9p and W9c. The volts of a CAN, RS-485 or USB line are the level of its driver.

### Contacts to order

Pieces for one pod without spares. The numbers follow from the table above.

<!-- begin crimps -->
| Contact | Pieces | Where |
|---|---|---|
| 43030-0007 | 10 | W3a 8, W3b 2 |
| 45750-3111 | 8 | W5 8 |
| 105300-2100 | 20 | W6a 4, W6b 4, W7 2, W9p 10 |
| 105300-1100 | 18 | W9c 10, W10a 4, W10b 4 |
| 105300-1200 | 20 | W11 20 |
| SSH-003T-P0.2-H | 16 | W12a 5, W12b 5, W13 6 |
| 50079-8000 | 4 | W17 4 |
<!-- end crimps -->

| Plug on the board | Plug of the cable | Contact and wire |
|---|---|---|
| Nano-Fit 105313-1102 and 105430-1102 (tin) | 105307-1202 | 105300-2100, tin, 20 to 22 AWG (EX) |
| Nano-Fit 105314-1104 (tin) | 105308-1204 | 105300-2100 for W7. 105300-1100, tin, 24 to 26 AWG (EX) for W10 |
| Nano-Fit 105314-1112 (tin) | 105308-1212 | 105300-2100 |
| Nano-Fit 105310-1110, black (tin) | 105308-1210 | 105300-1100 |
| Nano-Fit 105310-2210, natural (gold) | 105308-2210 | 105300-1200, gold, 24 to 26 AWG (EX). For 20 to 22 AWG 105300-2200 (EX) |
| Mini-Fit Jr 39-30-1060 and 50362462 | 39-01-2060 | 45750-3111, 16 AWG (EX) |
| Micro-Fit 43045-0800 and 43045-0200 | 43025-0800, 43025-0200 | 43030-0007, 20 to 24 AWG (EX) |
| JST SH, BM04B and SM04B | SHR-04V-S | SSH-003T-P0.2-H, 28 to 32 AWG (EX) |
| PicoBlade 0533980471 | 51021-0400 | 50079-8000, 26 to 28 AWG (EX) |
| ix Industrial 09452812561 | [09451812580XL](https://www.harting.com/en-US/p/ix-Industrial-10A-1-plug-A1-S-09451812580XL), 90 degrees | solder contacts, 22 to 28 AWG, cable 5.5 to 7.2 mm (EX) |

The gold plating of 105300-1200 and -2200 comes from a [maker drawing in an excerpt](https://www.farnell.com/cad/3578746.pdf). The tin plating of -1100 and -2100 comes from dealer listings only. **Read the drawing before the order.**

**Fixing:** a cable tie on a screwed base at each point of a way where the direction changes, no more than 100 mm apart. Bases on blind M3 threads in the floor, walls and lid. No glued bases: the air reaches 70 °C.

## 7. Holes for the housing

![Cut-out](cutout.svg)

### Connector

| Item | Value | Source |
|---|---|---|
| Middle of the hole | x -80, y -200, z 70, axis along y | chosen |
| Hole | Ø 40.2 ±0.1, right through | proposal. Above the M37 rear thread and below the 40.64 bore of the gasket (EX) |
| Screws | 4 x M3 x 10, A4-70, in blind threads. Core hole 8.5 deep, 3 mm of metal behind it, flat bottom or a tip of at most 1 mm | proposal. The flange holes are made for 3.5 mm screws, gasket holes 3.86 (EX). The heads leave 0.2 mm to a coupling nut of Ø 48 (CALC), so no washers. Try it with the real plug |
| Screw square | 38.10 x 38.10 | EX |
| Bosses inside | 4 x Ø 9, 7.5 mm high, they end 11.5 mm behind the outer face | CALC, 2.5 mm below the lid |
| Wall | 4 mm, flange outside | from pod.py |
| Flange | 46.02 x 46.02 | EX |
| Gasket | 0.64 mm, between flange and wall | EX |
| Face | flat within 0.1, Ra 1.6, bare metal inside 46 x 46 | proposal |
| Torque | 0.8 Nm with thread lock | RK1-525 in [parts.csv](../pod/parts.csv). Check against the gasket and the maker drawing |
| Free space inside | Ø 46 x 65 mm from the inner face, y -196 to -131 | EST. The pod CAD keeps it free |
| Free space outside | Ø 60 x 80 mm for plug, backshell and fingers | EST |

- The plug makes the pod 80 mm wider on the right side while the cable is on. The pod alone grows by about 24 mm (receptacle and cap, EST).
- The hole, the screws and the bosses are drawn in [body.py](../pod/body.py).

### Passages for the inside cables

The openings are drawn in the pod CAD ([body.py](../pod/body.py) and [top.py](../pod/top.py)). `cable.py --cad` compares this table with it. The point is the middle of the hole in the wall. R0 to R4 lead from the dry box to the pocket behind each radar. The two lid passages lead up to the lidar plate, the three cup passages lead into the cup of RK-NAV below the lidar.

<!-- begin pass -->
| Passage | Middle x, y, z | Axis | Thread | For |
|---|---|---|---|---|
| R0 | 165.3, 45, 72 | along x | M12x1.5 | W9.0 |
| R1 | 127.8, 156, 58 | 45 degrees, along the pocket | M12x1.5 | W9.1 |
| R2 | 127.8, -156, 58 | 45 degrees, along the pocket | M12x1.5 | W9.2 |
| R3 | -127.8, 156, 58 | 45 degrees, along the pocket | M12x1.5 | W9.3 |
| R4 | -127.8, -156, 58 | 45 degrees, along the pocket | M12x1.5 | W9.4 |
| fans | -164, 50, 58 | along x | M16x1.5 | W10a and W10b |
| lid, lidar | -92, 147, 106 | vertical | M16x1.5 | lidar cable, W7 and W8 |
| lid, RK-NAV | -60, 157, 106 | vertical | M16x1.5 | W11 |
| cup, front | 34, 14, 176 | along x | M12x1.5 | W16b |
| cup, rear | -28, -16, 176 | along x | M12x1.5 | W16a |
| cup, left | 3, 31, 176 | along y | M12x1.5 | W11 |
<!-- end pass -->

- Gland codes are open. A gland with several holes loses its IP rating if a hole does not match its cable.
- The coax cables of the cameras and all board to board wires stay inside the dry box and need no gland.
- M12 glands take cables up to about 6.5 mm (MEM). This is the limit for W9.0 to W9.4 and W11.
- W7 and W8 pass the lid as one lidar cable of 7 mm.

## 8. Findings for other files

The earlier list is done: the pod CAD has the connector at its new place, RK-PWR stands 8 mm further to the right, the rear wall has pockets at J5, J9 and J10, the radars have deeper pockets, and the lidar cable and the coax cables have a free way. What is left:

| No. | Finding | Basis | Proposal |
|---|---|---|---|
| 1 | The design file of RK-NAV asks for straight SMA plugs and no right angle plugs. Only the angled plug of 13 mm fits below the lidar plate | [RK-NAV](../../electronics/rk-nav/DESIGN.md), pod CAD | Change the text of the board file |
| 2 | RK-PWR J2 stands 0.4 mm in front of a post of RK-CAR. The middle contacts stay empty. 5.5 A for each of the four contacts at 11 A is accepted | CAD, plug size EST | Measure the plug. All six wires need another plug on RK-PWR |
| 3 | The battery cable is limited to 6.0 m. A battery in the engine bay is not reached on the reference vehicle | section 5 | Decide: other way through the car, or a second battery in the trunk |
| 4 | The screens of W9c and W11 have no point at RK-NET | board files, CAD | A screw on a post of RK-NET with a ring lug, or a clip on the floor below J6 |
| 5 | The coax of C3 passes the inside fan at 1.6 mm (gap of straight lines) | CAD | Tie it to the board side of its way, or move the way |
| 6 | Order codes are open for the glands, the plugs of the fans, the lidar cable, the radar cables, the antenna plug, the sealed car plugs | this file | Choose with samples in hand |
| 7 | The loop of 150 mm in W7, W8 and W11 above the lid is not drawn in the CAD | pod CAD | Tie it to the posts of the rear antenna plate. Try it with the first dome |

## 9. Not done

- No maker drawing was opened. Hole size, depth, cavity names, wire seal, tool settings and screw torque need it.
- No derating curve was read.
- The 10GBASE-T link through the octaxial contact, 5.5 m of 26 AWG and an SFP+ copper module was not simulated or tested.
- Glands, sealed car plugs, fan plugs, lidar cable and radar cables have no order codes.
- The loop inductance of the battery cable was calculated, not measured.
- The mass of the inside wiring is not in the mass table of the spec.
