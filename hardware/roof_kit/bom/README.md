# What to buy for the first pod

These lists say what to order, how many, and what must be true first. They hold no prices.

| File | Content |
|---|---|
| `kit-bom.csv` | All parts of **one** finished pod, sorted by assembly |
| `order-stage-a.csv` | Bench with bought boards: one of each sensor, carrier, module, supply |
| `order-stage-b.csv` | Our own boards, one after the other: B1 RK-NET, B2 RK-CAR, B3 RK-PWR, B4 RK-CAM4, B5 RK-NAV |
| `order-stage-c.csv` | Pod for the workshop: C1 printed fit model, C2 working pod with metal base, metal lid and metal rails |
| `order-stage-d.csv` | What the first pod for the road needs on top. The electronics and sensors move over from C2 |
| `items.csv` | The one table kept by hand. Change this file, not the lists |
| `build_bom.py` | Reads the data of the project and writes the five lists |

Every list line has a `release` value. Buy only lines with `now`.

| `release` | Meaning |
|---|---|
| `now` | Safe to order today. The code or the size is clear, and no open question of the design can change the part |
| `ask first` | A question is open. It stands in `before_order`. The larger ones are also in the lists of questions below |
| `with the board` | Buy together with the first board that needs it |
| `wait` | Something must be finished first. See `before_order` |
| `option` | Not needed in this plan. Quantity 0 |

`state` tells how sure the order code is: seen in a search excerpt, taken from a drawing or data file of this repository, or not confirmed. When `maker` is `any` or a workshop, the size or norm stands in `order_code` or in `item`. No maker page was opened. Stock and lead time figures come from search excerpts of 2026-12-25 and 26, and the pages themselves can be older. Lead times of boards, assembly and machine shops are our estimate. The column `lead_source` says which is which. Look again on the day of the order.

## Order of buying

1. **Ask today**: quotes for lidar, radars, cameras with the 30 degree lens, module, car connector. No lead time was found for most of them, so they can hold up everything. Ask about the header 105310-2210 on the same day: seven lines wait for that answer.
2. **Buy stage A**, lines `now`. The connector pair ASP-184329-01 and ASP-184330-01 is part of it. Mate it by hand and measure the 10 mm. Both big boards depend on it. Order the carrier only when the maker has answered about the camera driver (see below).
3. **Buy the long lead parts** of the boards (next table).
4. **RK-CAR and RK-NET in the same week**: five bare and two assembled of each. RK-CAR gets its first power without a module. Then the module, a T5000 at 100 W or less until the four tests in section 13 of the [system design](../docs/system-design.md) have passed. Steps 1 to 5 of the RK-NET bring-up (B1) run alone. Its 24 hour link test needs the running RK-CAR (B2) as the PCIe host.
5. **Gate**: no other board before the link test of RK-NET has passed. Only RK-PWR may be pulled forward, because a new RK-NET would not change it. The link test is step 8 of the [bring-up of RK-NET](../electronics/rk-net/DESIGN.md). RK-CAR does not wait for it: the test needs a running RK-CAR.
6. **RK-PWR** revision B. Then **RK-CAM4** (three assembled: two for the pod, one spare) and **RK-NAV**. The full order data stand in [electronics/ordering.md](../electronics/ordering.md).
7. **C1**: filament, screws, glands, both halves of the car connector. Two aluminium tubes in place of the printed rails save 20 hours of printing. They come cut and drilled to RK1-DR-07 sheet 3. With them C1 needs the T-bolts (`R-TBOLT`), rivet nuts M5 and M6 (`R-RIVET5`, `R-RIVET6`), the tool for them (`T-RIVTOOL`) and the sling (`R-SLING`). Bolts and sling are used again in C2, and one pack of rivet nuts of each size is enough for both. Fit everything with printed dummies and real plugs. C1 can run beside the boards.
8. **C2**: metal frame (`F-`), lid, rails and their screws, harness, car cable, pads, fans. Only after C1 has fitted.
9. **D**: milled housing, formed dome, coated windows, sheet carriers of the radars, carrying grips with handles and shackles. C2 has no grips, and its radars stand on parts of the frame. Only after C2 has passed the heat, water and vibration checks.

### Long lead parts, buy first

| Part | For | Found |
|---|---|---|
| MCP251863T-E/9PX | RK-NET | 36 to 53 weeks. Shops do not agree on stock |
| ECS-2520MVLC-400-CN-TR | RK-NET | No stock, 12 to 19 weeks for a sister code, 70 for others. Another 40 MHz oscillator can replace it |
| KSZ9567STXI | RK-NET | 4 to 42 weeks when stock ends |
| HX5120NLT, WGI210IT | RK-NET | 6 to 42 weeks for the transformer when stock ends. Two open questions, see below |
| 203456-0008 | RK-CAR | No shop lists it. A maker representative confirms the code in a forum. Ask Molex |
| EEHZU1E102UP, USB7252CT-I/KDX | RK-CAR | No stock seen, up to 43 and 28 weeks |
| SISS05DN-T1-GE3, AK3LPHEF1-156.2500T | RK-CAR | In stock at some shops, else 55 and 24 weeks |
| MAX96724GTN/VY+, MAX20087ATPA/VY+, 7-2287906-0 | RK-CAM4 | In stock at some shops, else 21 to 31 weeks |
| 410502 | RK-NAV | About 150 pieces seen. This is the P3H with heading. A dealer page for the P3H shows 410501, the version without heading. Ask before you pay |
| 9WPA0824P4G001 | fans | 12 to 16 weeks, stock not clear |

Some of these are still `ask first` in the lists, because the code, the source or the design is open. Ask for them on the first day.

**Three parts need a decision of the owner.** They have a long lead time, but the design can still drop them:

- WGI210IT and HX5120NLT form the link inside RK-NET that nobody has built yet ([rk-net/DESIGN.md](../electronics/rk-net/DESIGN.md), open items 1 and 15). It can only be proved on the first RK-NET. So the parts for the first two boards must be bought before the proof. Do not buy parts for more boards.
- EEHZU1E102UP has no confirmed vibration rating ([rk-car/DESIGN.md](../electronics/rk-car/DESIGN.md), open item 10). It is good enough for the bench. For the road the answer of the maker is needed.

Most small parts on the boards were not looked up one by one. Before each board order, load the lines of `order-stage-b.csv` into the list tool of two distributors. Check code, stock and life cycle there.

### These wait

| What | Waits for |
|---|---|
| All bare boards and assembly | Mated connector pair, long lead parts in hand, answers of the board maker |
| RK-CAR and RK-CAM4 in addition | The answer of the camera maker about the driver |
| RK-CAM4, RK-NAV and more RK-NET in addition | Step 8 of the [bring-up of RK-NET](../electronics/rk-net/DESIGN.md), the 24 hour link test |
| Nano-Fit plugs 105308-2210 and 105308-1212, gold contacts, RK-PWR J8, bare boards RK-NET, RK-PWR and RK-NAV | The hole pattern of 105310-2210. If it does not fit, RK-NET J7 and RK-NAV J1 get 2 x 6 ways, and RK-PWR J8 must get another number of ways |
| Flash U7 of RK-NET | The Intel image, one MAC address for each board, and a shop that writes it |
| Three more cameras and three more corner radars | The first ones work on the bench |
| Contacts and wire of the car cable | The pin letters of insert 25-17 from the maker drawing |
| Fuse of the car cable | T5000 (50 A) or T4000 (40 A) |
| Screws for module, lidar, radars and release tab | Length and thread. The screw list of the CAD model does not have them. The lines `X-...` hold the place, their quantities are partly a guess |
| All milled, turned and sheet metal parts | C1 has fitted, and the list "Must be settled before parts are ordered" in [mechanical/README.md](../mechanical/README.md#open) is empty. Drawings and STEP files are there |
| Metal frame of C2, lines `F-` | C1 has fitted. Drawings, DXF and STEP files are in [prototype/frame](../prototype/frame/README.md) |
| Dome, windows, housing RK1-101 | The checks on C2 |

## A change to the first plan

The bench was planned with the Jetson AGX Thor developer kit and a ready GMSL2 board. That kit has no camera connector (NVIDIA staff in their forum). The lists use a carrier board for a loose T5000 module instead. The maker names up to eight GMSL2 cameras, and the module moves on to RK-CAR and into the pod.

What this bench can show, and what not:

- **It can show** camera, lens, picture quality, ROS 2 and perception work, on the image of the carrier maker.
- **It cannot prove our camera driver.** The carrier has the camera chip MAX96712. RK-CAM4 has the MAX96724 with its own camera supply, and our driver is written for that. It is first proved on RK-CAM4 in step B4.
- **The software versions do not match yet.** Our software is written for JetPack 7.2 (L4T 39.2). The maker offers a 7.2 image for this carrier. Its camera example with four cameras of our type runs on a sister board with JetPack 7.1 (L4T 38.4.0). Two threads in the NVIDIA forum (378403 and 383949, read as search excerpts) report no picture from GMSL2 cameras through the SIPL camera software of L4T 39.2. One of them says V4L2 works. Our driver uses V4L2. Get a camera driver for 7.2 before you order, or plan stage A on JetPack 7.1.

## Data for the board maker

Send the gerber file, the placement file and the order notes. The order notes count when files disagree.

| Board | Size, layers | Special | Bare / assembled | Notes |
|---|---|---|---:|---|
| RK-NET | 64 x 150 mm, 6 | all vias filled and capped, impedance | 5 / 2 | [order notes](../electronics/rk-net/fab/rk-net-order-notes.txt) |
| RK-CAR | 180 x 100 mm, 10 | 3285 vias of 0.20 mm filled and capped, 0.10 mm track and gap, impedance | 5 / 2 | [order notes](../electronics/rk-car/fab/rk-car-order-notes.txt) |
| RK-PWR | 160 x 90 mm, 4 | 70 um copper on all layers with 0.16 mm track and gap, 210 filled and capped vias in solder pads | 5 / 2 | [order notes](../electronics/rk-pwr/fab/rk-pwr-order-notes.txt) |
| RK-CAM4 | 75 x 60 mm, 4 | all 376 vias of 0.35 mm filled and capped, impedance, frame with fiducials on both sides | 5 / 3 | [order notes](../electronics/rk-cam4/fab/rk-cam4-order-notes.txt) |
| RK-NAV | 60 x 60 mm, 4 | all vias filled and capped, two 50 ohm tracks | 5 / 2 | [order notes](../electronics/rk-nav/fab/rk-nav-order-notes.txt) |

For the assembler:

- RK-CAR: J8 stays empty, the kit does not use it.
- RK-CAR: J4 and J20 are bare pads for a cable. They are not in the BOM. Buy one cable TC2050-IDC-NL as a tool.
- RK-NET: U7 must hold its program before it is soldered. The image comes from Intel, each board needs its own MAC address. The adapter and clip in the list are only the way back when something went wrong.
- Spare parts for the machine are in the column `qty_order`: 10 pieces or 10 % for small chips, one piece for ICs and connectors, none for the most costly ones. Ask for the rule of the assembler.

## Questions to the makers

Ready to copy. Send them before the order.

**Jetson module (distributor)**
- What is the difference between 900-13834-0080-000 and 900-13834-0080-001? The same for 900-13834-0000-000 and -001.
- Price, stock and lead time for one T5000 and one T4000. Is there a limit for each customer?
- Do you have the thermal and mechanical drawings and the peak power figures for both?

**Carrier board 100066562 (Seeed)**
- Your lists name two GMSL2 boards in the box and up to eight cameras. Please confirm both in writing for the order.
- Is there a driver for SG3S-ISX031C-GMSL2F on JetPack 7.2 (L4T 39.2) for this carrier? Can we get its source code and the device tree? If not, when?
- Does the heat sink 100007973 fit another carrier with four M3 threads in a pattern of 79 x 92 mm? Which plug has its fan? Which screws are in the box?
- Does the supply 100044524 fit the adapter cable to XT30 in the box?

**Lidar OS1-128 (Ouster)**
- Full order code of REV8 with 128 lines, lead time, and what is in the box.
- Order code of a cable with angled connector and open ends. Pin list and wire size of this cable. Our plug takes AWG 28 to 22.
- Number, thread and depth of the fixing screws.
- Is a loan or demo unit possible?

**Radars DRVEGRD 169 and 171 (smartmicro)**
- Lead time for one 171 and one 169, then three more 169.
- Order code of the mating plug and of an angled cable for each type. Pin list.
- CAN FD version, bit rates, CAN data file, licence of the ROS 2 driver.
- Is there a 120 ohm resistor in the radar or in its cable?
- Number, thread and depth of the fixing screws.
- Which cover materials, thickness and distance do you allow in front of the radar?

**Cameras SG3S-ISX031C-GMSL2F (Sensing)**
- Full order codes with lens H120UA (118 degrees) and H30X (30 degrees), and lead time for one or two pieces.
- Drawing of the housing. Is it 25 x 25 x 18.6 mm? Which way does the FAKRA plug point?
- I2C addresses, trigger input and pulse length, supply voltage over the coax, driver for JetPack 7.

**Molex**
- 203456-0008: stock, lead time, samples. Drawing of the three ribs. Can 203456-0003 replace it?
- 105310-2210 with 105308-2210: does it use the same hole pattern as the black 105310-1110? Please send the drawing with hole pattern, key and plating.
- 105314-1112: drawing of the 12 way type.
- 79758-2140: is the contact tin or gold?

**Samtec**
- Do ASP-184329-01 and ASP-184330-01 mate, and is the board distance 10 mm?

**Septentrio**
- Is 410502 the mosaic-G5 P3H with heading? Current footprint drawing and lead time for two pieces.

**Microchip**
- MCP251863T-E/9PX, KSZ9567STXI, USB7252CT-I/KDX: lead time for small quantities. Are samples possible?
- HB1347-KIT-PDC: which lanes and pins of the FMC+ connector go to the PCIe edge?

**Intel, Pulse (through a distributor)**
- WGI210IT: how do we get the flash image for copper, and how is it written? How long will the chip be made?
- HX5120NLT: is it still for new designs? May one transformer join two gigabit PHYs on one board?

**Infineon, Panasonic, Vishay, Texas Instruments (through a distributor)**
- SLB9673AU20FW2610XTMA1 is marked obsolete. Is FW2613 a full replacement for Linux?
- EEHZU1E102UP: lead time and vibration rating. Is there a version with side terminals and the same values?
- WSLP2512L7500FEA: stock or lead time for ten pieces.
- LMR51460SQDRRRQ1: lead time. What changes with the F version?

**Amphenol**
- TVP00QDT-25-17PA-LC and TV06QDT-25-17SA: do they mate, is it key A on both, and are contacts included?
- Drawing of insert 25-17 with all pin letters.
- Which dash number of 21-032904 and 21-032905 fits a Cat 6A cable with 26 AWG?
- U773GC16382071: samples of ten pieces? If not, which cage has the same hole pattern?
- 095FJZFJZAH-012, -024 and M100: loss at 3 GHz. Is a length of 700 mm possible?

**Glenair**
- Full order code of 443HN042 for shell 25, 90 degrees, with screen band, for a cable of 18 to 21 mm.

**Board maker**
- Do you confirm every point of the order notes? RK-CAR: 0.17 mm from hole wall to copper and 0.30 mm copper to edge. RK-PWR: 0.16 mm track and gap on 70 um copper.
- Please quote five pieces of each board, with impedance report, filled vias and electrical test.

**Assembler**
- Please quote two boards each (RK-CAM4 three), with parts bought by you and with parts sent by us.
- Smallest quantity and extra parts you need for each size. X-ray of the board connectors. Can you program U7 on RK-NET?

**Cable shop**
- The lidar plug 09451812580XL has solder contacts. Can you solder it, or do you want the version with cutting contacts?
- Can you supply and fit the parts of the car side (line `CAR-ENDS`)? Which sealed plugs do you use?
- Can you crimp size 8, size 22D and octaxial contacts of the 38999 series? Can you use parts that we send?
- Please quote one car cable and two inside harnesses to the drawing in `mechanical/cable`, with a test of every wire.

**Machine shop, sheet metal shop**
- Please quote one set to the STEP files and drawings, with anodising. Which parts drive the cost, and what would you change?
- Rail tube 40 x 40 x 3 mm: do you have EN AW-6061-T6, or only 6082-T6?

**Thermoforming shop**
- Dome 3 mm ASA: cost of tool and first five parts, thinnest wall after forming, trimming tolerance.

**Optics shop**
- Six windows 33.8 x 33.8 x 2 mm plus four spare, hardened and coated on both sides, 420 to 680 nm. Black print on the inner face in three patterns, two windows of each, see RK1-119 in `mechanical/pod/parts.csv`.

**Seal shop**
- Silicone cord 3 mm and 1.8 mm in 50 Shore A, joined to rings. Only 60 Shore was found in shops.

## Not in the kit

- The test car, its crossbars and feet. The T-bolts must fit the slot of the bars.
- The computer in the car, its network port and the switches in the cabin (RK-CAB is not built).
- Workshop tools that a laboratory has: oscilloscope with 200 MHz, current probe, active probe, multimeter, soldering station, microscope, hot air, drills, torque wrench for 8 and 10 Nm with hexagon bits, a Linux computer for flashing and a second one with a network port that has PTP time stamps.
- Pulse generator for the load dump and ISO 7637-2 test (RK-PWR, bring-up step 19). Rent it or go to a laboratory. This test decides if the input of RK-PWR is right.
- Crimp tools. A cable shop does the crimps.
- Tests at a laboratory: water, vibration, EMC.

## How the script works

    python3 build_bom.py

It needs PyYAML. A second run changes nothing when no source has changed. It stops with a list of errors and writes nothing when

- a fitted part on a board has no order code,
- an item has no stage, or a part of the housing has no line in `items.csv`,
- two sources give different quantities, or the stages order less than one kit needs,
- an amount of money is in `items.csv`, in a list or in this file.

`mechanical/pod/parts.csv` comes from the CAD model of the housing. Run the script again after each change of that model.

Columns of `items.csv` that need care:

| Column | Rule |
|---|---|
| `kind` | `item`: one line. `group`: one line for every part number that fits the pattern in `covers`. `board`: a note on a part from the board BOMs, `id` is its order code |
| `needs` | Step and quantity, for example `A=1; C2=rest`. `kit` is the quantity of one kit, `rest` is the kit minus what earlier steps ordered. For a `board` line: empty, `tool` or `skip` |
| `kit_qty` | Where the quantity comes from: `spec:`, `parts`, `wires:`, `metres:` or `fixed:`. The text at the top of `build_bom.py` explains them |
| `order_rule` | `spare=2` or `spare=50%`, `min=10` for the smallest order, `pack=5` when it is sold by 5 |
| `covers` | Part numbers of the housing list. `~` in front: covered, but counted in another unit |
