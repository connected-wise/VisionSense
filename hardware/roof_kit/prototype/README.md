# Prototype guide: from an empty bench to the first road pod

**Nobody has done any of this yet.** No board, metal part, print or cable of this pod exists. The steps come from the design files, the simulations and the checks on the CAD model.

| Mark | Meaning |
|---|---|
| (C) | Calculated or simulated. Electrical values without a mark are also calculated |
| (E) | Search excerpt, page not opened |
| (P) | Proposal of this guide, no source |
| **estimate** | Working days of two people who know electronics and mechanics. No data behind it |

Here are the order, the values and the gates. Details stay in the linked documents, and those count when a value differs.

## 1. Read this first

**What you can buy now.** Buy only lines of the [order lists](../bom/README.md) with `now` in the column `release`.

| | Now | Wait |
|---|---|---|
| Stage A | Laboratory supply, connector pair, GNSS bench board, antennas, drive, CAN adapter | Lidar, radars, cameras, module, carrier. Send [the questions](../bom/README.md#questions-to-the-makers) on the first day |
| Stage B | Test gear | All five boards. **Order a board only when every point of "[Before you pay](../electronics/ordering.md#before-you-pay)" is done** |
| C1 | Filament, two aluminium tubes for the rails, screws, inserts, tape, taps, gland M16 | Glands M12: measure the cable of your radar first |
| C2 | Test gear, ASA, fans, foam, seal strip, paste | All metal parts and their screws, harness, car cable: until C1 has fitted |
| D | Nothing | Housing, dome, windows: until C2 has passed |

**Three decisions of the owner** hold up the first board order. Each is about a part with a long lead time that the design could still drop ([reasons](../bom/README.md#long-lead-parts-buy-first)).

1. `WGI210IT`, network chip: buy for two boards before the link test, or choose another?
2. `HX5120NLT`, transformer: the same question. Nobody has joined two chips with it in this way.
3. `EEHZU1E102UP`, capacitor: accept it for the bench without a confirmed vibration rating?

Later ones: T4000 or T5000 (before the car fuse), crossbar distance, lifting. The full list is in the [system design](../docs/system-design.md#15-open-decisions-for-the-owner).

**Rules that never change:**

- A printed part never carries a road load. Heat sink, claws, levers, rails, sling and their screws are metal in C2 and D.
- C1 stands on a table or a parked car. It never drives. C2 is for the bench, a parked car and slow private ground with the sling on.
- The module stays at **100 W or less** and no kit goes on a car until the board tests under "[What stays open](../docs/hardware-audit.md#what-stays-open-and-the-test-that-closes-it)" have passed.
- Stop at the first value that does not fit and find the cause.

## 2. Overview

```mermaid
flowchart LR
    A["A: bench<br>bought boards"] -->|connector pair mates at 10 mm| B12["B1 RK-NET<br>B2 RK-CAR"]
    B12 -->|link test 24 h passed| B3["B3 RK-PWR"]
    B3 --> B4["B4 RK-CAM4"]
    B4 --> B5["B5 RK-NAV"]
    START(["start"]) --> A
    START --> C1["C1: printed<br>fit model"]
    B5 -->|audit list closed| C2["C2: working pod<br>metal and ASA"]
    C1 -->|everything fits| C2
    C2 -->|heat, water, slow driving passed| D["D: first<br>road pod"]
```

| Stage | Result | Working days (**estimate**) | Waiting time beside it (**estimate** if not marked) |
|---|---|---:|---|
| A | One sensor of each kind gives data | 10 to 15 | Quotes and delivery of sensors and module, not known |
| B1 and B2 | Computer and network board work together | 15 to 25 | Boards and assembly 4 to 6 weeks. Some parts up to 70 weeks when no shop has stock (E) |
| B3 | Own supply feeds the computer | 8 to 12 | Boards 4 to 6 weeks, pulse laboratory |
| B4 | Our cameras and our driver work | 6 to 10 | Boards with B5, 4 to 6 weeks |
| B5 | Heading and time from our board | 4 to 6 | |
| C1 | Whole pod to touch, all plugs tried | 6 to 9 | About 8 to 10 days of printing on one printer |
| C2 | Pod that runs | 20 to 30 | Metal parts 2 to 4 weeks, harness and car cable |
| D | Pod for the road | 20 to 30 | Housing 4 to 8 weeks, dome 4 to 8 weeks, laboratories |

Sum: 89 to 137 working days for two people. With all waiting times plan 9 to 14 months (**estimate**). One missing chip can add more. C1 needs no board, so printing can start first.

## 3. If you only want to see and touch it

The shortest way to the pod in your hands, without electronics. The files show the pod of 26 December 2026, 02:45 UTC. For a model to look at that is good enough (P), also when the CAD moves a little later.

| Step | Do | Result |
|---:|---|---|
| 1 | Buy PETG and PLA with 20 % reserve. [Amounts](print/README.md#how-much) today: about 4.1 kg PETG and 1.1 kg PLA. Two aluminium tubes 40 x 40 x 3 mm, 980 mm long, for the rails. A box of M3 and M4 screws is enough here (P), the exact ones are in [this list](print/README.md#extra-screws-and-inserts) and in the [order list](../bom/order-stage-c.csv) | |
| 2 | Print plate `T-01`, 1.3 hours. Try keys, holes and joint | Test T1 of [these limits](print/settings.md#test-prints-to-do-first) |
| 3 | Print `C1-01` and `C1-02`, 23 hours. Push them together | Step at the joint 0.4 mm or less |
| 4 | Print the rest up to `C1-21`. All 21 [plates](print/README.md#plates) take about 135 hours (C). The tubes take the place of `C1-22` and `C1-23` | Sizes in [Measure](print/README.md#measure) |
| 5 | Make two wooden bars as a stand, 45 x 45 x 300 mm. Put the pod together, [19 steps](print/README.md#put-c1-together), about 2 days | Pod with dummies of sensors and boards on its rails |

**Smaller:** plates `C1-01` to `C1-14` and `C1-20` give housing, lid, dome and their posts without sensors, boards and rails: about 98 hours and 3.8 kg PETG (C). Leave off the lugs of plate `C1-05`, then the housing stands flat on the table without the bars. **Without a metal shop:** print the tubes, plates `C1-22` and `C1-23`. That is 20 hours and 1.0 kg more, and they are the riskiest prints: 305 mm high on a foot of 40 mm.

![C1, all printed pieces in their place](print/pictures/C1-together.jpg)

## 4. Room, tools and safety

**Room.** An electronics bench with ESD mat and wrist strap. A mechanics bench with a flat glass or plate of 500 x 500 mm. A corner for the printer with an air outlet to the outside. For C2 a level, dry parking space.

**Tools** are in the order lists of [stage A](../bom/order-stage-a.csv), [B](../bom/order-stage-b.csv) and [C](../bom/order-stage-c.csv). Lines with `T-` are test gear, `P-` is for printing. The lists leave out what a workshop has: oscilloscope with 200 MHz, multimeter, microscope, soldering station with hot air, caliper 300 mm, feeler gauges, scale to 30 kg.

**First power of each board.** Set the limit first, then connect the board. Nothing else is plugged in. These limits are for the first power only. Later steps need more current, their limits stand in the tables of section 6.

| Board | Supply | Limit | Expect |
|---|---:|---:|---|
| RK-NET | 12.0 V | 0.3 A | 0.05 to 0.25 A |
| RK-CAR | 12.0 V, then 23.5 V | 0.3 A, then 0.5 A | Below 50 mA at 23.5 V without a module |
| RK-CAR with module | 23.5 V from `T-SUPPLY` | 8 A | Console output on J7. The start takes about 6 A for a moment (C) |
| RK-PWR | 12 V, JP1 open | 0.1 A | Below 10 mA |
| RK-CAM4 | 12 V | 0.2 A | Three 12 V lights |
| RK-NAV | 12.0 V, from step 8 on with antennas | 0.15 A, then 0.35 A | 0.05 to 0.15 A, then about 0.16 A |

**Dangers**

| Danger | Rule |
|---|---|
| Battery side of RK-PWR | A car battery or the 60 A supply can weld metal. No rings. Fuse in the lead. On the car minus goes to the battery post, never to the body |
| Lidar | [Class 1](../docs/compliance-and-safety.md#6-laser-and-radio) for the older REV7 (E). For REV8 no such paper was found: get it first. Do not look into the window at close range. No film, no second window. A damaged lidar stays off |
| Radars | In the USA only in vehicles (E). We read this as: **do not let a radar transmit on an open bench.** Test it on a parked car. **The finished kit switches its radars on by itself**, so on the bench leave them unplugged. Ask what counts in your country. 20 cm distance to people (E) |
| Hot parts | U11 of RK-CAR may reach 110 °C in its load test. The lid is a heat sink, and the base plate of C2 gets up to 71 °C in the sun (C). Let them cool |
| ASA fumes | ASA gives off styrene. Lead the air outside, do not sit beside the printer. Alcohol and adhesive also need fresh air |
| Lifting | C2 weighs 17.4 to 17.7 kg (C). Table: two people. Roof: three people, two of them on platforms. C2 has no grips for a hoist, D has them. By the [NIOSH method](../docs/compliance-and-safety.md#4-roof-load-holding-height-and-handling) two people are not enough |
| Drop | A fall of 100 mm on the bare lugs can break the pod (C). The lugs reach 39 mm below the floor, so the pod never stands on them. On the bench it stands on **two wooden bars** 45 x 45 x 300 mm, laid across the car direction with their middle at x = -70 and x = 80 (from the lidar axis, front is plus). C1, C2 and the road pod touch them with the floor only (C). For transport use a foam cradle that carries the body |
| Static charge | Boards and module only with a wrist strap. Never plug a board, camera or flat cable with the power on |

**Records.** One folder for each board and pod: number, date, each measured value beside its limit, pictures, software version. The [record list](../docs/manufacturing-and-test.md#11-records) shows what the last stage will ask for.

## 5. Stage A: bench with bought boards

**Goal.** Every kind of sensor gives data on a bought computer. The board connector is proven.

**You need.** All lines `now` of [order-stage-a.csv](../bom/order-stage-a.csv), later the lines `ask first`. No prints.

1. **Send all questions** to the makers. File the answers, later stages need them.
2. **Connector pair** `FMC-PAIR-M` and `FMC-PAIR-F`. Push them together by hand. Measure the distance between the two solder sides with a caliper at four corners. Value: **10 mm**, ±0.2 mm (P).
   - *They do not mate or the distance is wrong:* order neither RK-CAR nor RK-NET.
3. **Simulated kit**, while you wait for parts. [Build](../software/README.md#build) the software on any PC, then:
   ```bash
   ros2 launch rk1_bringup kit.launch.py sim:=true
   ros2 topic hz /rk1/lidar/top/scan               # second shell
   ros2 topic hz /rk1/camera/front_wide/frame
   ```
   Values: 10 Hz and 30 Hz. The [topic table](../docs/software-integration.md#7-ros-2-topics-and-frames) has all others.
   - *Nothing arrives:* run the [tests of the packages](../software/README.md#tests) first.
4. **Camera driver.** Order the carrier only when its maker has answered. Either he has a camera driver for JetPack 7.2, or stage A runs on 7.1 ([why](../bom/README.md#a-change-to-the-first-plan)).
5. **Computer.** Mount module, heat sink and drive on the carrier. Use its own 24 V supply and the image of its maker. Value (P): ten starts out of ten, the drive appears in `lsblk`, one hour of full load without a drop in clock.
6. **Lidar** with its interface box on the network. First the viewer of the maker, then `ouster_ros`, then:
   ```bash
   ros2 launch rk1_bringup lidar.launch.py hostname:=<address of the lidar>
   ```
   Value: 10 scans per second, no lost packets in 10 minutes.
   - *No connection:* check address range and cable, then the interface box.
7. **GNSS bench board** with both antennas under open sky, 1 m apart. Value: a fix in about one minute, heading within 0.15° rms. Our 0.64° in the pod is scaled from that number, so write yours down.
   - *Heading is wrong by 180°:* swap the antennas.
8. **One camera** on the carrier. Value: 30 pictures per second for 10 minutes without an error. Then all three.
   - *No picture:* short coax, then the example program of the maker.
9. **Radars**, one at a time, with `T-CANFD` and `T-CANCABLE`, on a parked car. Value with the power off: 60 ohm between the two CAN wires. Then a target that follows a moving metal plate. The front radar sends about every 55 ms.
   - *No frames:* bit rate, resistor, wire order.
10. **Measure the current** of each sensor at start and in use. *More than in the [power budget](../electronics/rk-pwr/DESIGN.md#7-power-and-thermal-budget):* change the design before RK-PWR is ordered.
11. **Weigh and measure** each sensor: size, plug, screw holes. The [mechanical design](../mechanical/README.md#open) waits for them.

**Gate to stage B**

- [ ] Connector pair mates, 10 mm measured
- [ ] Three decisions of the owner written down
- [ ] Every point of [Before you pay](../electronics/ordering.md#before-you-pay) done
- [ ] One sensor of each kind gave data, currents and sizes recorded
- [ ] Answer about the camera driver in hand

**Cannot show:** our camera driver, because the bought carrier has another camera chip than RK-CAM4. Our supply, our time signals, heat in the closed box.

## 6. Stage B: own boards, one at a time

**Order of work.** The list calls RK-NET B1 and RK-CAR B2. They are ordered in the same week and need each other:

| Turn | Work |
|---:|---|
| 1 | RK-CAR steps 1 to 9, no module |
| 2 | RK-NET steps 1 to 5, alone |
| 3 | RK-CAR steps 10 and 11, with module. Step 12 without its line about the I210: that chip sits on RK-NET |
| 4 | Power off, module off RK-CAR. RK-NET step 6: put the boards together and fit the help wires of RK-CAR step 6 again (TP84 over 100 Ω to ground, TP86 over 1 kΩ to 3.3 V), else 12 V and 1.8 V are at 0 V. Measure both. Power off, remove the wires, then put the module back. Step 7. Now the I210 line of RK-CAR step 12. Then RK-NET step 10, then **8, the gate**, then 9 and 11 to 16 where the partner board exists |
| 5 | RK-PWR, then RK-CAM4, then RK-NAV |

Power up one board of each kind. The second one stays in its bag until the first has passed.

**For every board, before power**

1. Do the [incoming checks](../docs/manufacturing-and-test.md#bare-and-assembled-boards): revision, X-ray pictures, polarity, empty places.
2. Set voltage and limit from section 4 with the output open. Then connect.
3. Follow all steps of the bring-up of the board. The tables below hold only the values that decide.

### B1: RK-NET, network and time

**Goal.** Prove the link between the network chip and the switch. **Need:** step B1 in [order-stage-b.csv](../bom/order-stage-b.csv), a computer with PTP for step 13. **Steps:** [bring-up](../electronics/rk-net/DESIGN.md#11-bring-up). **Estimate:** 6 to 10 days.

| Step | Must be seen | If not |
|---:|---|---|
| 1 | 20 ohm or more at each test point, CHASSIS to GND 1 Mohm | Look for solder bridges. No power |
| 3 | +3V3 first, +1V2 about 2 ms later, TP15 high 58 ms after that | +1V2 before +2V5: stop |
| 6 | R247 and R248 are fitted on RK-CAR. `lspci` shows an Intel device | Check connector and clock |
| 7 | `lspci -nn` shows `8086:1533` | `8086:1531` means empty flash. Three ways to write it are in step 7 |
| 10 | `i2cdetect` shows 0x50, 0x58 and the switch. **Do it before step 8** | Level at R48 and R49 below 0.4 V? |
| **8** | `rk1-switch setup`, then `rk1-switch status` is complete. **1000 Mb/s, 24 hours without an error, 100 cold starts** | Try 100 Mb/s to find the bad pair. Then T5 and its eight capacitors. The AUX port is a way around for the bench only |
| 11 | 121 ohm without adapter, 60 ohm with it. All five buses at 500 kbit/s and 2 Mbit/s | Transceiver of that bus |
| 13, 14 | PTP offset below 1 µs. Trigger edge within 100 ns of the PPS edge | Needs the time source, so repeat after B5 |

**Gate**

- [ ] Step 8 passed on the first board. **Until then order no other board.** Only RK-PWR may be pulled forward
- [ ] Step 16: two hours at 65 °C air, U2 below 105 °C

**Cannot show:** the noise of the real pod and links under vibration.

### B2: RK-CAR, computer board

**Goal.** The module runs on our board. **Need:** step B2 in [order-stage-b.csv](../bom/order-stage-b.csv), module, cooler and drive from stage A. **Steps:** [bring-up](../electronics/rk-car/DESIGN.md#14-bring-up). **Estimate:** 9 to 15 days.

**Danger:** a fault in the supplies destroys the module. Steps 1 to 9 are without it.

| Step | Must be seen | If not |
|---:|---|---|
| 1 | R24 is 2.2 kΩ, R41 499 kΩ, R251 4.99 kΩ, R288 100 kΩ, R308 10 kΩ. SW2, R307, U65, U33 and BT1 empty | Correct before power |
| 4 | +5V_AON 4.99 V, +3V3_AON 3.33 V, all other rails 0 V | A rail that is on: stop |
| 6 | Limit 8 A from `T-SUPPLY`, the start takes about 6 A for a moment (C). `T-SUPPLY2` ends at 5 A. With the help wires SYS_VIN_HV rises in 6 ms to 15.9 V | Stop. This rail feeds the module |
| 7 | Limit 10 A for the T4000, 16 A for the T5000. The 1 ms pulse takes about 9 or 15 A at 23.5 V (C). Load step of the T4000 above 15.5 V, of the T5000 above 14.5 V | Look at the switch node, no module |
| **7** | **Loss of U11** with pads and metal plates, 20 minutes: 3 W or less at 5.7 A and 110 °C or less | The 100 W limit stays or goes down |
| 8 | Off between 24.5 and 26.5 V, on again between 23.3 and 25.5 V. Never above 26.5 V | Stop |
| 9 | VIN_PWR_ON below 0.3 V when off, also at 60 °C | R24 |
| 10 | Limit 8 A. Console on J7 with 115200 baud, TP85 above 2.0 V | Take the module off, repeat step 6 |
| 11 | First flash, see below | |
| 12 | Drive x4, uplink 10 Gbit/s. No new errors in 10 minutes of full traffic while the drive writes. The network chip x1 only with RK-NET on the board, turn 4 | Section 9.6 of its document |

**First flash.** Do [what must be filled in first](../software/linux/README.md#what-must-be-filled-in-first). Then follow [Flashing](../software/linux/README.md#flashing), the row for RK-CAR alone: laboratory supply at J2, **RK-PWR not connected**, because it restarts a silent computer. Then [Host setup](../software/linux/README.md#host-setup):

```bash
./install.sh --dry-run        # in software/linux/host, shows what it will do
```

**Gate**

- [ ] Steps 1 to 12 passed, the last line of step 12 in turn 4. Loss of U11 recorded
- [ ] Ten starts without help, 24 hours of load at 100 W or less
- [ ] Steps 13 to 15 wait for B3 and B4

**Cannot show:** peak load on a real battery, heat below the real lid.

### B3: RK-PWR revision B, supply

**Goal.** The kit runs from 12 V and survives the car. **Need:** step B3 in [order-stage-b.csv](../bom/order-stage-b.csv), and `T-SUPPLY`, `T-LOAD` and `T-RBIG` together, because one load alone is too small. **Steps:** [bring-up](../electronics/rk-pwr/DESIGN.md#11-bring-up). **Estimate:** 8 to 12 days and one day in a pulse laboratory.

**Danger:** the input carries more than 30 A in the peak tests. Fuse in the lead, eye protection. **No computer on J2 as long as jumper JP1 is closed, only the electronic load of step 14.** JP1 forces the converters on without firmware, so the rules that protect the computer are missing.

| Step | Must be seen | If not |
|---:|---|---|
| 1 | More than 50 kohm from J1 to J101. The board says revision B | No power |
| 2 | VPROT 11.9 V, +5VSB 4.9 to 5.1 V, +3V3 3.25 to 3.35 V, below 10 mA | Stop |
| 3 | -12 V: below 10 mA, VPROT 0 V | Input switch, stop |
| 5 | PB9 3.1 to 3.2 V, at 70 °C still above 2.6 V | Leakage of the diode on pin 7 |
| **6** | 12 V from `T-SUPPLY`, limit 8 A, scope on VIN_PWR (TP5) and on the bus (TP15). **The bus starts once and VIN_PWR stays below 45 V.** With a low limit the supply breaks down and the converters start again into a charged bus, that can damage a good board (C). Then bus 23.0 to 23.9 V, +12V 11.8 to 12.2 V | Stop, see step 9 |
| 7 | Limit 12 A, same scope, VIN_PWR below 45 V. Bus off at 7.1 to 8.8 V on TP5, on again 0.3 to 0.6 V higher | Stop |
| 8 | Load up to 12.8 A at 12 V and 9.5 V. Both phases within 0.3 A | Current sensing |
| **9** | **Restart test, no computer connected:** VIN_PWR stays below 45 V | Stop. This is an open finding of the audit |
| 11 | Cut between 24.1 and 25.3 V. Never above 26 V | Do not connect RK-CAR |
| 12 | Battery raised slowly: runs at 34 V, stops between 34.9 and 37.7 V (C). Above 36 V for one second at most. This tests U1. U36 shows only in step 19 | Stop |
| **13** | 5 µH and 20 mohm in the lead (`T-LINE`), 9.5 V, 263 W: input does not swing | Shorter cable loop. The test has no reserve |
| 14 | 11 A at the carrier output. T5000: 7 A, then 16.3 A for 1 ms. Bus above 18 V | T5000 stays at 100 W |
| 16 | Stop loop open: J14 opens within 10 ms. **It is not a safety function** | |
| **19** | Load dump and pulses at a laboratory, no damage. TP7 goes low when the battery passes 36.5 to 39.6 V, that is U36 | No car |

Then load the real firmware with your own key, see [First programming](../firmware/rk-pwr/README.md#first-programming). The key in the repository is public, so it is for the bench only.

Last, connect RK-CAR and do its steps 14 and 15. Value for a T5000: 19 V or more at its J2, down to 9.5 V of battery. A flash with RK-PWR connected needs the [service hold](../firmware/rk-pwr/README.md#service-hold).

**Gate**

- [ ] All steps passed, step 19 with the report of the laboratory
- [ ] Current reading corrected at 20 A
- [ ] RK-CAR runs 24 hours on RK-PWR without a restart

**Cannot show:** the real cable of a real car, vibration.

### B4: RK-CAM4, cameras

**Goal.** First picture through our own driver. **Need:** step B4 in [order-stage-b.csv](../bom/order-stage-b.csv), camera from stage A, resistor `T-RLOAD`. **Steps:** [bring-up](../electronics/rk-cam4/DESIGN.md#13-bring-up). **Estimate:** 6 to 10 days if the registers of the camera are known. Without them nobody can say.

**Order of power:** carrier on first, camera 12 V second. Off the other way round. Pull the flat cable only with everything off.

| Step | Must be seen | If not |
|---:|---|---|
| 1 | Label of J1 is 105430-1102, tin | Replace it |
| 3 | 1.79 V at TP13 and 1.20 V at TP14, both within 3 % | Stop |
| 4 | All lights except LOCK. `i2cdetect` shows 0x27 and 0x28. Low level below 0.36 V | R165 and R174 on RK-CAR, 1.8 V |
| 5 | Limit 0.6 A at J1. Camera below 200 mA at 12 V | Coax, camera |
| 6 | Limit 0.6 A at J1. 10 ohm on one port: the output limits at 333 to 391 mA, other ports keep 12 V | Stop, no camera |
| 7 | Limit 1.2 A at J1, four cameras take 0.95 A (C). Lock at 3 Gbit/s, test picture, camera, **10 minutes with no error**. Then two, then all you have | Link rate, second coax, 12 V at the camera |
| 8 | Delay from trigger to frame, recorded | As delivered the cameras do **not** follow the trigger |

**Gate**

- [ ] Three cameras on one board, 30 pictures per second, one hour without an error
- [ ] Second board on J10 passed too
- [ ] Scope picture: camera supply goes off before the carrier supply
- [ ] Other three cameras ordered. With them repeat steps 7 and 9 with four on one board

**Cannot show:** sharpness behind the pod windows, light spots inside the box.

### B5: RK-NAV, position and time

**Goal.** Heading, position and one clock for everything. **Need:** step B5 in [order-stage-b.csv](../bom/order-stage-b.csv), open sky. **Steps:** [bring-up](../electronics/rk-nav/DESIGN.md#11-bring-up). **Estimate:** 4 to 6 days.

Load `rk-nav-factory.bin` through J4 **before** the metal cover goes on, see [First start](../firmware/rk-nav/README.md#first-start).

| Step | Must be seen | If not |
|---:|---|---|
| 1 | 100 ohm or more at TP1 to TP4 | No power |
| 3 | TP4 3.24 to 3.41 V | Outside 3.135 to 3.465 V: stop, the receiver can be damaged |
| 8 | Receiver answers, FIX lights in about one minute | Antenna, open sky |
| 10 | 236 mm apart, J2 at the rear: 0.64° rms (C) | 180° off: antennas swapped |
| 11 | 9.81 m/s² within 1 % at rest | Tighten the four screws again, compare |
| 12 | First trigger edge within 100 ns of PPS | Firmware not locked |
| 14 | One hour with RK-NET at 921600 baud, no CRC error | Cable, termination |

Then repeat RK-NET steps 12 to 14, and run the [self-test](../software/linux/README.md#self-test) with all boards on the table. Pass: no FAIL in 19 functions, except for radars and cameras that are not plugged in.

**Gate to stage C2**

- [ ] Every row of "[What stays open](../docs/hardware-audit.md#what-stays-open-and-the-test-that-closes-it)" has passed. Only the last one, housing against the car, waits for C2
- [ ] All boards, the lidar and the cameras run 24 hours on the table
- [ ] Both kinds of radar gave targets through RK-NET, on a parked car or where they may transmit. Other three ordered

**Cannot show:** heading beside the metal lidar, reception in the closed pod. Step 16 of the bring-up belongs to C2.

## 7. Stage C1: printed fit model

**Goal.** Find every collision, short cable and hand that does not fit, before metal is cut. **C1 carries nothing but itself.**

**You need.** Step C1 in [order-stage-c.csv](../bom/order-stage-c.csv), plates `T-01` and `C1-01` to `C1-21` in [print/plates](print/plates/), and the two aluminium tubes (line `R-TUBE-C1`) in place of `C1-22` and `C1-23`. Real plugs: car connector pair, glands, coax, radar plug. Two wooden bars 45 x 45 x 300 mm as a stand. For step 10 a wooden box with handles and 17.5 kg of weight. **Estimate:** 6 to 9 working days, and about 135 hours of printing.

**Safety.** Fresh air at the printer. Care with the blade. On a car: engine off, no wind, somebody beside it, no water.

1. **Check that files and CAD belong together,** before you print and after each change of the [mechanical model](../mechanical/README.md):
   ```bash
   cd hardware/roof_kit/prototype/print
   python check_print.py C1
   ```
   Value: 0 failed. *If the files are older than the CAD:* build them again with the five commands in [Run it again](print/README.md#run-it-again-after-a-cad-change).
2. **Set up the printer** with [settings.md](print/settings.md) and [Open a plate in Bambu Studio](print/README.md#open-a-plate-in-bambu-studio). Grams and hours more than a third off the list mean a wrong setting.
3. **Plate T-01.** The key goes in by hand and does not rattle. Step at most 0.2 mm. *If not:* next gap in the table of T1.
4. **Plates C1-01 and C1-02.** Join them. Step at most 0.4 mm. *If not:* correct the shrinkage value, print again. Do not start the other 112 hours before this fits.
5. **Print the rest.** Measure: housing 420 x 400 mm within 1.0 mm, opening for the lid within 0.5 mm.
6. **Put it together** in the order of the [C1 steps](print/README.md#put-c1-together). It follows the [mechanical assembly](../mechanical/README.md#assembly) and adds the joints. A script has moved every piece in this order: nothing is in the way (C). Another order can block: RK-PWR does not go in when the lid is on, and the cover sheet does not go on over the lidar plate.
7. **Try every hand movement** with the real tools: each screw and plug, one camera, radar and fan out and in. Take a picture of what does not work.
8. **Cables.** Lay real or cut pieces of every cable. Value: a coax bends with 30 mm radius or more, no cable is pressed by the lid.
9. **On a parked car,** two people, with the real tubes in the rails (P). Does the tailgate open, can a hand reach sling and plug? Try hooks, catch, levers and sling. Printed levers show the way of the hand, not the force.
10. **Trial lift with a box, never with C1.** Take a closed wooden box of about 420 x 400 x 300 mm with its own handles at the sides. Screw 17.5 kg inside so that nothing can move. Lift it on the ground first, then to the height of the roof beside the car, then over the bars. This decides about the number of people and the hoist. C1 only holds itself: no weight goes into it, and nobody lifts it with a load.

**Gate to C2**

- [ ] All parts and plugs go in, in the right order, with the real tools
- [ ] Changes are in the model, `check_print.py` and [c2_check.py](frame/c2_check.py) run again without a failure
- [ ] Bar distance and height of your car measured
- [ ] Decision about lifting

**Cannot show:** strength, heat, water, stiffness, weight, vibration.

## 8. Stage C2: working pod

**Goal.** A pod that runs with all sensors, first parked, then slowly. It shows heat, water and calibration before the milled housing is ordered.

**Limits, always:** 30 km/h, private ground without other traffic, sling on, 35 °C in the sun, module at 90 W (T4000) or 100 W (T5000), rain only when parked. [All limits](frame/README.md#limits-of-use).

![C2: metal frame, printed walls and dome pulled apart](figures/c2-metal-and-print.jpg)

**You need.** Step C2 in [order-stage-c.csv](../bom/order-stage-c.csv), the metal parts C2-01 to C2-15 from [frame/README.md](frame/README.md#parts-and-how-to-make-them), plates `T-02` to `T-05` and `C2-01` to `C2-07`. The two wooden bars from C1. Torque wrenches for 0.6 to 10 Nm. **Estimate:** 20 to 30 working days, 85 hours of printing, 2 to 4 weeks for metal parts.

**Safety.** Section 4, all rows. Never lift at walls, dome, lid or radar. After a crash, a fall or a pull on the sling the pod goes out of use.

### Parts

1. Run [c2_check.py](frame/c2_check.py) with the final model, then [drawings.py](frame/drawings.py). Order the metal parts from the new files.
2. ASA tests `T-02` to `T-05`. Values in [Test prints](print/settings.md#test-prints-to-do-first): no corner lifts more than 0.3 mm, the leak box stays dry for 24 hours. *If not:* no C2 plate.
3. Measure the metal parts. A screw must go 6.2 mm into each M6 thread by hand. Tighten the three trial threads of the [plate order](frame/README.md#parts-and-how-to-make-them) to 10 Nm. *If one strips:* stop, all road loads hang on these threads.
4. Print the C2 plates. Follow the [order for a large ASA part](print/settings.md#order-for-a-large-asa-part): door shut for five hours after the end. *Open layer or leaning wall:* print again.
5. Join the walls dry on the real plate. All 18 screw holes must meet. Only then glue, as in [Put C2 together](print/README.md#put-c2-together).

### Assembly and tests before the car

6. [Frame steps](frame/README.md#assembly) 1 to 6: lugs set on the rails (32 x M6, 8 Nm, thread lock, paint mark), heat block, fan plate, walls, posts, ring, camera posts, connector. **Heat paste on both ends of all nine posts** now, they stay in. Without it the boards run about 5 K hotter (C). The module does not show it.
7. **Water test without boards**, frame step 7: dry paper on the plate, lid on, six caps RK1-121 to RK1-123 with seals RK1-141 on the wells, then the dome. Watering can for 10 minutes from above and from all sides, no jet. Value: dry paper. *If not:* find the place with coloured water, seal, repeat. Then only dome, caps and lid come off, walls and ring stay.
8. **Earth.** From the earth stud to each metal part 0.1 ohm or less. *If not:* clean the contact face, no anodised parts.
9. Frame steps 8 and 9: the boards go in from above through the ring, a script has checked their ways (C). Pads, cables and cameras as in [manufacturing, section 6](../docs/manufacturing-and-test.md#6-assembly).
10. **Power test with the lid open:** laboratory supply, temporary cooler with a fan on the module, both rear fans plugged in, a few minutes, radars unplugged. Six pictures, lidar, fix, no red light. *Something is missing:* repair it now, each opening of the lid costs a new seal.
11. Lid with seal and gel, 22 screws crosswise, 2 Nm, again after 24 hours. Then the six caps on the wells and the rest of frame step 10.
12. Weigh it. Value: 18 kg or less. *If more:* the strength values do not hold.
13. **Heat test on the bench,** first idle, then at the power limit, until stable. Watch `/rk1/thermal` and `/rk1/health`. Compare with [Heat](frame/README.md#heat). *More than 5 K above (P):* pads, paste, gel, fans.
14. In a cool room stop one main fan: the power goes down by itself. Stop both: orderly shutdown within 2 minutes.

### On the car

15. Prepare the car with section 4 of the [installation guide](../docs/installation-guide.md#4-prepare-the-car-once): rails, sling, cable, fuse 40 A (T4000) or 50 A (T5000).
16. **Polarity** at the plug: battery voltage, plus on L1 and L2. *If not:* fuse out at once.
17. [Put the pod on](../docs/installation-guide.md#5-put-the-pod-on). C2 has no grips, so three people lift it at the plate edge, see [Limits of use](frame/README.md#limits-of-use). Both levers and the rear catch snap, sling slack 20 mm or less.
18. **Housing to car, cable unplugged:** 1 MΩ or more, at each fitting. *If not:* do not plug in. Look at liners, dirt, pads.
19. Plug in. The pod starts at once, also with the ignition off. Run the self-test: no FAIL, now with five radars.
20. **Interference:** step 16 of RK-NAV. Record the satellites with radars, cameras and lidar on and off.
21. Calibrate, see section 10.
22. Go through [Before a pod goes on a car](../docs/compliance-and-safety.md#16-before-a-pod-goes-on-a-car). Write down which points stay open for private ground, and who decided it.
23. **Drive** at walking speed, then 10, 20 and 30 km/h, on flat ground, with a second person at the computer. Stop after 5 minutes and after each hour: paint marks, levers, sling, walls, play at the pod. *Anything moved:* back at walking speed, take the pod off.
24. Record one hour with `record:=sensors`. Look for lost frames and jumps in time.

**Gate to D**

- [ ] Water test, heat test and fan tests passed, measured values beside the calculated ones
- [ ] Five hours of slow driving (P) without a loose screw, crack or restart
- [ ] Camera angles changed by less than 0.1° after the drives
- [ ] Reception and heading recorded, noise scan made as a first look at EMC
- [ ] List of changes in the CAD, all checks of [mechanical](../mechanical/README.md#checks) run again

**Cannot show:** strength at road speed, crash loads, IP rating, vibration life, radio noise of the closed metal housing. So D repeats the tests.

## 9. Stage D: first road pod

**Goal.** One pod with the milled housing for the road, with a trained driver who controls the car at all times.

**You need.** [order-stage-d.csv](../bom/order-stage-d.csv). Electronics and sensors move over from C2. New cord seals, gel, thread lock. Laboratories for vibration, water, load and EMC. **Estimate:** 20 to 30 working days, 4 to 8 weeks for housing and dome.

1. Order from **released** drawings only. Today the [drawings](../mechanical/drawings/) are not released and hole patterns of some sensors are missing.
2. [Incoming check](../docs/manufacturing-and-test.md#milled-and-formed-parts) of housing, lid and dome. *Outside the limits:* no boards go in.
3. Assembly, all rows of [section 6](../docs/manufacturing-and-test.md#6-assembly), with leak test 1 a day after lid and well caps.
4. [Pod tests](../docs/manufacturing-and-test.md#7-pod-tests) in the order of the [flow for one pod](../docs/manufacturing-and-test.md#2-flow-for-one-pod): insulation, first start, heat in a chamber at 45 °C, [burn-in](../docs/manufacturing-and-test.md#9-burn-in-and-end-of-line-test) of 24 hours with five restarts, vibration, leak test 2. The bus stays between 23.0 and 23.9 V all the time. A loose contact shows there first.
5. [Calibration](../docs/manufacturing-and-test.md#8-calibration) with the pod warm. Then the end of line test on the car cable.
6. Load, crash, drop and cable tests T1, T2, T4 and T5 of the [test table](../docs/compliance-and-safety.md#9-hazards-and-tests), with a dummy pod where the table allows it.
7. Papers: permit, insurance, radar letters, laser report, personal data. The [compliance document](../docs/compliance-and-safety.md) says who does what. It is not legal advice.
8. First drive as in C2 step 23, then in small steps of speed. Torque check after 50 km. [Driving limits](../docs/installation-guide.md#9-driving-limits).

**Gate to the road**

- [ ] Every box in "[Before a pod goes on a car](../docs/compliance-and-safety.md#16-before-a-pod-goes-on-a-car)" ticked by somebody who did not build the pod
- [ ] Weighed, 18 kg or less, measured mass on the label. About 17.35 kg is expected (C)
- [ ] Roof limit of the car covers pod, rails and bars
- [ ] Records complete, calibration stored

**Cannot show:** that a second pod is as good, the life of seals and levers, or the safety of the automated driving itself.

## 10. Calibration

This repository has **no calibration program**. Tools and places for the results: [software, section 9](../docs/software-integration.md#9-calibration). Set-up and limits: [manufacturing, section 8](../docs/manufacturing-and-test.md#8-calibration).

1. Run the pod for one hour, lid closed, both levers closed on the rails.
2. Lens of each camera: mean error below 0.3 pixel.
3. Camera to lidar: below 0.1° and 5 mm on a target that you did not use before.
4. Radar to lidar: below 0.5°, with corner reflectors on open ground.
5. Heading: known line, 10 minutes, or a straight drive. Store it as `calibrated_heading_deg`.
6. Draw lidar points on the pictures at 10 m. Expected error in the wide and long range cameras: as assembled 6 and 25 pixels, calibrated 1 and 4 ([analysis](../analysis/README.md#7-calibration-and-position), C).

*Far worse:* look at the camera holder, then at the time stamps. Check it after each fitting of C2. Calibrate again after a camera, a holder or the lidar was out.

## 11. What is still missing

| Stage | Missing | What to do |
|---|---|---|
| B2, B4 | Pin table of the module and camera registers are empty | [What must be filled in first](../software/linux/README.md#what-must-be-filled-in-first) |
| A, C2 | Hole patterns of lidar, radars, antennas and cameras | Measure the bought parts |
| C2, D | Foam cradle for transport and storage | Not designed. On the bench the two wooden bars of section 4 do. Before the first transport in a car design the cradle: it carries the body, the lugs hang free with 39 mm |
| D | Vibration fixture is not designed | Design it during C2 |
| C2 | The 26 screws M3 of the well caps and the mesh hold in threads cut in ASA. The bosses are too small for inserts: 2.05 to 2.9 mm of material from the middle of the hole at the caps, an M3 insert needs 3.6 mm (C) | Now: [hand tap and 0.2 Nm](frame/README.md#small-parts-that-differ-from-the-housing). At the next change of the walls: bigger bosses with inserts |
| C1, C2 | The CAD is not released. Print and frame files belong to its state of 26 December 2026, 02:45 UTC | Before you order or print run [check_print.py](print/README.md#run-it-again-after-a-cad-change) and [c2_check.py](frame/README.md#run-it-again). They name every part that has changed |
