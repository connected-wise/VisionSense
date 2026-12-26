# Compliance and safety

**This is a plan. No pod exists, no test here has been run and no approval has been asked for.** It is not legal advice.

| Mark | Meaning |
|---|---|
| excerpt | Read in a search result. The page itself was not opened |
| knowledge | From memory, no source read |
| calculated | From a script of this repository or a short sum here |
| our choice | Our own rule, not taken from a law or standard |

Values without a mark come from [spec.yaml](../spec/spec.yaml) or the linked document. More sources are in the [register](source-register.csv).

## 1. Who is responsible for what

| Topic | Maker | Installer | Driver | Operator (runs the tests) |
|---|---|---|---|---|
| Safe product, defects, recall, serial numbers | **yes** | reports faults | reports | reports |
| Papers for EMC, radio, laser, cyber security | **yes** | keeps labels | - | changes no sensor |
| Car fits: roof limit, bars, battery, height | gives limits and check sheet | **checks, signs** | - | keeps the sheet of each car |
| Meter checks, section 5 | writes them | **polarity at the first plug on each car, housing to car at each fitting** | - | sees that they are done and written down |
| Levers, sling, plug, lamps, height label | writes the list | shows it | **checks before each drive** | trains the driver |
| Control of the car | - | - | **always** | second person works the kit |
| Drive-by-wire and its safety case | says what the pod does not do | - | - | **yes** |
| Permit, insurance, crash reports, personal data | gives papers | - | - | **yes** |

Our choice: the maker does not fit pods to cars and sells no cars with pods until a lawyer has cleared it (section 10).

## 2. What the pod does and does not do

The pod records and computes sensor data. It is for professional teams with a trained driver who holds the controls.

- **It does not steer, brake or accelerate.** It has no connection to the CAN bus of the car. The CAN pair in its cable is the service bus of the power board. Do not connect it to the car.
- **It is not a parking sensor.** On an SUV, cameras and lidar see the road only from 2.7 m in front, 4.7 m behind and 2.9 m beside the car. 77 m² of road within 5 m are unseen, on a van 139 m² ([analysis](../analysis/README.md), calculated). Someone must look around the car before it moves.
- **It has no functional safety rating** (ISO 26262, ISO 21448, UL 4600) and no approval. No driver may rely on its warnings.
- **It is not for driving without a person at the controls,** and not for private drivers.

| Limit | Value |
|---|---|
| Speed | 130 km/h, or the lower limit of car or bars. Loads are calculated to 160 km/h |
| Speed where people can step on the road | 65 km/h for tests of automated functions (advice, calculated) |
| Air | -20 to +45 °C at full module power (calculated). With less power to +55 °C (target, not checked). Storage -40 to +85 °C (target) |
| Car | 12 V, minus on the body. Crossbars **600 to 940 mm** apart, rated for 65 kg or more. Way of the cable to the battery 6.0 m at most |
| Switch off | Ignition wire or off switch fitted. Without both the pod runs until the battery is at 11.5 V (our choice, the owner decides) |
| Module | 100 W or less. The [system design](system-design.md#13-limits), section 13, names the four tests and the two changes that a T5000 needs for more |

The word "prototype" does not protect the maker. NHTSA opened the defect case [PE26007](https://static.nhtsa.gov/odi/inv/2026/INOA-PE26007-17274.pdf) in September 2026 on an aftermarket driving device (excerpt).

## 3. Safety concept

The driver is the safety layer. Nothing in the pod replaces the driver.

**Stop loop.** A stop switch in the car can open a wire loop. An open loop opens the contact "motion permitted" (J14, 60 V, 0.1 A) in hardware, without firmware. The bench limit is 10 ms, not measured. The computer keeps running. So do the sensors, unless jumper JP3 is closed.

**Motion permitted.** The contact closes only if the loop is closed, no fault is active, the module is ready and asks for it, and its last heartbeat is less than 3.5 s old. An operator can wire it into the enable of a drive-by-wire system.

**This is not a safety function:**

- It is one channel. Nothing reads the contact back, so a stuck contact is not seen.
- Drive-by-wire needs its own safety analysis and its own stop.
- If the software hangs, the contact opens up to 3.5 s later. At 130 km/h the car has then gone 126 m (calculated).
- Without a stop switch the contact stays open. Jumper JP5 closes the loop on the board. **With JP5 closed, a stop switch does nothing.**
- The board cannot tell "no switch fitted" from "switch pressed since the battery was connected".
- Never call it an emergency stop and use no red button on yellow. Its label says: "Opens the release contact. Does not stop the car."

Sources: [RK-PWR](../electronics/rk-pwr/DESIGN.md) sections 3.9 and 3.10, [its firmware](../firmware/rk-pwr/README.md). The firmware ran only in simulation and in an emulator.

### When a part fails

| Fault | What the pod does | What stays |
|---|---|---|
| Computer hangs | Contact opens within 3.5 s, fault message, fans at full speed | No restart by the power board. Only a computer that never started is restarted, three times at most |
| Supervisor hangs | Watchdog restarts it after 0.5 s, the contact opens | One chip carries it all |
| Load dump, 101 V | Input shuts off and starts again. The computer reboots | Ten losses of the bus in a row lock the kit off. The count ends after 10 minutes of good running |
| Over-voltage on the 23.5 V bus | The cut at 24.7 V acts in hardware, then the kit starts again | Three events without a quiet hour between them lock the kit off |
| Battery below 11.5 V for 60 s | Orderly shutdown (proposed value), **but only if the board has not seen the ignition since it got power** | With the ignition on and the engine off the pod only reports it. It runs until the input stops at about 7.9 V and the car does not start any more |
| One main fan stops | Module power goes down to 86 W (T4000) or 100 W (T5000) | Small margin at 50 °C |
| Both fans stop, car stands | Orderly shutdown within 2 minutes | Plate reaches its limit in 3.0 to 4.0 minutes at 45 °C and in 1.4 to 2.0 minutes at 50 °C, counted at full power. The firmware asks for 30 W at once |
| A sensor stops | `/rk1/health` goes to ERROR, the software takes back its request, the contact opens | Works only while the health node runs. A wrong but regular sensor is not seen |
| GNSS lost | Time runs on, state "holdover" | Position ends |
| One lever opens | Other lever and hooks hold, safety 3.7 at the toe and 2.8 at the right front lug | Below the required 3, so the driver must stop |

## 4. Roof load, holding, height and handling

The forces are calculated in [strength.md](../mechanical/pod/strength.md) with 18 kg for the pod. The required safety in driving is 3 against yield.

| Point | Result |
|---|---|
| Worst pull in driving | 388 N per hook, 295 N per lever |
| Preload | 1,200 N per lever, 4.1 times that pull, 2.0 times with one lever open |
| Rear toe | Safety 5.5, with the other lever open 3.7 |
| Front lugs | Safety 3.8 left and 3.5 right, with one lever open 3.0 and 2.8 |
| Clamps on the crossbars | Safety 1.8 against yield, from tightening alone. Eight M8 at 4 Nm, metal on metal, no plastic below |
| Crash, 15 g forward | **Slip safety of the clamps only 1.1 at 4 Nm.** At 6 Nm it is 1.7, but the clamps keep only 1.2 against yield and the lip of the slot carries 128 MPa. The sling is the second hold |
| Both levers open | Pod lifts at 198 km/h, with a gust at 126, in the worst case at 68. The rear catch then holds 590 N of 1,770 N |
| Sling | At 20 mm slack 6.8 kN with crossbars 600 mm apart, 5.3 kN at 760 mm, 4.5 kN at 940 mm. Its lug keeps a safety of 1.6 at 6.8 kN. **Pull it tight, 20 mm is a hard limit** |
| Flutter of the dome edge | Cannot be excluded for a hot dome at 160 km/h with a gust. Check it on the first dome |
| Not calculated | Fatigue, creep of the liners, the lever itself, hail, wind noise, a pod that is not centred between the bars |

The sling does not hold a crossbar that comes off the car.

**Roof load.** Pod 17.10 kg and about 0.25 kg of wires, glue and coats, rails 5.11 kg, cable part 0.62 kg ([CAD](../mechanical/README.md), calculated). With crossbars of 8 kg (assumed) this is about **31 kg** (our sum). strength.md has 31.9 kg, because it takes 18 kg for the pod. The lowest limit of car, bars and their feet counts. Under a limit of 34 kg only 2 to 3 kg are left.

**Height.** The pod ends 296 mm above the bars. The table takes bars 85 mm above the roof (calculated). The first three cars are those of the [analysis](../analysis/README.md), the last one is an assumed high van. Measure each car.

| | Hatchback | SUV, reference car | Van | High van |
|---|---:|---:|---:|---:|
| Roof above ground | 1.46 m | 1.68 m | 1.95 m | 2.70 m |
| Top of the pod | 1.84 m | 2.06 m | 2.33 m | 3.08 m |

US parking garages must give [7 ft, 2.134 m](https://regulations.justia.com/states/massachusetts/780-cmr/chapter-4/section-406/subsection-406-2), of clear height (excerpt, one state). Above 3 m Great Britain asks for a [height notice in the cab](https://www.legislation.gov.uk/uksi/1986/1078/regulation/10) (excerpt).

**Transport.** A drop of 100 mm on the bare lugs breaks the pod: 478 g on both rear toes with a safety of 0.62, or 338 g on one toe with 0.44. They bend from about 40 mm on. So:

- The pod always stands in a foam cradle that carries the body, not the lugs. About 10 mm of foam brings the load to 50 g (estimate). The cradle is not designed yet.
- After a fall without it, a workshop checks toes and lugs before the next drive.

**Lifting.** The NIOSH method starts from [23 kg](https://cdc.gov/niosh/ergonomics/about/RNLE.html) and allows nothing for hands [above 175 cm](https://stacks.cdc.gov/view/cdc/110725/cdc_110725_DS1.pdf) (excerpts). On the reference car the hands end at 1.8 to 1.9 m, so each person needs a stable platform. The pod lies 0.75 m inside the side of the car. That is more than the longest reach of the method, 63 cm. With 63 cm and a 40 cm platform it allows about 6 kg per person, and each of two persons carries about 8.7 kg (calculated, a guide only). **So two persons alone are not enough by this method.** The pod is lifted by two persons and a hoist, or by three persons, until a trial has shown that two are enough. Two grips screw onto the side walls for the lift (safety 3.4, calculated), with holes for the shackles of a hoist. The [installation guide](installation-guide.md) has the steps.

## 5. Electrical safety

12 V gives no dangerous shock, but a car battery can weld metal and start a fire. Never unplug a running kit. A kit that is plugged in starts at once, also with the ignition off ([installation guide](installation-guide.md), section 6).

| Rule | Reason |
|---|---|
| Fuse 40 A (T4000) or 50 A (T5000) in plus, within 0.2 m of the battery. Fit it last. Holder in a dry place | The cable before the fuse has no protection. The holder is not sealed |
| Two 8 AWG wires per pole in one tight bundle, 6.0 m at most | The limit of the loop is 4 µH, from 5 µH on the input swings (simulated). Many cars with the battery in the engine bay do not fit |
| Minus to the battery post, never to the body | The body as return opens the loop |
| Both minus contacts stay in use. Isolated USB adapter at the service port | If both open, 30 A look for a way through signal wires |
| No socket of the car as supply | Sockets often give [120 W](https://www.mazda.ca/en/digital-owners-manual/2024/mx-5/contents/67150100.html) (excerpt). The pod takes up to 275 W |

**The housing is battery minus and must not touch the car.** Plastic liners, laminate plates and rubber pads insulate it at eleven places. The sling is polyester. If plus and minus are swapped, the housing is battery plus. A second contact with the body is then a short circuit. The input survives -14 V by design, not tested.

**Two checks with a meter:**

1. **Polarity,** at the first plug on each car and after each work on the cable: battery voltage at the plug, plus on L1 and L2.
2. **Housing to car,** at each fitting of the pod and after each work on rails, hooks or pads. Pod on the car, cable unplugged: resistance from the housing to bare metal of the body and to a crossbar. Dry it must be 1 MΩ or more (our choice). If not, look for worn liners, metal dirt and rubber that conducts.

The second check comes at each fitting because dirt on the rails can bridge the insulation. It works only with the cable unplugged, so nobody can do it at each start of the engine. The [RK-PWR document](../electronics/rk-pwr/DESIGN.md), section 3.1, has the same rule. How often to measure is our choice, the owner decides. The [installation guide](installation-guide.md) has the steps, sections 4 and 5.

**Battery drain** (calculated): switched off, the pod draws 1.1 mA. A running T5000 at typical load uses 12 Ah in 37 minutes.

No lithium cell is fitted, the place for a clock cell on RK-CAR (BT1) stays empty. So transport rules for lithium cells do not apply (knowledge).

## 6. Laser and radio

**Lidar.** The Ouster OS1 REV7 is stated as [Class 1 to IEC/EN 60825-1:2014, 865 nm](https://autonomoustuff.com/-/media/Images/Hexagon/Hexagon-Core/autonomousstuff/pdf/ouster-os1-rev7-datasheet.ashx) (excerpt). **The pod uses REV8, and we found no such statement for REV8.** Get the class report before use. Class 1 counts for the unchanged product. No cover, film or second window. The maker advises against [looking into the window at close range](https://www.manualslib.com/manual/3021020/Ouster-Os1.html) (excerpt). A damaged lidar stays off.

**Radars.** One DRVEGRD 171 (76 to 77 GHz) and four DRVEGRD 169 (77 to 81 GHz). The pod has no cover in front of them.

- The FCC allows them only [in vehicles and in the operating areas of airports](https://www.law.cornell.edu/cfr/text/47/95.3331) (excerpt). We read this as: radars off on a tripod, a building or an open test bench.
- FCC records: [W34UMRRA4AB-A](https://fccid.io/W34UMRRA4AB-A) for the 171, without module approval. [W34UMRR9FA9](https://manuals.plus/smartmicro/drvegrd-169-umrr-9f-multi-mode-corner-radar-manual) for the 169, no module approval found (excerpts).
- The guide of a sister model asks for [20 cm distance to people](https://manuals.plus/smartmicro/umrr9d98-moving-platform-manual) (excerpt).

**GNSS** only receives. A GNSS repeater or simulator transmits and needs its own permission (knowledge).

**No cellular, Wi-Fi or Bluetooth radio is fitted.** Any such radio opens sections 10 and 13 again.

## 7. EMC plan

Nobody has made an EMC forecast. EMC was not part of the [hardware audit](hardware-audit.md).

| Weak point | Why |
|---|---|
| Battery cable | RK-PWR has a small input filter and no common mode choke. The cable is up to 6 m long and the housing is insulated from the car, so noise returns along the cable |
| Openings | Dome and lidar stand outside the metal box, six glass windows are in the wall |
| Network and USB in the same plug | They carry noise into the car |

| Step | When |
|---|---|
| 1. Near field probe and conducted noise of RK-PWR at 13.5 V and 9.5 V | First board. Leave room for a choke in the car cable |
| 2. GNSS signal strength with all boards on and off, lid closed | First closed pod |
| 3. Pre-test to CISPR 25 class 3 (our choice) in a rented chamber, all sensors on | Before any second set of boards |
| 4. Each test car with the pod on: radio, keyless entry, tyre sensors, reversing camera, emergency call | Before the first drive |
| 5. Accredited tests, section 9 | Final design only |

## 8. Temperature and water

At 45 °C air in the sun the module plate reaches 65 °C (T4000) or 71 °C (T5000 at 130 W), limits 75 and 80 °C ([cooling.md](../mechanical/pod/cooling.md), calculated, error about 4 °C). Converter U11 is at 103 or 122 °C, limit 125 °C, and a finer model gives about 8 °C more at 130 W. That is why the 100 W limit exists. In the cold the main fans rest until the module has passed 5 °C and rest again below 0 °C. While they rest, the module gets 90 W at most. The fans are rated from -20 °C (excerpt), and the firmware does not measure the outside air. So do not start the pod below -20 °C.

The touch temperature was not calculated. The plate below the fins may reach 80 °C. **Treat fins and cover as hot.** Wait 30 minutes after switching off (our choice).

IP67 is a target for the closed space with the boards. The rest gets wet by design: fins, fan bay, radar pockets and the space below the dome. Ten drains of 6 mm in the floor and six slots of 16 x 4.5 mm in the side walls must stay open. Weak points: the car plug (a dealer states IP66 only), a missing cap, the lid seal after each opening, and the cable at the tailgate, which needs a drip loop. No car wash and no pressure washer with the pod on the car.

## 9. Hazards and tests

"Limited by" is an intention in the design, not a proven effect. Steps are bring-up steps of the board documents.

| ID | Hazard | Cause | Limited by | What is left | Test |
|---|---|---|---|---|---|
| H1 | Pod leaves the car, 11 kJ at 130 km/h | Lever open, weak bar, crash | Hooks, levers, rear catch, sling, orange side of an open lever | Fatigue, creep, a bar that comes off | T1, T2, T3 |
| H2 | Hidden crack at a toe | Drop without cradle | Cradle, rule in section 4 | Nobody sees a small crack | T4 |
| H3 | Hits a low roof | Driver forgets the height | Label in the driver's view | Human error | Measure each car |
| H4 | Cable fire | Chafed wire, wrong or missing fuse | Fuse within 0.2 m, edge protection | The piece before the fuse | T5 |
| H5 | Short through the car body | Swapped wires, worn liner | Eleven insulated places, two meter checks of section 5 | Nothing watches it in use | Meter, T5 |
| H6 | Input swings, computer restarts | Cable too long or poles apart | 6.0 m, one bundle | The test has no reserve | RK-PWR step 13 |
| H7 | Over-voltage destroys parts | Load dump, restart into a charged bus (audit PWR-2, unclear) | Input switch, clamp D113 | Simulated only | RK-PWR steps 9, 19 |
| H8 | U11 overheats | Load above 100 W, pad P14 missing | 100 W limit, pad P14 | Loss is an estimate | RK-CAR step 7, then U11 at 130 W on a [plate at 75 °C](manufacturing-and-test.md#heat-test) |
| H9 | Module loses supply at its peak | T5000 with a weak battery | 100 W limit | 12 V needed in the worst case | RK-PWR step 14, then RK-CAR step 14 |
| H10 | Burn | Fins in the sun, fan failure | Cover sheet, label | Value not known | T6 |
| H11 | Water at the boards | Seal, cap, blocked drain | Seals, drains, membrane | No water sensor | T7 |
| H12 | Eye injury | Damaged or changed lidar | Class 1 product, no window | REV8 report missing | Paper check |
| H13 | Radio or radar disturbs the car or others | Noise of converters, five radars | Metal box, approved radars | No forecast | T8, T9 |
| H14 | Car moves on wrong data | Blind ring, dirt, wrong time, shifted camera | Driver, health messages, section 2 | Cameras do not follow the trigger yet | T10 |
| H15 | Operator trusts the stop loop | Looks like an emergency stop, JP5 closed, stuck contact | Labels, section 3 | One channel, not read back | RK-PWR step 16, before each test day |
| H16 | Late reaction to a hung computer | 3.5 s limit | Own watch in the drive-by-wire system | Up to 126 m | T10 |
| H17 | Flat battery, car does not start | Pod left running, ignition on with the engine off, no ignition wire | Ignition wire or off switch. Stop below 11.5 V, only while the ignition was not seen | **Ignition on and engine off: nothing stops the pod before 7.9 V.** Old battery | Current in the off state, run down with the ignition on |
| H18 | Attack over network or service port | No login on the dashboard, open ports | Section 13 | Most items open | T11 |
| H19 | Injury while lifting | About 17.4 kg at roof height | Two people and a hoist, or three people. Grips, platforms | Weight and reach are over the NIOSH value for two people, section 4 | Trial with a dummy |
| H20 | Driver distracted | Live view, fault finding | No driver display, second person | Discipline | Review |
| H21 | Safety part of the car disabled | Cable in an airbag path, lamp or aerial covered | Way through the tailgate | Each car differs | Check sheet |
| H22 | People recorded without a legal basis | Six cameras | Section 12 | Operator's duty | Review |

| Test | What | Level | Pass |
|---|---|---|---|
| T1 | Roof load, [ISO 11154](https://webstore.ansi.org/preview-pages/ISO/preview_ISO+11154-2023.pdf) (excerpt), plus pull tests of hook, toe, rear catch and sling lug | Standard, 18 kg. Catch 1,770 N, lug 6.8 kN | No yield, clamps move less than 1 mm |
| T2 | [City Crash](https://www.tuvsud.com/fr-fr/services/marques-de-certification-des-produits/ps-cert/certification-mark-for-roof-racks) (excerpt) with a dummy pod | 15 g in our design | Pod stays on the bars |
| T3 | Road, torque check after 50 km, then each 1,000 km | 5,000 km (our choice) | Nothing loose |
| T4 | Drop in the cradle. Vibration and shock of the pod on a fixture | 100 mm. [ISO 16750-3](https://cdn.standards.iteh.ai/samples/58049/7b18ead72b7f4b4e97f72f4b8fd8d185/ISO-16750-3-2012.pdf) Test IV, 27.1 m/s² rms, 8 h per axis. 500 m/s², 6 ms | No crack, full function |
| T5 | Short circuit and long load of the car cable | Fuse rating, 1 h | Fuse opens, wire stays below its limit |
| T6 | Heat with touch temperature, storage, damp heat, salt spray | 45 °C and 1000 W/m² with two fans, one, none. Storage -40 and +85 °C | Limits of section 8, orderly shutdown |
| T7 | Water, after T4 | 1 m, 30 minutes for the closed box. 1 h spray on the car | Box and cabin dry |
| T8 | Emissions, immunity, static discharge | UN R10, CISPR 25, 47 CFR 15, ISO 7637-2, ISO 10605 | Report of the lab |
| T9 | All radars on together | EN 301 091-1, EN 302 264, 47 CFR 95 | Radars inside their own approvals |
| T10 | Pull each sensor, stop the computer, remove GNSS, open the loop | On the bench | Every fault reported, contact opens |
| T11 | Port scan, unsigned firmware, removed drive | Section 13 | List complete |

The levers and toes do not carry the shock test, so the fixture holds the body. Board and pod tests of our own are in [manufacturing and test](manufacturing-and-test.md).

## 10. Vehicle, product and radio rules by region

The statements in **bold** were looked up again on 25 December 2026.

### United States

| Rule | Meaning for the pod |
|---|---|
| Vehicle safety law | Makers of aftermarket equipment must [notify and remedy defects](https://www.nhtsa.gov/interpretations/08-000233as) (excerpt). Plan it from the first sale, with 49 CFR [Part 573](https://www.ecfr.gov/current/title-49/subtitle-B/chapter-V/part-573) |
| **49 U.S.C. 30122** | Makers, dealers, rental companies and repair businesses must not make required safety equipment inoperative ([text](https://www.law.cornell.edu/uscode/text/49/30122)). The installing business must [decide this itself](https://nhtsa.gov/interpretations/30122-make-inoperative-alan-nappier-april-14), NHTSA approves nothing in advance (excerpts). No letter on sensor kits was found, and in 2025 NHTSA [took no position](https://www.federalregister.gov/documents/2025/01/15/2024-30854/ads-equipped-vehicle-safety-transparency-and-evaluation-program) on driving add-ons (excerpt). Lamps must not be [hidden or imitated](https://www.nhtsa.gov/interpretations/ncc-231121-001-autoliv-veoneer-spotlight-interpretation-1) (excerpt) |
| **NHTSA Standing General Order 2021-01** | The third version applies since [16 June 2025](https://www.nhtsa.gov/sites/nhtsa.gov/files/2025-04/third-amended-SGO-2021-01_2025.pdf). It binds [named makers and operators](https://public-inspection.federalregister.gov/2026-10363.pdf), no others. Serious crashes are due [within five days](https://www.nhtsa.gov/laws-regulations/standing-general-order-crash-reporting) (excerpts). An operator with its own automated driving system may be named. NHTSA [plans a permanent rule](https://www.federalregister.gov/documents/2026/07/31/2026-15483/av-framework-updates-and-request-for-comments-on-interim-guidance) (excerpt) |
| **FCC, radars** | Certified radar, no single licence. [50 dBm mean and 55 dBm peak](https://www.law.cornell.edu/cfr/text/47/95.3367) in 1 MHz (excerpt). The radars have no module approval. smartmicro must allow five in one pod in writing |
| FCC, digital part | Devices used [only in a vehicle](https://www.law.cornell.edu/cfr/text/47/15.103) are exempt from the technical limits (excerpt). The pod also runs on a bench, so we plan Part 15 B with a supplier's declaration |
| FDA, laser | A firm that builds in a certified laser product unchanged may count as a [distributor](https://www.law.cornell.edu/cfr/text/21/1002.1) with record duties. A consultant lists [eight conditions](https://www.advolocorp.com/en/us-compliance/fda-laser-product-registration/) (excerpts) |
| Export | NVIDIA lists Jetson modules as [5A992.c](https://developer.nvidia.com/embedded/faq). Lidar entries are [6A008.j and 6A998](https://www.bis.gov/regulations/ear/774) (excerpts). The pod needs its own classification |

**Parts from restricted countries.** The [BIS rule on connected vehicles](https://www.law.cornell.edu/cfr/text/15/791.301) leaves out lidar, radar, video and GNSS reception, but covers [add-on devices that connect a car](https://www.mayerbrown.com/en/insights/publications/2025/01/us-commerce-department-finalizes-rule-on-connected-vehicles-with-supply-chain-links-to-china-and-russia) (excerpts). The pod has none. **H.R. 8730** goes further. Congress passed the final text on [17 December 2026](https://digitalpolicyalert.org/event/47205-congress-adopted-connected-vehicle-security-act-of-2026-hb-8730). We found **no proof that it was signed** (excerpt). It would ban connectivity hardware from China, Russia, Iran and North Korea [from 2030](https://www.fleetowner.com/news/regulations/news/55426004/connected-vehicle-security-act-passes-what-fleets-need-to-know) and software from 2027. Its hardware part speaks of radio above 450 MHz. Whether radar is left out was not found. Check again after 4 January 2027 and before ordering radars in quantity.

US defence buyers may not buy [lidar from China](https://www.suasnews.com/2026/07/section-164-is-here-the-complete-guide-to-ndaa-compliant-lidar-in-2026/), and [Hesai and RoboSense](https://media.defense.gov/2026/Jun/08/2003945537/-1/-1/1/ENTITIES-IDENTIFIED-AS-CHINESE-MILITARY-COMPANIES-OPERATING-IN-THE-UNITED-STATES-IN-ACCORDANCE-WITH-SECTION-1260H.PDF) are on a list of the defence department (excerpts). The pod has an Ouster lidar. The cameras come from Sensing, based in Shenzhen (knowledge). The Livox lidar that the parts list names as an option for the bench has a [special FCC risk](https://www.fddaction.org/policy-alerts/2025/09/23/policy-alert-urgent-u-s-response-needed-to-counter-chinas-strategic-use-of-lidar-technology/) (excerpt) and must not go into a product.

### European Union

| Rule | Meaning for the pod |
|---|---|
| **UN R10, EMC of vehicles** | Aftermarket parts [without immunity-related function](https://eur-lex.europa.eu/legal-content/EN/TXT/HTML/?uri=CELEX%3A42022X2263) need no type approval. The maker declares that the emission limits of paragraphs 6.5 to 6.9 are met (excerpt, paragraph 3.2.9, 06 series). The British authority [says the same](https://www.vehicle-certification-agency.gov.uk/download-publication/4513/Type-Approval-for-Electro-Magnetic-Compatibility%20(1)/) (excerpt). The pod cannot act on the car, so we expect this case. **The [07 series](https://www.applusidiada.com/global/en/news/new-series-07-of-amendments-to-un-r10-regulation-on-electromagnetic-compatibility-enters-into-force) is in force since 12 June 2025** (excerpt). We did not see its wording |
| Radio equipment (RED), CE mark | Radars and GNSS make the pod radio equipment. RED then replaces the EMC directive (knowledge). Standards: [EN 302 264](https://standards.globalspec.com/std/10215588/en-302-264) (excerpt), EN 301 091-1, EN 303 413 for GNSS (knowledge). CEPT limits [77 to 81 GHz](https://docdb.cept.org/download/1695) to -3 dBm/MHz (excerpt), less than the FCC allows |
| **RED cyber security and Cyber Resilience Act** | See section 13 |
| Product liability | The new directive counts for products sold after [9 December 2026](https://www.sidley.com/en/insights/newsupdates/2026/10/revised-eu-product-liability-directive) and includes software (excerpt) |
| Roof load | No EU approval rule for roof carriers found. UN R26 has rules on outer edges of racks (knowledge). The limit of the car maker counts. Germany also limits [load that stands out](https://www.gesetze-im-internet.de/stvo_2013/__22.html) (excerpt) |

### Great Britain and Turkey

Other countries were not researched.

| Country | Rule |
|---|---|
| Great Britain | Radio equipment may carry [CE or UKCA](https://www.gov.uk/government/publications/radio-equipment-regulations-2017/radio-equipment-regulations-2017-great-britain) (excerpt). Height notice above 3 m, section 4 |
| Turkey, radio | A [regulation of 2020](https://www.resmigazete.gov.tr/eskiler/2020/11/20201105-6.htm) follows the RED. The authority's [list of licence-free devices](https://www.btk.gov.tr/uploads/pages/frekans-tahsisinden-muaf-telsiz-cihaz-sistemleri-olcutler-633d4ca68c0b1.pdf) has rows for both radar bands (excerpts) |
| Turkey, roof | Removable boxes and carriers need [no entry in the papers](https://www.trthaber.com/haber/gundem/port-bagajlara-ceza-donemi-sona-erdi-952625.html) since July 2026, says a news report (excerpt). It does not name sensor pods |

## 11. Test permits

Recording with a human driver may need no permit. The authority decides, not the maker.

| Place | Automated functions on public roads |
|---|---|
| California | Permit first. The definition can include [the party that installs the technology](https://www.dmv.ca.gov/portal/uploads/2021/03/AVB_Program_Tester_Brochure.pdf). New rules since [28 April 2026](https://www.dmv.ca.gov/portal/news-and-media/new-autonomous-vehicle-regulations-strengthen-oversight-and-enforcement-authorize-trucks-and-transit/) (excerpts) |
| Texas | [Authorisation](https://www.txdmv.gov/AVprogram) for commercial automated vehicles (excerpt) |
| Other US states | Sources [contradict each other](https://www.recordinglaw.com/us-laws/self-driving-car-laws/) (excerpt). Ask the state |
| Germany | [Test permit of the KBA](https://www.kba.de/EN/Themen_en/Typgenehmigung_en/Autonomes_automatisiertes_Fahren_en/Erprobungsgenehmigung_en/erprobungsgenehmigung_node_en.html) (excerpt) |
| Great Britain | [No permit](https://www.gov.uk/government/publications/trialling-automated-vehicle-technologies-in-public/code-of-practice-automated-vehicle-trialling) with a safety driver under normal law. A safety case is expected (excerpt) |
| Turkey | A [draft law](https://t24.com.tr/gundem/otonom-araclara-izin-denetim-ve-ceza-donemi-basliyor,1297309) of February 2026 would add a permit (excerpt). Ask a local lawyer |

For the training of test drivers use [SAE J3018](https://saemobilus.sae.org/content/J3018_202012) (excerpt).

## 12. Personal data

Six cameras record faces and number plates. GNSS shows where the crew was. In the EU and in Great Britain this is personal data (knowledge). The operator needs:

- a legal basis and a data protection impact assessment before the first drive (knowledge)
- a notice on the car and a web page, as [test fleets in Germany](https://www.capgemini.com/de-de/test-vehicle-privacy-information/) have (excerpt)
- a fixed time after which recordings are deleted, and access for named persons only
- faces and plates blurred before data is passed on

The software does not help yet. We found no blur, no deletion by age and no encryption of recordings in it (searched on 25 December 2026), and nothing that sends data to a cloud service. The drive sits inside the pod: a stolen pod is a data loss. We found no source for Turkey.

## 13. Cyber security

| Point | State today |
|---|---|
| Dashboard | **Not safe.** The [server of the repository](../../../src/dashboard_server.cpp) listens on all networks, port 8080, without login and without TLS. The [bridge launch file](../software/README.md) can start it. Do not start it on a shared network |
| Uplink port | Takes an address by DHCP and also has 192.168.61.1/24. SSH and ROS 2 (UDP, no login) answer there. No firewall is described. Use a separate network for the pod |
| USB console and service CAN | Both leave the pod in the car cable. Anyone at the plug can use them. Close the free ends |
| Firmware of RK-PWR and RK-NAV | Images are signed (Ed25519). **The default key is public in this repository.** Before a board leaves the desk, build with `RELEASE=1` and an own key. The tools write the private key without a password, so keep the file offline |
| Older firmware with a valid signature | The [protocol](../firmware/protocol/PROTOCOL.md) refuses an older version, unless service mode is open on the same link. The check is in the source of both boards, RK-PWR and RK-NAV. It was tested on a computer only |
| Boot loader | Its write protection is set by hand, step 5 of the [first start](../firmware/rk-pwr/README.md). In recovery it takes files over CAN |
| Service mode key | Protects against mistakes, not against people |
| Secure boot, disk encryption, passwords for each pod, list of software parts, contact for weakness reports | Open. All needed before a sale |

**EU rules, looked up again:**

- **RED cyber security** applies to radio equipment that reaches the internet, sold from 1 August 2025. [Regulation 2026/339](https://eur-lex.europa.eu/legal-content/EN/TXT/?uri=CELEX:32026R0339) ends it on 11 December 2027 (excerpt). The standard is [EN 18031](https://eur-lex.europa.eu/eli/dec_impl/2025/138/oj/eng), cited with restrictions (excerpt). Assume that the pod is in scope.
- **Cyber Resilience Act:** exploited weaknesses must be [reported since 11 September 2026](https://digital-strategy.ec.europa.eu/en/policies/cra-reporting). All other duties start on 11 December 2027 (excerpts). [Article 2](https://www.springlex.eu/en/packages/cra/cra-regulation/article-2/) leaves out products under the vehicle approval law. Parts sold apart from the approved car are [probably inside](https://www.automotive-iq.com/cybersecurity/articles/article-22c-exempts-your-vehicle-from-the-eu-cyber-resilience-act-it-doesnt-exempt-what-you-bolted-to-it), says a commentator (excerpts). Plan for it.

## 14. Materials and waste

- Vehicles are outside RoHS, but equipment that [also works outside a vehicle](https://www.imds-professional.com/en/correct-implementation-of-the-eu-rohs-directive/) is inside (excerpt). Build to RoHS and REACH. All board parts are ordered lead-free. Letters of the suppliers are open.
- WEEE registration in each EU country of sale (knowledge).
- Waste: body, lid and rails are aluminium, the dome ASA, the grille PA12, liners POM, pads EPDM. Boards, module and lidar are electronic waste. Remove or wipe the drive first.

## 15. What others must confirm

| Question | Who |
|---|---|
| Is the pod motor vehicle equipment, and which NHTSA duties start with the first sale? Is the maker or the operator named by the crash order? | US lawyer |
| Is H.R. 8730 law? Does it cover radar, or a pod sold for tests? | US trade lawyer |
| Does R10 paragraph 3.2.9 in the 07 series fit the pod? | Technical service |
| May five radars share one pod under their own FCC papers? | smartmicro, certification body |
| RED route, EN 18031 scope, single test plan for all radios | Notified body or accredited lab |
| Is the pod under the Cyber Resilience Act? | EU lawyer |
| Laser class report for the OS1 REV8. Maker or distributor for the FDA? | Ouster, laser consultant |
| Export class of the pod | Export lawyer |
| Load cases of ISO 11154 and profile of ISO 16750-3 for an 18 kg pod | Accredited lab |
| Permit for recording only, and data protection papers | State authority, operator's lawyer |
| Turkey: roof, data protection, laser, tests | Local lawyer |
| Product liability and test insurance | Insurer |

## 16. Before a pod goes on a car

- [ ] All open tests of the [hardware audit](hardware-audit.md) passed. Until then the module stays at 100 W and no pod goes on a car.
- [ ] T1, T4 (drop) and T5 passed. T-slot of this crossbar checked against the torque of the clamps (at 6 Nm its lip carries 128 MPa).
- [ ] Radar letter and laser report in hand.
- [ ] Crossbars 600 to 940 mm apart. Ignition wire or off switch fitted and tried.
- [ ] Meter checks of section 5 written down, polarity for this car, housing to car for this fitting.
- [ ] Labels on the pod: mass, two people with a hoist or three people, 130 km/h, hot surface, fuse size, FCC IDs of the radars, laser label visible, "Prototype. Not for sale."
- [ ] Label of section 3 at the stop switch. Height label in the driver's view.
- [ ] Hazard table reviewed by somebody who did not write it.

Do not write "safe", "certified", "IP67 tested", "street legal", "hands-free", "emergency stop", "NDAA compliant" or "free of Chinese parts" in any text about the pod.
