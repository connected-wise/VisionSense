# Compliance and safety

This document says what RK1 may be used for, what can go wrong, which rules apply in each market, and what must be tested before a
kit is shipped. It is a plan. RK1 has not been built. No test in this document has been run and no approval has been applied for.

Numbers without a link come from [spec/spec.yaml](../spec/spec.yaml) or are calculated here from it.

**How to read the sources**

| Mark | Meaning |
|---|---|
| (E) | Search excerpt only. We could not open the linked page from our work environment. Read the full text before you rely on it |
| (K) | Background knowledge, no source read |
| (C) | Calculated here or by a script in this folder |
| (choice) | Our own engineering choice, not taken from a rule |

Every web source below is marked (E). Nobody has read the full legal texts yet. This document is not legal advice. Section 9 lists what a
lawyer, a test lab or an approval authority must decide.

"Maker" means the company that sells RK1. "Test operator" means the customer that drives a car with it.

## 1. Intended use and limits

### 1.1 Intended use

RK1 records and processes sensor data on a car driven by a trained test driver. It is for professional teams that develop and test
perception, mapping, localisation and planning software.

| Condition | Limit |
|---|---|
| Users | Companies, universities and test fleets with a written test procedure. Not for sale to private drivers |
| Vehicle | Car, SUV or van up to 3.5 t with crossbars rated for at least 65 kg and a roof limit that covers bars, kit and cables |
| Driver | A trained driver holds the controls and watches the road at all times |
| Speed | 130 km/h maximum, or the lower limit of the car or crossbar maker |
| Ambient | -25 to +50 C in use, -40 to +70 C in storage |
| Vehicle supply | 12 V system, negative ground, 9 to 16 V |
| Vehicle data | Vehicle CAN is read only |

### 1.2 Foreseeable misuse

| Misuse | Why people will do it | What we do about it |
|---|---|---|
| Letting software drive the car on the kit's data without a proper drive-by-wire system and safety case | The computer is powerful enough to run driving software | No output to the car's controls. Vehicle CAN cannot transmit in the shipped hardware. Warning in the user guide and on first login |
| Treating the cabin stop button as an emergency stop for the car | It looks like one | Label it "data stop". No red mushroom button on a yellow ground. See section 8 |
| Driver watches the live view | The cabin network makes this easy | Live view needs a second person or a parked car. No screen is supplied for the driver |
| Fitting the kit on weak, short or worn bars, or on a car with a low roof limit | The car already has bars | Vehicle check sheet in the [installation guide](installation-guide.md) |
| Driving into a garage, car wash or drive-through | The driver forgets the extra height | Height label in the driver's view, value measured at installation |
| Driving above 130 km/h or off road | Test plans may ask for it | Limit on the label and in the guide. Speed log in the recording |
| Running the kit from a cigarette-lighter socket | Quick demo | Sockets are commonly limited to [120 W](https://www.mazda.ca/en/digital-owners-manual/2024/mx-5/contents/67150100.html) (E). The kit needs up to 280 W. No such cable is supplied |
| Using the kit on a tripod, building or drone with the radars on | Easy way to test at a desk or a junction | US rules allow these radars as [vehicle radar](https://www.law.cornell.edu/cfr/text/47/95.3331) and in airport air-operations areas only (E). Bench mode must keep the radars off |
| Putting a cover, film or second window over the lidar | Protection or styling | Forbidden in the guide. It can change the laser safety evidence |
| Lifting the kit by the skin, lidar or antennas | They are the parts you can reach | Marked lift points, two people at least |
| Moving the kit to another car without repeating the checks | Fleets share equipment | The check sheet belongs to the pair of kit and car, not to the kit |

### 1.3 What RK1 is not

- **No safety-rated stop.** The cabin stop loop removes a "motion permitted" signal and marks the recording. It does not stop the car.
- **No vehicle control.** RK1 does not steer, brake or accelerate. It has no connection that can do so.
- **No driver assistance function.** It gives no warning that a driver may rely on.
- **No functional safety rating.** We make no ASIL, ISO 26262, ISO 21448 (SOTIF) or UL 4600 claim, for the kit or any part of it.
  Distributor guidance steers in-vehicle production use to NVIDIA's DRIVE products instead of
  [Jetson](https://www.macnica.co.jp/en/business/semiconductor/articles/nvidia/145407/) (E, older text, not specific to this module).
- **Not for unattended driving.** Driving without a person at the controls is outside the intended use.
- **Not type-approved, not certified.** See section 3.

The words "developer kit" do not protect the maker. In September 2026 NHTSA opened defect investigation
[PE26007](https://static.nhtsa.gov/odi/inv/2026/INOA-PE26007-17274.pdf) (E) into an aftermarket driving device and its open software. The
agency also looks at [versions changed by third parties](https://electrek.co/2026/09/24/comma-ai-openpilot-nhtsa-investigation-crashes/) (E).
No defect finding was reported in our searches up to 23 December 2026.

## 2. Hazard analysis

### 2.1 Scale

| Level | Meaning |
|---|---|
| S3 | Death or serious injury is possible |
| S2 | Injury that needs treatment, or loss of the vehicle |
| S1 | Slight injury or property damage |
| S0 | Loss of data or time only |

We give severity only. There is no field data from which to state a probability. "Evidence needed" points to the test IDs in section 5.
Except where a script is named, none of the evidence exists yet.

A design measure is an intention, not a finished feature. "(proposed)" marks a measure that is asked for here and is not yet in
spec.yaml or in a design document. Section 6 shows the state of each security measure.

### 2.2 Hazard table

| ID | Hazard | Cause | Effect | Severity | Design measure | Remaining measure | Evidence needed |
|---|---|---|---|---|---|---|---|
| H1 | Kit leaves the roof | Wrong or loose fixings, weak bars, bar slips on the car, crash, fatigue, excess speed | Strikes people or another vehicle. 30 kg at 130 km/h carries about 19.6 kJ (C) | S3 | Eight M8 T-bolts on two bars, strength factor 3 on yield at the spec loads, separate steel tether, mass limit 30 kg, security nuts (proposed) | Vehicle check sheet, torque wrench, paint marks, re-torque interval, 130 km/h limit. The tether protects against a failed kit fixing. It does not hold a crossbar that comes off the car unless it has its own anchor | T01 to T08, strength calculation in the [mechanical design](../mechanical/DESIGN.md) |
| H2 | Vehicle too high | Kit adds 390 mm above the bar tops. Driver forgets | Collision with a garage, bridge or barrier. Kit torn off | S3 | Low body, 155 mm. Only the mast and lidar are higher. White colour | Measure after fitting, height label in the driver's view, route check | Height record for each car, see 2.3 |
| H3 | Electrical fire | Chafed battery cable, short, loose terminal, water in a connector, failed input parts | Fire in the engine bay, cabin or roof | S3 | 40 A fuse at the battery, current limit on every output, cable sized above the fuse rating, sealed connectors, over-temperature switch-off | Fuse within 175 mm of the battery, edge protection, clips, fuse fitted last, no unfused splice. The T5000 kit draws up to 33 A at 9.5 V with cable loss, 83 percent of the fuse rating (C, [power analysis](../analysis/power.py)). This is above the 80 percent guide in that analysis, so fuse and holder temperature must be measured | T30 to T33, cable temperature test at fuse rating |
| H4 | Load dump and other supply faults | Battery disconnected while the alternator charges, jump start, reversed cable | Input parts fail short and overheat. Kit stops | S2 | Input rated for ISO 16750-2 Test A, [79 to 101 V](https://www.vishay.com/docs/49748/49748.pdf) (E), 26 V jump start and -14 V reverse. Suppressor must stand off more than 101 V or it conducts the whole pulse | Never disconnect the car battery with the engine running | T30, T31, simulation in the [RK-PWR document](../electronics/rk-pwr/DESIGN.md) |
| H5 | Flat vehicle battery | Kit left on with the engine off, supervisor fault, old battery | Car does not start. Stranded in an unsafe place | S1 | Standby below 5 mA, low-battery shutdown, ignition sense | Cabin switch off at the end of each drive. Pull the fuse for long parking | T34, see 2.4 |
| H6 | Laser light | Lidar window damaged, lidar modified, rotation safeguard defeated, close viewing | Eye injury | S2 | Finished Class 1 product used unmodified. OS1 datasheets state [Class 1 to IEC/EN 60825-1:2014, 865 nm](https://autonomoustuff.com/-/media/Images/Hexagon/Hexagon-Core/autonomousstuff/pdf/ouster-os1-rev7-datasheet.ashx) (E, REV7). No extra window | Do not run a damaged lidar. The maker's manual advises against [looking into the window at close range](https://www.manualslib.com/manual/3021020/Ouster-Os1.html) (E) | T50, laser report from the lidar maker for the revision shipped |
| H7 | Radio emissions | Five radars close to people, unapproved radio change, electrical noise from the kit | Exposure, interference with car radio, keyless entry, tyre sensors or emergency call | S2 | Finished approved radars only. Default kit has no cellular, Wi-Fi or Bluetooth transmitter. Metal box, filtered inputs | Keep 20 cm from an active radar, as the maker's [integration guide](https://manuals.plus/smartmicro/umrr9d98-moving-platform-manual) for a sister model asks (E). Radars off in bench mode. Function check of the car after fitting | T40 to T46 |
| H8 | Hot surfaces | Heat sink fins near module temperature, sun, fan failure | Burn when touched. At 50 C with sun the skin is calculated at about 62 C, or 77 C when aged or dirty (C, [thermal analysis](../analysis/thermal.py)) | S2 | Fins inside a duct under the skin, over-temperature shutdown, white skin | Hot-surface label. Wait 30 minutes after switch-off (choice, to be confirmed) | T51 |
| H9 | Driver distraction | Live view, alarms, fault finding while driving | Crash | S3 | No driver display supplied. Few lights and one tone. Kit starts and records without operator input | Second person operates the kit. Use NHTSA's [distraction guidelines](https://www.nhtsa.gov/document/visual-manual-nhtsa-driver-distraction-guidelines-vehicle-electronic-devices-0) as the reference for anything the driver can see (E) | Review of every in-drive screen and tone, T61 |
| H10 | Wrong or late perception data | Blind ring round the car, dirt, rain on a radar face, shifted calibration, lost time sync, dropped frames, model error, radar interference | Customer software acts on false data. Crash if it is used for control | S3 | One time base, time stamps, health flags, stale-data marking, coverage gaps published | Trained driver in control. Calibration check after each fitting. Customer safety case. Blind zones in the user guide, see 2.6 | T60, T62, coverage script `analysis/coverage.py` |
| H11 | Cyber access | Open network service, default password, stolen kit, malicious update | False data, stolen recordings, entry to the customer's network | S2, S3 if used for control | Vehicle CAN cannot transmit, no radio in the default kit. Signed updates, closed services and an encrypted disk (proposed) | Baseline in section 6. Isolate the cabin network | T63 |
| H12 | Water ingress | Damaged seal, blocked vent, pressure washer, connector left open, water following the cable into the car | Short, corrosion, fogged windows, wet cabin | S2 | IP67 box, vent membrane, drip loops, sealed connectors, wet zone kept apart from the electronics | Caps on open connectors, no car wash with the kit fitted, seals replaced at service | T20 to T23 |
| H13 | Theft and tampering | Valuable kit in plain sight, common tools | Loss of kit and recordings. Loosened fixings may go unnoticed | S1, S3 if fixings are left loose | Security nuts, lockable bars, encrypted disk, serial numbers inside (all proposed) | Remove the kit overnight or park indoors. Check fixings before each drive | T63, tool-access check |
| H14 | Lifting injury | 25 to 30 kg, 1.1 m wide, lifted to roof height | Back or shoulder injury, dropped kit | S2 | Mass limit 30 kg. Marked lift points and feet that stand alone on the bars (proposed) | Hoist or four people preferred, two at least, stable platforms, see 2.5 | Lift trial with two fitters |
| H15 | Kit defeats a safety feature of the car | Cable in an airbag path, sunroof blocked, stop lamp or mirror view hidden, vehicle aerial shaded | Airbag injures, other drivers miss the stop lamp, emergency call fails | S3 | Kit stays inside the roof outline, no forward red or flashing lights, no drilling | Tailgate cable route preferred, check of third stop lamp and vehicle aerials in the vehicle check sheet | Check sheet for each car model |
| H16 | Changed vehicle behaviour | Mass high on the roof, drag, side wind | Longer stops, more body roll | S2 | 30 kg limit, compute box low on the bars | Load inside the car maker's limits, first drive at low speed, lower speed in wind | T08, lane-change part of T01 |
| H17 | Loss of privacy | Seven cameras record faces and number plates | Harm to third parties, legal claims | S1 | Encrypted disk and no upload by default (proposed) | Test operator's privacy notice and retention rule | Data protection assessment by the test operator |

### 2.3 Vehicle height

The kit's highest point is 390 mm above the crossbar top.

| | Low car | Reference SUV | High-roof van |
|---|---|---|---|
| Roof skin above ground | 1,450 mm | 1,680 mm | 2,700 mm |
| Crossbar top above the roof (assumed the same) | 85 mm | 85 mm | 85 mm |
| Kit above the crossbar top | 390 mm | 390 mm | 390 mm |
| **Total height** (C) | **1,925 mm** | **2,155 mm** | **3,175 mm** |

- US building codes based on the International Building Code ask for a clear height of at least
  [7 ft (2,134 mm)](https://regulations.justia.com/states/massachusetts/780-cmr/chapter-4/section-406/subsection-406-2) in parking garages (E).
  The reference SUV with RK1 is 21 mm higher than that. It does not fit every legal garage.
- In Great Britain a vehicle with a travelling height above 3 m needs a
  [height notice in the cab](https://www.legislation.gov.uk/uksi/1986/1078/regulation/10) (E). The high-roof van needs one.
- The example with 85 mm bars is not valid for every car. The fitter measures the real height.

### 2.4 Battery drain

From [analysis/power.py](../analysis/power.py). It assumes a 60 Ah battery at 12 V of which 20 percent, 12 Ah, may be used with the
engine off (C).

| State | Time until 12 Ah are used |
|---|---|
| Kit in standby at the 5 mA design limit | 100 days |
| Same, plus an assumed 30 mA for the parked car itself | 14 days |
| Supervisor and cabin unit left on at 2 W | 2.6 days |
| T4000 kit, worst case load, 235 W | 36 minutes |
| T5000 kit, worst case load, 280 W | 30 minutes |

The kit must therefore reach true standby after switch-off, and the cabin unit must go to sleep with it. T34 checks both. The user guide
tells the user not to run the kit for more than a few minutes with the engine off.

### 2.5 Lifting

The NIOSH lifting equation starts from a [23 kg load](https://cdc.gov/niosh/ergonomics/about/RNLE.html) under ideal conditions (E). Its
[tables](https://stacks.cdc.gov/view/cdc/110725/cdc_110725_DS1.pdf) give a limit of zero for hands above 175 cm (E). The bar top of the
reference SUV is at 176.5 cm. A person standing on the ground is therefore outside the method.

Screening result for hands at 136.5 cm, which means standing on a 40 cm platform, with a 50 cm reach, 61 cm of lift and good handles (C):
recommended limit 8.4 kg per person.

| People | 25 kg kit: load each, index | 30 kg kit: load each, index |
|---|---|---|
| 2 | 12.5 kg, 1.5 | 15 kg, 1.8 |
| 3 | 8.3 kg, 1.0 | 10 kg, 1.2 |
| 4 | 6.3 kg, 0.7 | 7.5 kg, 0.9 |

An index above 1 means higher risk. The equation is made for one person, so this is a guide only. Result: two people are the minimum for
an occasional fitting. For regular work use a hoist, a lift table or four people. The mechanical design needs marked lift points and
handles that suit this.

### 2.6 Known gaps in sensing

From [analysis/results/coverage.json](../analysis/results/coverage.json) for the reference SUV, flat ground, no option fitted (C). The
[analysis](../analysis/README.md) is the master if these values change.

| Sensor | First ground seen ahead of the front bumper | Behind the rear bumper | Beside the car |
|---|---|---|---|
| Lidar | 2.9 m | 3.5 m | 4.3 m |
| Cameras | 1.95 m | 6.9 m | 0.8 m |
| Radars | 8.55 m | 9.0 m | 10.45 m |

About 23 m2 of ground within 5 m of the car is seen by no sensor. A child, a kerb or an animal next to the car can be invisible to the
kit. The user guide must show this area as a drawing.

## 3. Regulatory plan

### 3.1 Who carries which duty

| Topic | Maker of RK1 | Fitter | Test operator |
|---|---|---|---|
| Safe product, defects, recall | Yes | Reports faults | Reports faults |
| Not disabling required vehicle safety equipment | Gives instructions | Yes, if it is a repair or other listed business | Good practice in any case |
| Emissions and radio papers | Yes | Keeps labels | Does not change radios |
| Road test permit, insurance, driver training, crash reports | Supports with documents | No | Yes |
| Personal data in recordings | Provides technical means | No | Yes |

Commercial rule (choice): the maker does not fit kits to cars and does not sell cars with kits fitted until counsel has cleared it. Two
reasons follow in the table for the USA.

### 3.2 Items checked again on 23 December 2026

| Item | What we found | Check again |
|---|---|---|
| Connected Vehicle Security Act, H.R. 8730 | House agreed to the final text [405 to 7 on 17 December](https://www.fleetowner.com/news/regulations/news/55426004/connected-vehicle-security-act-passes-what-fleets-need-to-know) (E). Enrolled text is dated [22 December](https://www.govinfo.gov/app/details/BILLS-119hr8730enr) (E). A news report said the President might sign it [on Monday 21 December](https://thenextweb.com/news/us-ban-chinese-cars-connected-vehicle-security-act-congress) (E). **We found no reliable report that it was signed.** One aggregator page called it signed, but other sources contradict it | Before any order for radios or cameras, and again after 4 January 2027. The President normally has ten days, not counting Sundays, after he receives a bill (K) |
| NHTSA Standing General Order 2021-01 | Third Amended Order in force since [16 June 2025](https://www.nhtsa.gov/sites/nhtsa.gov/files/2025-04/third-amended-SGO-2021-01_2025.pdf) (E). Its text says the duty lasts three years after issuance, which points to April 2028. A [California bill analysis](https://calmatters.digitaldemocracy.org/bills/ca_202520260sb572) says June 2028 (E). NHTSA says it is [writing a rule](https://www.federalregister.gov/documents/2026/07/31/2026-15483/av-framework-updates-and-request-for-comments-on-interim-guidance) to make the reporting permanent (E) | Each quarter |
| BIS connected vehicle rule | In effect since [17 March 2025](https://www.gibsondunn.com/bis-connected-vehicles-rule-effective-as-of-march-17-2025/) (E). Software ban from model year 2027. Hardware ban from model year 2030, or [1 January 2029 for units with no model year](https://nhimg.org/us-connected-vehicles-icts-rule-guide) (E). On 18 June 2026 BIS [narrowed General Authorization 1 to testing](https://www.afslaw.com/perspectives/national-security-counsel/bis-updates-connected-vehicle-rule-authorizations-amended) and opened an [approved supplier registry](https://www.bis.gov/media/documents/general-authorization-3-dtd-20260618-final.pdf) (E). We found no proposal that adds lidar or radar | Each quarter |
| Lidar ban for commercial buyers | The SAFE LiDAR Act, [H.R. 6576](https://www.congress.gov/bill/119th-congress/house-bill/6576), was still in committee in our sources (E). A similar [amendment](https://rules.house.gov/bill/119/hr-8800) was offered to the 2027 defence bill (E). We could not confirm whether it is in the final bill or whether that bill is law | January 2027 |
| NHTSA case PE26007 | Preliminary evaluation, [opened 21 September 2026](https://static.nhtsa.gov/odi/inv/2026/INOA-PE26007-17274.pdf) (E). No later news found | Each month |

### 3.3 United States

| Topic | Status for RK1 | Evidence needed | Who does it | Cost and time, where sourced |
|---|---|---|---|---|
| Vehicle Safety Act, defects | NHTSA letters say makers of aftermarket equipment must [notify and remedy safety defects](https://www.nhtsa.gov/interpretations/08-000233as) (E). Plan on this duty from the first sale | Serial number records, customer list, complaint log, defect decision procedure, 49 CFR [Part 573](https://www.ecfr.gov/current/title-49/subtitle-B/chapter-V/part-573) report template | Maker, counsel | No source |
| FMVSS and the make-inoperative rule | No FMVSS for roof carriers was found. [49 U.S.C. 30122](https://www.nhtsa.gov/interpretations/08-000233as) forbids makers, dealers, rental companies and repair businesses to disable required safety equipment. The owner is not on that list (E). In a 2025 proposal NHTSA [took no position](https://www.federalregister.gov/documents/2025/01/15/2024-30854/ads-equipped-vehicle-safety-transparency-and-evaluation-program) on how this applies to automated driving add-ons (E) | Check of each fitted car model against FMVSS 103, 104, 108, 111, 201, 205, 214 and 226 (K for the list). Lamps matter most: added equipment must not [hide, mask or imitate required lamps](https://www.nhtsa.gov/interpretations/ncc-231121-001-autoliv-veoneer-spotlight-interpretation-1) (E) | Maker writes the check. Fitter does it. Counsel confirms | A NHTSA letter cites up to $22,329 for each violation (E). Read the present figure in 49 CFR 578.6 |
| NHTSA Standing General Order | Applies to [named companies that are served with it](https://public-inspection.federalregister.gov/2026-10363.pdf) (E). We found no statement on a sensor kit without driving software. A customer that runs its own automated driving system may be a reporting entity. Reports of serious crashes are due [within five days](https://www.nhtsa.gov/laws-regulations/standing-general-order-crash-reporting) (E) | Written view from counsel on the maker's position. Contract clause that crashes with a fitted kit are reported to the maker within one day (choice) | Counsel, test operator | No source |
| State test permits | California needs a testing permit before an autonomous vehicle is tested on public roads. The definition can include [a party that installs the technology](https://www.dmv.ca.gov/portal/uploads/2021/03/AVB_Program_Tester_Brochure.pdf) (E). New rules were adopted on [28 April 2026](https://www.dmv.ca.gov/portal/news-and-media/new-autonomous-vehicle-regulations-strengthen-oversight-and-enforcement-authorize-trucks-and-transit/) (E). Texas needs [authorisation for commercial automated vehicles](https://www.txdmv.gov/AVprogram) that carry goods or passengers, enforced from 28 May 2026 (E). Results for Arizona, Nevada, Florida, Michigan and New York [conflict with each other](https://www.recordinglaw.com/us-laws/self-driving-car-laws/) (E) | Permit, insurance, driver training record. Plain data recording with a human driver may need no permit. The state decides | Test operator, with its own counsel | California, from papers of 2017 to 2021: $3,600 for 10 vehicles and 20 drivers, two years, $5,000,000 insurance or bond (E). The 2026 fee was not found |
| FCC Part 15 Subpart B | Digital devices used [only in a vehicle](https://www.law.cornell.edu/cfr/text/47/15.103) are exempt from the technical limits (E). RK1 also runs on a bench, so we do not use the exemption. Plan: Supplier's Declaration of Conformity, Class B target, Class A as fallback | Test report, declaration, US responsible party, user text | Maker, accredited lab | [$1,500 to $3,500, 1 to 4 weeks](https://www.celectronics.com/Resources/EMC-Testing-Cost-Guide) for a simple device (E). RK1 is not a simple device |
| FCC Part 95 Subpart M, radars | Vehicle radar at 76 to 81 GHz needs certification, not an individual licence. Limits: [50 dBm average and 55 dBm peak](https://www.law.cornell.edu/cfr/text/47/95.3367) EIRP in 1 MHz (E). DRVEGRD 171 is certified as [W34UMRRA4AB-A](https://fccid.io/W34UMRRA4AB-A), but not as a module (E). DRVEGRD 169 is certified as [W34UMRR9FA9](https://manuals.plus/smartmicro/drvegrd-169-umrr-9f-multi-mode-corner-radar-manual). We found no module approval for it (E). Sister model 152 has a [module approval for OEM integrators](https://fccid.io/W34UMRR9D98) (E) | Letter from smartmicro that allows five radars in one kit at roof height, FCC IDs visible or repeated on the kit, measurements with all radars on | Maker, smartmicro, a certification body | No source |
| FDA laser products | A maker that builds a certified laser product into its own product without change can be treated as a [distributor with record duties only](https://www.law.cornell.edu/cfr/text/21/1002.1) (E). A consultant says [eight conditions](https://www.advolocorp.com/en/us-compliance/fda-laser-product-registration/) must all be met and otherwise a product report on Form FDA 3632 is due before sale (E). FDA has a [product code for lidar](https://www.accessdata.fda.gov/scripts/cdrh/cfdocs/cfPCD_rh/classification.cfm?PCD=RFC) (E) | Lidar accession number and class report from Ouster for the shipped revision, proof that nothing was changed, distribution records | Maker, laser safety consultant | No source |
| BIS connected vehicle rule | Lidar, radar, video and GNSS are [outside the connectivity definition](https://www.sidley.com/en/insights/newsupdates/2025/01/us-department-of-commerce-finalizes-connected-vehicles-supply-chain-restrictions) (E). Aftermarket devices that directly provide connectivity [are covered](https://www.mayerbrown.com/en/insights/publications/2025/01/us-commerce-department-finalizes-rule-on-connected-vehicles-with-supply-chain-links-to-china-and-russia) (E). The default RK1 has no such radio. Fitting an automated driving system into a car can make the fitter a [connected vehicle manufacturer](https://www.law.cornell.edu/cfr/text/15/791.301) (E) | Origin list for every radio and every software part, supplier declarations. A separate file for any version with a modem | Maker, trade counsel | No source |
| H.R. 8730 | Not in force as far as we can tell, see 3.2. If signed: vehicles and software from 1 January 2027, connectivity hardware [from 1 January 2030](https://www.fleetowner.com/news/regulations/news/55426004/connected-vehicle-security-act-passes-what-fleets-need-to-know) (E). A Senate summary gives a minimum penalty of [$1.5 million or five times the value of the deal](https://www.slotkin.senate.gov/wp-content/uploads/2026/12/CVSA_Summary_Final.pdf), whichever is higher (E). Covers China, Russia, Iran and North Korea. The bill defines an automated driving system as [hardware and software that together](https://www.congress.gov/bill/119th-congress/house-bill/8730/text) can drive the car (E). The hardware definition speaks of radio above 450 MHz. We could not confirm whether the final text excludes radar as the BIS rule does. There is a [testing exception with conditions](https://www.govinfo.gov/content/pkg/BILLS-119hr8730eh/xhtml/BILLS-119hr8730eh.html) (E, House text) | Counsel's reading of the enrolled text on radar, kits and testing | Trade counsel | No source |
| Export classification | NVIDIA lists Jetson modules as [ECCN 5A992.c](https://developer.nvidia.com/embedded/faq) (E). Lidar entries are [6A008.j and 6A998](https://www.bis.gov/regulations/ear/774) (E). Ordinary time-of-flight lidar is probably outside 6A008.j, but the maker must say so. The complete kit needs its own classification | Letters from Ouster, smartmicro, the GNSS maker, the IMU maker and the camera maker. Classification memo. Customer and destination screening | Maker, export counsel | No source |
| Lithium battery transport | Not applicable while the kit has no lithium battery. Check that no coin cell is fitted on RK-CAR | Parts list check | Maker | UN 38.3 would cost [$2,000 to $10,000](https://pacific-battery.com/blog/un-38-3-testing-cost/) (E) |

### 3.4 European Union and United Kingdom

| Topic | Status for RK1 | Evidence needed | Who does it | Cost and time, where sourced |
|---|---|---|---|---|
| UN R10, vehicle EMC | Aftermarket parts [with no immunity-related function](https://eur-lex.europa.eu/legal-content/EN/TXT/HTML/?uri=CELEX%3A42022X2263) need no type approval. The maker must declare that the emission limits of paragraphs 6.5 to 6.9 are met (E, paragraph 3.2.9). We believe the default kit fits this case because it cannot act on the car. A technical service must confirm it. We could not check whether revision 7 changes the text. Many buyers still ask for an E-mark | Emission report to R10, declaration, written opinion. Immunity tests are planned anyway | Maker, technical service | Tests [from about $3,500](https://testups.eu/ece-r10/) (E). Authority fee [EUR 1,500 to 2,000](https://www.gzsa.com/services/emc-certification/regulation-no-10-electromagnetic-compatibility.html) (E). [8 to 12 weeks](https://instacertify.com/certification/emea/e-mark) for an E-mark (E) |
| Radio Equipment Directive and CE mark | The kit contains radars and GNSS receivers, so RED applies in place of the EMC Directive (K). Radar standards: [EN 302 264](https://standards.globalspec.com/std/10215588/en-302-264) for 77 to 81 GHz (E) and EN 301 091-1 for 76 to 77 GHz (K). CEPT limits the [77 to 81 GHz band](https://docdb.cept.org/download/1695) to -3 dBm/MHz mean e.i.r.p. for short-range vehicle radar on a no-interference basis (E). This is stricter than the FCC limit | smartmicro's EU declarations for both radars, combined test with all radios on, technical file, EU declaration, EU importer or representative | Maker, lab, notified body if a harmonised standard is not fully used | Multi-market EMC package [$10,000 to $20,000](https://www.celectronics.com/Resources/EMC-Testing-Cost-Guide) (E) |
| RED cyber security, EN 18031 | In force for internet-connected radio equipment [from 1 August 2025 to 10 December 2027](https://declarable.io/guides/cra-and-red-side-by-side) (E). Assume that RK1 is in scope because it can reach the internet through the cabin network | EN 18031-1 and -2 assessment, evidence from section 6 | Maker, lab | No source |
| Cyber Resilience Act | Reporting of exploited weaknesses has applied since [11 September 2026](https://www.kirkland.com/publications/kirkland-alert/2026/09/the-eu-cyber-resilience-act) (E). All other duties apply from 11 December 2027. Parts made [only for type-approved vehicles](https://www.lexology.com/library/detail.aspx?g=c53e3ad8-4863-4761-a8cd-1ff1856e3830) are excluded (E). RK1 also works on a bench, so assume it is in scope | Software parts list, weakness handling, support period, report channel, risk assessment | Maker | No source |
| New Product Liability Directive | Applies to products placed on the market after [9 December 2026](https://www.sidley.com/en/insights/newsupdates/2026/10/revised-eu-product-liability-directive) (E). Software counts as a product. Several member states [missed the deadline](https://www.faegredrinker.com/en/insights/publications/2026/12/transposing-the-eu-new-product-liability-directive-a-member-state-progress-report-december-2026-update) (E) | Design file, risk file, test records, insurance | Maker, insurer, counsel | No source |
| Roof load | We found no EU type-approval rule for roof carriers. We did not find a clear answer in [Regulation 2018/858](https://eur-lex.europa.eu/legal-content/EN/TXT/?uri=celex:32018R0858) (E). [ISO 11154:2023 with Amendment 1:2025](https://standards.iteh.ai/catalog/standards/iso/56a93902-c588-4d1a-a3c2-00a38febda4d/iso-11154-2023) is the test basis (E). The car maker's roof limit counts in every country. Germany also limits [load that projects forward](https://www.gesetze-im-internet.de/stvo_2013/__22.html) (E). RK1 stays behind the windscreen top edge on the reference car | ISO 11154 tests, City Crash test, load label, check sheet | Maker, TUV type lab | No source |
| Great Britain, product marks | Radio equipment may carry [CE or UKCA](https://www.gov.uk/government/publications/radio-equipment-regulations-2017/radio-equipment-regulations-2017-great-britain) (E) | Same technical file, UK contact address | Maker | No source |
| Great Britain, trials | Trials with a safety driver need [no permit or bond](https://www.gov.uk/government/publications/trialling-automated-vehicle-technologies-in-public/code-of-practice-automated-vehicle-trialling) if they follow UK law. A safety case is expected (E) | Safety case, insurance, driver training | Test operator | No source |
| Germany, trials | Testing automated functions on public roads needs a [KBA test permit](https://www.kba.de/EN/Themen_en/Typgenehmigung_en/Autonomes_automatisiertes_Fahren_en/Erprobungsgenehmigung_en/erprobungsgenehmigung_node_en.html) (E). Other EU countries have their own rules. We did not research them | Permit, supervision plan | Test operator | No source |
| Personal data | Companies that drive camera cars in Germany publish notices, mark their cars and [assess data protection risk](https://www.capgemini.com/de-de/test-vehicle-privacy-information/) (E). Follow that practice under the GDPR | Legal basis, notice on the car, retention time, deletion process | Test operator | No source |
| RoHS, REACH, WEEE | Vehicles are outside RoHS. Equipment that [also works outside a vehicle](https://www.imds-professional.com/en/correct-implementation-of-the-eu-rohs-directive/) is inside (E). Build to RoHS and REACH | Supplier declarations, WEEE registration | Maker | No source |

### 3.5 Turkey

| Topic | Status for RK1 | Evidence needed | Who does it |
|---|---|---|---|
| Radio equipment | The [Radio Equipment Regulation](https://www.resmigazete.gov.tr/eskiler/2020/11/20201105-6.htm) of 5 November 2020 follows Directive 2014/53/EU. BTK enforces it (E). BTK's list of licence-exempt devices has rows for [76 to 77 and 77 to 81 GHz](https://www.btk.gov.tr/uploads/pages/frekans-tahsisinden-muaf-telsiz-cihaz-sistemleri-olcutler-633d4ca68c0b1.pdf) that point to European standards (E, table badly readable). BTK published a [draft new text](https://www.btk.gov.tr/s3/web-btk-site/7708c26c-5161-4919-8b3d-daa31d4ac8fb/2026/05/1148cf1d-e114-4d99-af80-f2c933ec5ea1.docx) in 2026 (E, status not known) | EU technical file and CE mark, Turkish user guide, importer | Maker, importer |
| Fitting to the roof | News reports of [30 July 2026](https://www.trthaber.com/haber/gundem/port-bagajlara-ceza-donemi-sona-erdi-952625.html) say that removable roof boxes, tents and carriers no longer count as a technical modification and need no entry in the registration paper (E). We did not see the circular. It names boxes, tents and carriers, not sensor kits | Written answer from the authority or a local lawyer | Importer, test operator |
| Height | The [traffic regulation](https://www.mevzuat.gov.tr/mevzuatmetin/yonetmelik/7.5.8182.pdf) sets 4.00 m (E). A [2022 text](https://www.aso.org.tr/uploads/1/ui/50-06_22_22-94095201391.pdf) shows 3.00 m for cars (E, status not known). The reference SUV with RK1 is 2.16 m | Height record | Fitter |
| Automated driving tests | A type-approval rule for [fully autonomous vehicles](https://www.morogluarseven.com/tr/insights/yayinlar/makaleler/turkiyede-otonom-araclar-icin-ilk-yasal-duzenlemeler-yayimlandi/) exists (E). A [draft law of February 2026](https://t24.com.tr/gundem/otonom-araclara-izin-denetim-ve-ceza-donemi-basliyor,1297309) would add a permit for tests on open roads (E). We found no sign that it was passed | Local counsel before any test of automated functions | Test operator |

We did not find a source for Turkish data protection rules on test vehicles, laser products or roof load tests. Treat them as open.

### 3.6 Budget and time that have a source

| Item | Range | Source and quality |
|---|---|---|
| FCC Part 15B only | $1,500 to $3,500, 1 to 4 weeks | [Lab guide](https://www.celectronics.com/Resources/EMC-Testing-Cost-Guide) (E), simple device |
| EMC package for several markets | $10,000 to $20,000 | Same guide (E) |
| Automotive component EMC to CISPR 25 and ISO 11452 | $30,000 to $120,000 | [Market report](https://dataintelo.com/report/global-automotive-emc-testing-market) (E), low confidence |
| UN R10 tests, authority fee, duration | From $3,500, EUR 1,500 to 2,000, 8 to 12 weeks | Links in 3.4 (E) |
| Lab booking, each repeat after a failure | 4 to 8 weeks, 2 to 6 weeks | [EMC guide](https://markready.io/guides/emc-testing) (E) |
| ISO 11154, ISO 16750, IP, City Crash, laser and radio opinions | No usable source | Get two or three written quotes |

Do not add these ranges up and call the result a budget. They come from different kinds of source and cover different work.

## 4. Restricted vendors

### 4.1 Rules that decide which parts we may use

| Rule | What it does | Meaning for RK1 |
|---|---|---|
| DoD Section 1260H list | Names Chinese military companies. [Hesai and RoboSense](https://media.defense.gov/2026/Jun/08/2003945537/-1/-1/1/ENTITIES-IDENTIFIED-AS-CHINESE-MILITARY-COMPANIES-OPERATING-IN-THE-UNITED-STATES-IN-ACCORDANCE-WITH-SECTION-1260H.PDF) are on the June 2026 list (E). It limits defence contracts. It does not ban private sales. A court sent Hesai's case back in August 2026 [without removing the listing](https://www.courtlistener.com/opinion/10953100/hesai-technology-co-ltd-v-dod/) (E) | No listed maker in the default kit |
| Section 805, FY2024 defence act | Direct contracts barred since 30 June 2026. Goods that contain listed makers' products follow [from 30 June 2027](https://federalnewsnetwork.com/defense-main/2026/07/dod-issues-guidance-as-ban-on-chinese-companies-takes-effect/) (E) | A kit with a listed lidar is closed to defence buyers and possibly to their suppliers |
| Section 164, FY2025 defence act | Since [30 June 2026](https://www.suasnews.com/2026/07/section-164-is-here-the-complete-guide-to-ndaa-compliant-lidar-in-2026/) the US defence department may not buy or operate lidar from China, Russia, Iran or North Korea (E) | Same |
| BIS rule and H.R. 8730 | Section 3.3 | No Chinese or Russian cellular, Wi-Fi or Bluetooth part. No driving software from those countries |
| FCC Covered List | Blocks new equipment approvals. Foreign-made consumer routers were [added on 23 March 2026](https://docs.fcc.gov/public/attachments/DOC-420034A1.pdf) (E). Since 13 October 2026 a device with a [logic-bearing part from a listed maker](https://www.squirepattonboggs.com/insights/publications/fcc-logic-bearing-hardware-component-rules-take-effect/) gets no new approval (E) | Do not bundle a router. Screen every chip maker |
| Section 1709, FY2025 defence act | Reaches [DJI affiliates](https://www.fddaction.org/policy-alerts/2025/09/23/policy-alert-urgent-u-s-response-needed-to-counter-chinas-strategic-use-of-lidar-technology/). Livox is described as one (E) | Livox lidar is rejected, also as an option |

### 4.2 Default bill of materials

| Part | Maker | Finding | State |
|---|---|---|---|
| Module | NVIDIA, USA | None found. A [US-origin order code](https://www.cnx-software.com/2026/07/22/nvidia-increases-the-price-of-jetson-modules-and-devkits-by-up-to-101/) exists at a higher price (E) | Clear, needs supplier letter |
| Lidar | Ouster, USA | Maker states that its lidar [meets the defence act rules](https://investors.ouster.com/news-releases/news-release-details/ouster-digital-lidar-approved-defense-department-unmanned) (E). Most units are [built in Thailand](https://www.stocktitan.net/sec-filings/OUST/10-k-ouster-inc-files-annual-report-89a034c79b9a.html) (E) | Clear, needs supplier letter |
| Radars | smartmicro, Germany (K) | None found | Clear, needs supplier letter |
| GNSS receiver and antennas, IMU | Septentrio, u-blox, Murata (K for origin) | None found. GNSS reception is outside the BIS definition | Clear, needs supplier letter |
| Cameras | **Maker not named in the spec** | Several Sony ISX031 camera modules are made in China. Bring-up software from [SENSING](https://github.com/SENSING-Technology/nvidia-jetson-camera-drivers) includes a closed driver file. SENSING is based in Shenzhen (K). We found it on no list | **Open.** Name the maker before any origin claim |
| Cellular, Wi-Fi, Bluetooth | None fitted | Not applicable | Clear by omission |
| Router, switch box | None supplied | Not applicable | Clear by omission |
| Fans, connectors, chips | See the [bill of materials](../bom/README.md) | Not screened yet | Open |

Rules for changes:

1. No radio is added without a new check by trade counsel.
2. The RoboSense Fairy 96 option in the spec gets its own order code, its own label and a sentence on the 1260H list in the offer.
   It must not be sold as the same product.
3. The purchase file holds a signed origin declaration for every sensor, module and radio.
4. The words "US-clean", "NDAA compliant" and "free of Chinese parts" stay out of all texts until the camera line is closed and counsel
   agrees.

## 5. Test plan

### 5.1 Samples

The [manufacturing plan](manufacturing-and-test.md) has 10 DVT kits. This table shares them out. Three extra compute boxes and three extra
RK-PWR boards are needed.

| Sample | Use, in this order |
|---|---|
| DVT-01 | T50 (laser file review), then T40 to T44, emissions, radio and immunity |
| DVT-02 | T30 to T35 at kit level, T32 last because it can damage parts |
| DVT-03, DVT-04 | T07, T05, T06, T07 again, then T22, T21 and T23 |
| DVT-05 | T01 on 20 mm track, T02, T04, then T03 at 30 km/h. Destroyed |
| DVT-06 | T01 on 24 mm track, then T03 at 50 km/h. Destroyed |
| DVT-07 | T10 to T13, T51 |
| DVT-08 | T14, then T34 and a full function test |
| DVT-09, DVT-10 | T60 to T63, T45 and T46, then T08 on two different cars after T01, T02 and T04 have passed |
| BOX-1 to BOX-3 | T12, T20, T21, with heaters in place of boards |
| PWR-1 to PWR-3 | T30, T31 and T33 at board level, before any kit test |

Small sample counts show design faults. They do not prove a failure rate.

### 5.2 Mechanical and road tests

| ID | Test | Standard | Level | Samples | Pass criteria |
|---|---|---|---|---|---|
| T01 | Roof load: forward, rearward, side, vertical, lane change, braking | [ISO 11154:2023 + Amd 1:2025](https://webstore.ansi.org/preview-pages/ISO/preview_ISO+11154-2023.pdf) (E) | As in the standard, at 30 kg. One case uses 1.5 times the permitted load (E) | 2 kits, 2 track types | As in the standard, and no foot moves more than 1 mm (choice) |
| T02 | Tipping check of the high mast | Internal | 0.8 g forward, 0.5 g side, with drag at 160 km/h. Needed because the ISO test load has its centre of gravity only [50 to 80 mm](https://cdn.standards.iteh.ai/sist-preview/74148/c7f2e36e3b6d4bf98462d66d0ee9dbee/ISO-11154-2023.pdf) above the rack (E) | 1 kit | No yield, no slip, all feet stay in contact |
| T03 | City Crash | Method described by [TUV SUD](https://www.tuvsud.com/fr-fr/services/marques-de-certification-des-produits/ps-cert/certification-mark-for-roof-racks) (E) | 30 and 50 km/h | 1 kit for each speed | Kit and bars stay on the car. No part above 0.1 kg comes off (choice) |
| T04 | Tether after a failed fixing | Internal | Remove the fixings of one side, then 0.8 g forward load | 1 kit | Kit stays on the car |
| T05 | Random vibration | [ISO 16750-3](https://cdn.standards.iteh.ai/samples/58049/7b18ead72b7f4b4e97f72f4b8fd8d185/ISO-16750-3-2012.pdf) Test IV, 2012 table (E) | 27.1 m/s2 rms, 10 to 1,000 Hz, 8 h on each of 3 axes | 2 kits | Works during and after. No crack, no loose screw, camera angle change below 0.1 degree |
| T06 | Shock | ISO 16750-3, clause 4.2.2, as quoted in a [sensor datasheet](https://www.lem.com/sites/default/files/products_datasheets/hc16f_xx00-s00_public_v5.pdf) (E) | 500 m/s2, 6 ms half sine, 10 in each direction | 2 kits | As T05 |
| T07 | Resonance search | Internal | 5 to 200 Hz sweep before and after T05 | 2 kits | First mode of parts above 60 Hz, of the assembly on bars above 25 Hz, change below 5 percent |
| T08 | Road miles and torque loss | Internal | 5,000 km on two cars, with rough road and motorway (choice). Torque read at 50, 500 and 1,000 km and then every 1,000 km | 2 kits | No loose fixing. Torque loss below 20 percent between checks. No wind noise that masks warnings |

The [2023 edition](https://standards.iteh.ai/catalog/standards/iso/948d0715-7e28-448b-82f1-d0d5f31bac0c/iso-16750-3-2023) of ISO 16750-3 keeps
Test IV for small and light parts and adds Test XIV for larger ones (E). Buy it. The lab decides which one fits a 25 kg kit.

### 5.3 Climate and ingress tests

| ID | Test | Standard | Level | Samples | Pass criteria |
|---|---|---|---|---|---|
| T10 | Cold start | ISO 16750-4 (K for method) | -25 C, 12 h soak, then start | 1 kit | Starts without help. Fans stay off until the heat sink is above 5 C |
| T11 | Hot operation with sun | ISO 16750-4 and internal sun load | 50 C ambient with 1,000 W/m2, full load, car standing still | 1 kit | Module plate below 75 C (T4000) or 80 C (T5000), no unplanned shutdown |
| T12 | Storage and temperature cycles | ISO 16750-4 (K) | -40 to +70 C, cycle count from the lab | 1 kit, 3 boxes | Full function, box leak rate unchanged |
| T13 | Damp heat | ISO 16750-4 (K) | Cyclic, from the lab | 1 kit | No water inside, no fogged window after 30 minutes |
| T14 | Salt spray | [ISO 9227](https://www.iso.org/standard/81744.html) sets the method and no duration (E) | 480 h (choice) | 1 kit | No base metal attack on load-carrying parts, connectors open by hand |
| T15 | Sunlight ageing of the skin | ISO 4892-2 (K) | 1,000 h (choice) | 5 sheet samples | No crack, colour change agreed on a reference sample |
| T20 | Immersion, IP67 | ISO 20653. Level as in a [supplier guide](https://www.stockwell.com/ip-ratings-for-sealed-enclosures/) (E) | 1 m, 30 minutes | 3 boxes, after T12 | No water inside |
| T21 | Hot high-pressure jet, IP6K9K | ISO 20653. Level as in a [test note](https://dam.schurter.com/m/48c4cc271dd81f6d/original/IP6K9K-Lab-Test.pdf) (E) | 80 to 100 bar, 80 C, 14 to 16 l/min, 100 to 150 mm, four angles, 30 s each | 3 boxes, 2 kits with plugs mated | No water inside, seals in place |
| T22 | Dust | ISO 20653, code 6K (K) | From the standard | 2 kits | No dust inside |
| T23 | Rain at speed and water along the cables | Internal | Spray for 1 h with the kit on a car, cables through the door or tailgate seal | 1 kit | No water in the cabin or the box |

A 9K rating does not include an IP67 rating. Both tests are needed, and both come after vibration and temperature cycles on at least one
sample.

### 5.4 Electrical tests

| ID | Test | Standard | Level | Samples | Pass criteria |
|---|---|---|---|---|---|
| T30 | Supply range, jump start, reverse, load dump | ISO 16750-2. Values from [2023 extracts](https://aetechron.com/wp-content/uploads/2024/11/ISO16750-2-2023.html) (E) and [Vishay](https://www.vishay.com/docs/49748/49748.pdf) (E) | 9 to 16 V. 26 V for 60 s. -14 V for 60 s. Test A: 79 and 101 V, 0.5 and 4 ohm, 40 and 400 ms, 10 pulses at 1 minute | 3 boards, 1 kit | Works in range. No damage after each pulse. No smoke. Bus never above 25.0 V |
| T31 | Pulses and starting dip | [ISO 7637-2](https://www.analog.com/en/resources/technical-articles/ltspice-models-of-iso-7637-2-iso-16750-2-transients.html) and [ISO 16750-2 starting profile](https://www.analog.com/en/resources/analog-dialogue/articles/protecting-and-powering-automotive-electronics-systems-with-no-switching-noise.html) (E) | Pulses 1, 2a, 2b, 3a, 3b. Starting levels I to IV | 3 boards, 1 kit | No damage. Restart without help. Recording closed or marked |
| T32 | Static discharge | ISO 10605 (K) | 8 kV contact, 15 kV air (choice) | 1 kit | No damage. Automatic recovery |
| T33 | Short circuits | Internal | Short each output and the battery cable at the kit end | 3 boards, 1 harness | Fuse or limiter acts. Cable stays below its temperature rating, also at 40 A for 1 h. No flame |
| T34 | Standby current and low-battery shutdown | Internal | -25, +23 and +50 C | 2 kits | Below 5 mA with the cabin unit connected. Shutdown at the voltage in the RK-PWR document |
| T35 | Power cut during recording | Internal | 100 cuts at random times | 1 kit | File system opens. At most the last 2 s lost (choice) |

### 5.5 EMC, radio, laser and touch

| ID | Test | Standard | Level | Samples | Pass criteria |
|---|---|---|---|---|---|
| T40 | Emissions, automotive | [CISPR 25:2021](https://webstore.iec.ch/publication/64645) (E) | Class 3 target (choice), radars and all sensors on | 1 kit | Below the class limit, or a waiver for a named band |
| T41 | Emissions, USA | 47 CFR Part 15 Subpart B | Class B target | 1 kit | Below the limit with 3 dB margin (choice) |
| T42 | Emissions, UN R10 | R10, paragraphs 6.5 to 6.9 | As in the regulation | 1 kit | Pass, report from a recognised technical service |
| T43 | Immunity | R10 with ISO 11452-2 and -4 (K) | R10 level for sub-assemblies | 1 kit | No damage. No false "healthy" flag. Restart without help |
| T44 | Radio with everything on | EN 302 264, EN 301 091-1 and 47 CFR 95 Subpart M, as far as the lab asks | Five radars together | 1 kit | Radars stay inside their own approvals |
| T45 | Self-interference on GNSS | Internal | Signal level with the kit on and off | 2 kits | Loss below 2 dB (choice) |
| T46 | Effect on the car | Internal | Radio, keyless entry, tyre sensors, reversing camera, emergency call signal | 2 cars | No change that a driver would notice |
| T50 | Laser file | IEC 60825-1 and 21 CFR 1040 | Review of the maker's papers and of the fitted lidar | 1 kit | Lidar unchanged, window free, labels visible or repeated |
| T51 | Touch temperature | ISO 13732-1 (K) | During T11 | 1 kit | Parts that can be reached without tools stay below the burn limit for 1 s contact, or carry a label |

### 5.6 Function, data and security

| ID | Test | Standard | Level | Samples | Pass criteria |
|---|---|---|---|---|---|
| T60 | Late and missing data | Internal | Unplug each sensor, block each window, delay packets, remove GNSS | 2 kits | Every fault is flagged within 0.5 s (choice). Old data never carries a new time stamp |
| T61 | Cabin unit | Internal | Stop loop open, short, cut cable, low supply | 2 kits | "Motion permitted" is removed in each case. The function is logged. No safety rating is claimed |
| T62 | Vehicle CAN silence | Internal | 24 h on a live bus with every software fault we can create | 2 kits | No bit sent |
| T63 | Security test | Section 6 | Port scan, login test, unsigned update, disk removed | 2 kits | All items in section 6 pass |

## 6. Cyber security baseline

Rule set: ISO/SAE 21434 as the working method (K), EN 18031 for the EU, and the Cyber Resilience Act. We do not claim compliance with any of
them. All items must be done before the first kit leaves the maker. None is done today.

| No. | Requirement | Check | Present state |
|---|---|---|---|
| C1 | No service answers on the network without a login. The dashboard listens only on the cabin port, over TLS | Port scan on every connector | **Fails today.** The dashboard server in this repository (`src/dashboard_server.cpp`) listens on all interfaces, port 8080, with no login and no encryption |
| C2 | Each kit has its own password or key, printed on a card. No shared default | Two kits compared | Open |
| C3 | Secure boot is on and debug ports are closed or locked on shipped kits | Try an unsigned image and the recovery port | Open |
| C4 | Updates are signed. Going back to an older version needs a deliberate step. Microcontrollers check signatures too | Unsigned and old image refused | Open |
| C5 | Recordings and keys are on an encrypted disk | Read the disk in another computer | Open |
| C6 | Sensor ports, AUX port and cabin port are separate networks. A device on a sensor port cannot reach the cabin port | Ping and scan from each port | Open |
| C7 | Vehicle CAN cannot transmit in hardware. The solder link that enables transmission, JP1 on RK-CAB, is open when shipped. A software setting alone is not accepted | Schematic review, T62 | Drawn in the RK-CAB schematic, not tested |
| C8 | Position and time have a trust flag. A jump in position or time is reported | GNSS simulator with false signal | Open |
| C9 | Logs of logins, updates, faults and setting changes with time stamps | Review after T63 | Open |
| C10 | Software parts list with version, licence and country of origin for each part | Generated at each release | Open |
| C11 | Published contact for weakness reports, answer within 5 working days (choice), stated support period | Test message | Open |
| C12 | Duty roster for EU reports of exploited weaknesses. The first notice is due within 24 h (K) | Drill once a year | Open |
| C13 | No data leaves the kit unless the user turns it on | Network capture over 24 h | Open |
| C14 | Factory reset wipes recordings, keys and customer settings | Disk check after reset | Open |

The customer's duties belong in the user guide: change the password, isolate the cabin network, install updates and report a stolen kit.

## 7. Labels and information that ship with the kit

### 7.1 Labels

| Place | Text or content |
|---|---|
| Roof unit, type label | VisionSense RK1, variant, serial number, revision, measured mass in kg, 12 V, 40 A fuse, maker's name and address, country of origin |
| Roof unit, side | "Max 130 km/h. Check fixings before each drive." |
| Roof unit, near lift points | Lift points, "25 to 30 kg, two people or more" with the measured mass |
| Heat sink outlet | Hot-surface symbol |
| Lidar | The lidar maker's own laser labels, visible. If hidden, the same text on the kit |
| Radars | FCC ID of each radar, visible or repeated: "Contains FCC ID ...". Wording from the certification body |
| Battery harness, at the fuse | "40 A max. Fit fuse last. Disconnect before work on the kit." |
| Cabin unit | "Data stop. Does not stop the vehicle." |
| Windscreen or dashboard | "Vehicle height with kit: ____ m / ____ ft ____ in". Filled in by the fitter |
| FCC, CE, UKCA, E-mark, WEEE symbols | Only after the evidence in section 3 exists. Prototype kits carry "Prototype. Not for sale." |

### 7.2 Documents

1. [Installation guide](installation-guide.md) with vehicle check sheet and torque record.
2. User guide with intended use, misuse and limits from section 1, and the blind-zone drawing from 2.6.
3. Test driver guide, based on [SAE J3018](https://saemobilus.sae.org/content/J3018_202012), December 2020 (E). It covers training, take-over,
   crew roles and when to end a test. J3018 does not cover remote driving (E).
4. Laser and radio notices with the makers' texts.
5. Declarations of conformity, when they exist.
6. Calibration record and test record for the serial number.
7. Security sheet: ports, first login, update steps, support period, contact.
8. Open source licences and software parts list.
9. Known limits: ambient, rain, spray, dirt, radar shadows, GNSS loss, time sync loss.
10. Disposal and return address.

Ship documents in the language of the country of use.

## 8. Claims the marketing text must not make

| Do not write | Reason | You may write |
|---|---|---|
| "Turns any car into a self-driving car", "autopilot", "hands-free", "driverless" | The kit does not drive. NHTSA acts on such products | "Sensor and compute kit for teams that develop and test automated driving" |
| "Safe", "fail-safe", "crash-proof", "prevents accidents" | No evidence | Name the measure, for example "separate steel tether" |
| "Emergency stop", "safety stop" | The loop is not safety rated | "Data stop input" |
| "ASIL", "ISO 26262", "SOTIF", "UL 4600", "automotive grade" | No assessment. Single parts may have such grades. The kit has none | List a part's own grade with its name |
| "FCC certified", "CE certified", "E-marked", "IP67 tested", "ISO 11154 tested" | Nothing is tested | "Designed for IP67. Not tested yet." |
| "Street legal", "legal in all states", "no permit needed" | The operator and the state decide | "Check local rules before road tests" |
| "Fits every car" | Roof limit, bar type, height | "Fits crossbars 600 to 940 mm apart, rated for 65 kg or more. Vehicle check needed." |
| "Eye-safe" for the kit | The class belongs to the lidar | "Uses a Class 1 lidar" with the maker's data, once confirmed for the shipped revision |
| "Sees everything", "no blind spots", "360 degree safety" | There is a blind ring round the car | "360 degree view beyond the near-field zone shown in the guide" |
| "Works in all weather" | Not tested. Rain, dirt and ice reduce sensing | State the tested conditions when they exist |
| "NDAA compliant", "US-clean", "no Chinese parts" | Camera maker open, no counsel review | Nothing, for now |
| "Hacker-proof", "military-grade encryption" | Cannot be shown | List the measures from section 6 that are done |
| Test results, miles driven, customers, ratings | None exist | Calculated values marked as calculated |
| Pictures of a driver with hands off the wheel or eyes on a screen | Shows misuse | Pictures of a crew at work, driver's eyes on the road |

## 9. Decisions we cannot make ourselves

| Question | Who decides |
|---|---|
| Is RK1 motor vehicle equipment, and which NHTSA duties start with the first sale? | US counsel for vehicle safety |
| Is the maker or the customer a reporting entity under the Standing General Order? | US counsel |
| Does the fitted kit disable any required equipment on a given car? | Fitter with the maker's check, counsel for the text of the check |
| Is a state permit needed for data recording without automated driving? | State authority, customer's counsel |
| Does H.R. 8730 cover radar, the kit's software or a kit sold for tests? Is it law? | US trade counsel |
| Does a version with a modem count as connectivity hardware under 15 CFR 791? | US trade counsel, or an advisory opinion from BIS |
| Can five radars without module approval share one kit under their own FCC grants? | smartmicro and a certification body |
| Is the maker a distributor or a manufacturer of a laser product? | Laser safety consultant, FDA if unclear |
| ECCN of the complete kit | Export counsel |
| Does UN R10 paragraph 3.2.9 apply, or is an approval needed? | Technical service |
| Which RED conformity route applies, and is EN 18031 in scope? | Notified body or accredited lab |
| Is the kit outside the Cyber Resilience Act's vehicle exclusion? | EU counsel |
| Which ISO 16750-3 profile and which ISO 11154 load cases fit a kit with a mast? | Accredited lab |
| Does the July 2026 circular in Turkey cover a sensor kit? | Turkish authority or local counsel |
| Product liability and test insurance | Insurer |

## 10. Gate before the first kit leaves the maker

- [ ] T01 to T04 passed. No prototype drives on a public road before T01, T02 and T04 have passed.
- [ ] T30, T31 and T33 passed on RK-PWR boards. No kit is connected to a car before this.
- [ ] Radar letter from smartmicro and laser file from Ouster in hand.
- [ ] Emission tests passed for the country of delivery.
- [ ] All items in section 6 passed.
- [ ] Hazard table reviewed by a person who did not write it. Every S3 row signed.
- [ ] Counsel's written answers for section 9 on file for the country of delivery.
- [ ] Labels, guides and check sheet printed and tried by a technician who has never seen the kit.
- [ ] Complaint and recall procedure ready, with serial number records.
