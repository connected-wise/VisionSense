# System design

VisionSense RK1 is a roof-mounted sensor and compute kit for teams that develop and test automated driving. It bolts to
standard crossbars, needs one battery connection and one cable into the cabin, and delivers time-stamped data from seven
cameras, one 360 degree lidar, five radars and a dual-antenna GNSS/IMU to a Jetson T4000 or T5000 computer in the same housing.

Status: engineering release for a prototype build. Nothing here has been built, measured or certified yet. All numbers come
from [spec/spec.yaml](../spec/spec.yaml) and from the scripts in this folder unless a source is linked.

## 1. What the kit must do

| Need | Requirement | Where it is checked |
|---|---|---|
| See all round the car | Every azimuth covered by camera, radar and lidar | [analysis](../analysis/README.md), coverage |
| Fit most cars without drilling | Crossbars 600 to 940 mm apart, limit 30 kg, no roof contact | [mechanical design](../mechanical/DESIGN.md) |
| Survive a vehicle supply | 9 to 16 V, 26 V jump start, reverse battery, load dump | [RK-PWR](../electronics/rk-pwr/DESIGN.md) |
| Fuse sensors at speed | All sensors on one clock tied to GNSS time | [timing analysis](../analysis/README.md), section 7 below |
| Run current perception models on the car | 1,200 TFLOPS (T4000) or 2,070 TFLOPS (T5000), both at FP4 with sparsity | [RK-CAR](../electronics/rk-car/DESIGN.md) |
| Stay legal and safe to test with | A trained driver stays in control, the kit has no path to the car's controls | [compliance and safety](compliance-and-safety.md) |
| Good value | Spend on lidar range, compute and camera quality, save elsewhere | section 9 |

The kit does not steer, brake or accelerate. The vehicle CAN port is listen-only in hardware. Teams that want to actuate a car
use a certified drive-by-wire system from a specialist and connect it to their own software.

## 2. Architecture

```mermaid
flowchart LR
  subgraph Roof["Roof unit"]
    subgraph Sensors
      C["7x 3 MP HDR cameras<br/>GMSL2 with power over coax"]
      L["Ouster OS1-128 lidar"]
      R["1x front + 4x corner radar"]
      A["2x GNSS antennas, 1.0 m apart"]
    end
    subgraph Box["Sealed compute box"]
      CAM["RK-CAM4 x2<br/>GMSL2 to CSI-2"]
      CAR["RK-CAR carrier<br/>Jetson T4000 or T5000"]
      NET["RK-NET<br/>PTP switch, CAN FD, sync"]
      PWR["RK-PWR<br/>front end, 23.5 V bus, switches"]
    end
    NAV["RK-NAV in the lidar mast<br/>GNSS heading, IMU, PPS, trigger"]
  end
  subgraph Cabin
    CAB["RK-CAB cabin unit<br/>switch, stop loop, status"]
    PC["Laptop or in-car network"]
  end
  BAT["12 V battery, 40 A fuse"]
  C --> CAM --> CAR
  L -- 1000BASE-T --> NET
  R -- "CAN FD, one bus each" --> NET
  A --> NAV
  NAV -- "RS-422, PPS, FSYNC" --> NET
  NET -- "PCIe, SPI, UART" --> CAR
  NET -- FSYNC --> CAM
  BAT --> PWR --> CAR
  PWR --> CAM
  PWR --> NET
  PWR --> L
  PWR --> R
  PWR <-- "control cable" --> CAB
  CAR -- 10GBASE-T --> PC
```

| Unit | Job | Origin |
|---|---|---|
| [RK-CAR](../electronics/rk-car/DESIGN.md) | Jetson carrier: module power, NVMe, CSI, FMC+, 10 Gbit/s uplink | Derived from the Antmicro Jetson AGX Thor baseboard, Apache-2.0 |
| [RK-CAM4](../electronics/rk-cam4/DESIGN.md) (2 per kit) | Four GMSL2 camera inputs with protected power over coax | Derived from the Antmicro GMSL deserializer, Apache-2.0 |
| [RK-NET](../electronics/rk-net/DESIGN.md) | Gigabit switch with IEEE 1588, NIC, five CAN FD channels, sync distribution | Original |
| [RK-PWR](../electronics/rk-pwr/DESIGN.md) | Vehicle front end, 23.5 V bus, switched outputs, supervisor | Original |
| [RK-NAV](../electronics/rk-nav/DESIGN.md) | GNSS position and heading, IMU, PPS, camera trigger | Original |
| [RK-CAB](../electronics/rk-cab/DESIGN.md) | Cabin switch, stop loop, status lights, listen-only vehicle CAN | Original |

## 3. Main decisions

| Decision | Chosen | Alternatives and why not |
|---|---|---|
| Compute | T4000 as standard, T5000 as an option on the same boards | T5000 for all: $2,000 more per module at NVIDIA's [1,000-unit list price](https://developer.nvidia.com/embedded/faq) and 40 W more heat, with the same 273 GB/s memory bandwidth. Orin 64 GB lists at the same $2,999 as T4000 after the July 2026 price rise |
| Where the computer sits | In the roof unit | In the trunk: needs seven coax runs, three Ethernet runs and five CAN runs through the door seal. On the roof only battery, control and one Ethernet cable go inside |
| Carrier | Adapt a proven open 10-layer design | A new 699-pin carrier from zero carries the highest risk in the project. The Antmicro board passes design-rule and electrical checks and is Apache-2.0 |
| Cameras | 7x Sony ISX031, 3 MP, HDR, on-chip ISP | 8 MP raw sensors need ISP tuning and double the CSI load. The seven-camera layout follows the [surround set used in NVIDIA's open driving dataset](https://nvidia.github.io/ncore/conversions/pai/pai.html) (wide, tele, two cross, two rear-side, rear tele) |
| Camera link | GMSL2 over coax with power on the same cable | FPD-Link needs other cameras, Ethernet cameras add latency and compression |
| Lidar | One Ouster OS1-128, optional near-field pair | One lidar covers 360 degrees at 90 m on dark targets. Lower-cost option in section 9. A second supplier stays qualified because Ouster also owns a competing camera and compute maker |
| Radar | smartmicro DRVEGRD 171 front, 169 at the corners | Sold in small numbers with a public ROS 2 driver, sealed housings, wide supply range. Automotive tier-1 radars are not sold to small teams without a contract |
| Radar link | One CAN FD bus per radar | 100BASE-T1 gives more bandwidth but needs a PHY whose full pin data we could not open. It stays an option for revision B |
| System bus | 23.5 V | 12 V would need twice the copper and connectors. 48 V parts cost more and most sensors stop at 32 V. The carrier's own input protection opens at 25.4 V, so the bus sits just below 24 V |
| Time base | GNSS PPS into a PTP grandmaster and a hardware camera trigger | Software time stamps drift by milliseconds, which is centimetres to decimetres at road speed |
| Housing | Sealed aluminium box, finned lid in a ducted wet zone, white thermoformed skin | A fanless heat sink for 90 to 130 W would be much larger and heavier than the roof profile allows |

## 4. Variants

| | RK1-T4 | RK1-T5 |
|---|---|---|
| Module | Jetson T4000, 64 GB | Jetson T5000, 128 GB |
| Module power, default and maximum | 70 W, 90 W | 120 W, 130 W |
| Native CAN on the module | No, all CAN goes through RK-NET | Yes, not needed |
| Boards, housing, sensors, cables | Same | Same |
| Intended use | Perception, mapping, data collection, most planning stacks | Large end-to-end or language-driven models on the car |

Both modules share the 699-pin connector, so a kit can be upgraded by changing the module and the software image. The thermal
result for each variant is in the [analysis](../analysis/README.md).

## 5. Sensor suite

Positions are in the kit frame: x forward, y left, z up, origin on the crossbar top plane at the vehicle centreline.

| ID | Sensor | Position x, y, z (mm) | Yaw, elevation (deg) | Field of view (deg) |
|---|---|---|---|---|
| L0 | Ouster OS1-128 | 0, 0, 350 | 0, 0 | 360 x 44 |
| C0 | Camera, front wide | 528, 120, 84 | 0, -4 | 118 x 92 |
| C1 | Camera, front tele | 528, -120, 84 | 0, 0 | 30 x 24 |
| C2 | Camera, left cross | 120, 552, 84 | 90, -12 | 118 x 92 |
| C3 | Camera, right cross | 120, -552, 84 | -90, -12 | 118 x 92 |
| C4 | Camera, rear left | -380, 545, 84 | 152, -4 | 60 x 47 |
| C5 | Camera, rear right | -380, -545, 84 | -152, -4 | 60 x 47 |
| C6 | Camera, rear tele | -528, 0, 84 | 180, 0 | 30 x 24 |
| R0 | DRVEGRD 171, front long range | 530, 0, 58 | 0, 0 | 100 x 20 |
| R1 | DRVEGRD 169, front left corner | 488, 508, 58 | 45, -3 | 130 x 15 |
| R2 | DRVEGRD 169, front right corner | 488, -508, 58 | -45, -3 | 130 x 15 |
| R3 | DRVEGRD 169, rear left corner | -488, 508, 58 | 135, -3 | 130 x 15 |
| R4 | DRVEGRD 169, rear right corner | -488, -508, 58 | -135, -3 | 130 x 15 |
| A0 | GNSS antenna, main | -100, 500, 118 | - | sky |
| A1 | GNSS antenna, heading | -100, -500, 118 | - | sky |
| I0 | IMU on RK-NAV | 0, 0, 262 | - | - |

Reasons for the layout:

- The lidar sits highest, on the centreline, so the roof blocks as little of its downward view as possible. The kit skin stays
  below its lower beams down to -18 degrees.
- Front cameras sit side by side on the front edge. The wide one covers junctions, the narrow one reads lights and small objects far
  ahead. Lidar or radar gives range for both.
- Side cameras point straight out and 12 degrees down to see kerbs, lane lines and cyclists next to the car.
- Rear-side cameras look back at 152 degrees for overtaking traffic.
- Corner radars at 45 and 135 degrees overlap by 40 degrees at the front, rear and sides. The front radar has its own narrow
  long-range beam.
- GNSS antennas sit 1.0 m apart across the car. A longer baseline gives better heading and both have a clear sky view beside the mast.

Ground close to the car is hidden from a roof-mounted lidar. The analysis gives the size of that zone. The optional pair of
short-range lidars on ports LIDAR-B and LIDAR-C closes most of it.

## 6. Boards and connections

| Link | From | To | Physical | Notes |
|---|---|---|---|---|
| Battery | 40 A fuse at the battery, 8 AWG | RK-PWR J1 | Deutsch DTP04-4P bulkhead | Two contacts per pole |
| 23.5 V bus | RK-PWR J2 | RK-CAR J2 | Mini-Fit Jr 2x3 | Same pinout as the carrier's 24 V input |
| Camera power | RK-PWR J3, J4 | RK-CAM4 A and B | Nano-Fit 1x2 | 12 V, 2.5 A limit each |
| Lidar power | RK-PWR J5 to J7 | Lidar cables | Nano-Fit 1x2 | 23.5 V, 2 A limit each |
| Radar power | RK-PWR J8 | Five radar cables | Nano-Fit 2x5 | 23.5 V, 1 A limit each |
| Control | RK-PWR J11 | RK-CAB J1 | M12 A-coded, 8 pin | 5 V standby, service CAN, stop loop, enable, ignition |
| FMC+ | RK-NET J1 | RK-CAR J18 | Samtec 10 mm stack | PCIe, SPI, I2C, UART, GPIO, 12 V and 3.3 V |
| Camera data | RK-CAM4 A, B | RK-CAR J11, J10 | 50-way 0.5 mm FFC | Two x4 CSI-2 ports each |
| Lidar data | RK-NET J2 to J4 | M12 X-coded LIDAR-A to C | ix Industrial to M12 | 1000BASE-T with IEEE 1588 |
| Radar data | RK-NET J6 | Five radar cables | Nano-Fit 2x5 | CAN FD, screened twisted pair |
| Navigation | RK-NET J7 | RK-NAV J1 | Nano-Fit 2x5 | 12 V, RS-422 data, PPS and FSYNC |
| Cabin network | RK-CAR SFP+ | M12 X-coded CABIN | 10GBASE-T module | Falls back to 1000BASE-T |

Full pin tables are in the board documents. [spec.yaml](../spec/spec.yaml) is the master.

## 7. Time synchronisation

```mermaid
flowchart LR
  G["GNSS receiver<br/>on RK-NAV"] -- PPS --> M["RK-NAV microcontroller"]
  G -- PPS --> N["RK-NET receivers"]
  N -- PPS --> I["I210 hardware clock<br/>PTP grandmaster"]
  N -- PPS --> J["Jetson GPIO, system clock"]
  I -- "PTP over Ethernet" --> L["Lidar"]
  M -- "FSYNC 30 Hz, locked to PPS" --> N
  N -- FSYNC --> C["Both camera deserializers"] --> CC["All seven cameras"]
  M -- "FSYNC time mark" --> G
  J -- "CAN receive time stamps" --> R["Radar"]
```

Every camera exposes on the same edge, and the GNSS receiver time-stamps that edge. The lidar follows the PTP clock. Radar
frames are time-stamped on arrival by the CAN controllers, so radar has the loosest timing (target 5 ms). Budgets: lidar 10 us,
cameras 50 us to UTC. The error chain is worked out in the [analysis](../analysis/README.md).

If GNSS is lost, the RK-NAV timer keeps running on its crystal. Sensors stay aligned with each other because they still share one
source. Only the offset to UTC grows.

## 8. Power and operating states

```mermaid
stateDiagram-v2
  [*] --> Off
  Off --> Standby: battery connected
  Standby --> Starting: cabin switch on, battery above 10.5 V
  Starting --> Running: bus good, module ready
  Running --> Stopping: switch off, ignition off longer than the set time, or battery low
  Stopping --> Standby: module reports shutdown, or 60 s timeout
  Running --> Fault: over-current, over-temperature or over-voltage
  Fault --> Standby: cause cleared and switch cycled
```

- Standby keeps only the supervisor alive. Target draw is below 5 mA so a parked car does not lose its battery in days.
- Starting order: 23.5 V bus, carrier, camera power, lidar, radars, fans. Each step is checked before the next one.
- Stopping sends a shutdown request to the module and waits, so recordings close cleanly.
- The stop loop in the cabin removes the hardware "motion permitted" signal and marks the recording. It does not stop the car and it
  is not a safety function.

| Load | T4000 kit | T5000 kit |
|---|---|---|
| 23.5 V bus, worst case | 219 W | 261 W |
| From the battery, worst case | 235 W | 280 W |
| Battery current at 13.8 V | 17.0 A | 20.3 A |
| Battery current at 9.5 V | 24.7 A | 29.5 A |

These totals use the spec budget and converter efficiency targets. The rail by rail budget is in the [analysis](../analysis/README.md).

## 9. Price and performance

Where the money goes: lidar, compute module, radars and cameras are most of the material cost. The boards, housing and cables are a
smaller share. The costed bill of materials is in [bom](../bom/README.md).

How the design keeps cost down without hurting the result:

1. T4000 instead of T5000 as standard. NVIDIA's published language-model benchmarks put T4000 at roughly 66 to 92 percent of T5000
   ([table reposted by the Edge AI and Vision Alliance](https://www.edge-ai-vision.com/2026/01/accelerate-ai-inference-for-edge-and-robotics-with-nvidia-jetson-t4000-and-nvidia-jetpack-7-1/)), for 60 percent of the list price.
2. One long-range 360 degree lidar instead of three to five smaller ones.
3. Finished automotive camera modules with an on-chip image processor, so no image tuning project is needed.
4. An open, checked carrier design as the base.
5. Low-volume processes: thermoformed skin, machined box, turned mast. No injection moulds.
6. Standard crossbars bought with the car or locally, not shipped with the kit.

Public prices of nearby products, seen in December 2026. None of the computers includes lidar, radar or a roof structure.

| Product | What it is | Public price |
|---|---|---|
| [Stereolabs ZED Box 2 Max](https://www.stereolabs.com/store/products/zed-box-2-max-t5000) | T4000 or T5000 computer with 8 GMSL2 inputs | from $5,999 (T4000), from $7,999 (T5000) |
| [Leopard LI-THOR-BOX](https://leopardimaging.com/?p=70571) | T5000-class computer with 8 GMSL2 inputs | $10,450 |
| [Advantech MIC-742-AT](https://coastipc.com/mic-742-at-ai-inference-system-accelerated-by-nvidia-jetson-thor) | Industrial Thor computer | from $10,055 |
| [AVL Dynamic Ground Truth System](https://www.avl.com/en/testing-solutions/automated-and-connected-mobility-testing/avl-dynamic-ground-truth-system) | One-box roof sensor unit for reference data, no autonomy computer | on request |
| [RoboSense RS-Reference](https://www.robosense.ai/en/news-show-1473/) | Roof bracket with lidar, radar, RTK and camera for reference data | on request |

Our searches found no roof kit with Jetson compute, lidar, cameras and radar at a public price. That is not proof that none exists.

Lower-cost build: a RoboSense Fairy lidar fits the same mast with an adapter plate and lists for about $2,200, with 80 m range on dark
targets. RoboSense was added to the US [DoD 1260H list](https://www.wilmerhale.com/en/insights/client-alerts/20260611-pentagon-adds-65-new-entities-to-the-1260h-list-of-chinese-military-companies) in June 2026, so this build does not suit
customers with US defence contracts. We keep it as a documented option, not the default.

## 10. Maintainability

- Every external cable ends in a sealed connector on the rear bulkhead. The roof unit comes off with four feet and three cables.
- The box lid carries the heat sink and module. Boards are reachable from below after the box is removed from the frame.
- Sensors are replaceable one at a time. Each bracket locates on two dowels, so only that sensor needs a calibration check.
- All microcontrollers update through the module. The cabin unit also has a USB-C service port.

## 11. Main risks and what closes them

| Risk | Effect | Closed by |
|---|---|---|
| The MAX96724 deserializer has no ready driver package for the chosen cameras on Thor | Cameras late | Driver work on a development board before boards are ordered, or a change to MAX96712 |
| CSI at 1.5 Gbit/s per lane with two cameras per port not yet proven on T4000 | Fewer cameras at full rate | Bench test with the Antmicro boards |
| High-speed layout routed but not simulated | PCIe or Ethernet errors | Signal integrity simulation, then first-article measurement |
| Heat at 50 C ambient with sun | Module slows down | Thermal prototype of lid, duct and fans |
| Fans rated to -10 C | Start in winter | Heat-first start-up in firmware, vendor approval, cold chamber test |
| Lidar and radar prices only on request, long lidar backlog | Cost and delivery | Written quotes, second lidar qualified |
| Power stage under load dump | Damaged kit | ISO 16750-2 pulse test on the first RK-PWR boards |

"Ready to ship" is the goal of this design, not its present state. The path from here to a shippable kit is in
[manufacturing and test](manufacturing-and-test.md).
