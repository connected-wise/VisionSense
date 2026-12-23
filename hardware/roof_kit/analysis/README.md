# RK1 engineering analysis

This document covers field of view, data, power, heat, structure, timing and calibration of the VisionSense RK1 roof kit. Every number comes from a script in this folder that reads `../spec/spec.yaml`. Nothing here was measured. The kit has not been built.

Rebuild everything with:

```
python analysis/run_all.py
```

It takes about two minutes. The scripts write `results/*.json` and `figures/*.png`. `report.py` then fills this page from `README.template.md`, so change the template and not this file.

Sources: values marked "excerpt" come from search excerpts of datasheets, not from opened datasheets. Values marked "assumed" or "estimate" are engineering judgement. Some geometry was read from `mechanical/cad` on 2026-12-23, while that design was still in progress. Those values are marked CAD.

## Recommended changes to the spec

Ordered by risk.

| No. | Change | Why |
| ---: | --- | --- |
| 1 | Set `mast.height_z` to [150, 313] and state the bridge plate over the fins | A mast on the lid at 94 mm blocks the middle of the heat sink. The plate limit is then missed by 5.2 K (T4000) and 10.8 K (T5000) at 50 °C. The CAD already uses a bridge. |
| 2 | Add a limit of 70 °C for the air inside the box. Add a small internal fan and gap pads on the hot parts. Specify an industrial grade SSD | The closed box reaches 79 and 82 °C at 50 °C ambient. |
| 3 | Use 40 x 60 x 3 longerons, or limit the crossbar spread to 830 mm | With 40 x 40 x 3 the first mode is 47 Hz at 940 mm spread. The spec asks for 60 Hz. |
| 4 | State where the 9.5 V limit is measured: at the kit terminals, not at the battery. Or let the converter deliver full power from 8.5 V | The 5 m cable drops 0.92 V at 9.5 V. |
| 5 | For T5000 use 6 AWG or two 10 AWG wires per pole and a 50 A fuse. Check the connector | 33.1 A is 83 % of the 40 A fuse. DTP contacts take 10 to 14 AWG (excerpt), so 8 AWG does not fit without a splice. |
| 6 | Add a requirement for the 1 ms module peak: capacitance at the module and on the 23.5 V bus, and a current limit that waits longer than 1 ms | The 9.5 A rail cannot carry 200 or 330 W. The energy must come from capacitors. |
| 7 | Do not allow the near-field lidar pair together with T5000 at 130 W, or raise the bus rating to 330 W | The bus would carry 309 W of 300 W. |
| 8 | Add the window heaters to `budget_w` (21 W estimate) and give them a connector and a switch. Add an efficiency for the converters of RK-NET, RK-NAV and the drive | They are in the enclosure section but not in the power section. |
| 9 | Confirm with the radar vendor that the target list is available on CAN FD. Keep 100BASE-T1 as the second path | Classic CAN at 500 kbit/s cannot carry more than 70 targets per cycle. One datasheet excerpt says that the 169 has no CAN FD target output yet. |
| 10 | Define the camera time budget at the trigger edge. Require the exposure time in the metadata of each frame. Add an IMU budget of 100 µs and a hold-over requirement | The middle of the exposure moves by up to 5.5 ms. That is 100 times the budget. |
| 11 | Set the default lidar mode to 2,048 x 10 Hz | A pedestrian gets 10 points at 68 m instead of 48 m. The largest profile at 2,048 x 20 Hz does not fit in 1 Gbit/s. |
| 12 | Add speed limits for operation to the spec, see the speed advice table | The sensors see far enough for 130 km/h only on a dry road, and only for a car ahead or a target the tele camera can classify. |
| 13 | Apply the random vibration and shock levels to the compute box, the mast and the sensors. Test the whole kit on crossbars to ISO 11154, the standard for roof load carriers | The whole kit would load the bars with 4.9 kN in vibration and 11 kN in shock. The bars are rated 65 kg. |
| 14 | Specify the tether: 6 mm steel rope, or 4 mm with 20 mm slack at most | 4 mm rope with 100 mm slack has a safety of 1.1. |
| 15 | Heat sink: 8 mm lid under 38 mm fins, phase change pad, duct cover 1 mm above the fins or less, back-draught flap on each fan | Adds 1.4 to 2.2 K. The target is already met without it. |
| 16 | Use one value for the GNSS baseline | The spec has 1.00 m, the CAD has 0.94 m. |

## Requirements compliance

"Met" means that a calculation in this folder shows it. It does not mean that a test was done.

| Requirement | Value | Result | Detail | Margin | Evidence |
| --- | --- | --- | --- | --- | --- |
| envelope.height_above_crossbar | 390 mm | met | lidar top at 387.2 mm | 2.8 mm | spec.yaml, positions |
| envelope length, width, body height, skin bottom | 1080 x 1120 x 155, 6 mm | not evaluated here | sensor positions leave 8 to 12 mm to the edge; the front radar is 25.7 mm deep, so state whether its position is the centre or the face |  | mechanical/checks |
| crossbars.spread | 600 to 940 mm | **partly met** | first mode reaches 60 Hz only up to 833 mm with the 40 x 40 x 3 tube | −107 mm | structure.py |
| crossbars.min_bar_load_rating | 65 kg | met | 30 kg is 46 % of the rating; check the roof rating of the car too | 35 kg | structure.py |
| crossbars.fixings, T-bolts | 8 x M8 | met | slip safety 18 or more, uplift 79 N against 3,750 N preload |  | structure.py |
| crossbars.fixings, tether | independent steel tether | **partly met** | 4 mm rope: safety 2.3 at 20 mm slack, 1.1 at 100 mm |  | structure.py |
| mass.target, mass.limit | 25 kg, 30 kg | not evaluated here | no mass list yet; loads use 30 kg |  | mechanical/mass.csv |
| lidar field of view and range | 360 x 44 deg, 90 m at 10 % | **partly met** | ground seen from 2.9 m front, 3.5 m rear, 4.3 m side; roof and skin hide 3.6 % of the points |  | coverage.py |
| radar, 360 degree coverage | five radars | met | at least one radar at every azimuth, two or more over 62 % | 40 deg smallest overlap | coverage.py |
| radar data link | CAN FD, one channel each | **open** | 255 targets load the bus to 48 % at 2 Mbit/s, 251 % at classic 500 kbit/s; the target list on CAN FD is not confirmed for the 169 |  | data.py |
| cameras, 360 degree coverage | seven cameras | met | at least one camera at every azimuth, two or more over 48 % | 17 deg smallest overlap | coverage.py |
| camera link and CSI-2 | 1920 x 1536, 30 fps, 2 per port | met | 56 % of a port at 1.5 Gbit/s per lane, link 56 % | 44 % | data.py |
| compute, 10 Gbit/s uplink | 10GBASE-T | **partly met** | all cameras raw YUV422 need 108 %, NV12 82 % |  | data.py |
| RK-NET uplink | 1 Gbit/s, PCIe x1 | **partly met** | 27 % in the default mode, 123 % at 2048 x 20 Hz with the largest profile |  | data.py |
| PCIe lanes on T4000 | 8 lanes | met | 8 lanes planned, C3 x2 spare included | 0 | data.py |
| battery.operating_v, full_power_from_v | 9 to 16 V, full from 9.5 V | **partly met** | with 9.5 V at the battery the kit sees 8.58 V on T5000 and 8 AWG | −0.92 V | power.py |
| battery fault voltages | 26 V, reverse 14 V, 101 V load dump, 6 V crank | not evaluated here | circuit simulation belongs to RK-PWR |  | electronics/rk-pwr |
| battery_fuse_a | 40 A | **partly met** | T4000 69 %, T5000 83 % of the rating at 9.5 V, rule is 80 % | −2.9 % | power.py |
| battery_cable_awg | 8 AWG, 5 m | **partly met** | drop 0.92 V at 9.5 V; the DTP contact takes 10 to 14 AWG |  | power.py |
| main_bus.max_w | 300 W | **partly met** | T5000 265 W; with the near-field pair 309 W | 35 W, −9 W with the pair | power.py |
| module_rail.continuous_a | 9.5 A | met | T5000 8.2 A | 1.3 A | power.py |
| module peak for 1 ms | T4000 200 W, T5000 330 W | **open** | needs 12.6 and 20.8 A from a 9.5 A rail; 6.3 mF at the module for T5000 |  | power.py |
| camera_bus, standby, switched outputs | 5 A, 1 A, 2 A, 1 A, 2.5 A, 11 A | met | highest share 68 %, carrier output |  | power.py |
| standby below 5 mA | 5 mA | not evaluated here | at 5 mA a 60 Ah battery loses 20 % in 100 days; the current itself needs a circuit check |  | power.py |
| budget_w and efficiency | as listed | **partly met** | converter for RK-NET, RK-NAV and the drive has no efficiency in the spec, 0.90 used; window heaters of about 21 W are missing |  | power.py |
| time_sync lidar | 10 µs | met | 1.5 µs | 8.5 µs | timing.py |
| time_sync camera | 50 µs | met | 22.1 µs for the trigger edge, after correcting 15 µs; the middle of the exposure can move by 5.5 ms | 27.9 µs | timing.py |
| time_sync radar | 5,000 µs | **open** | estimate 5,912 µs, root sum square 3,379 µs, no vendor data | −912 µs | timing.py |
| ambient 50 °C, module | 75 °C, 80 °C plate | met | 66 and 71 °C with both fans; one fan failed 70 and 77 °C | 9.2, 8.7 K | thermal.py |
| ambient 50 °C, module, fans off and standing | 75 °C, 80 °C plate | **not met** | highest ambient 7 and −11 °C; firmware must cut power | −43, −61 K | thermal.py |
| ambient 50 °C, parts inside the box | no limit in the spec | **not met** | box air 79 and 82 °C, above the 70 °C of a normal SSD; 67 and 69 °C with the recommended changes | −12 K | thermal.py |
| ambient -25 °C | start and run | **partly met** | fans must stay off when cold; the sink then settles at 34 and 61 °C at full power. Cold start of each part not checked |  | thermal.py |
| storage -40 to 70 °C |  | not evaluated here | part list check |  | bill of materials |
| solar 1,000 W/m² |  | met | included; an aged skin costs 0.2 K |  | thermal.py |
| compute_box IP67, IP6K9K; sensors IP67 |  | not evaluated here | needs parts and a test |  | test plan |
| braking 0.8 g, acceleration 0.5 g, lateral 0.5 g | safety 3 | met | frame stress 7.6 MPa or less, safety 32; feet do not slip |  | structure.py |
| wind at 130 and 160 km/h | safety 3 | met | drag 178 and 269 N, lift 556 and 843 N, coefficients assumed |  | structure.py |
| random_vibration | ISO 16750-3 Test IV, 27.1 m/s² | **partly met** | frame 38 MPa at 3 sigma, safety 6.4; the whole kit would put 4.9 kN into bars rated 65 kg |  | structure.py |
| shock | 500 m/s², 6 ms, safety 3 | **not met** | frame 171 MPa, safety 1.4; with the 40 x 60 x 3 tube 2.0. Suitable for the boxes, not for the whole kit |  | structure.py |
| first_mode_min_hz | 60 Hz | **partly met** | 70 Hz at 760 mm, 47 Hz at 940 mm | 10 Hz, −13 Hz | structure.py |
| assembly_mode_min_hz | 25 Hz | met | 35 Hz at 30 kg, 27 Hz with the softest bar | 10 Hz | structure.py |
| thermal.ttp_to_ambient_target | 0.28, 0.2 C/W | met | 0.176 and 0.164 C/W | 0.10, 0.04 C/W | thermal.py |
| enclosure.mast.height_z | [94, 313] mm | **not met** | a mast that stands on the lid at 94 mm blocks the fins: margin −5.2 and −10.8 K. The CAD uses a bridge plate at 150 mm |  | thermal.py |
| mast stiffness | part of first mode | met | 147 Hz on a 10 mm bridge plate, tip moves 0.05 mm | 87 Hz | structure.py |
| windows, vent, seal | 30 x 30 mm heated glass, PMF100585, 3 mm cord at 25 % | not evaluated here | heater power and its connector are missing in the spec |  | mechanical, test plan |
| gnss_antennas, imu | baseline 1.0 m | met | heading 0.15 deg rms, 0.26 m at 100 m; CAD baseline 0.94 m gives 0.16 deg |  | calibration.py |
| interfaces (pin tables) |  | not evaluated here | net list checks of the boards |  | electronics |

## 1. Field of view and ground coverage

Script: `coverage.py`.

### Method

The car is a set of convex boxes: body, hood, windshield, roof and rear glass, with the sizes of the reference vehicle. The kit skin is a second body. A ray from each sensor to each point of a 50 mm ground grid is seen when it lies in the field of view and does not hit the car or the kit. The same test runs at 0.5 and 1.0 m above the ground for low objects.

```
pixels on target     px = size / distance x pixels per radian
points on target     N = (width / (distance x azimuth step)) x (height / (distance x beam step))
stopping distance    s = v t + v² / (2 a)
```

Assumptions: 40 px for a detection and 10 lidar points for a detection, deceleration 7.0 m/s² dry and 4.5 m/s² wet, reaction 1.0 s for the system with brake build-up and 1.5 s for a safety driver.

### Results near the car

![Near field coverage from above](figures/coverage_near_field.png)

| Sensors | Unseen within 2 m | Unseen within 5 m | Unseen area (m²) | Front (m) | Rear (m) | Side (m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Lidar | 100 % | 65 % | 93.8 | 2.90 | 3.50 | 4.30 |
| Radar | 100 % | 100 % | 144.5 | 8.55 | 9.00 | 10.45 |
| Cameras | 49 % | 19 % | 27.2 | 1.95 | 6.90 | 0.80 |
| All sensors, any one | 49 % | 16 % | 23.3 | 1.95 | 3.50 | 0.80 |
| Lidar and a camera at the same spot | 100 % | 68 % | 97.7 | 2.90 | 6.90 | 4.30 |
| Lidar with two OS0-32 (option) | 38 % | 14 % | 20.5 | 2.90 | 3.50 | 0.45 |
| Cameras with a wide camera on the tailgate (option) | 35 % | 9 % | 13.6 | 1.95 | 0.55 | 0.80 |
| All sensors with both options | 26 % | 7 % | 10.2 | 1.95 | 0.55 | 0.45 |

![Side view with the lower limits](figures/side_view.png)

The table counts bare ground. Things that stand up are seen earlier. For the top of a 1.0 m tall object, 1.4 % of the area within 5 m is unseen by all sensors together.

- The lidar alone does not see the ground within 4.3 m of the doors. The near-field pair closes this gap to 0.45 m.
- The cameras see no ground behind the car for 6.9 m, because the rear camera is a tele camera and the roof hides the area below it. A wide camera on the tailgate cures this. A wide camera at the rear of the kit does not: it starts at 5.5 m.
- The radars see the ground from 8.6 m. In the ultra-short range mode of the corner radars this improves to 4.5 m in front.
- The kit is not a parking sensor. Do not use it for driving off without a person who watches the area around the car.

![Lowest free lidar beam over azimuth](figures/lidar_lower_limit.png)

The lowest lidar beam is at −22 deg. The rear edge of the roof cuts it at −19.9 deg, and the corners of the kit skin at −18.0 deg. In the worst direction 11.5 of 128 beams are lost, over all directions 3.6 % of the points. The lidar would have to stand 61 mm higher to clear the skin. That is not worth it. Mask the affected beams in the driver.

### Results far from the car

![Far field coverage from above](figures/coverage_far_field.png)

![Azimuth coverage of cameras and radars](figures/azimuth_overlap.png)

| Neighbours | Type | Overlap (deg) |
| --- | --- | ---: |
| C0 to C2 | camera | 28 |
| C2 to C4 | camera | 27 |
| C4 to C6 | camera | 17 |
| C6 to C5 | camera | 17 |
| C5 to C3 | camera | 27 |
| C3 to C0 | camera | 28 |
| R0 to R1 | radar | 70 |
| R1 to R3 | radar | 40 |
| R3 to R4 | radar | 40 |
| R4 to R2 | radar | 40 |
| R2 to R0 | radar | 70 |
| C4 to C5 (without C6) | camera | 4 |
| C1 inside C0 | camera | 30 |

Every direction has at least one camera and one radar. Two or more cameras cover 48 % of the circle, two or more radars 62 %. The loss of one side camera or one corner radar opens a gap.

![Pixels on target](figures/camera_pixels.png)

Pedestrian height and car width in pixels:

| Cameras | px per deg | 25 m | 50 m | 100 m | 200 m | Pedestrian range | Car range |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| C0, C2, C3 (118 deg) | 16.3 | 63 / 67 | 32 / 34 | 16 / 17 | 8 / 8 | 40 m | 35 m |
| C4, C5 (60 deg) | 32.0 | 125 / 132 | 62 / 66 | 31 / 33 | 16 / 17 | 78 m | 69 m |
| C1, C6 (30 deg) | 64.0 | 249 / 264 | 125 / 132 | 62 / 66 | 31 / 33 | 156 m | 138 m |

![Lidar points on a pedestrian](figures/lidar_points.png)

| Lidar mode | 25 m | 50 m | 90 m | Range for 10 points, one scan | Range for 10 points, 100 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1024 x 10 Hz | 36.7 | 9.2 | 2.8 | 48 m | 48 m |
| 1024 x 20 Hz | 36.7 | 9.2 | 2.8 | 48 m | 68 m |
| 2048 x 10 Hz | 73.3 | 18.3 | 5.7 | 68 m | 68 m |
| 2048 x 20 Hz | 73.3 | 18.3 | 5.7 | 68 m | 96 m |

At 90 m only 3.1 beams hit a pedestrian. The column setting helps, the number of beams does not change.

### Stopping distance and speed advice

![Stopping distance and detection range](figures/stopping_distance.png)

| Speed (km/h) | Dry, system (m) | Dry, driver (m) | Wet, system (m) | Wet, driver (m) |
| --- | ---: | ---: | ---: | ---: |
| 30 | 13 | 17 | 16 | 20 |
| 50 | 28 | 35 | 35 | 42 |
| 70 | 46 | 56 | 61 | 71 |
| 90 | 70 | 82 | 94 | 107 |
| 110 | 97 | 113 | 134 | 150 |
| 130 | 129 | 147 | 181 | 199 |

| What must be detected, and by which sensor | Range (m) | Dry, system (km/h) | Dry, driver (km/h) | Wet, system (km/h) | Wet, driver (km/h) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Pedestrian, lidar 1,024 columns | 48 | 69 | 60 | 58 | 52 |
| Pedestrian, lidar 2,048 columns | 68 | 86 | 77 | 72 | 66 |
| Any 10 % target, lidar range limit | 90 | 103 | 93 | 86 | 79 |
| Car, front tele camera | 138 | 133 | 123 | 110 | 103 |
| Pedestrian, front tele camera | 156 | 143 | 133 | 118 | 111 |
| Car, front radar range limit | 240 | 184 | 173 | 151 | 144 |

The free distance is measured from the front bumper, so the sensor position is taken off the range.

- At 130 km/h the car needs 129 m on a dry road and 181 m on a wet road.
- 130 km/h is possible on a dry road when the front tele camera finds the target. It is not possible on a wet road.
- A pedestrian that only the lidar can find limits the speed to 86 km/h dry and 72 km/h wet, for example at night. The OS1 Max option would raise the range limit of 90 m to 200 m, but not the number of points.

Limits of the model: flat road, clear air, no curve, clean windows, one box model of a car. The range of the lidar is the vendor figure for a 10 % target. Rain, fog and dirt shorten all ranges and are not modelled.

## 2. Data rate and storage

Script: `data.py`.

### Method

```
camera rate      = width x height x 16 bit x frames per second
port load        = cameras x rows x (line bytes x 8 / lanes / lane rate + 1 µs gap) x frames per second
CAN frame time   = worst-case bits with stuffing / bit rate, header and data phase separate for CAN FD
recording time   = 4 TB x 0.93 / sum of rates
```

### Cameras

![CSI-2 and CAN load](figures/data_csi_can.png)

| Port | Cameras | Active data (Gbit/s) | Per lane (Gbit/s) | Port busy at 1.5 Gbit/s per lane | Port busy at 2.5 Gbit/s per lane |
| --- | ---: | ---: | ---: | ---: | ---: |
| Board A port 1 | 2 | 2.83 | 0.71 | 56 % | 38 % |
| Board A port 2 | 2 | 2.83 | 0.71 | 56 % | 38 % |
| Board B port 1 | 2 | 2.83 | 0.71 | 56 % | 38 % |
| Board B port 2 | 1 | 1.42 | 0.35 | 28 % | 19 % |

Each camera makes 1.42 Gbit/s, all seven 9.9 Gbit/s in YUV422 and 7.4 Gbit/s in NV12. The GMSL2 link of 3 Gbit/s is 56 % full. User reports in the research notes say that 1.5 Gbit/s per lane is the highest rate that works on this module today. Two cameras per port stay clear of that limit, four do not.

All cameras together are 1.24 times one 4K60 video stream. T4000 has one hardware encoder, T5000 has two (excerpt). The excerpts disagree on the encoder throughput, so measure it before you promise seven compressed streams on T4000.

### Lidar, radar and the RK-NET uplink

| Mode | Points per second | Single return (Mbit/s) | Largest profile (Mbit/s) |
| --- | ---: | ---: | ---: |
| 1024 x 10 Hz | 1,310,720 | 127 | 295 |
| 1024 x 20 Hz | 2,621,440 | 254 | 590 |
| 2048 x 10 Hz | 2,621,440 | 254 | 590 |
| 2048 x 20 Hz | 5,242,880 | 509 | 1,180 |

![RK-NET uplink and recording time](figures/data_network_storage.png)

| Lidar set-up | Data (Mbit/s) | Load of 1 Gbit/s |
| --- | ---: | ---: |
| L0 at 1024 x 10 Hz | 133 | 13 % |
| L0 at 2048 x 10 Hz | 265 | 27 % |
| L0 at 2048 x 10 Hz and near pair | 334 | 33 % |
| L0 at 2048 x 20 Hz and near pair | 599 | 60 % |
| OS1 Max, 256 channels at 2048 x 10 Hz | 528 | 53 % |
| L0 at 2048 x 10 Hz, largest profile | 616 | 62 % |
| L0 at 2048 x 10 Hz and near pair, largest profile | 770 | 77 % |
| L0 at 2048 x 20 Hz, largest profile | 1,232 | 123 % |

CAN load per radar with 16 bytes per target and a list every 55 ms (assumed: two 8 byte words per target, the longest list is 255):

| Bus | 64 targets | 128 targets | 255 targets | Largest list at 70 % load |
| --- | ---: | ---: | ---: | ---: |
| classic 500 kbit/s | 63 % | 126 % | 251 % | 70 |
| FD 500 kbit/s and 2 Mbit/s | 12 % | 24 % | 48 % | 372 |
| FD 500 kbit/s and 5 Mbit/s | 6 % | 12 % | 24 % | 752 |

Classic CAN fails for normal traffic scenes. CAN FD at 2 Mbit/s is enough. All five radars make 5,909 frames per second and 4.4 Mbit/s on the SPI buses, which is a real interrupt load. Use the FIFO of the CAN controllers. The CAN FD output of the target list is an open question to the vendor, see recommendation 9.

### PCIe lanes

| Use | Controller | Lanes | On T4000 and T5000 |
| --- | --- | ---: | --- |
| NVMe drive | C5 | 4 | yes |
| RK-NET Ethernet controller | C2 | 1 | yes |
| M.2 key E slot | C1 | 1 | yes |
| FMC+ spare | C3 | 2 | yes |

The plan needs 8 lanes and uses no lane that only T5000 has. T4000 has 3 of the 10 Gbit/s Ethernet ports, T5000 has 4, and the design uses 1.

### Recording

| What is stored | Rate (MB/s) | Hours on 4 TB |
| --- | ---: | ---: |
| all raw, YUV422 | 1,271 | 0.8 |
| all raw, NV12 | 961 | 1.1 |
| raw at 10 frames per second | 445 | 2.3 |
| H.265 training quality | 52 | 20.0 |
| H.265 review quality | 40 | 25.7 |

Raw recording fills the drive in less than an hour. Use it for short scenes. H.265 at 0.10 to 0.25 bit per pixel (assumed) gives a full day of driving. Raw YUV422 needs 108 % of the 10 Gbit/s uplink and does not fit. NV12 needs 82 %.

Limits of the model: the bytes per radar target and the coded bits per pixel are assumptions. Processor load, drive temperature and sustained write speed are not modelled.

## 3. Power

Script: `power.py`.

### Method

The loads of `budget_w` are added from the load to the battery through the efficiencies of the spec. The converter is a load of constant power behind the cable, so the current is the solution of

```
I = P / (V_battery - I R)       R = cable at 60 °C, both poles, 5 m one way, plus 4 mΩ for fuse and contacts
```

The spec gives the worst case only. Idle and typical values are estimates and are listed in `results/power.json`.

### Budget

![Power per variant and mode](figures/power_budget.png)

| Quantity | T4000 idle | T4000 typical | T4000 worst | T5000 idle | T5000 typical | T5000 worst |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Module rail (W) | 25 | 70 | 90 | 35 | 120 | 130 |
| Carrier input (W) | 49 | 103 | 134 | 59 | 155 | 176 |
| Cameras (W) | 3 | 17 | 17 | 3 | 17 | 17 |
| Lidar (W) | 15 | 15 | 22 | 15 | 15 | 22 |
| Radars (W) | 10 | 23 | 23 | 10 | 23 | 23 |
| Fans (W) | 3 | 10 | 26 | 3 | 10 | 26 |
| 23.5 V bus (W) | 80 | 169 | 223 | 90 | 221 | 265 |
| 23.5 V bus (A) | 3.4 | 7.2 | 9.5 | 3.8 | 9.4 | 11.3 |
| From the battery (W) | 87 | 181 | 239 | 98 | 237 | 284 |

| Rail | T4000 | T5000 | Limit | T4000 share | T5000 share |
| --- | ---: | ---: | ---: | ---: | ---: |
| Main bus, 300 W | 223 | 265 | 300 W | 74 % | 88 % |
| Main bus with two OS0-32 added | 267 | 309 | 300 W | 89 % | 103 % |
| Carrier output | 5.7 | 7.5 | 11 A | 52 % | 68 % |
| Module rail, 15.9 V | 5.7 | 8.2 | 9.5 A | 60 % | 86 % |
| Camera bus, 12 V | 1.4 | 1.4 | 5 A | 28 % | 28 % |
| Lidar output, each | 1.3 | 1.3 | 2.0 A | 64 % | 64 % |
| Radar output, R0 | 0.3 | 0.3 | 1.0 A | 30 % | 30 % |
| Fan output, each | 0.6 | 0.6 | 1.0 A | 55 % | 55 % |
| Standby, 5 V | 0.4 | 0.4 | 1 A | 40 % | 40 % |

The margin on the main bus is thin: T5000 leaves 35 W on the 300 W bus. Window heaters at 3 W each would take 21 W of it.

### Cable, fuse and current

![Current and voltage drop](figures/power_cable.png)

| Variant | Cable, each pole | A at 9.5 V | A at 12 V | A at 13.8 V | Drop at 9.5 V (V) | Voltage at the kit (V) | Share of 40 A |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| T4000 | 8 AWG | 27.4 | 21.0 | 18.0 | 0.76 | 8.74 | 69 % |
| T4000 | 6 AWG | 26.6 | 20.6 | 17.8 | 0.51 | 8.99 | 67 % |
| T4000 | 2 x 10 AWG | 27.0 | 20.8 | 17.9 | 0.62 | 8.88 | 67 % |
| T5000 | 8 AWG | 33.1 | 25.2 | 21.5 | 0.92 | 8.58 | 83 % |
| T5000 | 6 AWG | 32.0 | 24.7 | 21.2 | 0.61 | 8.89 | 80 % |
| T5000 | 2 x 10 AWG | 32.5 | 24.9 | 21.4 | 0.75 | 8.75 | 81 % |

The usual rule is that a fuse carries 80 % of its rating for a long time. T5000 with 8 AWG is just above. A larger fuse needs a cable that it protects.

### Short module peaks

| 1 ms module peak | T4000 | T5000 |
| --- | ---: | ---: |
| Peak for 1 ms (W) | 200 | 330 |
| Current needed at 15.9 V (A) | 12.6 | 20.8 |
| Module input limit (A) | 11.5 | 22.0 |
| Lowest rail voltage that carries the peak (V) | 17.4 | 15.0 |
| Carrier input current (A), limit 11 A | 10.6 | 16.4 |
| Peak on the 23.5 V bus (W), rated 300 W | 339 | 476 |
| Capacitance at the module for a dip to 15 V (mF) | 3.5 | 12.9 |
| Capacitance at the module for a dip to 14 V (mF) | 1.7 | 6.3 |
| Capacitance at the module for a dip to 12 V (mF) | 0.9 | 3.3 |
| Capacitance on the 23.5 V bus for a dip to 21 V (mF) | 0.7 | 3.2 |

The module may draw its peak for 1 ms. T4000 at 200 W needs more current than its input limit of 11.5 A (excerpt) allows at 15.9 V, so the peak would be cut or the rail must be set above 17.4 V. Read the module design guide before the module rail is frozen.

### Standby and the battery

![Days until the battery has lost 20 percent](figures/power_standby.png)

At 5 mA a 60 Ah battery loses 20 % in 100 days. The car itself draws about 30 mA (assumed), and both together give 14 days. If the supervisor and the cabin unit stay awake at 2 W, it is 2.5 days. The supervisor must sleep. With the engine off and the kit running, 12 Ah last 48 minutes (T4000, typical) or 30 minutes (T5000, worst case).

Limits of the model: constant efficiency at all loads, no inrush, no ageing of the battery.

## 4. Heat

Script: `thermal.py`.

### Answer first

The 50 °C target **is met** for both modules with two fans, with one failed fan, with a dirty intake mesh, and with the fans off above 56 km/h (T5000, careful assumption). It **is not met** in two cases:

1. Fans off and the car standing. The highest ambient is then 7 °C for T4000 and −11 °C for T5000. After both fans stop at 50 °C, the plate reaches its limit in about 137 s and 99 s. Firmware must watch both tachometers and cut the module power to 34 and 52 W.
2. The air inside the closed box reaches 79 and 82 °C. The module does not mind, but a normal SSD is limited to 70 °C.

### Method

The base plate is a two-dimensional grid with the module footprint as the heat input. The air warms up along the fins. The fan curve and the pressure loss of duct and fins are solved for the flow. A small network adds the box air, the box walls, the skin, the cavity and the sun.

```
channel flow        Gnielinski above Re 3,000, developing laminar flow below 2,300, blend between
fin efficiency      tanh(m H) / (m H),  m = sqrt(2 h / (k t))
pressure            fan curve(Q) = f(Re) (L/D) rho v²/2 + K rho v²/2
plate temperature   T_plate = T_base,max + P (R_gel + R_pedestal)
```

| Input | Value | Source |
| --- | --- | --- |
| Sink | base 250 x 200 x 6 mm, fins 40 mm high, 1.6 mm thick, pitch 6.0 mm | spec |
| Aluminium | 167 W/mK, 6061-T6, one part with the lid | CAD. The spec has 6063-T5, 201 W/mK |
| Joint | 0.6 mm gel at 7.5 W/mK, 8.65 mm pedestal | CAD |
| Fans | two Sanyo Denki 9WPA0824P4G001 in front of the fins: 139 m³/h free flow and 210 Pa each | CAD and excerpt. The shape of the curve is assumed |
| Duct loss | K = 3, fouled mesh K = 10, stopped rotor K = 6 | assumed |
| Duct cover | 1 mm above the fins | CAD |
| Air at the intake | +2 K from the warm skin, 5 % recirculation, plus the heat of the fans | assumed |
| Heat in the box | 60 W (T4000) and 65 W (T5000) from boards and losses | `power.py` |
| Skin | absorbs 30 % of the sun when new, 60 % when aged | assumed |

### Results of the current design

![Fan curve and system curve](figures/thermal_fan_curve.png)

| Case | Air (m³/h) | T4000 plate (°C) | Margin (K) | Highest ambient (°C) | T5000 plate (°C) | Margin (K) | Highest ambient (°C) | 50 °C met |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Both fans, standing in the sun | 160 | 65.8 | 9.2 | 59 | 71.3 | 8.7 | 59 | yes |
| Both fans, aged skin | 160 | 66.0 | 9.0 | 59 | 71.5 | 8.5 | 59 | yes |
| Both fans, intake mesh fouled | 121 | 68.2 | 6.8 | 57 | 74.5 | 5.5 | 56 | yes |
| Both fans, driving 100 km/h | 160 | 63.3 | 11.7 | 62 | 68.7 | 11.3 | 61 | yes |
| One fan failed, rotor open | 83 | 70.0 | 5.0 | 55 | 76.9 | 3.1 | 53 | yes |
| One fan failed, back-draught flap | 111 | 68.8 | 6.2 | 56 | 75.3 | 4.7 | 55 | yes |
| Fans off, driving 100 km/h | 117 | 65.3 | 9.7 | 60 | 71.6 | 8.4 | 58 | yes |
| Fans off, driving 50 km/h | 54 | 68.4 | 6.6 | 57 | 75.7 | 4.3 | 54 | yes |
| Fans off, standing | 0 | 118.4 | −43.4 | 7 | 141.1 | −61.1 | −11 | **no** |

The resistance from the plate to the ambient air is 0.176 C/W for T4000 (target 0.28) and 0.164 C/W for T5000 (target 0.20).

![Highest ambient per case](figures/thermal_cases.png)

![Plate temperature over ambient](figures/thermal_ttp_vs_ambient.png)

![Temperature of the sink base](figures/thermal_base_map.png)

### What changes the result

| Change against the current design | T4000 margin (K) | T5000 margin (K) | T4000 (C/W) | T5000 (C/W) |
| --- | ---: | ---: | ---: | ---: |
| Design | 9.2 | 8.7 | 0.176 | 0.164 |
| No duct cover, 16 mm open above the fins | 6.4 | 5.0 | 0.206 | 0.192 |
| Mast foot 150 mm standing on the lid (spec height_z 94) | −5.2 | −10.8 | 0.336 | 0.314 |
| Phase change pad instead of gel | 9.7 | 9.4 | 0.170 | 0.158 |
| Laminar correlation only | 7.2 | 6.1 | 0.197 | 0.184 |
| Wakefield DC0803824H2B fans | 9.3 | 8.9 | 0.175 | 0.162 |
| Delta PFB0824UHEP6 fans | 10.3 | 10.2 | 0.164 | 0.152 |
| 6063-T5 as in the spec | 9.9 | 9.8 | 0.167 | 0.155 |

![Fin geometry and box air](figures/thermal_sweep_box.png)

The mast on the lid is the only change that breaks the target. The choice of the fan matters by less than 2 K.

### Results with the recommended values

8 mm lid under 38 mm fins, phase change pad at 0.30 °C cm²/W, gap pads from the hot parts to the walls, and an internal fan that moves the box air:

| Case | Air (m³/h) | T4000 plate (°C) | Margin (K) | Highest ambient (°C) | T5000 plate (°C) | Margin (K) | Highest ambient (°C) | 50 °C met |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Both fans, standing in the sun | 157 | 64.4 | 10.6 | 61 | 69.2 | 10.8 | 61 | yes |
| Both fans, aged skin | 157 | 64.6 | 10.4 | 60 | 69.4 | 10.6 | 61 | yes |
| Both fans, intake mesh fouled | 120 | 66.6 | 8.4 | 58 | 72.1 | 7.9 | 58 | yes |
| Both fans, driving 100 km/h | 157 | 61.9 | 13.1 | 63 | 66.6 | 13.4 | 63 | yes |
| One fan failed, rotor open | 81 | 68.5 | 6.5 | 56 | 74.7 | 5.3 | 55 | yes |
| One fan failed, back-draught flap | 110 | 67.1 | 7.9 | 58 | 72.9 | 7.1 | 57 | yes |
| Fans off, driving 100 km/h | 116 | 63.6 | 11.4 | 61 | 69.1 | 10.9 | 61 | yes |
| Fans off, driving 50 km/h | 53 | 66.8 | 8.2 | 58 | 73.3 | 6.7 | 57 | yes |
| Fans off, standing | 0 | 115.0 | −40.0 | 10 | 136.0 | −56.0 | −6 | **no** |

The box air falls to 67 and 69 °C. The case with the fans off and the car standing still fails. No sink of this size can hold 90 or 130 W without air flow.

### Other temperatures

- Mast with RK-NAV: 75 °C standing in the sun, 56 °C driving. Use parts rated 85 °C or more on RK-NAV.
- Kit off, parked in the sun at 50 °C: skin 61 °C, cavity 56 °C. With an aged skin 77 and 61 °C.
- The fans push from the front, so their own heat enters the fins. This costs less than 0.5 K.

Checks: the base grid refined by two changes the peak by 0.1 %. The mean rise is 0.0480 C/W against 0.0487 C/W from the effectiveness formula.

Limits of the model: the flow into the fins is even, contact pressure is even, and the module is one uniform source. Expect ±3 K on the plate and ±8 K on the box air. The natural convection value is taken from one catalogue profile and scaled. A flow test of the duct and a heater test of the lid come first in the prototype plan.

## 5. Structure

Script: `structure.py`.

### Method

The frame, the mast, the crossbars and the box carrier are three-dimensional beams with 12 degrees of freedom per element. The compute box is a rigid mass on its four brackets. The bridge plate under the mast is a grillage of beams on four posts. The total mass is 30 kg (mass target in spec.yaml, mechanical/mass.csv did not exist).

```
drag, lift          F = 0.5 rho (1.2 v)² c A         Cd 0.8, CL 0.4, both assumed
random vibration    g_rms = sqrt(pi/2 x f x Q x PSD(f)),  Q = 10
preload             F = T / (0.2 d)
tether              F² / (2 k) = F0 (slack + F / k)
```

### Wind and foot loads

![Wind loads and frame stiffness](figures/structure_wind_modes.png)

Drag is 178 N at 130 km/h and 269 N at 160 km/h. Lift is 556 and 843 N. The kit costs 6.4 kW of engine power at 130 km/h. Above about 86 km/h the lift is larger than the weight of a 25 kg kit, so the bolts hold the kit down, not gravity.

| Load case | Lowest foot (N) | Highest foot (N) | Uplift per bolt (N) | Horizontal (N) | Slip safety |
| --- | ---: | ---: | ---: | ---: | ---: |
| Braking 0.8 g | 65 | 82 | 0 | 235 | 26 |
| Braking 0.8 g with lift at 130 km/h | −77 | −54 | 39 | 235 | 25 |
| Acceleration 0.5 g and wind at 130 km/h | −86 | −45 | 43 | 325 | 18 |
| Lateral 0.5 g and wind at 130 km/h | −86 | −45 | 43 | 231 | 26 |
| Wind at 160 km/h | −158 | −117 | 79 | 269 | 22 |
| Braking and lateral with wind at 160 km/h | −157 | −117 | 79 | 278 | 21 |

Negative values pull the foot up. The preload is 3,750 N per bolt at 6 Nm. The bolts are not the weak point. The lip of the T-slot is: with a 2 mm lip (assumed) the bending stress is 234 MPa. Use the torque that the bar maker allows, about 4 Nm for this lip. Even then the slip safety stays above 10.

### First modes

![First mode shapes](figures/structure_mode_shapes.png)

| Longeron | Mass (kg) | Spread 600 mm (Hz) | Spread 760 mm (Hz) | Spread 940 mm (Hz) |
| --- | ---: | ---: | ---: | ---: |
| 40 x 40 x 3 (spec) | 25 | 96 | 75 | 50 |
| 40 x 40 x 3 (spec) | 30 | 85 | 70 | 47 |
| 40 x 60 x 3 | 25 | 140 | 115 | 78 |
| 40 x 60 x 3 | 30 | 130 | 108 | 73 |
| 40 x 80 x 3 | 25 | 142 | 141 | 106 |
| 40 x 80 x 3 | 30 | 142 | 141 | 101 |

The longerons bend between the crossbars, so a wide spread is the worst case. The 40 x 40 x 3 tube holds 60 Hz up to 833 mm spread. The 40 x 60 x 3 tube holds it over the whole range.

On real crossbars the kit moves at 35 Hz (30 kg) or 38 Hz (25 kg). The crossbars govern this, not the frame. The requirement of 25 Hz is met down to a bar with 15,000 mm⁴.

### Mast

The first mode of the mast with the lidar is 147 Hz on the 10 mm bridge plate. The plate is the soft part: 36 kNm/rad in pitch and 102 kNm/rad in roll. Two ribs of 8 x 20 mm raise the mode to 194 Hz. At 160 km/h with 0.8 g braking the tip moves 0.05 mm and tilts 0.015 deg. That is far below the calibration error.

### Vibration and shock

![Response to vibration and shock](figures/structure_vibration_shock.png)

| Part | First mode (Hz) | 3 sigma (g) | Shock (g) | Stress 3 sigma (MPa) | Stress shock (MPa) | Safety 3 sigma | Safety shock |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Kit on its crossbars | 35 | 16.8 | 38 | 43 | 97 | 5.6 | 2.5 |
| Frame on rigid bars, spec tube | 70 | 14.8 | 67 | 38 | 171 | 6.4 | 1.4 |
| Frame on rigid bars, 40 x 60 x 3 | 108 | 13.7 | 82 | 20 | 119 | 12.1 | 2.0 |
| Mast and lidar | 147 | 13.0 | 84 | 3.2 (shock) |  |  |  |

The yield strength is 240 MPa for 6061-T6. The CAD joins the frame with bolted plates. A welded frame would have 115 MPa next to the weld and would fail in shock.

- Random vibration is met with a safety of 6.4 at 3 sigma. Fatigue of the bolted joints over 8 h per axis is not calculated.
- Shock with a safety of 3 is not met by the frame. The safety against yield is 1.4. A pulse of 50 g for 6 ms is a level for small electronic units. It is much too hard for a 30 kg roof load.
- The lidar on the mast sees 84 g in the shock pulse. Compare this with the shock rating of the lidar before the test.

### Tether and crossbars

![Tether force and crossbar stiffness](figures/structure_tether_bars.png)

| Tether | Breaking load (kN) | Peak at 20 mm slack (kN) | Safety | Peak at 100 mm slack (kN) | Safety |
| --- | ---: | ---: | ---: | ---: | ---: |
| 4 mm steel rope | 8.9 | 3.8 | 2.3 | 8.1 | 1.1 |
| 6 mm steel rope | 20.0 | 5.6 | 3.6 | 12.0 | 1.7 |
| 25 mm polyester sling, 0.5 m | 20.0 | 2.3 | 8.5 | 4.7 | 4.2 |

This case assumes that all bolts are lost at 130 km/h. Slack multiplies the force. Keep it at 20 mm or less. The breaking loads are typical catalogue values from memory; take the value of the part that you buy.

30 kg use 46 % of the 65 kg rating of the bars. The lowest roof limit of a common car in the research notes is 68 kg with the bars included (excerpt). That leaves 30 kg next to the kit with an 8 kg rack.

Checks: a simple beam gives 148.3 Hz in the model and 148.6 Hz by formula, and the same sag and stress to four digits. The PSD integrates to 27.1 m/s² (spec 27.1). The model mass is 30.0 kg.

Limits of the model: joints are rigid, the drag and lift coefficients are assumed, and gusts, side wind and flutter of the skin are not included. The skin needs its own check.

## 6. Timing

Script: `timing.py`.

### Method

The chain runs from the GNSS receiver to each sensor. RK-NAV sends the PPS to the I210 network controller, which is the PTP master for the lidar. The microcontroller on RK-NAV captures the same PPS and makes the 30 Hz trigger for the cameras. The PTP messages pass the switch on RK-NET. The peaks of all steps are added, which is careful. The root sum square is given for comparison.

| Sensor | Limit (µs) | Sum of peaks (µs) | Root sum square (µs) | Constant part to correct (µs) | Met |
| --- | ---: | ---: | ---: | ---: | ---: |
| Lidar | 10 | 1.5 | 1.0 | 0 | yes, calculated |
| Camera | 50 | 22.1 | 20.8 | 15 | yes, calculated |
| Radar | 5,000 | 5,912.5 | 3,378.8 | 30,000 | not shown |

![Time error budget](figures/timing_budget.png)

| Sensor | Step | Peak error (µs) | Kind | Basis |
| --- | --- | ---: | --- | --- |
| Lidar | GNSS PPS against UTC | 0.06 | stays | 3 sigma of 20 ns rms (G13) |
| Lidar | Multiplexer, RS-422 driver, cable, receiver | 0.02 | stays | about 60 ns constant, 20 ns spread, estimate |
| Lidar | I210 time stamp and ts2phc servo | 0.025 | stays | 8 ns step, 5 to 25 ns reported (T08) |
| Lidar | PTP through the RK-NET switch | 0.2 | stays | estimate; needs the transparent clock of the switch |
| Lidar | Clock inside the lidar | 1 | stays | 1 µs or better quoted for lidars of this class (T14) |
| Lidar | Column time stamp | 0.2 | stays | estimate, the firing time inside a column |
| Camera | GNSS PPS against UTC | 0.06 | stays | 3 sigma of 20 ns rms (G13) |
| Camera | FSYNC timer on RK-NAV | 0.146 | stays | simulate_fsync, 3 sigma, rate corrected every second |
| Camera | RS-422 and board buffers | 0.05 | stays | about 100 ns constant, 50 ns spread, estimate |
| Camera | GMSL2 trigger forwarding | 15 | constant, corrected | 15 µs in compensated mode, 7 ns skew (T11) |
| Camera | Start of exposure waits for the next line | 20.8 | stays | one line time, sensor behaviour assumed |
| Camera | Camera trigger input to imager | 1 | stays | estimate |
| Radar | Host clock from PTP hardware clock | 5 | stays | phc2sys over PCIe, estimate |
| Radar | CAN controller, SPI and interrupt | 1,000 | stays | Linux interrupt and SPI queue, estimate |
| Radar | First frame waits for the bus | 408 | stays | one 64 byte frame at 500 kbit/s and 2 Mbit/s, data.py |
| Radar | Radar processing delay | 30,000 | constant, corrected | constant part, must be measured, estimate |
| Radar | Radar processing jitter | 2,000 | stays | no public figure, must be measured, estimate |
| Radar | Time inside the measurement burst | 2,500 | stays | middle of the burst unknown, estimate |

The lidar budget holds only when the switch runs as a transparent or boundary clock. Without it, one full frame of other traffic delays a PTP message by 12.3 µs, which is more than the whole budget.

The radar rows are estimates without vendor data. Mount a corner reflector on a moving rail, or compare the radar range rate with the wheel speed, and measure the delay before you use the radar for fusion.

### Making the trigger

![Error of the camera trigger edge](figures/timing_fsync.png)

The timer runs at 170 MHz, so one step is 5.9 ns. One frame is 5,666,666.67 steps. That is not a whole number, so the firmware must round every edge from the PPS and not reload a fixed count. Without a rate correction the 10 ppm crystal lets the trigger drift by 10.7 µs before the next PPS. With the rate from the last PPS intervals the error is 49 ns rms. The simulation includes 20 ns rms of PPS noise and a warm-up drift of 0.05 ppm/s. RK-NAV feeds the trigger back to an event input of the GNSS receiver, so the real error can be logged.

### Rolling shutter and exposure

The camera reads its rows one after the other. The last row is 32 ms later than the first (line time of 20.8 µs assumed). At 130 km/h the car moves 1.15 m in this time. Correct every image row, or every detection by its row. The middle of the exposure moves by up to 5.5 ms with the exposure time. Read the exposure time of each frame.

The lidar turns at 10 Hz and locks its angle to 0.5 deg, which is 139 µs. Set the phase so that the beam points forward 58 deg after the trigger. Then the beam and the middle row of the front cameras meet. The cameras at the side and rear still differ by up to 16.7 ms, which is 0.6 m at 130 km/h. Motion correction with the IMU is therefore needed in all cases.

### Error in space

| Time error | Time (µs) | Own motion at 130 km/h (mm) | Oncoming car, 260 km/h closing (mm) | Turning at 30 deg/s, point at 50 m (mm) |
| --- | ---: | ---: | ---: | ---: |
| Lidar budget | 10.0 | 0.4 | 0.7 | 0.3 |
| Camera budget | 50.0 | 1.8 | 3.6 | 1.3 |
| Radar budget | 5,000 | 180.6 | 361.1 | 130.9 |
| Lidar result | 1.5 | 0.1 | 0.1 | 0.0 |
| Camera result | 22.1 | 0.8 | 1.6 | 0.6 |
| Radar result | 5,912 | 213.5 | 427.0 | 154.8 |
| One camera line | 20.8 | 0.8 | 1.5 | 0.5 |
| Camera exposure midpoint unknown | 5,450 | 196.8 | 393.6 | 142.7 |
| Camera readout, first to last row | 31,949 | 1,153.7 | 2,307.4 | 836.4 |
| Half a camera period | 16,667 | 601.9 | 1,203.7 | 436.3 |

### Latency

![Age of the data at the message](figures/timing_latency.png)

| Sensor | Typical (ms) | Worst (ms) | Travel at 130 km/h, typical (m) | Worst (m) |
| --- | ---: | ---: | ---: | ---: |
| Camera | 39 | 82 | 1.4 | 3.0 |
| Lidar, full turn | 55 | 118 | 2.0 | 4.2 |
| Lidar, 36 deg slices | 8 | 22 | 0.3 | 0.8 |
| Radar | 48 | 106 | 1.7 | 3.8 |

All stages are estimates except the readout, the scan and the CAN transfer. A full lidar turn is the oldest data. Slices of 36 deg cut the age to 8 ms.

From the event to the brake pressure the whole chain takes 372 to 828 ms. This includes 30 to 60 ms for perception, 20 to 50 ms for planning and 250 to 500 ms for the brake (all assumed). The coverage section uses 1.0 s, which is on the safe side.

### Without GNSS

| Clock on RK-NAV | Lidar limit reached (s) | Camera limit reached (s) | Radar limit reached (s) |
| --- | ---: | ---: | ---: |
| crystal on RK-NAV, 0.5 ppm/K | 69 | 155 | 1,549 |
| TCXO, 0.05 ppm/K | 219 | 490 | 4,899 |

These times are against UTC, with 0.5 K per minute of temperature change (assumed). The sensors stay aligned to each other much longer, because RK-NAV sends its own PPS to the network controller when the receiver has no fix. A TCXO is a cheap improvement.

## 7. Calibration and localisation

Script: `calibration.py`.

### Lever arms

All axes are parallel to the kit frame (x forward, y left, z up). Elevation is positive when the sensor looks up.

| Sensor | x from IMU (mm) | y from IMU (mm) | z from IMU (mm) | x from lidar (mm) | y from lidar (mm) | z from lidar (mm) | Yaw (deg) | Elevation (deg) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| L0 | 0 | 0 | 88 | 0 | 0 | 0 | 0 | 0 |
| C0 | 528 | 120 | −178 | 528 | 120 | −266 | 0 | −4 |
| C1 | 528 | −120 | −178 | 528 | −120 | −266 | 0 | 0 |
| C2 | 120 | 552 | −178 | 120 | 552 | −266 | 90 | −12 |
| C3 | 120 | −552 | −178 | 120 | −552 | −266 | −90 | −12 |
| C4 | −380 | 545 | −178 | −380 | 545 | −266 | 152 | −4 |
| C5 | −380 | −545 | −178 | −380 | −545 | −266 | −152 | −4 |
| C6 | −528 | 0 | −178 | −528 | 0 | −266 | 180 | 0 |
| R0 | 530 | 0 | −204 | 530 | 0 | −292 | 0 | 0 |
| R1 | 488 | 508 | −204 | 488 | 508 | −292 | 45 | −3 |
| R2 | 488 | −508 | −204 | 488 | −508 | −292 | −45 | −3 |
| R3 | −488 | 508 | −204 | −488 | 508 | −292 | 135 | −3 |
| R4 | −488 | −508 | −204 | −488 | −508 | −292 | −135 | −3 |
| A0 | −100 | 500 | −144 | −100 | 500 | −232 | 0 | 0 |
| A1 | −100 | −500 | −144 | −100 | −500 | −232 | 0 | 0 |

An angle error of 0.1 deg at the IMU moves the position of a camera by about 1.0 mm. The lever arms can be taken from the CAD. The angles cannot.

### GNSS heading and outage

![Heading error and drift without GNSS](figures/calibration_gnss.png)

With a baseline of 1.00 m the heading error is 0.15 deg rms in open sky (excerpt). That is 0.13 m at 50 m and 0.26 m at 100 m. The antennas sit side by side, so the receiver gives heading and roll, not pitch. One millimetre of error in the antenna position turns the heading by 0.057 deg. This offset is constant. Remove it with a straight drive.

Lateral error without GNSS, 1 sigma, gyro and wheel speed only:

| Speed | After 5 s (m) | After 10 s (m) | After 30 s (m) | After 60 s (m) |
| --- | ---: | ---: | ---: | ---: |
| 50 km/h | 0.09 | 0.18 | 0.57 | 1.25 |
| 130 km/h | 0.24 | 0.47 | 1.47 | 3.25 |

Lane keeping in a tunnel needs lidar or camera localisation after about 5 s at 130 km/h. The gyro bias after estimation (5 deg/h) and the start error (0.075 deg) are assumed.

### Tolerance chain

Two chains were simulated with 200,000 samples. Each joint has a form tolerance over its length and an even distribution. The inputs are in `calibration.py`.

| Chain | Angle, 1 sigma per axis (deg) | Angle, 95 % (deg) | Position, 1 sigma per axis (mm) | Position, 95 % (mm) |
| --- | ---: | ---: | ---: | ---: |
| Lidar to camera, as assembled | 0.42 | 1.1 | 0.5 | 1.3 |
| Lidar to IMU, as assembled | 0.23 | 0.6 | 0.1 | 0.3 |

![Lidar points in the camera image](figures/calibration_reprojection.png)

| Camera | px per deg | As assembled, 50 m (px) | Calibrated, 50 m (px) | Calibrated, sun on the kit, 50 m (px) | Calibrated, 5 m (px) |
| --- | ---: | ---: | ---: | ---: | ---: |
| C0 | 16.3 | 6.8 | 0.8 | 1.7 | 1.2 |
| C1 | 62.5 | 26.3 | 3.1 | 6.6 | 4.8 |
| C2 | 16.3 | 6.8 | 0.8 | 1.7 | 1.2 |
| C3 | 16.3 | 6.8 | 0.8 | 1.7 | 1.2 |
| C4 | 29.0 | 12.2 | 1.5 | 3.0 | 2.2 |
| C5 | 29.0 | 12.2 | 1.5 | 3.0 | 2.2 |
| C6 | 62.5 | 26.3 | 3.1 | 6.6 | 4.8 |

- The parts alone are not good enough. The tele camera would be off by 26 px. Every kit needs a calibration with a target.
- "Calibrated" means 0.05 deg and 5 mm, 1 sigma (assumed, typical for a good target set-up).
- Sun on the kit undoes part of it. A difference of 5 K between the top and the bottom of the longerons turns the front cameras by 0.09 deg. The whole kit grows by 1.9 mm from cold to hot, which does not matter.
- Calibrate at the operating temperature. Watch the error during driving, and correct the camera angles online.
- The IMU and the lidar share one mast. Their relative angle is stable. Find it once by driving a figure eight.

### Calibration steps

1. Take the lever arms from the table above.
2. Calibrate the lens of each camera on the bench.
3. Mount the kit, let it warm up for 30 minutes, and calibrate lidar to cameras with targets at 5 to 15 m around the car.
4. Drive figures of eight and a straight line in open sky. Solve for lidar to IMU, for the heading offset of the antennas and for the wheel speed scale.
5. Solve for radar to lidar with a corner reflector. Measure the radar delay at the same time.
6. Store the result with the serial number of the kit. Repeat after any part was removed.

Limits of the model: small angles add linearly, the joints do not settle, and the lens model has no error.

## Files

| File | Content |
| --- | --- |
| `run_all.py` | runs everything in the right order |
| `common.py` | reads the spec, plot style, result files |
| `coverage.py`, `data.py`, `power.py`, `thermal.py`, `structure.py`, `timing.py`, `calibration.py` | one topic each |
| `report.py`, `README.template.md` | build this page and the compliance table |
| `results/` | one JSON file per script, with inputs and assumptions |
| `figures/` | PNG, 200 dpi |
