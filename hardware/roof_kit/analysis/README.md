# RK1 engineering analysis

This page covers what the compact pod sees, its data, power, timing and calibration. The numbers come from the scripts in this folder, which read [spec.yaml](../spec/spec.yaml), or from the [CAD folder](../mechanical/README.md) where the text says so. Nothing was built or measured.

Heat and strength are calculated next to the CAD model: [cooling.md](../mechanical/pod/cooling.md) and [strength.md](../mechanical/pod/strength.md).

Values marked "assumed" are engineering judgement. Datasheet values come from search excerpts, not from opened datasheets.

## Main results

| Question | Answer |
| --- | --- |
| What does the pod not see? | The road close to the car. On an SUV the cameras and the lidar together see all of it from 2.7 m in front, 4.7 m behind and 2.9 m beside the car. On a van from 8.4, 9.6 and 5.1 m |
| Is that worse than a rig with sensors at the roof edges? | Yes. Unseen road within 5 m of the SUV: 77 m² with the pod, 16 m² with the same sensors at the roof edges |
| How far does it see? | A person at 68 m with the lidar and at 152 m with the long range cameras |
| Is there enough power? | Yes. With all parts at full load a T5000 at 130 W takes 256 W of 300 W on the main bus and 29 A at 9.5 V at the pod, 30 A with 4.5 m of cable |
| Do the data paths fit? | Yes. The busiest CSI-2 port runs at 56 %. Classic CAN is too slow for the radars, they need CAN FD |
| Is the timing good enough? | Lidar, cameras and IMU: yes. Radar: not by this estimate, 5.9 ms against a limit of 5 ms |
| What limits the heading? | The antennas stand only 236 mm apart: 0.64° rms. Above 10 km/h the direction of travel is more accurate |

## 1. View close to the car

Script: [coverage.py](coverage.py).

**The pod is not a parking sensor.** All sensors sit within 420 mm in the middle of the roof, so the edges of the roof hide the road next to the car. Do not let software move a standing car on the basis of the pod alone.

![Road seen by the cameras and the lidar around three cars](figures/coverage_near_field.png)

| Car | Seen by | Road: front / rear / side (m) | Child 1.0 m: front / rear / side (m) | Unseen road within 5 m (m²) | Share (%) |
| --- | --- | ---: | ---: | ---: | ---: |
| Hatchback | cameras | 3.7 / 6.4 / 2.2 | 0.3 / 1.7 / 1.5 | 70 | 50 |
| Hatchback | lidar | 2.1 / 4.4 / 3.6 | 0.0 / 1.0 / 1.2 | 69 | 50 |
| Hatchback | camera or lidar | 2.1 / 4.4 / 2.2 |  | 55 | 40 |
| SUV | cameras | 4.6 / 7.0 / 2.9 | 1.1 / 2.3 / 2.6 | 92 | 63 |
| SUV | lidar | 2.7 / 4.7 / 4.1 | 0.2 / 1.3 / 1.6 | 90 | 62 |
| SUV | camera or lidar | 2.7 / 4.7 / 2.9 |  | 77 | 53 |
| Van | cameras | 13.1 / 14.3 / 5.1 | 5.8 / 7.1 / 5.2 | 148 | 100 |
| Van | lidar | 8.4 / 9.6 / 6.1 | 3.5 / 4.7 / 3.1 | 139 | 94 |
| Van | camera or lidar | 8.4 / 9.6 / 5.1 |  | 139 | 94 |

A distance counts from the bumper or the door. From there on every spot is seen over the full width or length of the car. "Child" means that at least the top of a 1.0 m tall child is visible.

What sets the limits:

- **Roof edges.** They hide the road from the cameras to the front, the rear and the sides, and from the lidar to the rear. On a van the pod stands 1.7 m from both ends of the roof, so nothing sees the road within 8.4 m in front of it.
- **Lowest lidar beam.** It points 22° down and reaches the road 5.0 m from the lidar on the SUV. Beside the car this limits the lidar and not the roof.
- **Rails and clamps.** The rails end 0.28 m in front of the pod and as far behind it. They hide a strip of road from camera C0. On the SUV C0 sees the full width of the car from 4.6 m. With front ends cut to x 420 mm it would be 2.9 m. The rear camera C4 has the same rails in its view, but the roof edge hides more. The lidar looks over the rails.
- **Distance of the crossbars.** At 600 mm the bars stand in the view of the side cameras. The road beside the SUV is then seen from 4.1 m instead of 2.9 m. 940 mm give the same as 760 mm, only C0 alone sees from 5.1 m.
- **Radars.** They look level, so they need distance. A 1.0 m tall child comes into their view 2.9 m in front of the SUV, 4.5 m behind and 5.9 m beside it. The corner radars have an ultra-short range mode with a taller beam. With it the lowest visible height 4 m beside the SUV is 0.9 m.

![Lowest height that is visible at each distance](figures/coverage_visible_height.png)

Read this figure as follows: beside an SUV the cameras see everything above 1.1 m at a distance of 2 m, and the lidar everything above 0.8 m. A child that stands there is in the lidar data, but only with the top 16 cm. The curves show the highest hidden spot at each distance. At 3 m the end of a crossbar still hides spots up to 0.9 m from the cameras beside the front of the SUV, although they see the road there from 2.9 m on.

### The pod in its own views

| Part in the view | C0 | C4 | C2, C3 | C1, C5 | R0 | R1 to R4 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Rails and clamps, this model, crossbars 600 to 940 mm apart (%) | 9 to 11 | 9 to 11 | 0 | 0 | 7 to 8 | 1 |

This is the share of the image, for a radar of its field of view. The [CAD check](../mechanical/README.md#checks) also has the hooks, stops and levers. It gives 10 to 11 % for C0 and C4 and 8 % for R0.

The CAD check also covers the housing, which is not in this model. The pod itself takes 0.2 % of the image of C0, 2.8 % of C2, 2.6 % of C3 and 0.9 % of C4, all in the corners. C1, C5 and the radars see no part of it. The lowest lidar beam passes 2.6 mm above the dome. Mask the parts in the software.

### Compared with a spread-out rig, and what a customer can do

"Same sensors at the roof edges" moves each camera to the edge of the roof in its viewing direction, at the same height. Each cell gives the distance from which camera or lidar see the road (front / rear / side, m) and the unseen road within 5 m.

| Setup | Hatchback | SUV | Van |
| --- | ---: | ---: | ---: |
| Pod as specified | 2.1 / 4.4 / 2.2, 55 m² | 2.7 / 4.7 / 2.9, 77 m² | 8.4 / 9.6 / 5.1, 139 m² |
| Crossbars 100 mm higher | 2.3 / 3.3 / 1.4, 35 m² | 2.9 / 3.4 / 1.8, 48 m² | 6.2 / 7.4 / 3.3, 111 m² |
| Van: pod on the front bars |  |  | 3.6 / 15.4 / 5.1, 125 m² |
| Rails end at x 420 mm in front | 2.1 / 4.4 / 2.2, 55 m² | 2.7 / 4.7 / 2.9, 77 m² | 8.4 / 9.6 / 5.1, 139 m² |
| Pod and four cameras on the car body | 0.3 / 0.1 / 1.3, 6 m² | 0.3 / 0.1 / 1.7, 8 m² | 0.3 / 0.1 / 2.2, 14 m² |
| Same sensors at the roof edges | 1.4 / 0.9 / 0.7, 12 m² | 1.7 / 1.5 / 0.8, 16 m² | 1.2 / 1.6 / 1.1, 17 m² |
| Same sensors at the roof edges, with two near-field lidars | 1.4 / 0.9 / 0.4, 10 m² | 1.7 / 1.5 / 0.4, 12 m² | 1.2 / 1.6 / 0.3, 10 m² |

1. **Add short range sensors on the car body.** Four wide cameras in the grille, the tailgate and the mirrors leave 8 m² unseen on the SUV, less than the spread-out rig. Read the car's own parking cameras or ultrasonic sensors, or connect cameras to the customer's computer. Camera board B has two free ports, but the pod has no connector outside for them.
2. **Raise the crossbars by 100 mm.** This cuts the unseen area on the SUV from 77 to 48 m². The kit then stands 100 mm higher. The forces on the taller feet of the roof rack were not calculated.
3. **On a van, choose which end matters.** On bars near the front of the roof the view in front starts at 3.6 m instead of 8.4 m. Behind the van it starts at 15.4 m instead of 9.6 m.
4. **Keep the rails 980 mm long.** At 940 mm crossbar distance the clamps end flush with the rails, and the rear ends hold the cable clamps. Front ends cut to x 420 mm fit crossbars up to 800 mm apart and help only camera C0. They do not change what camera and lidar see together.
5. **Have a person check around the car before it drives off.** Without extra sensors this is a rule, not advice.

The compact pod also has two advantages. Camera and lidar sit 0.23 m apart in plan instead of 0.6 to 1.2 m, so both see nearly the same side of an object. And the calibration between the sensors stays when the pod is taken off the car.

### All directions and overlap

![Field of view of each sensor over the azimuth](figures/azimuth_overlap.png)

- Every direction is covered by the lidar, at least one camera and at least one radar.
- The wide cameras overlap by 28° at each corner. The overlap starts 0.5 to 0.9 m from the lidar axis, so there is no gap between two cameras outside the car.
- The front radar overlaps each front corner radar by 70°. The corner radars overlap by 40°.
- The roof takes 3 to 4 % of the lidar points on hatchback and SUV and 12 % on the van.

### Limits of the model

- Hatchback and van are generic shapes with assumed sizes: 4.28 m long and 1.46 m high, 4.97 m and 1.95 m. The crossbars are 85 mm above the roof in all cases.
- The roofs are flat. If the SUV roof falls 40 mm to its rear edge, the lidar sees the road from 4.0 m behind the car instead of 4.7 m. A van with a level roof gets no such gain.
- Hooks, levers, dome and windows are not in the model. Rails, clamps, crossbars and the body of the pod are.
- Mirrors, a roof aerial and roof boxes are missing. Anything on the roof higher than the crossbars costs view.
- The distances over the roof edge agree with a calculation by hand within 16 mm.

## 2. Range and speed

![Pixels and lidar points on a pedestrian over distance](figures/detection_range.png)

| Cameras and lens | Pixels per degree | Person at 25 m (px) | 50 m | 100 m | 200 m | Range, person (m) | Range, car (m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| C1, C5, 30° | 62.5 | 244 | 122 | 61 | 30 | 152 | 134 |
| C0, C2, C3, C4, 118° | 16.3 | 63 | 32 | 16 | 8 | 40 | 35 |

A detection needs 40 pixels of height or 10 lidar points, both assumed. The person is 1.7 x 0.5 m, the car 1.5 m high. The lidar has a range of 90 m on a 10 % target, and a person at that distance gets 6 points.

Beside the car only the wide cameras and the lidar work, so a person is found up to 40 and 68 m. A car at 100 km/h covers the camera distance in 1.4 s. At a junction with fast cross traffic the corner radars have to do the work.

Highest speed (km/h) at which the car stops within the free distance:

| What limits the view | Free distance (m) | Dry, system | Dry, driver | Wet, system | Wet, driver |
| --- | ---: | ---: | ---: | ---: | ---: |
| Pedestrian, lidar | 65 | 85 | 75 | 70 | 65 |
| 10 % target, lidar range limit | 88 | 100 | 90 | 85 | 75 |
| Pedestrian, long range camera C1 | 150 | 140 | 130 | 115 | 110 |
| Car, long range camera C1 | 132 | 130 | 120 | 105 | 100 |

Braking is 7.0 m/s² dry and 4.5 m/s² wet. The system reacts in 1.0 s with brake build-up, the safety driver in 1.5 s. All four are assumed. The speeds are rounded down to 5 km/h.

**Speed advice for tests with a safety driver: 65 km/h where people can step on the road.** Up to 110 km/h is possible if the long range camera is trusted alone.

## 3. Data

Script: [data.py](data.py).

| Path | Load | Limit | Share (%) |
| --- | ---: | ---: | ---: |
| Camera to deserializer, GMSL2 at 3 Gbit/s | 1.42 Gbit/s | 2.6 Gbit/s usable | 56 |
| CSI-2 port with two cameras, 4 lanes | 0.71 Gbit/s per lane | 1.5 Gbit/s per lane | 56 |
| Lidar, 2048x10, on the RK-NET uplink | 265 Mbit/s | 1 Gbit/s | 27 |
| Lidar, same mode, largest data format | 616 Mbit/s | 1 Gbit/s | 62 |
| Radar, 255 targets, CAN FD 2 Mbit/s | 26.3 ms | 55 ms cycle | 48 |
| Radar, 255 targets, CAN FD 5 Mbit/s | 13.2 ms | 55 ms cycle | 24 |
| Radar, 255 targets, classic CAN | 138 ms | 55 ms cycle | **251** |
| All sensors raw, YUV422, over the 10 Gbit/s uplink | 8.8 Gbit/s | 9.4 Gbit/s usable | 93 |
| All sensors raw, NV12, over the 10 Gbit/s uplink | 6.6 Gbit/s | 9.4 Gbit/s usable | 71 |

![Load of the CSI-2 lanes and the CAN buses](figures/data_csi_can.png)

- **Two cameras per CSI-2 port is right.** Three would take 85 % of 1.5 Gbit/s per lane, the highest rate users report as working. Board B uses one port for C4 and C5, the other one is free.
- **Radar.** Classic CAN at 500 kbit/s carries 70 targets per cycle at most. The sizes used are 16 bytes per target and a 55 ms cycle, both assumed.
- **Uplink.** Raw YUV422 from all cameras leaves 7 % of the 10 Gbit/s link. ROS 2 message overhead can use that up. Send NV12 or fewer frames.
- **Recording.** The lidar uses 254 Mbit/s, the cameras 8.5 Gbit/s. A 4 TB drive holds 0.9 h of raw data or 21 h with H.265 at 0.25 bit per pixel (assumed). The drive in the [parts list](../bom/README.md) has 1 TB, a quarter of that.
- **Encoder.** Six streams are 1.07 times one 4K stream at 60 Hz. The T4000 has one encoder and the T5000 two. Measure the T4000 before you promise six compressed streams.

![Lidar load on RK-NET and recording time](figures/data_network_storage.png)

## 4. Power

Script: [power.py](power.py). "Worst" is the budget in the spec with all parts at full load at the same time, plus the fan inside the housing at full speed (6.7 W, search excerpt). Its normal 50 % take 0.7 W ([cooling.md](../mechanical/pod/cooling.md)).

| Power (W) | T4000, idle | T4000, typical | T4000, worst | T5000, idle | T5000, typical | T5000, worst |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Module | 25 | 70 | 90 | 35 | 120 | 130 |
| Input of the carrier, with drive, SFP+, RK-NET and RK-NAV | 44 | 97 | 132 | 54 | 150 | 174 |
| Main bus, 23.5 V | 77 | 164 | 214 | 88 | 217 | 256 |
| **At the pod connector** | 84 | 177 | 230 | 95 | 233 | 275 |
| Turned into heat on the boards | 53 | 114 | 153 | 64 | 170 | 198 |

![Power by group](figures/power_budget.png)

| Output, worst case | Limit | T4000 | T5000 |
| --- | ---: | ---: | ---: |
| Main bus | 300 W | 214 W, 71 % | 256 W, 85 % |
| Main bus with window heaters | 300 W | 233 W, 78 % | 275 W, 92 % |
| Output to the carrier | 11 A | 5.63 A, 51 % | 7.42 A, 67 % |
| Module rail, 15.9 V | 9.5 A | 5.66 A, 60 % | 8.18 A, 86 % |
| Camera bus, 12 V | 5 A | 1.48 A, 30 % | 1.48 A, 30 % |
| Camera output, board A | 2.64 A | 0.94 A, 36 % | 0.94 A, 36 % |
| Lidar output | 2.14 A | 1.28 A, 60 % | 1.28 A, 60 % |
| Radar output, R0 | 1.09 A | 0.30 A, 27 % | 0.30 A, 27 % |
| Fan output, each | 1.09 A | 0.37 A, 34 % | 0.37 A, 34 % |
| Standby, 5 V | 1 A | 0.40 A, 40 % | 0.40 A, 40 % |

- **The T5000 is limited to 100 W** until converter U11 on RK-CAR and the 1 ms peak have been tested ([system design](../docs/system-design.md#13-limits), section 13). Its worst case is then 224 W on the main bus, 241 W at the pod connector and 25 A at 9.5 V. The tables show the full 130 W.
- Six window heaters of 3 W are an option. They add 19 W on the main bus and still fit.
- The module may draw 200 W (T4000) or 330 W (T5000) for 1 ms. The carrier input then takes 11 or 16 A. The hardware limit of that output is 24 to 31 A, and capacitors carry the bus. The simulation is in [RK-PWR](../electronics/rk-pwr/DESIGN.md).

Battery cable with two 8 AWG wires for each pole, copper at 60 °C, resistances as in the [cable design](../mechanical/cable/README.md). Its longest cable of 6.0 m does not reach a battery in the engine bay of the reference car:

| Worst case | Current at 9.5 V (A) | Drop at 9.5 V (V) | Drop at 13.8 V (V) | Battery voltage for 9.5 V at the pod (V) |
| --- | ---: | ---: | ---: | ---: |
| T4000, battery in the trunk, 4.5 m | 25.1 | 0.34 | 0.23 | 9.8 |
| T4000, longest cable allowed, 6.0 m | 25.3 | 0.43 | 0.29 | 9.9 |
| T5000, battery in the trunk, 4.5 m | 30.1 | 0.39 | 0.27 | 9.9 |
| T5000, longest cable allowed, 6.0 m | 30.5 | 0.51 | 0.34 | 10.0 |

- The 9.5 V for full power count at the pod. With a weak battery the control software should lower the module power before the voltage gets there.
- With the pod off and firmware that uses the stop mode, the battery loses 1.1 mA. At that current 12 Ah last 455 days, and the car itself (30 mA assumed) empties the battery first.
- With the engine off, 12 Ah of a 60 Ah battery run a T5000 for 37 minutes at typical load.

## 5. Heat and strength

Both were calculated for the pod in the CAD folder. This table only shows the main results.

| Result | Value | Source |
| --- | --- | --- |
| Module plate at 50 °C and full sun, car standing, T4000 / T5000 at 130 W | 70 / 76 °C, limit 75 / 80 °C, error about 4 K | [cooling.md](../mechanical/pod/cooling.md) |
| Highest ambient for full power, T4000 / T5000 at 100 W | 49 / 48 °C. RK-CAR sets it, not the plate | [cooling.md](../mechanical/pod/cooling.md) |
| One main fan stopped, T4000 / T5000 | the module goes down to 86 / 100 W, later 115 W for the T5000. The plate reaches its limit at 88 / 117 W (50 °C) | [cooling.md](../mechanical/pod/cooling.md) |
| Highest pull in driving at one hook / one lever | 388 / 295 N | [strength.md](../mechanical/pod/strength.md) |
| First mode on crossbars 600 to 940 mm apart | 19 to 17 Hz | [strength.md](../mechanical/pod/strength.md) |
| Crash with 15 g, clamps against sliding on the crossbars | safety 1.1 at 4 Nm, 1.7 at 6 Nm | [strength.md](../mechanical/pod/strength.md) |

## 6. Timing

Script: [timing.py](timing.py). All sensors get their time from the PPS pulse of the GNSS receiver on RK-NAV. The sum adds all peak errors, which is the cautious way.

| Sensor | Sum of errors (µs) | Limit (µs) | Constant part to correct in software (µs) | Result |
| --- | ---: | ---: | ---: | ---: |
| Lidar | 1.5 | 10 | 0 | met |
| Camera, trigger edge | 22.1 | 50 | 15 | met |
| IMU | 15.2 | 100 | 1,000 | met |
| Radar | 5,912 | 5,000 | 30,000 | **not met** |

![Error budget of each time chain](figures/timing_budget.png)

- **Camera.** The time stamp belongs to the trigger edge. The middle of the exposure moves by up to 5.5 ms with the exposure time, or 0.2 m at 130 km/h. Software must read the exposure time of each frame and correct for it. The sensor also reads its rows over 32 ms.
- **Radar.** Its chain is made of estimates, because no public figure gives the delay in the sensor. Measure it, or raise the limit in the spec to 10 ms. An error of 5.9 ms is 214 mm of travel at 130 km/h.
- **IMU.** The filter in the sensor delays the data by about 1 ms (assumed). The delay is constant and must be corrected.
- **Network.** The PTP value needs the transparent clock of the switch on RK-NET. Without it one full frame ahead of a sync message costs 12 µs, more than the whole lidar budget.
- **Without GNSS** the timer on RK-NAV runs on. The lidar limit is reached after 69 s and the camera limit after 155 s, at 0.5 ppm/K and 0.5 K per minute (assumed). All sensors drift together, so fusion still works.
- **Lidar and cameras.** The lidar turns 10 times per second, the cameras fire 30 times. If the beam points forward at a trigger, it passes the side cameras 8.3 ms and the rear cameras 16.7 ms away from the nearest trigger. Correct lidar points for the motion of the car.

### Age of the data

![Age of the data when the message is published](figures/timing_latency.png)

| Sensor | Typical (ms) | Worst (ms) | Travel at 130 km/h, typical / worst (m) |
| --- | ---: | ---: | ---: |
| Camera | 39 | 82 | 1.4 / 3.0 |
| Lidar, full turn | 55 | 118 | 2.0 / 4.2 |
| Lidar, 36° slices | 8 | 22 | 0.3 / 0.8 |
| Radar | 48 | 106 | 1.7 / 3.8 |

With perception, planning and brake build-up the whole chain takes 0.4 s, 0.8 s at worst. Section 2 uses 1.0 s.

## 7. Calibration and position

Script: [calibration.py](calibration.py). The design poses of all sensors are in [rk1.urdf](../software/rk1.urdf). They are not a calibration.

### Heading

![Heading error over speed, and drift without GNSS](figures/calibration_gnss.png)

- The spec gives 0.64° rms, scaled from a value for 1 m antenna distance. At 100 m this is 1.1 m to the side. This holds for open sky.
- **The lidar stands between the antennas.** It hides 12 % of the sky above 10° from each of them, up to 56° elevation ([CAD](../mechanical/README.md)). The heading needs satellites that both antennas see, so it loses about 24 % of the sky (calculated here, lidar and plate as cylinders). Reflections at the lidar come on top. Measure the heading first on a prototype, with the lidar in place.
- An error of 1 mm in the antenna position turns the heading by 0.24°.
- **Use the direction of travel above 10 km/h.** With a velocity error of 0.03 m/s (assumed) it gives 0.12° at 50 km/h. The antennas are needed for standing and slow driving. 1.0 m of antenna distance would be needed for 0.15°, so this cannot be cured inside the pod.
- The antenna line runs along the car. It gives heading and pitch (1.1° rms), not roll. Roll comes from the IMU.

Error to the side with gyro and wheel speed only, 1 sigma, start with 0.1° heading error:

| Speed | 5 s without GNSS (m) | 10 s without GNSS (m) | 30 s without GNSS (m) | 60 s without GNSS (m) |
| --- | ---: | ---: | ---: | ---: |
| 50 km/h | 0.1 | 0.2 | 0.7 | 1.6 |
| 130 km/h | 0.3 | 0.6 | 1.9 | 4.1 |

### Between lidar, cameras and IMU

| State | C0, wide, 10 m (px) | C0, 100 m (px) | C1, long range, 10 m (px) | C1, 100 m (px) |
| --- | ---: | ---: | ---: | ---: |
| As assembled | 6.4 | 6.4 | 24.7 | 24.7 |
| Calibrated | 0.9 | 0.8 | 3.6 | 3.1 |
| Calibrated, pod hot | 1.3 | 1.2 | 5.1 | 4.7 |

The table shows how far a lidar point lands from its place in the image (1 sigma).

- **As assembled the sensors do not fit together.** The optical axis of a camera may be 0.5° off its housing (assumed), and this decides the result. The mechanical parts add 0.07° on the lidar side. Calibrate each pod with targets.
- **Calibrated** means 0.05° and 5 mm, a good result with targets (assumed).
- **Pod warm.** Lid and floor do not have the same temperature, which bends the body. With a running fan the floor is 8 K warmer at most ([cooling.json](../mechanical/pod/cooling.json)). For 20 K, taken high on purpose, the cameras turn by 0.05° against the lidar. That is as large as the calibration error itself. Calibrate with the pod warm.
- **Pod taken off and put back.** The sensors keep their places to each other. The pod can sit up to 0.2° differently on the car, if the front lugs sit up to 0.3 mm unevenly on their stops, to either side (assumed). Check the heading of the pod against the direction of travel after each mounting.
- **IMU to lidar.** As assembled 0.3° (1 sigma), or 0.5 m at 100 m. The IMU sits on RK-NAV right below the lidar plate, so the distance is only 60 mm.

## 8. Requirements

"Met" means that a calculation shows it. No test was done.

| Requirement | Value | Result | Detail | Source |
| --- | --- | --- | --- | --- |
| Height above the crossbar | 300 mm | met | lidar top at 296.2 mm | spec.yaml |
| A camera, a radar and the lidar in every direction | 360° | met | overlap of neighbours 28° or more. Not close to the car, section 1 | coverage.py |
| Mass of the pod | 17 kg, target | **not met** | 17.10 kg in the CAD, about 0.25 kg of wires, glue and coats on top | mechanical |
| Blind zone near the car | no value in the spec | open | 77 m² of road within 5 m of the SUV unseen | coverage.py |
| Camera data | 6 x 30 fps | met | 56 % of a CSI-2 port | data.py |
| Radar data link | CAN FD | open | the maker has to confirm the target list on CAN FD | data.py |
| Uplink | 10GBASE-T | partly | raw YUV422 of all sensors takes 93 % | data.py |
| Main bus | 300 W | met | T5000 256 W, 275 W with window heaters | power.py |
| Module rail | 9.5 A | met | T5000 8.2 A | power.py |
| Battery fuse | 40 A / 50 A | met | 60 and 58 % of the rating at 9.5 V | power.py |
| Full power from 9.5 V | at the pod | partly | the battery needs 9.8 to 10.0 V because of the cable | power.py |
| Lidar, camera and IMU to UTC | 10, 50, 100 µs | met | 1.5, 22 and 15 µs | timing.py |
| Radar to UTC | 5,000 µs | **not met** | sum 5,912 µs, root of squares 3,379 µs, all estimates | timing.py |
| Hold-over without GNSS | 69 s lidar, 155 s camera | met | 69 and 155 s at 0.5 K per minute | timing.py |
| Heading | 0.64° rms | open | scaled from a value for 1 m, for open sky. The lidar hides 12 % of the sky from each antenna | calibration.py |
| Module plate at 50 °C in the sun | 75 / 80 °C | met | 70 / 76 °C. That leaves 4.9 / 4.3 K, with an error of about 4 K | cooling.md |
| First mode on crossbars | 16 Hz | met | 19 to 17 Hz at 600 to 940 mm crossbar distance, bar stiffness assumed | strength.md |
| Shock 500 m/s², pod alone on a fixture | safety 3 | **not met** | front lugs 1.2, rear toes 1.3. The levers do not carry it. The fixture must hold the body and is not designed | strength.md |
| IP67, storage at -40 and +85 °C, cable faults | as in the spec | open | needs parts and tests | test plan |

## 9. Open points

| Point | What to do |
| --- | --- |
| Blind zone near the car | Put a limit for each class of car into the spec, and decide whether the pod gets an outside connector for two more cameras |
| Rails in the views of C0, C4 and R0 | No limit is set. Mask them in the images and ask the radar maker what metal at the edge of the view of R0 does |
| Radar time stamps | Ask the maker for the delay, or measure it with a moving target |
| Radar target list on CAN FD | Get it in writing. Keep 100BASE-T1 as the second path |
| Heading with 236 mm antenna distance and the lidar in between | Test on a roof before any function depends on it |
| Glass windows in front of the wide lenses | Reflections and the loss at the edge of the image were not calculated. The lens is not chosen, its pupil may sit 5 mm behind its front at most ([mechanical](../mechanical/README.md)) |

## Rebuild

```
python analysis/run_all.py              all scripts, about 3 minutes, up to 7 on a busy machine
python analysis/run_all.py power report  one script, then this page
```

Needs Python 3.9 with numpy, scipy, matplotlib and PyYAML. The scripts write `results/*.json` and `figures/*.png`. `report.py` fills this page from `README.template.md`. Change the template, not this file.
