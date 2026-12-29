# RK1 engineering analysis

This page covers what the compact pod sees, its data, power, timing and calibration. The numbers come from the scripts in this folder, which read [spec.yaml](../spec/spec.yaml), or from the [CAD folder](../mechanical/README.md) where the text says so. Nothing was built or measured.

Heat and strength are calculated next to the CAD model: [cooling.md](../mechanical/pod/cooling.md) and [strength.md](../mechanical/pod/strength.md).

Values marked "assumed" are engineering judgement. Datasheet values come from search excerpts, not from opened datasheets.

## Main results

| Question | Answer |
| --- | --- |
| What does the pod not see? | The road close to the car. On an SUV the cameras and the lidar together see all of it from {{n(near['SUV'][POD]['either']['front']['ground_m'], 1)}} m in front, {{n(near['SUV'][POD]['either']['rear']['ground_m'], 1)}} m behind and {{n(near['SUV'][POD]['either']['side']['ground_m'], 1)}} m beside the car. On a van from {{n(near['Van'][POD]['either']['front']['ground_m'], 1)}}, {{n(near['Van'][POD]['either']['rear']['ground_m'], 1)}} and {{n(near['Van'][POD]['either']['side']['ground_m'], 1)}} m |
| Is that worse than a rig with sensors at the roof edges? | Yes. Unseen road within 5 m of the SUV: {{n(area('SUV', POD))}} m² with the pod, {{n(area('SUV', EDGE))}} m² with the same sensors at the roof edges |
| How far does it see? | A person at {{n(cov['lidar_points']['modes']['2048x10']['range_for_detect_scan_m'])}} m with the lidar and at {{n(cov['pixels']['30']['ped_range_m'])}} m with the long range cameras |
| Is there enough power? | Yes. With all parts at full load a T5000 at 130 W takes {{n(w5['main_bus_w'])}} W of 300 W on the main bus and {{n(pwr['fuse']['T5000']['current_a'])}} A at 9.5 V at the pod, {{n(pwr['current']['T5000']['worst']['9.5']['battery in the trunk, 4.5 m']['current_a'])}} A with 4.5 m of cable |
| Do the data paths fit? | Yes. The busiest CSI-2 port runs at {{n(dat['camera']['csi_ports']['board A port 1']['load_pct_at_1p5'])}} %. Classic CAN is too slow for the radars, they need CAN FD |
| Is the timing good enough? | Lidar, cameras and IMU: yes. Radar: not by this estimate, {{n(ti['budget']['radar']['sum_us'] / 1e3, 1)}} ms against a limit of 5 ms |
| What limits the heading? | The antennas stand only {{n(cal['gnss']['antenna_distance_m'] * 1e3)}} mm apart: {{n(cal['gnss']['heading_rms_deg'], 2)}}° rms. Above {{n(cal['gnss']['course_better_above_kmh'])}} km/h the direction of travel is more accurate |

## 1. View close to the car

Script: [coverage.py](coverage.py).

**The pod is not a parking sensor.** All sensors sit within {{spec['envelope']['length_x']}} mm in the middle of the roof, so the edges of the roof hide the road next to the car. Do not let software move a standing car on the basis of the pod alone.

![Road seen by the cameras and the lidar around three cars](figures/coverage_near_field.png)

{{t_near()}}

A distance counts from the bumper or the door. From there on every spot is seen over the full width or length of the car. "Child" means that at least the top of a 1.0 m tall child is visible.

What sets the limits:

- **Roof edges.** They hide the road from the cameras to the front, the rear and the sides, and from the lidar to the rear. On a van the pod stands {{n(cars['Van']['kit_x'] - cars['Van']['roof_front'], 1)}} m from both ends of the roof, so nothing sees the road within {{n(near['Van'][POD]['either']['front']['ground_m'], 1)}} m in front of it.
- **Lowest lidar beam.** It points 22° down and reaches the road {{n(cov['lidar_lower_limit']['SUV']['ground_ring_radius_m'], 1)}} m from the lidar on the SUV. Beside the car this limits the lidar and not the roof.
- **Rails and clamps.** The rails end {{n((spec['mounting']['rails']['length'] - spec['envelope']['length_x']) / 2e3, 2)}} m in front of the pod and as far behind it. They hide a strip of road from camera C0. On the SUV C0 sees the full width of the car from {{n(near['SUV'][POD]['camera']['front']['ground_m'], 1)}} m. With front ends cut to x 420 mm it would be {{n(near['SUV'][RAIL]['camera']['front']['ground_m'], 1)}} m. The rear camera C4 has the same rails in its view, but the roof edge hides more. The lidar looks over the rails.
- **Distance of the crossbars.** At {{spec['crossbars']['spread_min']}} mm the bars stand in the view of the side cameras. The road beside the SUV is then seen from {{n(cov['crossbar_distance_suv'][str(spec['crossbars']['spread_min'])]['either']['side']['ground_m'], 1)}} m instead of {{n(near['SUV'][POD]['either']['side']['ground_m'], 1)}} m. {{spec['crossbars']['spread_max']}} mm give the same as {{spec['crossbars']['spread_nominal']}} mm, only C0 alone sees from {{n(cov['crossbar_distance_suv'][str(spec['crossbars']['spread_max'])]['camera']['front']['ground_m'], 1)}} m.
- **Radars.** They look level, so they need distance. A 1.0 m tall child comes into their view {{n(near['SUV'][POD]['radar']['front']['child_m'], 1)}} m in front of the SUV, {{n(near['SUV'][POD]['radar']['rear']['child_m'], 1)}} m behind and {{n(near['SUV'][POD]['radar']['side']['child_m'], 1)}} m beside it. The corner radars have an ultra-short range mode with a taller beam. With it the lowest visible height 4 m beside the SUV is {{n(cov['lowest_visible_height_m']['SUV']['radar, ultra-short range mode']['side']['4'], 1)}} m.

![Lowest height that is visible at each distance](figures/coverage_visible_height.png)

Read this figure as follows: beside an SUV the cameras see everything above {{n(cov['lowest_visible_height_m']['SUV']['camera']['side']['2'], 1)}} m at a distance of 2 m, and the lidar everything above {{n(cov['lowest_visible_height_m']['SUV']['lidar']['side']['2'], 1)}} m. A child that stands there is in the lidar data, but only with the top {{n(cov['child_1m_in_lidar']['SUV']['side']['2']['visible_m'] * 100)}} cm. The curves show the highest hidden spot at each distance. At 3 m the end of a crossbar still hides spots up to {{n(cov['lowest_visible_height_m']['SUV']['camera']['side']['3'], 1)}} m from the cameras beside the front of the SUV, although they see the road there from {{n(near['SUV'][POD]['camera']['side']['ground_m'], 1)}} m on.

### The pod in its own views

| Part in the view | C0 | C4 | C2, C3 | C1, C5 | R0 | R1 to R4 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Rails and clamps, this model, crossbars {{spec['crossbars']['spread_min']}} to {{spec['crossbars']['spread_max']}} mm apart (%) | {{hid(['C0'])}} | {{hid(['C4'])}} | {{hid(['C2', 'C3'])}} | {{hid(['C1', 'C5'])}} | {{hid(['R0'])}} | {{hid(['R1', 'R2', 'R3', 'R4'])}} |

This is the share of the image, for a radar of its field of view. The [CAD check](../mechanical/README.md#checks) also has the hooks, stops and levers. It gives {{n(M['rail_pct'][0])}} to {{n(M['rail_pct'][1])}} % for C0 and C4 and {{n(M['rail_pct'][2])}} % for R0.

The CAD check also covers the housing, which is not in this model. The pod itself takes {{n(M['body_pct'][0], 1)}} % of the image of C0, {{n(M['body_pct'][1], 1)}} % of C2, {{n(M['body_pct'][2], 1)}} % of C3 and {{n(M['body_pct'][3], 1)}} % of C4, all in the corners. C1, C5 and the radars see no part of it. The lowest lidar beam passes {{n(M['lidar_beam_mm'][0], 1)}} mm above the dome. Mask the parts in the software.

### Compared with a spread-out rig, and what a customer can do

"Same sensors at the roof edges" moves each camera to the edge of the roof in its viewing direction, at the same height. Each cell gives the distance from which camera or lidar see the road (front / rear / side, m) and the unseen road within 5 m.

{{t_setups()}}

1. **Add short range sensors on the car body.** Four wide cameras in the grille, the tailgate and the mirrors leave {{n(area('SUV', BODY))}} m² unseen on the SUV, less than the spread-out rig. Read the car's own parking cameras or ultrasonic sensors, or connect cameras to the customer's computer. Camera board B has two free ports, but the pod has no connector outside for them.
2. **Raise the crossbars by 100 mm.** This cuts the unseen area on the SUV from {{n(area('SUV', POD))}} to {{n(area('SUV', HIGH))}} m². The kit then stands 100 mm higher. The forces on the taller feet of the roof rack were not calculated.
3. **On a van, choose which end matters.** On bars near the front of the roof the view in front starts at {{n(near['Van'][FRONT]['either']['front']['ground_m'], 1)}} m instead of {{n(near['Van'][POD]['either']['front']['ground_m'], 1)}} m. Behind the van it starts at {{n(near['Van'][FRONT]['either']['rear']['ground_m'], 1)}} m instead of {{n(near['Van'][POD]['either']['rear']['ground_m'], 1)}} m.
4. **Keep the rails {{spec['mounting']['rails']['length']}} mm long.** At {{spec['crossbars']['spread_max']}} mm crossbar distance the clamps end flush with the rails, and the rear ends hold the cable clamps. Front ends cut to x 420 mm fit crossbars up to 800 mm apart and help only camera C0. They do not change what camera and lidar see together.
5. **Have a person check around the car before it drives off.** Without extra sensors this is a rule, not advice.

The compact pod also has two advantages. Camera and lidar sit {{n(cov['azimuth']['camera_to_lidar_m']['pod']['C0'], 2)}} m apart in plan instead of {{n(cov['azimuth']['camera_to_lidar_m']['roof_edges']['C2'], 1)}} to {{n(cov['azimuth']['camera_to_lidar_m']['roof_edges']['C4'], 1)}} m, so both see nearly the same side of an object. And the calibration between the sensors stays when the pod is taken off the car.

### All directions and overlap

![Field of view of each sensor over the azimuth](figures/azimuth_overlap.png)

- Every direction is covered by the lidar, at least one camera and at least one radar.
- The wide cameras overlap by {{n(cov['azimuth']['pairs'][0]['overlap_deg'])}}° at each corner. The overlap starts {{n(min(p['overlap_starts_m_from_lidar'] for p in cov['azimuth']['pairs'] if p['kind'] == 'camera'), 1)}} to {{n(max(p['overlap_starts_m_from_lidar'] for p in cov['azimuth']['pairs'] if p['kind'] == 'camera'), 1)}} m from the lidar axis, so there is no gap between two cameras outside the car.
- The front radar overlaps each front corner radar by {{n(cov['azimuth']['pairs'][RR[0]]['overlap_deg'])}}°. The corner radars overlap by {{n(cov['azimuth']['pairs'][RR[1]]['overlap_deg'])}}°.
- The roof takes {{n(cov['lidar_lower_limit']['Hatchback']['points_lost_pct'])}} to {{n(cov['lidar_lower_limit']['SUV']['points_lost_pct'])}} % of the lidar points on hatchback and SUV and {{n(cov['lidar_lower_limit']['Van']['points_lost_pct'])}} % on the van.

### Limits of the model

- Hatchback and van are generic shapes with assumed sizes: {{n(cars['Hatchback']['length'], 2)}} m long and {{n(cars['Hatchback']['roof_z'], 2)}} m high, {{n(cars['Van']['length'], 2)}} m and {{n(cars['Van']['roof_z'], 2)}} m. The crossbars are {{n(cov['assumptions']['bar_over_roof_m'] * 1e3)}} mm above the roof in all cases.
- The roofs are flat. If the SUV roof falls 40 mm to its rear edge, the lidar sees the road from {{n(near['SUV'][DROP]['lidar']['rear']['ground_m'], 1)}} m behind the car instead of {{n(near['SUV'][POD]['lidar']['rear']['ground_m'], 1)}} m. A van with a level roof gets no such gain.
- Hooks, levers, dome and windows are not in the model. Rails, clamps, crossbars and the body of the pod are.
- Mirrors, a roof aerial and roof boxes are missing. Anything on the roof higher than the crossbars costs view.
- The distances over the roof edge agree with a calculation by hand within {{n(cov['check_roof_edge']['largest_difference_m'] * 1e3)}} mm.

## 2. Range and speed

![Pixels and lidar points on a pedestrian over distance](figures/detection_range.png)

{{t_pixels()}}

A detection needs 40 pixels of height or 10 lidar points, both assumed. The person is 1.7 x 0.5 m, the car 1.5 m high. The lidar has a range of 90 m on a 10 % target, and a person at that distance gets {{n(cov['lidar_points']['modes']['2048x10']['per_scan']['90'])}} points.

Beside the car only the wide cameras and the lidar work, so a person is found up to {{n(cov['pixels']['118']['ped_range_m'])}} and {{n(cov['lidar_points']['modes']['2048x10']['range_for_detect_scan_m'])}} m. A car at 100 km/h covers the camera distance in {{n(cov['pixels']['118']['ped_range_m'] / (100 / 3.6), 1)}} s. At a junction with fast cross traffic the corner radars have to do the work.

Highest speed (km/h) at which the car stops within the free distance:

{{t_speed()}}

Braking is {{cov['assumptions']['decel']['dry']}} m/s² dry and {{cov['assumptions']['decel']['wet']}} m/s² wet. The system reacts in {{cov['assumptions']['t_system_s']}} s with brake build-up, the safety driver in {{cov['assumptions']['t_driver_s']}} s. All four are assumed. The speeds are rounded down to 5 km/h.

**Speed advice for tests with a safety driver: {{n(adv['Pedestrian, lidar']['wet_driver_kmh'] // 5 * 5)}} km/h where people can step on the road.** Up to {{n(adv['Pedestrian, long range camera C1']['wet_driver_kmh'] // 5 * 5)}} km/h is possible if the long range camera is trusted alone.

## 3. Data

Script: [data.py](data.py).

{{t_data()}}

![Load of the CSI-2 lanes and the CAN buses](figures/data_csi_can.png)

- **Two cameras per CSI-2 port is right.** Three would take {{n(dat['camera']['csi_what_if']['3 cameras on one port']['load_pct_at_1p5'])}} % of 1.5 Gbit/s per lane, the highest rate users report as working. Board B uses one port for C4 and C5, the other one is free.
- **Radar.** Classic CAN at 500 kbit/s carries {{n(dat['can']['targets_at_70pct_load'][CL])}} targets per cycle at most. The sizes used are 16 bytes per target and a 55 ms cycle, both assumed.
- **Uplink.** Raw YUV422 from all cameras leaves {{n(100 - dat['uplink_10g']['raw_yuv422_load_pct'])}} % of the 10 Gbit/s link. ROS 2 message overhead can use that up. Send NV12 or fewer frames.
- **Recording.** The lidar uses {{n(dat['lidar']['2048x10']['mbps_single_return'])}} Mbit/s, the cameras {{n(dat['camera']['total_gbps_yuv422'], 1)}} Gbit/s. A 4 TB drive holds {{n(dat['recording']['all raw, YUV422']['hours_on_4tb'], 1)}} h of raw data or {{n(dat['recording']['H.265 training quality']['hours_on_4tb'])}} h with H.265 at 0.25 bit per pixel (assumed). The drive in the [parts list](../bom/README.md) has 1 TB, a quarter of that.
- **Encoder.** Six streams are {{n(dat['camera']['encoder_load_4kp60'], 2)}} times one 4K stream at 60 Hz. The T4000 has one encoder and the T5000 two. Measure the T4000 before you promise six compressed streams.

![Lidar load on RK-NET and recording time](figures/data_network_storage.png)

## 4. Power

Script: [power.py](power.py). "Worst" is the budget in the spec with all parts at full load at the same time, plus the fan inside the housing at full speed ({{n(pwr['inside_fan_w']['full'], 1)}} W, search excerpt). Its normal 50 % take {{n(pwr['inside_fan_w']['run'], 1)}} W ([cooling.md](../mechanical/pod/cooling.md)).

{{t_power()}}

![Power by group](figures/power_budget.png)

{{t_rails()}}

- **The T5000 is limited to {{n(pwr['t5000_at_100_w']['module_rail_w'])}} W** until converter U11 on RK-CAR and the 1 ms peak have been tested ([system design](../docs/system-design.md#13-limits), section 13). Its worst case is then {{n(pwr['t5000_at_100_w']['main_bus_w'])}} W on the main bus, {{n(pwr['t5000_at_100_w']['battery_w'])}} W at the pod connector and {{n(pwr['t5000_at_100_w']['current_9v5_a'])}} A at 9.5 V. The tables show the full 130 W.
- Six window heaters of 3 W are an option. They add {{n(pwr['window_heaters']['T5000']['main_bus_w'] - w5['main_bus_w'])}} W on the main bus and still fit.
- The module may draw 200 W (T4000) or 330 W (T5000) for 1 ms. The carrier input then takes {{n(pwr['module_peak']['T4000']['carrier_input_a'])}} or {{n(pwr['module_peak']['T5000']['carrier_input_a'])}} A. The hardware limit of that output is {{n(LIM[0])}} to {{n(LIM[1])}} A, and capacitors carry the bus. The simulation is in [RK-PWR](../electronics/rk-pwr/DESIGN.md).

Battery cable with two 8 AWG wires for each pole, copper at 60 °C, resistances as in the [cable design](../mechanical/cable/README.md). Its longest cable of {{n(spec['power']['battery_wiring']['max_length_m'], 1)}} m does not reach a battery in the engine bay of the reference car:

{{t_battery()}}

- The 9.5 V for full power count at the pod. With a weak battery the control software should lower the module power before the voltage gets there.
- With the pod off and firmware that uses the stop mode, the battery loses {{n(pwr['standby']['pod off, calculated']['ma'], 1)}} mA. At that current 12 Ah last {{n(pwr['standby']['pod off, calculated']['days'])}} days, and the car itself ({{pwr['assumptions']['car_own_drain_ma']}} mA assumed) empties the battery first.
- With the engine off, 12 Ah of a 60 Ah battery run a T5000 for {{n(pwr['engine_off_minutes']['T5000']['typical'])}} minutes at typical load.

## 5. Heat and strength

Both were calculated for the pod in the CAD folder. This table only shows the main results.

| Result | Value | Source |
| --- | --- | --- |
| Module plate at 50 °C and full sun, car standing, T4000 / T5000 at 130 W | {{n(E['standing in the sun']['T4000']['ttp_c'])}} / {{n(E['standing in the sun']['T5000']['ttp_c'])}} °C, limit {{spec['compute']['T4000']['ttp_max_c']}} / {{spec['compute']['T5000']['ttp_max_c']}} °C, error about 4 K | [cooling.md](../mechanical/pod/cooling.md) |
| Highest ambient for full power, T4000 / T5000 at 100 W | {{n(M['ambient'][0])}} / {{n(M['ambient'][1])}} °C. RK-CAR sets it, not the plate | [cooling.md](../mechanical/pod/cooling.md) |
| One main fan stopped, T4000 / T5000 | the module goes down to {{n(FAN1_SET['T4000'])}} / {{n(pwr['t5000_at_100_w']['module_rail_w'])}} W, later {{n(FAN1_SET['T5000'])}} W for the T5000. The plate reaches its limit at {{n(FAN1['T4000']['module_w_at_limit'])}} / {{n(FAN1['T5000']['module_w_at_limit'])}} W (50 °C) | [cooling.md](../mechanical/pod/cooling.md) |
| Highest pull in driving at one hook / one lever | {{n(HOOK_N)}} / {{n(LEVER_N)}} N | [strength.md](../mechanical/pod/strength.md) |
| First mode on crossbars {{spec['crossbars']['spread_min']}} to {{spec['crossbars']['spread_max']}} mm apart | {{n(RAIL_HZ[0])}} to {{n(RAIL_HZ[1])}} Hz | [strength.md](../mechanical/pod/strength.md) |
| Crash with 15 g, clamps against sliding on the crossbars | safety {{n(SLIP['4 Nm'], 1)}} at 4 Nm, {{n(SLIP['6 Nm'], 1)}} at 6 Nm | [strength.md](../mechanical/pod/strength.md) |

## 6. Timing

Script: [timing.py](timing.py). All sensors get their time from the PPS pulse of the GNSS receiver on RK-NAV. The sum adds all peak errors, which is the cautious way.

{{t_time()}}

![Error budget of each time chain](figures/timing_budget.png)

- **Camera.** The time stamp belongs to the trigger edge. The middle of the exposure moves by up to {{n(ti['rolling_shutter']['midpoint_shift_ms'], 1)}} ms with the exposure time, or {{n(ti['rolling_shutter']['midpoint_shift_travel_m'], 1)}} m at 130 km/h. Software must read the exposure time of each frame and correct for it. The sensor also reads its rows over {{n(ti['rolling_shutter']['readout_ms'])}} ms.
- **Radar.** Its chain is made of estimates, because no public figure gives the delay in the sensor. Measure it, or raise the limit in the spec to 10 ms. An error of {{n(ti['budget']['radar']['sum_us'] / 1e3, 1)}} ms is {{n(ti['spatial']['radar result']['along_mm'])}} mm of travel at 130 km/h.
- **IMU.** The filter in the sensor delays the data by about 1 ms (assumed). The delay is constant and must be corrected.
- **Network.** The PTP value needs the transparent clock of the switch on RK-NET. Without it one full frame ahead of a sync message costs {{n(ti['ptp_without_transparent_clock_us'])}} µs, more than the whole lidar budget.
- **Without GNSS** the timer on RK-NAV runs on. The lidar limit is reached after {{n(ti['holdover_s']['crystal on RK-NAV, 0.5 ppm/K']['lidar'])}} s and the camera limit after {{n(ti['holdover_s']['crystal on RK-NAV, 0.5 ppm/K']['camera'])}} s, at 0.5 ppm/K and 0.5 K per minute (assumed). All sensors drift together, so fusion still works.
- **Lidar and cameras.** The lidar turns 10 times per second, the cameras fire 30 times. If the beam points forward at a trigger, it passes the side cameras {{n(ti['lidar_phase']['misfit_ms_beam_forward_at_trigger']['C2'], 1)}} ms and the rear cameras {{n(ti['lidar_phase']['misfit_ms_beam_forward_at_trigger']['C4'], 1)}} ms away from the nearest trigger. Correct lidar points for the motion of the car.

### Age of the data

![Age of the data when the message is published](figures/timing_latency.png)

{{t_latency()}}

With perception, planning and brake build-up the whole chain takes {{n(ti['reaction_chain']['typical_ms'] / 1e3, 1)}} s, {{n(ti['reaction_chain']['worst_ms'] / 1e3, 1)}} s at worst. Section 2 uses 1.0 s.

## 7. Calibration and position

Script: [calibration.py](calibration.py). The design poses of all sensors are in [rk1.urdf](../software/rk1.urdf). They are not a calibration.

### Heading

![Heading error over speed, and drift without GNSS](figures/calibration_gnss.png)

- The spec gives {{n(cal['gnss']['heading_rms_deg'], 2)}}° rms, scaled from a value for 1 m antenna distance. At 100 m this is {{n(cal['gnss']['lateral_error_m']['100'], 1)}} m to the side. This holds for open sky.
- **The lidar stands between the antennas.** It hides {{n(M['sky'][0])}} % of the sky above 10° from each of them, up to {{n(M['sky'][1])}}° elevation ([CAD](../mechanical/README.md)). The heading needs satellites that both antennas see, so it loses about {{n(cal['sky']['hidden_for_heading_pct'])}} % of the sky (calculated here, lidar and plate as cylinders). Reflections at the lidar come on top. Measure the heading first on a prototype, with the lidar in place.
- An error of 1 mm in the antenna position turns the heading by {{n(cal['gnss']['antenna_1mm_deg'], 2)}}°.
- **Use the direction of travel above {{n(cal['gnss']['course_better_above_kmh'])}} km/h.** With a velocity error of 0.03 m/s (assumed) it gives {{n(cal['gnss']['course_rms_deg']['50'], 2)}}° at 50 km/h. The antennas are needed for standing and slow driving. {{n(cal['gnss']['distance_for_0p15deg_m'], 1)}} m of antenna distance would be needed for 0.15°, so this cannot be cured inside the pod.
- The antenna line runs along the car. It gives heading and pitch ({{n(cal['gnss']['pitch_rms_deg'], 1)}}° rms), not roll. Roll comes from the IMU.

Error to the side with gyro and wheel speed only, 1 sigma, start with 0.1° heading error:

{{t_outage()}}

### Between lidar, cameras and IMU

{{t_px()}}

The table shows how far a lidar point lands from its place in the image (1 sigma).

- **As assembled the sensors do not fit together.** The optical axis of a camera may be {{cal['assumptions']['camera_axis_deg']}}° off its housing (assumed), and this decides the result. The mechanical parts add {{n(max(cal['tolerance']['lidar_part']['angle_1s_deg']), 2)}}° on the lidar side. Calibrate each pod with targets.
- **Calibrated** means 0.05° and 5 mm, a good result with targets (assumed).
- **Pod warm.** Lid and floor do not have the same temperature, which bends the body. With a running fan the floor is {{n(GRAD, 0)}} K warmer at most ([cooling.json](../mechanical/pod/cooling.json)). For 20 K, taken high on purpose, the cameras turn by {{n(cal['drift']['body_bend_deg'], 2)}}° against the lidar. That is as large as the calibration error itself. Calibrate with the pod warm.
- **Pod taken off and put back.** The sensors keep their places to each other. The pod can sit up to {{n(cal['remount']['yaw_deg'], 1)}}° differently on the car, if the front lugs sit up to {{cal['assumptions']['seat_mm']}} mm unevenly on their stops, to either side (assumed). Check the heading of the pod against the direction of travel after each mounting.
- **IMU to lidar.** As assembled {{n(max(cal['tolerance']['lidar_to_imu']['angle_1s_deg']), 1)}}° (1 sigma), or {{n(cal['lidar_imu_effect_m_at_100m']['as_assembled'], 1)}} m at 100 m. The IMU sits on RK-NAV right below the lidar plate, so the distance is only {{n(spec['sensors']['lidar']['units'][0]['pos'][2] - spec['sensors']['imu']['pos'][2])}} mm.

## 8. Requirements

"Met" means that a calculation shows it. No test was done.

{{compliance()}}

## 9. Open points

| Point | What to do |
| --- | --- |
| Blind zone near the car | Put a limit for each class of car into the spec, and decide whether the pod gets an outside connector for two more cameras |
| Rails in the views of C0, C4 and R0 | No limit is set. Mask them in the images and ask the radar maker what metal at the edge of the view of R0 does |
| Radar time stamps | Ask the maker for the delay, or measure it with a moving target |
| Radar target list on CAN FD | Get it in writing. Keep 100BASE-T1 as the second path |
| Heading with {{n(cal['gnss']['antenna_distance_m'] * 1e3)}} mm antenna distance and the lidar in between | Test on a roof before any function depends on it |
| Glass windows in front of the wide lenses | Reflections and the loss at the edge of the image were not calculated. The lens is not chosen, its pupil may sit 5 mm behind its front at most ([mechanical](../mechanical/README.md)) |

## Rebuild

```
python analysis/run_all.py              all scripts, about 3 minutes, up to 7 on a busy machine
python analysis/run_all.py power report  one script, then this page
```

Needs Python 3.9 with numpy, scipy, matplotlib and PyYAML. The scripts write `results/*.json` and `figures/*.png`. `report.py` fills this page from `README.template.md`. Change the template, not this file.
