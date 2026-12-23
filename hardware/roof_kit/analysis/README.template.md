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
| 1 | Set `mast.height_z` to [150, 313] and state the bridge plate over the fins | A mast on the lid at 94 mm blocks the middle of the heat sink. The plate limit is then missed by {{n(-th['variants'][MASTK]['T4000']['margin_k'], 1)}} K (T4000) and {{n(-th['variants'][MASTK]['T5000']['margin_k'], 1)}} K (T5000) at 50 °C. The CAD already uses a bridge. |
| 2 | Add a limit of 70 °C for the air inside the box. Add a small internal fan and gap pads on the hot parts. Specify an industrial grade SSD | The closed box reaches {{n(now[BOTH]['T4000']['box_air_c'])}} and {{n(now[BOTH]['T5000']['box_air_c'])}} °C at 50 °C ambient. |
| 3 | Use 40 x 60 x 3 longerons, or limit the crossbar spread to {{n(st['widest_spread_for_first_mode_mm'][SPECT] // 10 * 10)}} mm | With 40 x 40 x 3 the first mode is {{n(f1(f'{SPECT}, 30 kg, spread 940'))}} Hz at 940 mm spread. The spec asks for 60 Hz. |
| 4 | State where the 9.5 V limit is measured: at the kit terminals, not at the battery. Or let the converter deliver full power from 8.5 V | The 5 m cable drops {{n(pwr['current']['T5000']['worst']['9.5']['8 AWG']['drop_v'], 2)}} V at 9.5 V. |
| 5 | For T5000 use 6 AWG or two 10 AWG wires per pole and a 50 A fuse. Check the connector | {{n(pwr['current']['T5000']['worst']['9.5']['8 AWG']['current_a'], 1)}} A is {{n(pwr['fuse']['T5000, 8 AWG']['share_of_rating_pct'])}} % of the 40 A fuse. DTP contacts take 10 to 14 AWG (excerpt), so 8 AWG does not fit without a splice. |
| 6 | Add a requirement for the 1 ms module peak: capacitance at the module and on the 23.5 V bus, and a current limit that waits longer than 1 ms | The 9.5 A rail cannot carry 200 or 330 W. The energy must come from capacitors. |
| 7 | Do not allow the near-field lidar pair together with T5000 at 130 W, or raise the bus rating to 330 W | The bus would carry {{n(rails5['main bus with two OS0-32 added']['value'])}} W of 300 W. |
| 8 | Add the window heaters to `budget_w` ({{n(pwr['window_heaters']['total_w'])}} W estimate) and give them a connector and a switch. Add an efficiency for the converters of RK-NET, RK-NAV and the drive | They are in the enclosure section but not in the power section. |
| 9 | Confirm with the radar vendor that the target list is available on CAN FD. Keep 100BASE-T1 as the second path | Classic CAN at 500 kbit/s cannot carry more than {{n(dat['can']['targets_at_70pct_load']['classic 500 kbit/s'])}} targets per cycle. One datasheet excerpt says that the 169 has no CAN FD target output yet. |
| 10 | Define the camera time budget at the trigger edge. Require the exposure time in the metadata of each frame. Add an IMU budget of 100 µs and a hold-over requirement | The middle of the exposure moves by up to {{n(ti['rolling_shutter']['midpoint_shift_ms'], 1)}} ms. That is 100 times the budget. |
| 11 | Set the default lidar mode to 2,048 x 10 Hz | A pedestrian gets 10 points at {{n(cov['lidar_points']['modes']['2048x10']['range_for_detect_scan_m'])}} m instead of {{n(cov['lidar_points']['modes']['1024x10']['range_for_detect_scan_m'])}} m. The largest profile at 2,048 x 20 Hz does not fit in 1 Gbit/s. |
| 12 | Add speed limits for operation to the spec, see the speed advice table | The sensors see far enough for 130 km/h only on a dry road, and only for a car ahead or a target the tele camera can classify. |
| 13 | Apply the random vibration and shock levels to the compute box, the mast and the sensors. Test the whole kit on crossbars to ISO 11154, the standard for roof load carriers | The whole kit would load the bars with {{n(dyn['kit on its crossbars']['total_force_3s_n'] / 1e3, 1)}} kN in vibration and {{n(dyn['kit on its crossbars']['total_force_shock_n'] / 1e3)}} kN in shock. The bars are rated 65 kg. |
| 14 | Specify the tether: 6 mm steel rope, or 4 mm with 20 mm slack at most | 4 mm rope with 100 mm slack has a safety of {{n(st['tether']['ropes']['4 mm steel rope']['safety_at_100mm'], 1)}}. |
| 15 | Heat sink: 8 mm lid under 38 mm fins, phase change pad, duct cover 1 mm above the fins or less, back-draught flap on each fan | Adds {{n(rec[BOTH]['T4000']['margin_k'] - now[BOTH]['T4000']['margin_k'], 1)}} to {{n(rec[ONE]['T5000']['margin_k'] - now[ONE]['T5000']['margin_k'], 1)}} K. The target is already met without it. |
| 16 | Use one value for the GNSS baseline | The spec has 1.00 m, the CAD has 0.94 m. |

## Requirements compliance

"Met" means that a calculation in this folder shows it. It does not mean that a test was done.

{{compliance()}}

## 1. Field of view and ground coverage

Script: `coverage.py`.

### Method

The car is a set of convex boxes: body, hood, windshield, roof and rear glass, with the sizes of the reference vehicle. The kit skin is a second body. A ray from each sensor to each point of a 50 mm ground grid is seen when it lies in the field of view and does not hit the car or the kit. The same test runs at 0.5 and 1.0 m above the ground for low objects.

```
pixels on target     px = size / distance x pixels per radian
points on target     N = (width / (distance x azimuth step)) x (height / (distance x beam step))
stopping distance    s = v t + v² / (2 a)
```

Assumptions: 40 px for a detection and 10 lidar points for a detection, deceleration {{cov['assumptions']['decel']['dry']}} m/s² dry and {{cov['assumptions']['decel']['wet']}} m/s² wet, reaction {{cov['assumptions']['t_system_s']}} s for the system with brake build-up and {{cov['assumptions']['t_driver_s']}} s for a safety driver.

### Results near the car

![Near field coverage from above](figures/coverage_near_field.png)

{{t_ground()}}

![Side view with the lower limits](figures/side_view.png)

The table counts bare ground. Things that stand up are seen earlier. For the top of a 1.0 m tall object, {{n(cov['near_field']['object_1.0m']['all']['unseen_pct_within_5m'], 1)}} % of the area within 5 m is unseen by all sensors together.

- The lidar alone does not see the ground within {{n(cov['near_field']['ground']['lidar']['first_seen_left_m'], 1)}} m of the doors. The near-field pair closes this gap to {{n(cov['near_field']['ground']['lidar_plus_near_pair']['first_seen_left_m'], 2)}} m.
- The cameras see no ground behind the car for {{n(cov['near_field']['ground']['camera']['first_seen_rear_m'], 1)}} m, because the rear camera is a tele camera and the roof hides the area below it. A wide camera on the tailgate cures this. A wide camera at the rear of the kit does not: it starts at {{n(cov['near_field']['ground']['camera_plus_rear_wide_on_kit']['first_seen_rear_m'], 1)}} m.
- The radars see the ground from {{n(cov['near_field']['ground']['radar']['first_seen_front_m'], 1)}} m. In the ultra-short range mode of the corner radars this improves to {{n(cov['radar_ultra_short_mode']['ground']['first_seen_front_m'], 1)}} m in front.
- The kit is not a parking sensor. Do not use it for driving off without a person who watches the area around the car.

![Lowest free lidar beam over azimuth](figures/lidar_lower_limit.png)

The lowest lidar beam is at {{n(cov['lidar_lower_limit']['lower_edge_deg'])}} deg. The rear edge of the roof cuts it at {{n(cov['lidar_lower_limit']['rear_roof_edge_deg'], 1)}} deg, and the corners of the kit skin at {{n(cov['lidar_lower_limit']['worst_deg'], 1)}} deg. In the worst direction {{n(cov['lidar_lower_limit']['beams_lost_worst'], 1)}} of 128 beams are lost, over all directions {{n(cov['lidar_lower_limit']['points_lost_pct'], 1)}} % of the points. The lidar would have to stand {{n(cov['lidar_lower_limit']['lidar_raise_needed_to_clear_skin_mm'])}} mm higher to clear the skin. That is not worth it. Mask the affected beams in the driver.

### Results far from the car

![Far field coverage from above](figures/coverage_far_field.png)

![Azimuth coverage of cameras and radars](figures/azimuth_overlap.png)

{{t_overlap()}}

Every direction has at least one camera and one radar. Two or more cameras cover {{n(cov['azimuth']['camera_two_or_more_pct'])}} % of the circle, two or more radars {{n(cov['azimuth']['radar_two_or_more_pct'])}} %. The loss of one side camera or one corner radar opens a gap.

![Pixels on target](figures/camera_pixels.png)

Pedestrian height and car width in pixels:

{{t_pixels()}}

![Lidar points on a pedestrian](figures/lidar_points.png)

{{t_points()}}

At 90 m only {{n(cov['lidar_points']['rows_on_pedestrian_at_90m'], 1)}} beams hit a pedestrian. The column setting helps, the number of beams does not change.

### Stopping distance and speed advice

![Stopping distance and detection range](figures/stopping_distance.png)

{{t_stop()}}

{{t_speed()}}

The free distance is measured from the front bumper, so the sensor position is taken off the range.

- At 130 km/h the car needs {{n(cov['stopping']['distance_m']['130']['dry_system'])}} m on a dry road and {{n(cov['stopping']['distance_m']['130']['wet_system'])}} m on a wet road.
- 130 km/h is possible on a dry road when the front tele camera finds the target. It is not possible on a wet road.
- A pedestrian that only the lidar can find limits the speed to {{n(cov['stopping']['speed_advice']['pedestrian, lidar 2,048 columns']['dry_system_kmh'] // 1)}} km/h dry and {{n(cov['stopping']['speed_advice']['pedestrian, lidar 2,048 columns']['wet_system_kmh'] // 1)}} km/h wet, for example at night. The OS1 Max option would raise the range limit of 90 m to 200 m, but not the number of points.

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

{{t_csi()}}

Each camera makes {{n(dat['camera']['gbps_each_yuv422'], 2)}} Gbit/s, all seven {{n(dat['camera']['total_gbps_yuv422'], 1)}} Gbit/s in YUV422 and {{n(dat['camera']['total_gbps_nv12'], 1)}} Gbit/s in NV12. The GMSL2 link of 3 Gbit/s is {{n(dat['camera']['gmsl_3g_load_pct'])}} % full. User reports in the research notes say that 1.5 Gbit/s per lane is the highest rate that works on this module today. Two cameras per port stay clear of that limit, four do not.

All cameras together are {{n(dat['camera']['encoder_load_4kp60'], 2)}} times one 4K60 video stream. T4000 has one hardware encoder, T5000 has two (excerpt). The excerpts disagree on the encoder throughput, so measure it before you promise seven compressed streams on T4000.

### Lidar, radar and the RK-NET uplink

{{t_lidar_rate()}}

![RK-NET uplink and recording time](figures/data_network_storage.png)

{{t_uplink()}}

CAN load per radar with {{dat['can']['target_bytes']}} bytes per target and a list every {{n(dat['can']['cycle_s'] * 1e3)}} ms (assumed: two 8 byte words per target, the longest list is 255):

{{t_can()}}

Classic CAN fails for normal traffic scenes. CAN FD at 2 Mbit/s is enough. All five radars make {{n(dat['can']['frames_per_s_five_radars'])}} frames per second and {{n(dat['can']['spi_mbps_five_radars'], 1)}} Mbit/s on the SPI buses, which is a real interrupt load. Use the FIFO of the CAN controllers. The CAN FD output of the target list is an open question to the vendor, see recommendation 9.

### PCIe lanes

{{t_pcie()}}

The plan needs {{dat['pcie']['total']}} lanes and uses no lane that only T5000 has. T4000 has {{dat['pcie']['mgbe']['T4000']}} of the 10 Gbit/s Ethernet ports, T5000 has {{dat['pcie']['mgbe']['T5000']}}, and the design uses {{dat['pcie']['mgbe_used']}}.

### Recording

{{t_record()}}

Raw recording fills the drive in less than an hour. Use it for short scenes. H.265 at 0.10 to 0.25 bit per pixel (assumed) gives a full day of driving. Raw YUV422 needs {{n(dat['uplink_10g']['raw_yuv422_load_pct'])}} % of the 10 Gbit/s uplink and does not fit. NV12 needs {{n(dat['uplink_10g']['raw_nv12_load_pct'])}} %.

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

{{t_budget()}}

{{t_rails()}}

The margin on the main bus is thin: T5000 leaves {{n(300 - rails5['main bus, 300 W']['value'])}} W on the 300 W bus. Window heaters at 3 W each would take {{n(pwr['window_heaters']['total_w'])}} W of it.

### Cable, fuse and current

![Current and voltage drop](figures/power_cable.png)

{{t_current()}}

The usual rule is that a fuse carries 80 % of its rating for a long time. T5000 with 8 AWG is just above. A larger fuse needs a cable that it protects.

### Short module peaks

{{t_peak()}}

The module may draw its peak for 1 ms. T4000 at 200 W needs more current than its input limit of 11.5 A (excerpt) allows at 15.9 V, so the peak would be cut or the rail must be set above {{n(pwr['module_peak']['T4000']['lowest_rail_v_for_peak'], 1)}} V. Read the module design guide before the module rail is frozen.

### Standby and the battery

![Days until the battery has lost 20 percent](figures/power_standby.png)

At 5 mA a 60 Ah battery loses 20 % in {{n(pwr['standby_days']['kit at 5 mA'])}} days. The car itself draws about 30 mA (assumed), and both together give {{n(pwr['standby_days']['kit at 5 mA and car at 30 mA'])}} days. If the supervisor and the cabin unit stay awake at 2 W, it is {{n(pwr['standby_days']['supervisor and cabin left on at 2 W'], 1)}} days. The supervisor must sleep. With the engine off and the kit running, 12 Ah last {{n(pwr['engine_off_minutes']['T4000']['typical'])}} minutes (T4000, typical) or {{n(pwr['engine_off_minutes']['T5000']['worst'])}} minutes (T5000, worst case).

Limits of the model: constant efficiency at all loads, no inrush, no ageing of the battery.

## 4. Heat

Script: `thermal.py`.

### Answer first

The 50 °C target **is met** for both modules with two fans, with one failed fan, with a dirty intake mesh, and with the fans off above {{n(max(x['T5000'] for x in [th['speed_needed_fans_off_kmh']['0.1']]))}} km/h (T5000, careful assumption). It **is not met** in two cases:

1. Fans off and the car standing. The highest ambient is then {{n(now[OFF]['T4000']['ambient_at_limit_c'])}} °C for T4000 and {{n(now[OFF]['T5000']['ambient_at_limit_c'])}} °C for T5000. After both fans stop at 50 °C, the plate reaches its limit in about {{n(th['seconds_to_limit_after_fan_stop']['T4000'])}} s and {{n(th['seconds_to_limit_after_fan_stop']['T5000'])}} s. Firmware must watch both tachometers and cut the module power to {{n(now[OFF]['T4000']['max_module_w_at_ambient'])}} and {{n(now[OFF]['T5000']['max_module_w_at_ambient'])}} W.
2. The air inside the closed box reaches {{n(now[BOTH]['T4000']['box_air_c'])}} and {{n(now[BOTH]['T5000']['box_air_c'])}} °C. The module does not mind, but a normal SSD is limited to 70 °C.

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
| Aluminium | {{n(th['assumptions']['aluminium_w_per_mk'])}} W/mK, 6061-T6, one part with the lid | CAD. The spec has 6063-T5, 201 W/mK |
| Joint | 0.6 mm gel at 7.5 W/mK, 8.65 mm pedestal | CAD |
| Fans | two Sanyo Denki 9WPA0824P4G001 in front of the fins: 139 m³/h free flow and 210 Pa each | CAD and excerpt. The shape of the curve is assumed |
| Duct loss | K = {{n(th['assumptions']['k_duct'])}}, fouled mesh K = {{n(th['assumptions']['k_duct_fouled'])}}, stopped rotor K = {{n(th['assumptions']['k_rotor'])}} | assumed |
| Duct cover | 1 mm above the fins | CAD |
| Air at the intake | +2 K from the warm skin, 5 % recirculation, plus the heat of the fans | assumed |
| Heat in the box | {{n(th['assumptions']['box_heat_w']['T4000'])}} W (T4000) and {{n(th['assumptions']['box_heat_w']['T5000'])}} W (T5000) from boards and losses | `power.py` |
| Skin | absorbs 30 % of the sun when new, 60 % when aged | assumed |

### Results of the current design

![Fan curve and system curve](figures/thermal_fan_curve.png)

{{t_thermal(now)}}

The resistance from the plate to the ambient air is {{n(now[BOTH]['T4000']['r_ttp_to_ambient'], 3)}} C/W for T4000 (target 0.28) and {{n(now[BOTH]['T5000']['r_ttp_to_ambient'], 3)}} C/W for T5000 (target 0.20).

![Highest ambient per case](figures/thermal_cases.png)

![Plate temperature over ambient](figures/thermal_ttp_vs_ambient.png)

![Temperature of the sink base](figures/thermal_base_map.png)

### What changes the result

{{t_variants()}}

![Fin geometry and box air](figures/thermal_sweep_box.png)

The mast on the lid is the only change that breaks the target. The choice of the fan matters by less than 2 K.

### Results with the recommended values

8 mm lid under 38 mm fins, phase change pad at 0.30 C cm²/W, gap pads from the hot parts to the walls, and an internal fan that moves the box air:

{{t_thermal(rec)}}

The box air falls to {{n(rec[BOTH]['T4000']['box_air_c'])}} and {{n(rec[BOTH]['T5000']['box_air_c'])}} °C. The case with the fans off and the car standing still fails. No sink of this size can hold 90 or 130 W without air flow.

### Other temperatures

- Mast with RK-NAV: {{n(th['mast_c']['standing'])}} °C standing in the sun, {{n(th['mast_c']['driving'])}} °C driving. Use parts rated 85 °C or more on RK-NAV.
- Kit off, parked in the sun at 50 °C: skin {{n(th['hot_soak']['new white skin']['skin_c'])}} °C, cavity {{n(th['hot_soak']['new white skin']['cavity_c'])}} °C. With an aged skin {{n(th['hot_soak']['aged or dirty skin']['skin_c'])}} and {{n(th['hot_soak']['aged or dirty skin']['cavity_c'])}} °C.
- The fans push from the front, so their own heat enters the fins. This costs less than 0.5 K.

Checks: the base grid refined by two changes the peak by {{n(100 * abs(th['checks']['max_ttp_fine_c_per_w'] / th['checks']['max_ttp_coarse_c_per_w'] - 1), 1)}} %. The mean rise is {{n(th['checks']['mean_rise_c_per_w'], 4)}} C/W against {{n(th['checks']['mean_rise_from_effectiveness_c_per_w'], 4)}} C/W from the effectiveness formula.

Limits of the model: the flow into the fins is even, contact pressure is even, and the module is one uniform source. Expect ±3 K on the plate and ±8 K on the box air. The natural convection value is taken from one catalogue profile and scaled. A flow test of the duct and a heater test of the lid come first in the prototype plan.

## 5. Structure

Script: `structure.py`.

### Method

The frame, the mast, the crossbars and the box carrier are three-dimensional beams with 12 degrees of freedom per element. The compute box is a rigid mass on its four brackets. The bridge plate under the mast is a grillage of beams on four posts. The total mass is 30 kg ({{m_['source']}}).

```
drag, lift          F = 0.5 rho (1.2 v)² c A         Cd {{st['assumptions']['cd']}}, CL {{st['assumptions']['cl']}}, both assumed
random vibration    g_rms = sqrt(pi/2 x f x Q x PSD(f)),  Q = {{n(st['assumptions']['q_factor'])}}
preload             F = T / (0.2 d)
tether              F² / (2 k) = F0 (slack + F / k)
```

### Wind and foot loads

![Wind loads and frame stiffness](figures/structure_wind_modes.png)

Drag is {{n(st['wind']['130']['drag_n'])}} N at 130 km/h and {{n(st['wind']['160']['drag_n'])}} N at 160 km/h. Lift is {{n(st['wind']['130']['lift_n'])}} and {{n(st['wind']['160']['lift_n'])}} N. The kit costs {{n(st['wind']['130']['power_kw'], 1)}} kW of engine power at 130 km/h. Above about {{n(130 * (25 * 9.81 / st['wind']['130']['lift_n']) ** .5)}} km/h the lift is larger than the weight of a 25 kg kit, so the bolts hold the kit down, not gravity.

{{t_feet()}}

Negative values pull the foot up. The preload is {{n(st['bolts']['preload_n'])}} N per bolt at {{n(st['bolts']['torque_nm'])}} Nm. The bolts are not the weak point. The lip of the T-slot is: with a 2 mm lip (assumed) the bending stress is {{n(st['bolts']['slot_lip_stress_mpa'])}} MPa. Use the torque that the bar maker allows, about {{n(st['bolts']['torque_for_160mpa_in_lip_nm'])}} Nm for this lip. Even then the slip safety stays above 10.

### First modes

![First mode shapes](figures/structure_mode_shapes.png)

{{t_modes()}}

The longerons bend between the crossbars, so a wide spread is the worst case. The 40 x 40 x 3 tube holds 60 Hz up to {{n(st['widest_spread_for_first_mode_mm'][SPECT])}} mm spread. The 40 x 60 x 3 tube holds it over the whole range.

On real crossbars the kit moves at {{n(st['assembly_modes']['30 kg'][0]['hz'])}} Hz (30 kg) or {{n(st['assembly_modes']['25 kg'][0]['hz'])}} Hz (25 kg). The crossbars govern this, not the frame. The requirement of 25 Hz is met down to a bar with 15,000 mm⁴.

### Mast

The first mode of the mast with the lidar is {{n(st['mast']['first_mode_hz']['bridge plate 10 mm'])}} Hz on the 10 mm bridge plate. The plate is the soft part: {{n(st['mast']['bridge_nm_per_rad']['plain'][1] / 1e3)}} kNm/rad in pitch and {{n(st['mast']['bridge_nm_per_rad']['plain'][0] / 1e3)}} kNm/rad in roll. Two ribs of 8 x 20 mm raise the mode to {{n(st['mast']['first_mode_hz']['bridge plate with two 8 x 20 mm ribs'])}} Hz. At 160 km/h with 0.8 g braking the tip moves {{n(st['mast']['static']['tip_mm'], 2)}} mm and tilts {{n(st['mast']['static']['tilt_deg'], 3)}} deg. That is far below the calibration error.

### Vibration and shock

![Response to vibration and shock](figures/structure_vibration_shock.png)

{{t_dyn()}}

The yield strength is {{n(st['assumptions']['yield_mpa']['6061-T6 parent'])}} MPa for 6061-T6. The CAD joins the frame with bolted plates. A welded frame would have {{n(st['assumptions']['yield_mpa']['6061-T6 weld zone'])}} MPa next to the weld and would fail in shock.

- Random vibration is met with a safety of {{n(dyn['frame on rigid bars, spec tube']['safety_3s'], 1)}} at 3 sigma. Fatigue of the bolted joints over 8 h per axis is not calculated.
- Shock with a safety of 3 is not met by the frame. The safety against yield is {{n(dyn['frame on rigid bars, spec tube']['safety_shock'], 1)}}. A pulse of 50 g for 6 ms is a level for small electronic units. It is much too hard for a 30 kg roof load.
- The lidar on the mast sees {{n(dyn['mast and lidar']['shock_g'])}} g in the shock pulse. Compare this with the shock rating of the lidar before the test.

### Tether and crossbars

![Tether force and crossbar stiffness](figures/structure_tether_bars.png)

{{t_tether()}}

This case assumes that all bolts are lost at 130 km/h. Slack multiplies the force. Keep it at 20 mm or less. The breaking loads are typical catalogue values from memory; take the value of the part that you buy.

30 kg use {{n(st['crossbars']['share_pct'])}} % of the 65 kg rating of the bars. The lowest roof limit of a common car in the research notes is 68 kg with the bars included (excerpt). That leaves {{n(st['crossbars']['roof_limit_kg']['68 kg roof, rack included'])}} kg next to the kit with an 8 kg rack.

Checks: a simple beam gives {{n(st['checks']['beam_mode_fe_hz'], 1)}} Hz in the model and {{n(st['checks']['beam_mode_formula_hz'], 1)}} Hz by formula, and the same sag and stress to four digits. The PSD integrates to {{n(st['checks']['psd_rms_m_s2'], 1)}} m/s² (spec 27.1). The model mass is {{n(st['checks']['kit_model_mass_kg'], 1)}} kg.

Limits of the model: joints are rigid, the drag and lift coefficients are assumed, and gusts, side wind and flutter of the skin are not included. The skin needs its own check.

## 6. Timing

Script: `timing.py`.

### Method

The chain runs from the GNSS receiver to each sensor. RK-NAV sends the PPS to the I210 network controller, which is the PTP master for the lidar. The microcontroller on RK-NAV captures the same PPS and makes the 30 Hz trigger for the cameras. The PTP messages pass the switch on RK-NET. The peaks of all steps are added, which is careful. The root sum square is given for comparison.

{{t_time_sum()}}

![Time error budget](figures/timing_budget.png)

{{t_time()}}

The lidar budget holds only when the switch runs as a transparent or boundary clock. Without it, one full frame of other traffic delays a PTP message by {{n(ti['ptp_without_transparent_clock_us'], 1)}} µs, which is more than the whole budget.

The radar rows are estimates without vendor data. Mount a corner reflector on a moving rail, or compare the radar range rate with the wheel speed, and measure the delay before you use the radar for fusion.

### Making the trigger

![Error of the camera trigger edge](figures/timing_fsync.png)

The timer runs at {{n(ti['assumptions']['timer_hz'] / 1e6)}} MHz, so one step is {{n(ti['fsync']['tick_ns'], 1)}} ns. One frame is {{n(ti['assumptions']['timer_hz'] / 30, 2)}} steps. That is not a whole number, so the firmware must round every edge from the PPS and not reload a fixed count. Without a rate correction the 10 ppm crystal lets the trigger drift by {{n(ti['fsync']['uncorrected_peak_us'], 1)}} µs before the next PPS. With the rate from the last PPS intervals the error is {{n(ti['fsync']['corrected_rms_ns'])}} ns rms. The simulation includes 20 ns rms of PPS noise and a warm-up drift of 0.05 ppm/s. RK-NAV feeds the trigger back to an event input of the GNSS receiver, so the real error can be logged.

### Rolling shutter and exposure

The camera reads its rows one after the other. The last row is {{n(ti['rolling_shutter']['readout_ms'])}} ms later than the first (line time of {{ti['rolling_shutter']['line_us']}} µs assumed). At 130 km/h the car moves {{n(ti['rolling_shutter']['travel_m_at_130'], 2)}} m in this time. Correct every image row, or every detection by its row. The middle of the exposure moves by up to {{n(ti['rolling_shutter']['midpoint_shift_ms'], 1)}} ms with the exposure time. Read the exposure time of each frame.

The lidar turns at 10 Hz and locks its angle to {{ti['lidar_phase']['lock_error_deg']}} deg, which is {{n(ti['lidar_phase']['lock_error_us'])}} µs. Set the phase so that the beam points forward {{n(ti['lidar_phase']['phase_for_mid_readout_deg'])}} deg after the trigger. Then the beam and the middle row of the front cameras meet. The cameras at the side and rear still differ by up to {{n(ti['lidar_phase']['worst_possible_ms'], 1)}} ms, which is {{n(ti['lidar_phase']['worst_travel_m'], 1)}} m at 130 km/h. Motion correction with the IMU is therefore needed in all cases.

### Error in space

{{t_spatial()}}

### Latency

![Age of the data at the message](figures/timing_latency.png)

{{t_latency()}}

All stages are estimates except the readout, the scan and the CAN transfer. A full lidar turn is the oldest data. Slices of 36 deg cut the age to {{n(ti['latency']['Lidar, 36 deg slices']['typical_ms'])}} ms.

From the event to the brake pressure the whole chain takes {{n(ti['reaction_chain']['typical_ms'])}} to {{n(ti['reaction_chain']['worst_ms'])}} ms. This includes 30 to 60 ms for perception, 20 to 50 ms for planning and 250 to 500 ms for the brake (all assumed). The coverage section uses 1.0 s, which is on the safe side.

### Without GNSS

{{table(['Clock on RK-NAV', 'Lidar limit reached (s)', 'Camera limit reached (s)', 'Radar limit reached (s)'], [[k] + [n(v[x]) for x in ('lidar', 'camera', 'radar')] for k, v in ti['holdover_s'].items()])}}

These times are against UTC, with 0.5 K per minute of temperature change (assumed). The sensors stay aligned to each other much longer, because RK-NAV sends its own PPS to the network controller when the receiver has no fix. A TCXO is a cheap improvement.

## 7. Calibration and localisation

Script: `calibration.py`.

### Lever arms

All axes are parallel to the kit frame (x forward, y left, z up). Elevation is positive when the sensor looks up.

{{t_lever()}}

An angle error of 0.1 deg at the IMU moves the position of a camera by about {{n(cal['lever_effect_of_0p1deg_mm']['C0'], 1)}} mm. The lever arms can be taken from the CAD. The angles cannot.

### GNSS heading and outage

![Heading error and drift without GNSS](figures/calibration_gnss.png)

With a baseline of {{n(cal['gnss']['baseline_m'], 2)}} m the heading error is {{n(cal['gnss']['heading_rms_deg'], 2)}} deg rms in open sky (excerpt). That is {{n(cal['gnss']['lateral_error_m']['50'], 2)}} m at 50 m and {{n(cal['gnss']['lateral_error_m']['100'], 2)}} m at 100 m. The antennas sit side by side, so the receiver gives heading and roll, not pitch. One millimetre of error in the antenna position turns the heading by {{n(cal['gnss']['antenna_1mm_deg'], 3)}} deg. This offset is constant. Remove it with a straight drive.

Lateral error without GNSS, 1 sigma, gyro and wheel speed only:

{{t_outage()}}

Lane keeping in a tunnel needs lidar or camera localisation after about 5 s at 130 km/h. The gyro bias after estimation (5 deg/h) and the start error (0.075 deg) are assumed.

### Tolerance chain

Two chains were simulated with {{n(cal['assumptions']['samples'])}} samples. Each joint has a form tolerance over its length and an even distribution. The inputs are in `calibration.py`.

| Chain | Angle, 1 sigma per axis (deg) | Angle, 95 % (deg) | Position, 1 sigma per axis (mm) | Position, 95 % (mm) |
| --- | ---: | ---: | ---: | ---: |
| Lidar to camera, as assembled | {{n(max(cal['tolerance']['lidar_to_camera']['angle_1s_deg']), 2)}} | {{n(cal['tolerance']['lidar_to_camera']['angle_total_95_deg'], 1)}} | {{n(max(cal['tolerance']['lidar_to_camera']['pos_1s_mm']), 1)}} | {{n(cal['tolerance']['lidar_to_camera']['pos_total_95_mm'], 1)}} |
| Lidar to IMU, as assembled | {{n(max(cal['tolerance']['lidar_to_imu']['angle_1s_deg']), 2)}} | {{n(cal['tolerance']['lidar_to_imu']['angle_total_95_deg'], 1)}} | {{n(max(cal['tolerance']['lidar_to_imu']['pos_1s_mm']), 1)}} | {{n(cal['tolerance']['lidar_to_imu']['pos_total_95_mm'], 1)}} |

![Lidar points in the camera image](figures/calibration_reprojection.png)

{{t_px()}}

- The parts alone are not good enough. The tele camera would be off by {{n(cal['reprojection_px']['C1']['as assembled']['50'])}} px. Every kit needs a calibration with a target.
- "Calibrated" means 0.05 deg and 5 mm, 1 sigma (assumed, typical for a good target set-up).
- Sun on the kit undoes part of it. A difference of {{n(cal['drift']['gradient_k'])}} K between the top and the bottom of the longerons turns the front cameras by {{n(cal['drift']['longeron_bend_deg'], 2)}} deg. The whole kit grows by {{n(cal['drift']['growth_mm_full_length_for_75k'], 1)}} mm from cold to hot, which does not matter.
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
