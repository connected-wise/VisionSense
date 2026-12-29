# Software of the roof pod: how the parts work together

This page is for the person who connects the pod to an own system or brings one up. It shows which program does what, in which order, and what is still missing. The details stand in the README files, and this page links to them.

**State: nothing here has run on hardware.** No pod exists yet. The programs were built and tested on a PC, in an emulator and against simulated boards and sensors.

| Mark | Meaning |
|---|---|
| CALC | Calculated by a script of this repository |
| PC | Seen on a test PC with simulated parts |
| EX | Read in an excerpt of a document that was not opened |
| ASSUMED | A working value without a source |

Values without a mark are settings in the code. If this page and the code differ, the code counts.

| Topic | Page |
|---|---|
| ROS 2 packages, topics, services, build, tests | [software/README.md](../software/README.md) |
| Device tree, camera drivers, flashing, host services | [software/linux/README.md](../software/linux/README.md) |
| Programs of the two microcontrollers | [firmware/README.md](../firmware/README.md), [RK-PWR](../firmware/rk-pwr/README.md), [RK-NAV](../firmware/rk-nav/README.md) |
| Every message, fault bit and parameter of the boards | [PROTOCOL.md](../firmware/protocol/PROTOCOL.md) |
| Load, timing, range, calibration errors | [analysis/README.md](../analysis/README.md) |
| The hardware | [system-design.md](system-design.md) |

## 1. What runs where

```mermaid
flowchart LR
  subgraph sens["Boards and sensors"]
    NAV["RK-NAV<br/>time, PPS, trigger, GNSS, IMU"]
    CAM["6 cameras on 2 RK-CAM4"]
    RAD["5 radars"]
    LID["Lidar"]
    PWR["RK-PWR<br/>supplies, start and stop, fans, limits, motion contact"]
  end
  subgraph kern["Kernel and host services on the module"]
    VID["rk_gmsl, rk_isx031<br/>/dev/rk_cam0 to rk_cam5"]
    CAN["CAN FD ports<br/>radar0 to radar4"]
    ETH["Port sens0 with the clock of the I210<br/>rk1-ts2phc takes the PPS and the number of the second from rk_nav<br/>rk1-ptp4l gives the time to the lidar"]
    CHR["rk1-chrony<br/>system clock"]
    PD["rk1-powerd<br/>contact to RK-PWR, power mode"]
  end
  subgraph ros["ROS 2 nodes, started by rk1-ros"]
    NS["6 camera nodes, os_driver, smart_radar, radar_guard"]
    NB["rk_pwr, rk_nav"]
  end
  subgraph use["Users of the topics"]
    HM["health_monitor, heat_guard"]
    REC["recorder, writes to /data"]
    VS["bridge to VisionSense"]
  end
  NAV -- "PPS" --> ETH
  NAV -- "30 Hz trigger" --> CAM
  CAM -- "GMSL2, CSI-2" --> VID --> NS
  RAD -- "CAN FD, SPI" --> CAN --> NS
  LID <-- "UDP, PTP" --> ETH --> NS
  ETH --> CHR
  NAV -- "UART2, /dev/rk_nav" --- NB
  PWR -- "UART5" --- PD -- "/dev/rk_pwr" --- NB
  NS --> VS
  NS --> REC
  NB --> REC
  NB --> HM
```

| Place | Owner of | If it dies |
|---|---|---|
| RK-PWR | All supplies, both main fans, the motion contact | Watchdog restart. The outputs stay as they are |
| RK-NAV | Time, trigger, IMU, position | Watchdog restart. The trigger stops in between |
| Host services | Clocks, network, power mode of the module, contact to RK-PWR | systemd starts them again |
| ROS 2 nodes | Sensor data, recording, health | The launch file starts them again after 2 to 3 s |

There is one process for each camera, so one camera that hangs does not stop the others. The system is Jetson Linux R39.2 with Ubuntu 24.04 and ROS 2 Jazzy.

## 2. Start

The pod starts by itself as soon as it has a battery, also with the ignition off. The ignition counts from the first time that it was on ([rules and voltages](system-design.md#11-on-the-roof-and-how-the-supply-behaves)).

| Time | What happens |
|---|---|
| 0 | More than 9.0 V and the wish to run for 50 ms. RK-PWR starts the 23.5 V bus, which has 200 ms |
| About 10 s after the battery came | The carrier gets its supply. RK-PWR always keeps it off for 10 s before |
| 6 s later | The module has power. Lidar and radars go on, 50 ms apart |
| Not measured | The module boots. `rk1-powerd` sends STARTING once per second. RK-PWR waits 180 s for the first message, then it restarts the carrier, three times at most |
| When `rk_pwr` runs | The host says READY. Without that node `rk1-powerd` says it when the system is up, at the latest after 90 s. **Only then the cameras get power** |
| 10 s with a good PPS, or 120 s without | The time gate `rk1-time-ready` opens. PTP, `chrony` and the radar ports start behind it. So without GNSS the radars are silent for about two minutes |

The nodes start with the pod only if `/etc/rk1/host.conf` names a workspace, see [ROS nodes at the start](../software/linux/README.md#ros-nodes-at-the-start). The clocks need `rk_nav`, so set this up first. By hand:

```bash
ros2 launch rk1_bringup kit.launch.py                # the pod
ros2 launch rk1_bringup kit.launch.py sim:=true      # everything simulated, on any PC
```

`ros2 launch rk1_bringup kit.launch.py --show-args` lists the arguments.

## 3. Stop, power states and what the host must do

| When | What happens |
|---|---|
| 60 s after ignition off | RK-PWR goes to STOPPING and gives the host 60 s |
| Up to 15 s later | `rk_pwr` publishes `/rk1/power/shutdown_request`. The recorder closes its files |
| Then | `rk_pwr` writes the disks, sends SHUTDOWN to RK-PWR and runs `systemctl poweroff`. The command needs a polkit rule for this user (action `org.freedesktop.login1.power-off`), see [the rule](../software/linux/README.md#right-to-switch-off). Without it `rk1-powerd` switches the computer off 20 s later |
| 30 s after the request, if no node did it | `rk1-powerd` does the same. Its `client_grace` is 40 s, but it keeps 30 s of the 60 s for the system |
| Carrier below 0.3 A for 3 s, and 5 s more | Cameras, sensors, carrier and bus go off, 10 ms apart |
| 60 s after the request | They go off in any case |

If the ignition comes back in the first 60 s, before RK-PWR stops, nothing happens and the recording goes on. **If the ignition comes back while RK-PWR stops, the kit ends the stop, stays off for at least 10 s and starts again by itself. The recording does not go on.** Start it again by hand, or start the kit with a profile and `record_now:=true`, for example `record:=sensors record_now:=true`.

The off switch does the same as the ignition, but without the first 60 s. Wait 3 minutes before you unplug.

| State | Meaning | Host must |
|---|---|---|
| STANDBY | Off, waits for a reason to start | - |
| STARTING | Bus and carrier come up | Send HOST_STATE within 180 s |
| RUNNING | Normal | Send HOST_STATE once per second. After 3.5 s of silence the permission to move is gone, after 10 s comes the fault HOST_SILENT |
| STOPPING | Asks for the shutdown | Close files, send SHUTDOWN, power off |
| FAULT | Stopped by a fault, or locked | Look at `/rk1/faults` after the next start |
| SERVICE_HOLD | The module alone has power, for a flash. 2 h at most | Nothing. No sensor is on, motion is never permitted |

With `rk1-powerd` running, all of this is done. It owns the serial port and offers `/dev/rk_pwr` to **one** other program. A system without it is switched off and on again after 180 s ([what helps](../software/linux/README.md#work-without-the-power-service)). For a flash use the [service hold](../software/linux/README.md#flashing).

**Motion.** The contact "motion permitted" at J14 closes only if the host allows it with `/rk1/power/permit_motion`, the stop loop is closed and no fault is there. Without a stop switch it stays open. It has one channel and **is not a safety function**.

**Weak battery.** When the engine starts and the voltage falls below about 7.9 V (CALC), the bus stops and the computer restarts. The recorder loses the open file of 60 s at most.

## 4. Time

All stamps in ROS are UTC. RK-NAV, the I210 and PTP count TAI, which is 37 s ahead.

1. The GNSS receiver gives one pulse per second. RK-NAV steers its own time line with it.
2. RK-NAV makes the camera trigger from this time line: 30 Hz, 1 ms wide, in phase with the pulse. `/rk1/nav/set_trigger` changes it to 10, 15 or 20 Hz.
3. The pulse, 100 ms wide, sets the clock of the I210 on RK-NET. `ts2phc.pulsewidth` in [ts2phc-rk1.conf](../software/linux/host/root/etc/linuxptp/ts2phc-rk1.conf) must match this width. The number of the second comes from `rk_nav` on TCP 127.0.0.1:10110.
4. `ptp4l` gives this time to the lidar. The switch of RK-NET must be a transparent clock for that. `rk1-switch` sets it after each start.
5. `chrony` sets the system clock from the I210. Nothing else may set it.

The pulse also reaches GPIO57 as `/dev/pps_nav`. Only `rk1-selftest` reads it today.

| Sensor | Stamp | Error (CALC) | Limit |
|---|---|---:|---:|
| Lidar | PTP time of each packet | 1.5 µs | 10 µs |
| Camera with trigger | The edge that RK-NAV measured, not the middle of the exposure | 22 µs | 50 µs |
| Camera without trigger | Start of the frame by the capture driver | not calculated | 50 µs |
| IMU | Data ready edge, taken by the timer of RK-NAV | 15 µs | 100 µs |
| Radar | Stamp of the driver, or the arrival if that is impossible | 5.9 ms | 5 ms, **not met** |

**As delivered the cameras do not follow the trigger**, because the register document of the camera maker is missing. The launch files see that by themselves (`camera_trigger:=auto`). The stamp rules are in [software/README.md](../software/README.md#time-stamps).

| Case | What happens |
|---|---|
| GNSS lost while driving | RK-NAV goes to HOLDOVER and runs on. The lidar limit is reached after 69 s, the camera limit after 155 s (CALC). After 155 s the state is FREE_RUN. All sensors drift together, so they still fit to each other. PTP clients are not told, because `rk1-ptp-class` runs only at the start |
| No GNSS at the start | After 120 s all clocks run on the time of the computer. `/run/rk1/time` says `free`, and `stamps_are_gnss` in `/rk1/time/status` is false |
| GNSS comes late | `rk1-time-late` waits until RK-NAV was locked for 10 s and nothing records. Then all clocks make one step, which takes 15 s to 3 minutes. The recorder does not start in this time. While a recording runs, RK-NAV also holds its own first step back, so it reaches LOCKED only after the recording. `late_sync = no` in `host.conf` switches it off. [Details](../software/linux/README.md#gnss-comes-late) |
| Leap second list too old | `rk1-ts2phc` corrects the list for this start. Warnings begin 180 days before its end. Update the package `tzdata` |
| New leap second | Update `tzdata` and change 37 to the new value in five files: [ouster.yaml](../software/ros2/rk1_bringup/config/ouster.yaml), [rk1_hw.yaml](../software/ros2/rk1_hw/config/rk1_hw.yaml), [ptp4l-rk1.conf](../software/linux/host/root/etc/linuxptp/ptp4l-rk1.conf), [rk1-ptp-class](../software/linux/host/root/usr/lib/rk1/rk1-ptp-class) and [rk1-time-ready](../software/linux/host/root/usr/lib/rk1/rk1-time-ready) |

A recording that you start with an own `ros2 bag record` is not known to `rk1-time-late`. It can get a step in its stamps.

## 5. Data paths and load

| Path | Way | Load (CALC) |
|---|---|---|
| Camera | GMSL2 at 3 Gbit/s to RK-CAM4 | 56 % |
| Two cameras | One CSI-2 port with 4 lanes, two virtual channels | 56 % of 1.5 Gbit/s per lane |
| Lidar, 2048x10 | 1000BASE-T, switch, I210, PCIe | 265 Mbit/s, 27 % |
| Radar R0 | CAN FD with 2 Mbit/s, 255 targets every 55 ms | 48 % |
| Radars R1 to R4 | CAN FD with 5 Mbit/s each | 24 % |
| All five radars on the SPI buses | Three buses, 8 MHz to start with | 4.4 Mbit/s together |
| RK-NAV | UART, 921600 baud | 15 %, 25 % with raw GNSS data |
| RK-PWR | UART, 921600 baud | below 1 % |
| All raw data to the car | 10GBASE-T, port `uplink0` | 93 % as YUV422, 71 % as NV12 |

- **Cameras.** C0 to C3 are on RK-CAM4 A, C4 and C5 on board B. They appear as `/dev/rk_cam0` to `/dev/rk_cam5`, UYVY, 1920 x 1536. One full stream has 177 MB/s. The driver gives each camera its own I2C addresses, see [rk-cam4/DESIGN.md](../electronics/rk-cam4/DESIGN.md#8-i2c-addresses). Bus names and chip selects are in the [device tree part](../software/linux/README.md#device-tree).
- **Large topics cost only when somebody reads them.** Take `image_half` if it is enough. `raw_every` of `cameras.launch.py` thins out the full images.
- **Transport.** Six image streams do not fit through the default settings of Fast DDS. The launch files set [fastdds_rk1.xml](../software/ros2/rk1_bringup/config/fastdds_rk1.xml) for their own nodes. Your own programs need the same file, see [Transport](../software/README.md#transport). With it all six cameras came with 30 Hz at one reader (PC).
- **To the car.** There is no node that sends NV12 or compressed images. ROS 2 over the 10 Gbit/s port with all raw images leaves no reserve. Subscribe to fewer or half size images.
- **Age of the data** at the reader, typical and worst: camera 39 and 82 ms, lidar 55 and 118 ms, radar 48 and 106 ms (CALC).

## 6. Network

| Port | Address | Use |
|---|---|---|
| `uplink0`, SFP+ | DHCP, and 192.168.61.1/24 unless another device has it | To the car. A computer on the same cable takes 192.168.61.2 |
| `sens0`, I210 | 192.168.60.1/24, lidar 192.168.60.10 | Sensors only. Nothing is forwarded between the two |

The addresses are proposals. The cabin network is planned as 192.168.50.0/24. `chrony` answers there and in 192.168.61.0/24. Another range needs a line in `/etc/chrony/rk1.conf`.

| Service | Port | Reachable from |
|---|---|---|
| Lidar data, IMU of the lidar | UDP 7502, 7503 | `sens0` |
| PTP | UDP 319, 320 (standard) | `sens0`. `ptp4l` runs on no other port |
| Time by NTP | UDP 123 (standard) | Cabin network and 192.168.61.0/24 |
| RMC with the number of the second | TCP 10110 | Only the module itself |
| ROS 2 | UDP, ports of Fast DDS, from 7400 for domain 0 (standard) | Every network. No login |
| SSH | TCP 22 (standard) | Every network, as the system sets it |
| Dashboard of VisionSense, only with the bridge | TCP 8080 | Every network. **No login, no encryption** |

There is no firewall in the kit software. Use a separate network for the pod, and read [cyber security](compliance-and-safety.md#13-cyber-security).

The service CAN (J11 pins 3 and 4, 500 kbit/s and 2 Mbit/s) belongs to RK-PWR alone. Without service mode it can only be read. Do not connect it to the CAN bus of the car.

## 7. ROS 2 topics and frames

Types, services and QoS are in [software/README.md](../software/README.md#topics). `<c>` is front_wide, front_tele, left_cross, right_cross, rear_wide or rear_tele. `<r>` is front, front_left, front_right, rear_left or rear_right. "Watched" is the rate that the health monitor expects.

| Topic | From node | Frame | Watched | In every recording |
|---|---|---|---:|---|
| `/rk1/camera/<c>/image_raw`, `/rk1/camera/<c>/image_half` | `/rk1/camera/<c>/<c>` | `camera_<c>_optical` | by `frame` | by profile |
| `/rk1/camera/<c>/camera_info` | same | same | | yes |
| `/rk1/camera/<c>/camera_info_half` | same | same | | by profile |
| `/rk1/camera/<c>/frame` | same | same | 30 Hz | yes |
| `/rk1/camera/trigger` | `/rk1/rk_nav` | | 30 Hz | yes |
| `/rk1/lidar/top/points` | `/rk1/lidar/top/os_driver` | `lidar_top_base_link` | by `scan` | no, the packets |
| `/rk1/lidar/top/lidar_packets`, `/rk1/lidar/top/metadata`, `/rk1/lidar/top/telemetry` | same | | | yes |
| `/rk1/lidar/top/scan` | same | | 10 Hz | no |
| `/rk1/radar/<r>/targets` | `/rk1/radar_guard` | `radar_<r>_link` | 12 Hz | yes |
| `/rk1/nav/imu/data_raw` | `/rk1/rk_nav` | `imu_link` | 200 Hz | yes |
| `/rk1/nav/fix`, `/rk1/nav/velocity` | same | `gps_link` | 20 Hz, not required | yes |
| `/rk1/nav/heading` | same | `rk1_kit_link` | | yes |
| `/rk1/nav/status`, `/rk1/nav/health`, `/rk1/nav/board`, `/rk1/nav/gnss_raw` | same | | | yes |
| `/rk1/time/status` | same | | 1 Hz | yes |
| `/rk1/nav/corrections` | your RTCM source | | | yes |
| `/rk1/power/state`, `/rk1/power/channels`, `/rk1/power/limit`, `/rk1/power/board` | `/rk1/rk_pwr` | | | yes |
| `/rk1/power/rails`, `/rk1/thermal` | same | | 5 Hz, 1 Hz | yes |
| `/rk1/power/shutdown_request` | same | | | no |
| `/rk1/faults`, `/rk1/events` | both board nodes | | | yes |
| `/rk1/health` | `/rk1/health_monitor` | | | yes |
| `/rk1/recording/status` | `/rk1/recorder` | | | no |
| `/diagnostics` | most nodes | | | yes |
| `/tf`, `/tf_static`, `/robot_description` | `/rk1/rk1_state_publisher` | all | | yes |

Not in the table: `/rk1/smart_radar/can_targets_0` to `/rk1/smart_radar/can_targets_4`, the lists of the radar driver before `radar_guard` has checked them.

**Frames.** `base_link` is on the road below the pod. `rk1_kit_link` is 1.765 m above it for the reference car, at the top of the crossbars. All sensor frames hang directly on `rk1_kit_link`. `lidar_top_base_link` is the housing of the lidar and carries the points. The `_optical` frames look along z. `gps_link` is the main antenna at the rear, `gps_heading_link` the front one. x is forward, y left, z up.

[rk1.urdf](../software/rk1.urdf) and [sensors.yaml](../software/sensors.yaml) are generated from [spec.yaml](../spec/spec.yaml) by [generate.py](../software/generate.py). Do not edit them by hand. They hold the design, not a calibration.

## 8. Recording

```bash
ros2 launch rk1_bringup kit.launch.py record:=half
ros2 service call /rk1/recording/set_active std_srvs/srv/SetBool "{data: true}"
```

`record_now:=true` starts at once. The files are MCAP, 60 s each, in `/data`. It must be an own partition. Each folder also gets `sensors.yaml`, `rk1.urdf`, the calibration files and the versions. At 95 % of the disk the recorder stops.

| Profile | Images | With the lidar | 4 TB drive lasts |
|---|---|---:|---:|
| `sensors` | none | 32 MB/s | 32 h |
| `front` | half size, two front cameras | 165 MB/s | 6.3 h |
| `half` | half size, all cameras | 430 MB/s | 2.4 h |
| `raw10` | full size at 10 Hz | 386 MB/s | 2.7 h |
| `raw` | full size at 30 Hz | 1094 MB/s | 0.9 h |

All values are calculated from the sizes of the images and 254 Mbit/s of the lidar. The hours count 93 % of the 4 TB, as in the [analysis](../analysis/README.md): formatting takes about 2 %, and the recorder stops at 95 % of the rest. Nobody has measured if drive and module keep up with `raw`. There is no profile with H.265, because the encoder node is not written. Start some seconds before you need the data: in the tests the last topic came up to 6 s after the start (PC).

Recordings are not encrypted and faces are not blurred. See [personal data](compliance-and-safety.md#12-personal-data).

## 9. Calibration

Do it with a warm pod, after one hour ([steps and limits](manufacturing-and-test.md#8-calibration)). **This repository has no calibration program.** It only says where the results go.

| Value | Made with | Goes to | Until then |
|---|---|---|---|
| Lens of each camera | `camera_calibration` of ROS or a tool with the same format, at 1920 x 1536 | `/etc/rk1/calibration/<c>.yaml` | `K` is zero and the diagnostics say "not calibrated". The nominal values in `sensors.yaml` are never published |
| Place of the sensors to each other, and of the pod on the car | Targets seen by both sensors, tape measure | No place yet. The launch files read only the installed `rk1.urdf`, which holds the design | Error at 10 m about 6 pixels in the wide and 25 in the long range cameras (CALC) |
| Heading of the antennas against the pod | Straight drive or a known line | `calibrated_heading_deg:=` of `hw.launch.py`, which sets `heading_offset_deg` | 0 |
| Delay from the trigger to the frame | Measurement on the camera | `sensor_delay` of `camera_node`. No launch file has an argument for it yet | 0 |
| Direction of the lidar beam at the pulse | Measurement on the pod | `phase_lock_offset` in `ouster.yaml` | 0 |
| Bias of the IMU | Rest on a level plate | Parameters GYRO_BIAS_X to ACCEL_BIAS_Z of RK-NAV with `/rk1/nav/parameter` | 0 |
| Noise of the IMU | Allan plot | `gyro_stddev`, `accel_stddev` in `rk1_hw.yaml` | Values from memory |
| Current monitors of RK-PWR | End of line test | Parameters GAIN_LIDAR_A to GAIN_BATTERY with `/rk1/power/parameter` | 1.0 |

The two antennas are 236 mm apart, so the heading has an error of about 0.64° rms (scaled from a longer distance). Above 10 km/h use the direction of travel. Check the heading of the pod after each fitting on the car.

## 10. Heat

The limits come from [cooling.md](../mechanical/pod/cooling.md#what-the-firmware-has-to-do). They are calculated. Four programs and the kernel share the work:

| Program | Watches | Does |
|---|---|---|
| RK-PWR | Its three thermistors | 10 W less every 30 s above 95 °C, stop above 110 °C |
| RK-PWR | Main fans | One stands: 86 W (T4000) or 100 W (T5000). Both stand: 30 W, and stop after 30 s if the car stands. Above 50 km/h it may go on with 60 or 80 W |
| RK-PWR | Air at its board | Less power above 70 °C |
| RK-PWR | Module temperature, cold | The main fans start above 5 °C and rest again below 0 °C. 90 W at most while they rest |
| Kernel | Module temperature | Inside fan on RK-CAR: 50 % from the start, faster from 74 °C (T4000) or 80 °C (T5000) |
| `rk1-powerd` | Drive and module power, from which it estimates converter U11 | Less power in steps. T5000 never above 100 W |
| `recorder` | Drive | Half of the images above 79 °C, no recording above 82 °C |
| `heat_guard` | RK-NAV below the lidar | Lidar to standby above 82 °C, off above 85 °C |

RK-PWR only asks for less power. `rk1-powerd` chooses the mode with `nvpmodel`. The [full table](../software/linux/README.md#heat-rules) has the steps back. "Half of the images" counts for every reader of the recorded image topic, so a perception node on `image_half` gets 15 Hz too.

An unknown speed counts as standing. RK-PWR gets the speed from `/rk1/nav/velocity`. Set `module` in `rk1_hw.yaml` to T4000 or T5000, else RK-PWR uses the lower limit. No program knows the temperature of the outside air. The main fans are rated from -20 °C (EX), so do not start the pod below that ([system-design.md](system-design.md#10-cooling)).

## 11. Faults and messages

Look in this order:

1. `/rk1/health`: one level for the pod, one line per topic with rate, age and silence.
2. `/diagnostics`: every node says in words what is wrong.
3. `/rk1/faults`: the faults that RK-PWR and RK-NAV have now. `/rk1/events`: each change with its time. The boards keep their events without power. `/rk1/power/read_event_log` and `/rk1/nav/read_event_log` send them again.
4. `sudo rk1-selftest`: 19 functions with a hint for the repair ([how to run it](../software/linux/README.md#self-test)).

| Text in `/diagnostics` | Meaning |
|---|---|
| "not calibrated" | Normal before the calibration. The level stays at WARN |
| "the camera runs on its own clock, not on the trigger" | Normal while the register tables are empty |
| "no trigger and no frames" | RK-NAV gives no trigger, or the cameras have no power. Look at `/rk1/power/channels` |
| "clock of the capture buffers unknown" | The capture driver uses a clock that the node cannot match. No image goes out |
| "no GNSS time" | RK-NAV is not locked. Stamps follow the host clock |
| "host clock is off by" | GNSS came late, or `chrony` does not run |
| "no target lists" | Radar without power or CAN, or the time gate is still closed |
| "runs without CAN FD" | The port has classic CAN. A full list does not fit then |
| "module limited to" | Heat or fans, see section 10 |
| "rk1-powerd does not report" | The service is down. Nobody watches U11 and the drive |
| "mistake in host.conf" | The service runs, but with the built-in value for the named setting |
| "and not because of the heat" | Somebody has switched the lidar off. It stays off until somebody switches it on |
| "the driver does not say its mode" | The heat rule cannot bring the lidar to standby, only off |

Fault names of the boards and what to do on the car: [installation-guide.md](installation-guide.md#12-faults). `/rk1/power/clear_faults` clears stored faults, `/rk1/power/set_output` switches one output again. An output that trips more than three times in a row stays off.

The lamps on the boards are not visible from outside.

## 12. Updates and keys

| Part | Way | State |
|---|---|---|
| RK-PWR, RK-NAV | Signed image over the UART: FW_BEGIN, FW_DATA, FW_END, RESET. New image on trial until the module has talked for 30 s, way back after three starts without that | Boards and boot loaders have it. **No program on the module sends it yet** |
| RK-PWR, boot loader only | The same over the service CAN, if no good program is there | The same |
| First programming and repair | SWD, J13 on RK-PWR and J4 on RK-NAV, lid open | [Steps](../firmware/rk-pwr/README.md#first-programming) |
| Module | Flash over USB, lid open | [Steps](../software/linux/README.md#flashing) |
| Kit services and kernel modules | `software/linux/host/install.sh` | |
| ROS packages | `colcon build` on the module | |

There is no update over the network and no update server.

**Keys.** Images are signed with Ed25519. The key in this repository is for the desk and **public**. Make an own one before a board leaves the desk. Keep the private key outside of the repository. In the folder `hardware/roof_kit`:

```bash
P=firmware/rk-pwr N=firmware/rk-nav
mkdir -p ~/rk1-keys
KEY=~/rk1-keys/KEY.pem                                 # private, never into git
python3 $P/tools/image.py new-key $KEY                 # prints PUBKEY
make -C $P images PUBKEY=... RELEASE=1
make -C $N factory PUBKEY=... RELEASE=1                # rk-nav-factory.bin, for J4 of RK-NAV
python3 $P/tools/image.py factory $P/build/rk-pwr-loader.bin $P/build/rk-pwr.bin $P/build/rk-pwr-factory.bin --key $KEY   # for J13 of RK-PWR
# Only for updates over the link:
python3 $P/tools/image.py sign $P/build/rk-pwr.bin --key $KEY
python3 $N/tools/sign_image.py $N/build/rk-nav.bin --key $KEY
```

- **Do all steps for both boards.** On RK-PWR the program and the boot loader hold the public key, on RK-NAV only the boot loader. A board that was programmed with a file of the desk takes images from everybody.
- With an own key the build of RK-PWR writes no factory file and removes an old one. The tool refuses a program or a boot loader with another public key than the one of the signature.

- One key can serve both boards. The key file has no password. Keep it offline.
- After an update leave the kit on until the module has talked for 30 s. Three short trips without that bring the old program back.
- An older version is refused, unless service mode is open on the same link. Raise the version for every image that you give away.
- The key in the message SERVICE is printed in the protocol. It stops mistakes, not people.
- After each change of `protocol.yaml` build the firmware and `rk1_hw` again and run `install.sh` again. The nodes report a board with another schema.
- Secure boot of the module and disk encryption are not set up.

## 13. The VisionSense nodes of this repository

`kit.launch.py visionsense:=true` also starts `visionsense_bridge.launch.py`. It feeds the present nodes of the package `visionconnect` with the topics of the pod.

| Node | Gets | Note |
|---|---|---|
| `detect`, `lanedet` | `image_half` of `front_wide` | `camera:=` chooses another camera |
| `classify`, `adas` | Results of the two | `adas` gets the new image size and centre |
| `bev` | Detections, lanes, IMU, position, speed | A small node, `visionsense_adapter`, turns the axes of the IMU and gives the speed over ground |
| `gui`, `dashboard` | Image and results, `rear_wide` as second image | 3D boxes off, no stereo depth |
| `driver_monitor` | `/camera/raw` | Off. The pod has no camera in the cabin |
| `camera_stereo`, `stereo_depth_ffs`, `imu_gps` | - | Not started. The pod replaces them |

Do not start the pod with `launch_visionsense.sh`. It belongs to the old cameras and sets other DDS options.

**Before it can run on the module** (see also [what the newer system means](../software/linux/README.md#what-the-newer-system-means-for-visionsense)):

- `CMakeLists.txt` of the repository names GPU architecture 87 for three CUDA libraries and has fixed paths to `/opt/ros/humble`. The new module needs architecture 110 (EX), CUDA 13 and Jazzy.
- The TensorRT engines must be made again from ONNX on the module.
- `CMakeLists.txt` also needs `jetson-utils` and `jetson-inference`. We did not find out if they build on JetPack 7.2.
- `detect` and `lanedet` stamp their results with the time of processing (`ROS_TIME_NOW` in `src/node_detect.cpp` and `src/node_lanedet.cpp`). For a fusion with lidar or radar they must pass on the stamp of the image.

**What needs tuning on recordings:**

- `crop_ratio` of `lanedet` and all thresholds in `config/config.yaml`. They belong to the old camera and its place.
- `bev` takes the camera as a pinhole over a flat road. `front_wide` is a fisheye, so positions near the edge are wrong.
- `gui` has fixed camera values in its source (`CAM_FX`, `CAM_CX`). They are for the old camera.
- The models saw other images in their training. Nobody tested them with these cameras.

The bridge was tested with stand-ins for these nodes (PC). The perception itself did not run. No node of the repository uses the lidar or the radars yet.

## 14. What the customer must provide

| What | From | Goes to | Missing until then |
|---|---|---|---|
| Pin sheet of the module | Vendor of the module, behind its login | [module-pins.csv](../software/linux/dt/pins/module-pins.csv), then `make -C dt` in `software/linux` | Cameras, radars, PPS, settings of the switch |
| Register document of the camera module: external trigger, start, stop | Maker of the cameras | [rk_isx031_tables.h](../software/linux/drivers/rk_isx031_tables.h) | Common trigger of the cameras |
| `ouster_ros` 0.15.3 and `umrr_ros2_driver`, commit 12c8707 | Their makers | Workspace, before `colcon build` | Lidar, radars |
| Answers of the radar maker: does the library use CAN FD, sample points, zero of the time stamp | Maker of the radars | `radar.yaml`, files of `radar0` to `radar4` | Full target lists, time of the radars |
| Image for the I210 flash with a MAC address | Vendor of the chip | Chip U7, before assembly | Lidar, all clocks and the radar ports (`rk1-can` waits for the time gate) |
| Own signing key | Section 12 | Boot loaders | Protection against foreign firmware |
| Correction data (RTCM) | A correction service | `/rk1/nav/corrections`. There is no NTRIP client here | Position in centimetres |
| Workspace and user | You | Section `[ros]` in [host.conf](../software/linux/host/root/etc/rk1/host.conf) | Start with the pod |
| Partition for `/data`, network with DHCP | You | | Recording, address in the cabin |

The full list for a first build is in [what must be filled in first](../software/linux/README.md#what-must-be-filled-in-first).

## 15. Limits and what is not proven

**Never tried, because no hardware exists:**

- The device tree, both kernel modules and the flash
- Cameras on the common trigger, and the clock of the capture buffers
- PTP through the switch, the pulse input of the I210, every value of accuracy
- Five radars on CAN FD, with the closed library of the maker
- The real drivers of lidar and radar. Neither was built here
- The step of all clocks after a late fix, on the whole pod
- Start and stop times of the module, its load and all temperatures
- Recording at full rate, and any run longer than a minute

**Known limits:**

- The time of the radars does not meet its limit on paper.
- Exposure time and gain are not reported, so the stamp cannot be moved to the middle of the exposure.
- No 10 bit video, no H.265, no NTRIP client, no program for calibration, no program that sends firmware updates.
- One reader too many of a full size image costs a full copy. Watch the load.
- A node can hang at its end in Fast DDS 2.14.7, in 2 of 312 stops (PC). The launch system kills it after 15 s. No recording is lost.
- Speed of travel is known only with a GNSS fix. In a tunnel the rule for both fans takes the car as standing.

What each README lists as not tried: [ROS 2](../software/README.md#not-tried), [Linux](../software/linux/README.md#only-hardware-can-show), [firmware](../firmware/README.md#what-was-not-tried), [RK-PWR](../firmware/rk-pwr/README.md#what-was-not-tried), [RK-NAV](../firmware/rk-nav/README.md#what-was-not-tried).
