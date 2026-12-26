# Software of the RK1 kit

ROS 2 packages, sensor list and transforms for the roof kit. The Linux part (kernel drivers, device tree, network, time, power service) has its own page in [linux/README.md](linux/README.md). The microcontroller firmware and the serial protocol are in [../firmware](../firmware).

**State: nothing here has run on hardware.** No kit exists yet. The packages build on a PC for ROS 2 Jazzy, and their logic was tested there against simulated boards and sensors. The section [Not tried](#not-tried) lists what is open.

## Folders

| Path | Content |
|---|---|
| [sensors.yaml](sensors.yaml), [rk1.urdf](rk1.urdf) | Sensors, topics, frames and nominal intrinsics. Generated from `spec/spec.yaml` by [generate.py](generate.py), not edited by hand |
| [ros2/rk1_msgs](ros2/rk1_msgs) | Messages and services for power, thermal, time, faults, camera frames, health and recording |
| [ros2/rk1_hw](ros2/rk1_hw) | `power_node` for RK-PWR, `nav_node` for RK-NAV, simulated boards |
| [ros2/rk1_camera](ros2/rk1_camera) | `camera_node`, one process per camera |
| [ros2/rk1_radar](ros2/rk1_radar) | `radar_guard_node` behind the vendor driver, `radar_sim_node` |
| [ros2/rk1_bringup](ros2/rk1_bringup) | Launch files, parameters, health monitor, recorder, heat guard, bridge to the VisionSense nodes |
| [linux/](linux) | Kernel modules, device tree, host services |

## Build

```bash
mkdir -p ~/rk1_ws/src
ln -s <repository>/hardware/roof_kit/software/ros2/rk1_* ~/rk1_ws/src/
cd ~/rk1_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

`rk1_hw` generates its protocol code from `../firmware/protocol` during the build. If the packages are copied and not linked, give the path with `-DRK1_KIT_DIR=<repository>/hardware/roof_kit`.

The kit also needs two packages that are not in this repository:

| Package | Version | Note |
|---|---|---|
| `ouster_ros` | 0.15.3 | Lidar driver |
| `umrr_ros2_driver` | commit 12c8707 | Radar driver. Its installation downloads a closed library from the maker |

The simulation needs neither of them. If one is missing on the kit, the launch writes an error, that sensor stays without data, and everything else starts. The code uses no call that Humble lacks, as far as we know. It was built for Jazzy only.

## Start

```bash
# Everything simulated, on any computer
ros2 launch rk1_bringup kit.launch.py sim:=true

# The kit
ros2 launch rk1_bringup kit.launch.py

# The kit, a recorder that waits for its service, and the VisionSense perception nodes
ros2 launch rk1_bringup kit.launch.py record:=half visionsense:=true
```

`kit.launch.py --show-args` lists the arguments. Every part also starts alone:

| Launch file | Starts |
|---|---|
| `hw.launch.py` | `/rk1/rk_pwr`, `/rk1/rk_nav` and `/rk1/heat_guard` |
| `cameras.launch.py cameras:=front_wide,rear_wide` | One node per camera |
| `lidar.launch.py` | Ouster driver and a node that configures and activates it, also after a crash |
| `radars.launch.py` | Radar driver and guard |
| `description.launch.py` | Transforms from `rk1.urdf` |
| `health.launch.py` | Health monitor |
| `recording.launch.py profile:=sensors` | Recorder |
| `visionsense_bridge.launch.py` | Perception nodes of this repository on the topics of the kit |

The first four take `sim:=true`. A node that dies is started again.

On the kit the launch file should start with the computer, because the clocks need `rk_nav`. The service `rk1-ros` does that, see [linux/README.md](linux/README.md#ros-nodes-at-the-start).

The simulation plays both boards on pseudo terminals from the same protocol file as the firmware. The simulated RK-PWR has its hardware revision, the contact of the stop loop and the service hold with the rules of the firmware. It is a second program with the same rules, not the firmware itself. The cameras show moving colour bars, or raw frames from a file with `sim.file`. The simulated car drives a circle to the left. In the simulation the command for the power off is replaced, so a test never switches off the computer.

## Topics

Types without a package are from `rk1_msgs`. `<c>` is one of front_wide, front_tele, left_cross, right_cross, rear_wide, rear_tele. `<r>` is one of front, front_left, front_right, rear_left, rear_right.

| Topic | Type | Rate | Frame |
|---|---|---|---|
| `/rk1/camera/<c>/image_raw` | sensor_msgs/Image, uyvy 1920 x 1536 | 30 Hz | `camera_<c>_optical` |
| `/rk1/camera/<c>/image_half` | sensor_msgs/Image, rgb8 960 x 768 | 30 Hz | same |
| `/rk1/camera/<c>/camera_info`, `camera_info_half` | sensor_msgs/CameraInfo | 30 Hz | same |
| `/rk1/camera/<c>/frame` | CameraFrame: trigger number, latency, counters | 30 Hz | same |
| `/rk1/camera/trigger` | CameraTrigger: number, time and time base of each edge | 30 Hz | |
| `/rk1/lidar/top/points` | sensor_msgs/PointCloud2 | 10 Hz | `lidar_top_base_link` |
| `/rk1/radar/<r>/targets` | sensor_msgs/PointCloud2 | about 18 Hz | `radar_<r>_link` |
| `/rk1/nav/imu/data_raw` | sensor_msgs/Imu, no orientation | 200 Hz | `imu_link` |
| `/rk1/nav/fix` | sensor_msgs/NavSatFix, height above the ellipsoid | 20 Hz | `gps_link` |
| `/rk1/nav/velocity` | geometry_msgs/TwistStamped, east north up | 20 Hz | `gps_link` |
| `/rk1/nav/heading` | sensor_msgs/Imu, only the yaw is valid | 20 Hz | `rk1_kit_link` |
| `/rk1/nav/status`, `nav/health` | GnssStatus, NavHealth | 20 Hz, 1 Hz | |
| `/rk1/nav/gnss_raw`, `nav/corrections` | SerialData, from and to the receiver | as they come | |
| `/rk1/time/status` | TimeStatus: state, `stamps_are_gnss`, leap seconds | 1 Hz | |
| `/rk1/power/state`, `power/channels`, `power/limit` | PowerState, PowerChannels, PowerLimit | latched | |
| `/rk1/power/rails`, `/rk1/thermal` | PowerRails, ThermalStatus | 5 Hz, 1 Hz | |
| `/rk1/power/shutdown_request` | ShutdownRequest | latched | |
| `/rk1/faults`, `/rk1/events` | FaultStatus (latched), KitEvent | on change | |
| `/rk1/power/board`, `/rk1/nav/board` | BoardStatus: firmware, link counters | 1 Hz | |
| `/rk1/recording/status` | RecordingStatus | latched | |
| `/rk1/health` | KitHealth | 1 Hz | |

Images and clouds are only made while somebody subscribes. Images are best effort with depth 1, like the topics that the VisionSense nodes read. IMU, fix and velocity are reliable.

| Service | Type | Does |
|---|---|---|
| `/rk1/power/set_output` | SetOutput | Switches one output on or off, or clears its trip |
| `/rk1/power/clear_faults` | ClearFaults | Clears stored faults |
| `/rk1/power/shutdown` | Shutdown | Power off, power cycle or cancel |
| `/rk1/power/permit_motion` | std_srvs/SetBool | The host allows motion. RK-PWR has the last word |
| `/rk1/nav/set_trigger` | SetTrigger | Rate, pulse width and phase of the camera trigger |
| `/rk1/power/parameter`, `/rk1/nav/parameter` | BoardParameter | Reads or writes a parameter of a board |
| `/rk1/power/read_event_log`, `/rk1/nav/read_event_log` | ReadEventLog | Sends the stored events again |
| `/rk1/power/service_mode`, `/rk1/nav/service_mode` | std_srvs/SetBool | Service mode of the board |
| `/rk1/recording/set_active` | std_srvs/SetBool | Starts and stops a recording |

## Time stamps

All stamps are UTC. The boards and PTP use TAI, the drivers convert it.

| Source | Rule |
|---|---|
| RK-NAV | The board stamps with the time of the receiver. The leap seconds come from the receiver, before that from `tai_minus_utc` |
| RK-NAV without time, RK-PWR | The board only knows its uptime. The node measures the offset to the host clock and converts. It asks eight times within about 0.2 s after a start or a change of the board time, then once per second. In this time only an answer with an error below 2.5 ms counts. Until one comes, the edges of the trigger have no usable time and their images are dropped. One late answer could else give the images the wrong edge |
| RK-NAV with time, host clock not on GNSS | The offset is above 1 ms, for example after a start in a garage. The node moves the stamps to the host clock, so that all sensors of the kit keep one time. `stamps_are_gnss` is false, and the diagnostics show an error with the offset |
| Cameras with the external trigger | The stamp is the trigger edge that RK-NAV measured, not the arrival of the frame. The hardware stamp of the capture driver only selects the edge, within 5 ms |
| Cameras without it | The stamp is the start of the frame by the capture driver. `trigger_frame` is 0, and the diagnostics show a warning |
| Lidar | PTP time minus 37 s. The next leap second needs a change in `ouster.yaml` |
| Radars | Stamp of the driver. A stamp in the future or older than 0.2 s is replaced by the arrival, and the diagnostics say so |

**As delivered, the cameras run without the trigger**, because the register tables of `rk_isx031` are empty, see [linux/README.md](linux/README.md#camera-drivers). The launch argument `camera_trigger` decides it:

| `camera_trigger:=` | Does |
|---|---|
| `auto` | Default. Asks the loaded driver, in `/sys/module/rk_isx031/parameters/external_trigger` |
| `true` | Every frame needs its edge. With cameras that run on their own clock most frames are dropped |
| `false` | Frames keep the time of the capture. The six cameras are not synchronous |

With the trigger, a camera frame without its edge is dropped and counted, because its time would be a guess. All six cameras get the same edge, so frames of one moment have equal stamps and equal `trigger_frame`. `CameraFrame` counts frames lost by the capture driver, edges without a frame, damaged frames and order errors.

`sensor_delay` is the time from the edge to the start of the frame. It is 0 until somebody measures it. The clock of the V4L2 buffers is found at the start by comparing the stamps with the host clocks. If none fits, no image goes out.

`nav_node` serves RMC sentences on 127.0.0.1:10110, so that `ts2phc` knows the number of each second. After each one comes a sentence of the kit with the leap seconds, `$PRK1T,37,A,0,A*CS`: TAI minus UTC in seconds, A if the receiver knows it (else V), the change at the end of the day, and A for locked or H for holdover. The services in `linux/` read it.

If GNSS comes after the start of the clocks, the times go to GNSS in one step as soon as nothing records. The section "GNSS comes late" in [linux/README.md](linux/README.md#gnss-comes-late) has the details.

## Which driver, and why

**GNSS: `rk1_hw`, not the Septentrio ROS driver.** The serial ports of the receiver go to the microcontroller of RK-NAV. The module has no connection to the receiver, so a host driver has nothing to open. `nav_node` gives the position, velocity, heading and quality that RK-NAV forwards. Raw receiver data goes through `nav/gnss_raw`, corrections through `nav/corrections`. There is no NTRIP client in these packages.

**Lidar: `ouster_ros`** with the parameters in [ouster.yaml](ros2/rk1_bringup/config/ouster.yaml). The names were compared with the parameter file of release 0.15.3. The driver was not built here.

**Radars: `umrr_ros2_driver`** with the parameters in [radar.yaml](ros2/rk1_bringup/config/radar.yaml). The layout of the CAN messages is only in the closed library, so this repository has no decoder of its own. Points that are open:

- The data rates are 2 Mbit/s for R0 and 5 Mbit/s for R1 to R4 in all files of the kit. The 500 kbit/s of the arbitration and the sample points are not confirmed by the maker.
- The header of the library has `CAN_MAX_DATA_BYTES 8`, and the driver has one setting `baudrate`. We found no sign of CAN FD in it. The kit has CAN FD. Ask the maker before you order.
- The library stamps in microseconds. What the zero is was not found out. `radar_guard_node` catches impossible stamps.
- The driver writes configuration files into its own install folder at the start. The user that starts it needs the right to do so.

`radar_guard_node` adds what the driver does not do: frames of the URDF, a check of stamps and rates, and the state and errors of the CAN interfaces.

## Power and shutdown

On the kit the service `rk1-powerd` (folder `linux/`) owns the serial port. It keeps RK-PWR informed when ROS does not run, and it sets the power mode of the module. `power_node` opens the shared port `/dev/rk_pwr`.

When the ignition goes off:

1. RK-PWR reports the stop. `power_node` publishes `power/shutdown_request`.
2. The recorder closes its files and publishes `active: false`.
3. After that, or after `shutdown_grace` (15 s), `power_node` tells RK-PWR and runs `poweroff_command`. The command needs a polkit rule for this user (action `org.freedesktop.login1.power-off`), see [the rule](linux/README.md#right-to-switch-off). Without it `rk1-powerd` switches the computer off 20 s later.
4. If ROS fails to do this, `rk1-powerd` does it. RK-PWR cuts the power after its own limit in any case.

RK-PWR reports the stop 60 s after the ignition went off. If the ignition comes back before that, nothing happens and the recording goes on. **If the ignition comes back while RK-PWR stops, the kit ends the stop, stays off for at least 10 s and starts again by itself. The recording does not go on.** Start it again by hand, or start the kit with a profile and `record_now:=true`, for example `record:=sensors record_now:=true`.

**Motion.** RK-PWR gives the permission to move only while its stop loop is closed. The diagnostics of `rk_pwr` show the loop as closed, open, or open and never seen closed since the start. The last one can mean a missing plug.

**Service hold.** For a flash RK-PWR can feed the module alone for up to 2 h, see [linux/README.md](linux/README.md#flashing). `/rk1/power/state` shows it as `SERVICE_HOLD`. The nodes do nothing in this state, and the sensors have no power.

A power limit can also ask for a stop, for example when both outside fans stand still. RK-PWR stays in RUNNING for another 30 s then. The nodes keep the stop until the limit goes away, and close the recording in the same way.

RK-PWR gives the cameras power only after the host says READY. If the cameras stay dark, look at `/rk1/power/channels` first.

## Health

`/rk1/health` has one level for the kit and one entry per watched topic with rate, age and silence. The list is in [health.yaml](ros2/rk1_bringup/config/health.yaml). The monitor also reads `/diagnostics` of all nodes. `rk_pwr` adds the speed of the inside fan on J15 of RK-CAR, which RK-PWR cannot see. It watches `frame` and `scan` and not the images and clouds, because each subscriber of a large topic costs a copy.

Before a calibration all cameras report "not calibrated", so the level stays at WARN. Without a file the `K` in `camera_info` is zero, which ROS defines as uncalibrated. The nominal values of `sensors.yaml` are not published as if they were measured. Put the files as `/etc/rk1/calibration/<camera>.yaml` in the format of `camera_calibration`.

## Heat

The rules and their sources are in [linux/README.md](linux/README.md#heat-rules). All limits are calculated, nothing was measured. On the ROS side two nodes take part:

| Node | Does |
|---|---|
| `recorder` | Above 79 degC of the drive: half of the images. Above 82 degC: closes the files and refuses a new recording until the drive is cooler. It does not start again by itself |
| `heat_guard` | Lidar to standby above 82 degC at RK-NAV, off above 85 degC, back to normal below 79 degC. Shows the drive, the estimate for U11 and the limit of the module in `/diagnostics` as `heat: module and drive` and `heat: lidar` |

- **Half of the images** means that the camera publishes every second image of the topic that is recorded. All other readers of this topic get half too, for example the perception nodes on `image_half` with the profile `half`. The recorder sets the parameters `raw_divider` and `half_divider` of `camera_node` for it, and sets them back at the end. `frame` keeps its 30 Hz.
- The profile `sensors` has no images, so there is nothing to halve. The status says so.
- For the standby the guard reads the configuration of the lidar with the service `get_config` of `ouster_ros`, changes `operating_mode` and gives it back with `set_config`. It needs the package `ouster_sensor_msgs`, which comes with the driver. Without it the lidar can only be switched off.
- The guard owns the operating mode of the lidar. A standby that you set by hand goes back to normal when the guard starts.
- The guard reads `/rk1/power/channels`. If `LIDAR_A` is off and the guard did not do it, the guard says WARN and leaves it off. Switch it on with `/rk1/power/set_output`.
- If the guard dies while its lidar is off, the next one takes over: at 79 degC or more at RK-NAV it counts the lidar as its own and switches it on again below 79 degC. If RK-NAV has already cooled down, nobody can say who it was. Then the lidar stays off with WARN.
- A driver that does not answer `get_config`, a missing `ouster_sensor_msgs`, an unknown temperature or an unknown state of the output give WARN too, because the rule cannot work then. The simulated lidar has no `get_config`, so a simulated kit shows this WARN.
- `heat: module and drive` is at WARN when the drive, the module power or U11 is unknown, and at ERROR for a mistake in `host.conf`.
- On a computer without `/run/rk1` there is no rule for the drive.

## Recording

The recorder starts `ros2 bag record` with MCAP files of 60 s. `ros2 bag` needs a few seconds to find all topics. In the tests the last one came up to 6 s after the start, so start early. The recorder does not start while the host services set the clocks, and says why in its answer. It sees that in `/run/rk1` (parameter `time_folder`). On a computer without this folder it starts at once. Each recording is a folder with the bag, `sensors.yaml`, `rk1.urdf`, the calibration files and the versions of the packages. A second recording within the same second gets `_2` behind its name.

| Profile | Adds to position, power, radar and lidar packets | Images, calculated |
|---|---|---|
| `sensors` | nothing | 0 |
| `front` | Half size images of the two front cameras | 133 MB/s |
| `half` | Half size images of all cameras | 398 MB/s |
| `raw10` | Full size at 10 Hz | 354 MB/s |
| `raw` | Full size at 30 Hz | 1062 MB/s |

The profiles with H.265 from the system design are missing, because the encoder node is not written. Nobody measured whether ROS and the drive keep up with `raw`.

## Transport

Set this in every shell that reads images of the kit:

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$(ros2 pkg prefix rk1_bringup)/share/rk1_bringup/config/fastdds_rk1.xml
```

The launch files set it for their own nodes, unless one of the Fast DDS variables is already set. The profile gives each process 64 MB of shared memory and keeps UDP for other computers. The two usual settings lose most images of six cameras. Rates at one C++ subscriber on the test PC, with the simulated cameras at 30 Hz and the lidar at 10 Hz:

| Images, all six cameras | Default of Fast DDS | `LARGE_DATA` | Profile of the kit |
|---|---|---|---|
| Half size | 11 to 17 Hz, lidar 2 Hz | 9 to 17 Hz, lidar 7 Hz | 30 Hz, lidar 10 Hz |
| Full size | 4 to 8 Hz, lidar 2 Hz | 2 to 6 Hz, lidar 8 Hz | 30 Hz, lidar 10 Hz |
| Both | not measured again | not measured again | 30 Hz, lidar 10 Hz |

The last column was measured again with this version on a PC with 4 cores that did nothing else: 30.0 Hz for each of the six cameras in all three cases, also for full size and half size together, and 10.0 Hz for the lidar. An image was 46 to 63 ms old when it arrived. The other two columns are from an earlier version on a busy PC. While other programs use the whole processor, the rates fall to 22 to 30 Hz for the full size and 9 to 28 Hz for both together. Each value is one short run. Measure again on the module. Do not start the kit through `launch_visionsense.sh`: that script belongs to the old cameras and sets a profile of its own.

Programs that were killed leave files in `/dev/shm/fastrtps_*`. If topics stay silent, stop everything that uses ROS and delete these files.

## Bridge to the VisionSense nodes

`visionsense_bridge.launch.py` starts `detect`, `classify`, `lanedet`, `adas`, `bev`, `gui` and `dashboard` with the half size image of `front_wide`. `camera:=` selects another one. It does not start `camera_stereo`, `stereo_depth_ffs` and `imu_gps`, because the kit replaces them. `driver_monitor` needs a cabin camera and is off.

Two inputs of `bev` do not follow the ROS conventions, so a small node adapts them:

- `bev` counts a turn to the right as positive. It gets the IMU in the frame `imu_link_frd`, with y and z negated.
- `bev` takes `linear.x` of the velocity as the speed. It gets the speed over ground there.

Limits of the bridge:

- There is no stereo depth. `bev` takes distances from the camera height over a flat road, and the 3D boxes are off. The camera height comes from the URDF with the roof at its nominal height.
- `bev` assumes a pinhole camera. `front_wide` is a fisheye, so positions near the edge of the image are wrong. `front_tele` fits better but sees less.
- `crop_ratio` of `lanedet` and the thresholds belong to the old camera. Tune them on recordings.
- The models were trained on other images. Nobody tested them on these cameras.

## Settings for a real kit

1. `module: T4000` or `T5000` for `/rk1/rk_pwr` in [rk1_hw.yaml](ros2/rk1_hw/config/rk1_hw.yaml). Without it RK-PWR uses the lower power limit.
2. Calibration files of the cameras, and `sensor_delay` of the camera modules.
3. `heading_offset_deg`: argument `calibrated_heading_deg` of `hw.launch.py`.
4. Phase of the lidar: `phase_lock_offset` in `ouster.yaml`.
5. Noise of the IMU from an Allan plot. The present values are from memory.
6. `/data` on its own partition.
7. The section `[ros]` of `/etc/rk1/host.conf`, so that the nodes start with the kit.

## Tests

```bash
colcon test --packages-select rk1_msgs rk1_hw rk1_camera rk1_radar rk1_bringup --parallel-workers 1 --retest-until-pass 2
colcon test-result --all
```

Use one worker, because the launch tests measure rates.

| Package | Tests |
|---|---|
| `rk1_hw` | Clock conversion, change of the time base, message conversion, RMC and leap seconds, shutdown sequence, link with a late answer to the question for the time. Both nodes against the simulated boards: telemetry, commands, lost answers, lost and damaged frames, pulled plug, silent board, restart, the sign of life for RK-NAV, firmware with another protocol, orderly shutdown, stop by a power limit, stop loop, service hold, inside fan. `power_node` behind the real `rk1-powerd` program with replaced system calls. The tool `service.py` of the firmware against the simulated RK-PWR over UART and CAN frames |
| `rk1_camera` | Buffer clocks, trigger matching, counters, image conversion, calibration. The V4L2 code against a played driver. The node with lost, missed and damaged frames, and with fewer images while it runs. Six pairs of nodes with a host clock that is off by 20 ms, by one trigger period or by an hour, with a late fix, and with free running cameras |
| `rk1_radar` | Checks of clouds and stamps, state of CAN interfaces from a copied sysfs, the node with silent and wrong sensors |
| `rk1_bringup` | Health logic, configuration, the whole kit simulated with topics, types, rates, frames, QoS and transforms, a killed node, recordings, a recorder that waits for the clocks and one with a hot drive, the heat rule of the lidar with a stand-in for its driver, a guard that dies and a lidar that somebody switches off, launch files of both sensor drivers and of the bridge, missing drivers |

Result of the last run on the test PC (Ubuntu, ROS 2 Jazzy from a conda channel, not the packages of Ubuntu 24.04):

```text
Summary: 208 tests, 0 errors, 0 failures, 1 skipped
```

`colcon` counts the 22 test programs in addition to the 186 test cases. The packages ran one after the other. `rk1_msgs` has no tests. The skipped test needs `ouster_sensor_msgs`, which was not installed for this run. It passed in an earlier run. `test_clock_shift` failed once, because a node did not end (see [the known fault](#known-fault-a-node-that-does-not-end)), and passed when `rk1_camera` ran again. The tests need free disk space of about 1 GB, which they give back.

## Not tried

- **Everything on the module**: UARTs, cameras, CAN, PTP, PPS, load of the processor, temperature.
- **V4L2 with a real driver.** The test plays the driver behind the system calls. The clock and the meaning of the buffer stamp on this module are not proven. Exposure and gain are not reported, because `rk_isx031` has no such control yet.
- **CAN.** The test PC has no CAN sockets. The reader of error frames was not run.
- **`ouster_ros` and `umrr_ros2_driver`.** Neither could be built here. The launch files were tested with stand-ins that have the same names. The standby of the lidar was tested with the real `ouster_sensor_msgs` and a stand-in for the driver.
- **`visionconnect`.** It needs CUDA. The bridge was tested with stand-ins that have the topics and QoS from `src/node_*.cpp`. The perception itself did not run.
- **Real satellites and corrections.** The receiver is simulated.
- **The step to GNSS after a late fix on the whole kit.** The nodes were tested with a late fix and a wrong host clock, the change back to GNSS only in the class `TimeBase`, and the service with replaced programs. All of it was not tested together, and nobody knows how the lidar takes the step.
- **Heat rules.** No drive, no lidar and no converter got hot. The tests give numbers to the programs.
- **Humble**, `raw` recording at full rate, and runs longer than a minute.

## Known fault: a node that does not end

Now and then a node does not stop after Ctrl-C. The launch system kills it after 15 s. A debugger showed the process in a busy loop in `DomainParticipant::set_listener` of Fast DDS 2.14.7, called by `rmw_fastrtps` while it destroys the node. A stress test with six small publishers that stop at the same time had 2 such cases in 312 stops. `test_clock_shift` stops 12 nodes at the same time. It failed in 5 of 50 runs, each time only because one node did not end. The debugger was on two of these nodes and showed the same loop. The fault is outside of these packages. No recording is lost, because the recorder closes the bag before that point.

The launch tests check the exit codes strictly, so this fault can fail a test. `--retest-until-pass 2` repeats such a test.
