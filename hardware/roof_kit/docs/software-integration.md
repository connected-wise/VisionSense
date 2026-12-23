# Software integration

How the RK1 roof kit connects to the VisionSense ROS 2 stack: base system, drivers, protocols, time, topics, recording, updates and
bring-up order.

Nothing in this document has run on RK1 hardware, because no RK1 board exists yet. Two scripts did run and are named where they
matter: [generate.py](../software/generate.py) (frames and sensor list) and the frame codec in section 7.2.

**How facts are marked.** A plain link was opened and read, in most cases as the source file on GitHub. A link followed by *excerpt* was
read only in a search result, or comes from the project research, which is mostly search excerpts. Check those against the full document before you build on them.
"Calculated" and "assumed" mean what they say. Kit dimensions, ports and budgets come from [spec.yaml](../spec/spec.yaml).

## 1. Summary

| Topic | Decision |
|---|---|
| Base system | JetPack 7.2 (Jetson Linux 39.2), Ubuntu 24.04, kernel 6.8, ROS 2 Jazzy |
| Existing stack | `visionconnect` is ported, not rewritten. Detection, classification, lanes, ADAS, BEV, GUI and dashboard stay. The stereo pair and the stereo depth nodes are not used |
| New ROS packages | `rk1_msgs`, `rk1_cameras`, `rk1_bridge`, `rk1_bringup`, in the same workspace |
| Camera driver | V4L2 through the NVIDIA capture path. Start from a camera vendor's Thor package, adapted to RK-CAM4. This is the largest software risk |
| Lidar, radar | Public vendor drivers, configured but not modified |
| Time | GNSS PPS disciplines the I210 clock. The I210 is the PTP grandmaster. chrony steers the system clock from the I210 |
| Boards to module | One framed serial protocol for RK-NAV and RK-PWR, section 7 |
| Frames | [rk1.urdf](../software/rk1.urdf) and [sensors.yaml](../software/sensors.yaml), both generated from the spec |

```mermaid
flowchart LR
  subgraph kernel[Kernel]
    V[V4L2, 7 cameras]
    E[igb, I210]
    C[mcp251xfd, 5 CAN ports]
    U[UART2, UART5]
  end
  subgraph new[New or third party]
    RC[rk1_cameras]
    OS[ouster_ros]
    SM[umrr_ros2_driver]
    BR[rk1_bridge]
    REC[recorder]
  end
  subgraph old[Existing visionconnect nodes]
    D[detect] --> CL[classify]
    L[lanedet] --> A[adas] --> BV[bev]
    D --> BV
    BV --> UI[dashboard, gui]
  end
  V --> RC
  E --> OS
  C --> SM
  U --> BR
  BR -- "trigger times" --> RC
  RC --> D
  RC --> L
  BR -- "IMU, fix, heading" --> BV
  OS --> BV
  RC & OS & SM & BR --> REC
```

## 2. Base system

| Item | Today | RK1 |
|---|---|---|
| Module | Orin NX 16 GB | Jetson T4000, option T5000 |
| JetPack, Jetson Linux | 6.2, 36.4.3 ([release notes](https://docs.nvidia.com/jetson/archives/r36.4.3/ReleaseNotes/Jetson_Linux_Release_Notes_r36.4.3.pdf), *excerpt*) | 7.2, 39.2 ([NVIDIA announcement](https://forums.developer.nvidia.com/t/jetpack-7-2-jetson-software-goes-agentic-with-jetson-linux-39-2/372056), *excerpt*) |
| Kernel, Ubuntu | 5.15, 22.04 (same release notes, *excerpt*) | 6.8, 24.04 ([Seeed wiki](https://wiki.seeedstudio.com/flash_and_ota_jetpack_7.2/), *excerpt*) |
| CUDA, TensorRT | 12.6, 10.3 (same release notes, *excerpt*) | 13.2.1, 10.16.2 ([JetPack page](https://developer.nvidia.com/embedded/jetpack), *excerpt*) |
| GPU architecture for `CUDA_ARCHITECTURES` | 87 | 110, compute capability 11.0 ([support matrix](https://nvidia.github.io/TensorRT-Edge-LLM/0.11.0/user_guide/getting_started/support-matrix.html), *excerpt*) |
| ROS 2 | Humble, supported to May 2027 | Jazzy, supported to May 2029 ([REP-2000](https://github.com/ros-infrastructure/rep/blob/master/rep-2000.rst)) |

Why Jazzy: REP-2000 pairs Humble with Ubuntu 22.04 and Jazzy with Ubuntu 24.04. JetPack 7.2 gives Ubuntu 24.04, so Jazzy installs
from packages and Humble would have to be built from source or run in a container. Ubuntu 24.04 on arm64 is a Tier 1 platform for
Jazzy ([release page](https://docs.ros.org/en/jazzy/Releases/Release-Jazzy-Jalisco.html), *excerpt*).

Pin one Jetson Linux point release (39.2.x) for the whole kit fleet. The camera driver is built against one kernel source tree.

## 3. How the kit plugs into the existing stack

The tables describe the repository as read on 2026-12-23 (`visionconnect` 4.0.1). Where [CLAUDE.md](../../../CLAUDE.md) and the code
disagree, this document follows the code:

- CLAUDE.md says the launch script sets `FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA`. `launch_visionsense.sh:32` sets a shared memory profile instead.
- CLAUDE.md names the LightStereo node `stereo_depth`. `launch/visionsense.launch.py` starts `stereo_depth_ffs`.

### 3.1 Work that touches the whole package

| Change | Where |
|---|---|
| `CUDA_ARCHITECTURES` 87 to 110 | `CMakeLists.txt` lines 64, 69, 74 |
| Hard-coded `/opt/ros/humble` include paths | `CMakeLists.txt` from line 119. Replace with the ament targets |
| `find_package(vpi 3)` and `/opt/nvidia/vpi2/lib64` | `CMakeLists.txt` lines 37 and 59. Check the VPI version in JetPack 7.2 |
| `/opt/ros/humble/setup.bash`, `/home/jetson/VisionSense` | `launch_visionsense.sh` lines 32 and 45. Use the workspace path and `$ROS_DISTRO` |
| `jetson-utils`, `jetson-inference` | No confirmation was found that they build on JetPack 7.2. `rk1_cameras` does not need them. Test that build first, because `image_converter` and other shared code need them |
| TensorRT engines | Not portable between devices or versions. Rebuild each `.engine` from ONNX on the kit |
| DDS shared memory segment | `fastdds_profile.shm.xml` has 64 MB. Two full UYVY frame sets of seven cameras are 82.6 MB (calculated). Use 128 MB or more for the camera process, or pass images inside one process |
| Header stamps | `detect` and `lanedet` stamp their output with the current time (`node_detect.cpp:266`, `node_lanedet.cpp:244` and `:292`). They must copy the input stamp and frame |

### 3.2 Node by node

"Stays" means only the common porting work above.

| Node | Verdict | What changes |
|---|---|---|
| `camera_stereo` | Not used | Reads one 3840 x 1200 side-by-side device and stamps after capture (`node_camera_stereo.cpp:311`). Replaced by `rk1_cameras` |
| `stereo_depth`, `stereo_depth_ffs` | Out of scope | The seven cameras do not form a rectified stereo pair. Range comes from lidar and radar |
| `detect` | Changes | One subscription and `BATCH_SIZE 1` today (`node_detect.cpp:18`). Phase 1: run it on `front_wide` only. Phase 2: batch of up to seven, one tracker per camera, and an output message with a header |
| `classify` | Stays | Works on sign crops of any size. Bind it to `front_wide` or `front_tele` |
| `lanedet` | Small change | Input `front_wide`. Re-tune `crop_ratio` (0.60 in `config.yaml:89`) with `scripts/lanedet_crop_calibrator.py`, because lens and mounting height differ |
| `adas` | Small change | New image size parameters. Measure `ref_center_x_normalized` again on the car |
| `bev` | Changes | See below |
| `imu_gps` | Not used | Its I2C IMU and `gpsd` input are replaced by `rk1_bridge`. Remap the new topics to `/imu_gps/imu/data`, `/imu_gps/gps/fix` and `/imu_gps/gps/velocity` |
| `driver_monitor` | Optional | Works from any image topic (`camera_topic`). An interior camera can use the spare port B4. The IMX219 service has no hardware on RK1 |
| `dashboard` | Changes | Selects between two cameras today. Needs seven, plus power, time and recorder status. It listens on all interfaces and the code shows no login, so see section 13 |
| `gui` | Small change | Constants `CAM_FX` and `CAM_CX` (`node_gui.cpp:151` and `:153`) must come from `CameraInfo` |

`bev` needs four fixes before its output can be trusted on the kit:

1. **Yaw sign.** The node keeps yaw as 0 = north, clockwise positive, and adds `gz * dt` (`node_bev.cpp:313`). An IMU with z up
   (REP-103) reads positive counter-clockwise. The sign must be negative, or the node must use the new heading topic.
2. **Camera height and pitch.** `camera_height_m` is 1.2. On the reference vehicle `front_wide` is 1.849 m above ground and looks
   4 degrees down (spec). The flat ground projection has no pitch term today.
3. **Intrinsics.** It reads `K_left` from `stereo_calib.yaml`. It must read the calibration of `front_wide`.
4. **Range.** It uses the stereo depth image. Replace this with lidar points projected into the camera, using the URDF.

Messages: `Detect.msg`, `Track.msg`, `Signs.msg` and `Lanes.msg` have no header of their own, and `Detect.msg` carries the full image. With seven
cameras that copies every frame again. Add a `std_msgs/Header` and drop the embedded image in a version 2 of these messages. Keep the old
ones until `gui` and `dashboard` are ported.

### 3.3 New packages

| Package | Content |
|---|---|
| `rk1_msgs` | `CameraTrigger`, `TimeStatus`, `PowerState`, `PowerChannels`, `NavHealth`, `KitEvent`, `CanFrames`. Fields follow section 7 |
| `rk1_cameras` | C++ component. Opens seven V4L2 devices, matches each frame to a trigger time (section 8.5), publishes images and `CameraInfo` |
| `rk1_bridge` | C++ node. One serial thread per board, ROS topics and services, NMEA RMC server for ts2phc, shutdown and firmware update |
| `rk1_bringup` | Launch files, udev and systemd files, driver configuration, `rk1.urdf`, `sensors.yaml` |

Image encodings: `cv_map` in `src/common/include/common.h:24` accepts `mono8`, `bgr8`, `rgb8`, `mono16` and `rgba8`, not UYVY. So `rk1_cameras` also publishes
a scaled `rgb8` image for the existing nodes and keeps the full UYVY frame for the recorder. Load `rk1_cameras`, `detect`, `lanedet` and the recorder as components in
one process where possible. ROS 2 can then hand over image pointers instead of copies
([intra-process demo](https://docs.ros.org/en/jazzy/Tutorials/Demos/Intra-Process-Communication.html)). Follow the repository rules: CUDA kernels in
`src/cuda/`, no helper processes, no rosbridge.

## 4. Device tree

### 4.1 Camera control bus

RK-CAR is derived from the Antmicro Thor baseboard and RK-CAM4 from the Antmicro GMSL deserializer
([baseboard](https://github.com/antmicro/jetson-agx-thor-baseboard)). The table was read from the netlist and
schematics of those reference designs. Check it against the final RK-CAR and RK-CAM4 schematics before use.

| Item | Value |
|---|---|
| Module bus | I2C4, 1.8 V, pins J1 D61 (clock) and E60 (data) |
| Multiplexer | PI4MSD5V9548A, address 0x70, eight channels |
| Channels 0 and 1 | FFC J11, RK-CAM4-A. Both channels reach the same deserializer. Use channel 0, leave channel 1 disabled |
| Channels 2 and 3 | FFC J10, RK-CAM4-B. Use channel 2, leave channel 3 disabled |
| Deserializer address | 0x27 (7 bit) on both boards. The boards share one strap setting, so only the multiplexer separates them |
| Serializer address | 0x40 (7 bit) in the [kernel binding example](https://github.com/torvalds/linux/blob/v7.4/Documentation/devicetree/bindings/media/i2c/maxim,max96717.yaml). Read it from the camera datasheet |

All four cameras of a board answer at the same addresses, so the deserializer driver must translate them. Alias plan (7 bit), unique
over both boards so that a log line names one camera:

| Camera | Board, port | Serializer | Camera control | Camera EEPROM |
|---|---|---|---|---|
| native address | | 0x40 | 0x5D | 0x51 |
| C0 front_wide | A1 | 0x41 | 0x11 | 0x61 |
| C1 front_tele | A2 | 0x42 | 0x12 | 0x62 |
| C2 left_cross | A3 | 0x43 | 0x13 | 0x63 |
| C3 right_cross | A4 | 0x44 | 0x14 | 0x64 |
| C4 rear_left | B1 | 0x45 | 0x15 | 0x65 |
| C5 rear_right | B2 | 0x46 | 0x16 | 0x66 |
| C6 rear_tele | B3 | 0x47 | 0x17 | 0x67 |
| spare | B4 | 0x48 | 0x18 | 0x68 |

The native values 0x5D and 0x51 come from the
[Sensing overlay for Thor](https://github.com/SENSING-Technology/nvidia-jetson-camera-drivers). Another ISX031 vendor can use others. No alias
collides with 0x27, 0x40 or 0x70.

### 4.2 CSI ports

| Port | Module lanes | `port-index`, `tegra_sinterface` | Cameras, virtual channel |
|---|---|---|---|
| J11 CAM0 | CSI2 + CSI3, four lanes | 2, `serial_c` | C0 on 0, C1 on 1 |
| J11 CAM1 | CSI0 + CSI1 | 0, `serial_a` | C2 on 0, C3 on 1 |
| J10 CAM2 | CSI4 + CSI5 | 4, `serial_e` | C4 on 0, C5 on 1 |
| J10 CAM3 | CSI6 + CSI7 | 6, `serial_g` | C6 on 0, spare on 1 |

Index values 0 and 2 are used in the Sensing overlay. Values 4 and 6 follow the same pattern and are assumed. A forum answer states that the
controllers sit on CSI0 to CSI4 and CSI6, and that CSI5 and CSI7 only work as the upper half of a four-lane port
([thread](https://forums.developer.nvidia.com/t/t5000-csi-lane-configurations/360309), *excerpt*). The plan above respects that.

Lane rate: two cameras need 0.71 Gbit/s of active video per lane (calculated, [data.json](../analysis/results/data.json)). Users report
time-outs above 1.5 Gbit/s per lane with the MAX96724 on Thor
([thread](https://forums.developer.nvidia.com/t/max96724-4-lane-csi-4x1920x1536-yuv422-30-on-jetson-thor-r38-4-1-5-gbps-too-small-2-0-gbps-times-out/386056), *excerpt*).
Set 1.2 Gbit/s first and do not go above 1.5. Vendor overlays that put four cameras on one port need about 2 Gbit/s and must be changed for RK1.

### 4.3 Overlay outline, NVIDIA capture path

This is the planned shape of the first overlay. It passes the device tree compiler with the placeholders filled in, and has not run on a module. Property names follow the Sensing overlay. `rk1,...` strings and lane settings are placeholders.

```dts
/dts-v1/;
/plugin/;
/ {
    overlay-name = "RK1 cameras";
    /* add the T4000 string from /proc/device-tree/compatible of the real module */
    compatible = "nvidia,tegra264";

    fragment@0 {
        target-path = "/bus@0/i2c@XXXXXXXX";          /* controller of module pins I2C4, from the pinmux sheet */
        __overlay__ {
            #address-cells = <1>; #size-cells = <0>;
            status = "okay";
            clock-frequency = <100000>;
            i2c-mux@70 {
                compatible = "nxp,pca9548";            /* PI4MSD5V9548A is register compatible: check */
                reg = <0x70>;
                #address-cells = <1>; #size-cells = <0>;
                i2c@0 {                                 /* RK-CAM4-A */
                    reg = <0>; #address-cells = <1>; #size-cells = <0>;
                    max96724_a: deserializer@27 { compatible = "rk1,max96724"; reg = <0x27>; };
                    cam_c0@11 {
                        compatible = "rk1,isx031-gmsl2";
                        reg = <0x11>;  def-addr = <0x5d>;   /* alias, native */
                        rk1,deserializer = <&max96724_a>;  rk1,gmsl-port = <0>;
                        mode0 {
                            num_lanes = "4";       tegra_sinterface = "serial_c";
                            vc_id = "0";           phy_mode = "DPHY";
                            mode_type = "yuv";     pixel_phase = "uyvy";
                            active_w = "1920";     active_h = "1536";
                            csi_pixel_bit_depth = "16";
                            serdes_pix_clk_hz = "300000000";   /* 1.2 Gbit/s x 4 lanes / 16 bit */
                        };
                        ports { #address-cells = <1>; #size-cells = <0>;
                            port@0 { reg = <0>; endpoint {
                            vc-id = <0>; port-index = <2>; bus-width = <4>;
                            remote-endpoint = <&csi_in0>; }; }; };
                    };
                    /* cam_c1@12 vc 1, cam_c2@13 serial_a vc 0, cam_c3@14 serial_a vc 1 */
                };
                i2c@2 { reg = <2>; /* RK-CAM4-B: deserializer@27, cam_c4@15 ... cam_c6@17 */ };
            };
        };
    };
    /* fragment@1: tegra-capture-vi and nvcsi with num-channels = <7>, one channel per camera,
       and tegra-camera-platform with one module entry per camera */
};
```

Rules for the real file:

- Take lane order and polarity from the RK-CAR and RK-CAM4 schematics. The CSI pairs on J10 and J11 are not in numerical order.
- Enable only the CSI ports that have a board fitted. Keep one overlay with A and B and one with A alone for bring-up.
- Leave carrier signals VSYNC_CAM0 to 3 (GPIO45 to 48) as inputs. FSYNC comes from RK-NET J8 and J9. Two drivers on one line must not happen.

### 4.4 Mainline outline

The kernel now has a driver for this chip, see section 5.1. Its binding describes the same hardware in a different way: the
deserializer owns an address translator and one bus per GMSL link
([binding](https://github.com/torvalds/linux/blob/v7.4/Documentation/devicetree/bindings/media/i2c/maxim,max96712.yaml)).

```dts
deserializer@27 {
    compatible = "maxim,max96724";
    reg = <0x27>;
    i2c-alias-pool = <0x41 0x42 0x43 0x44>;
    i2c-atr {
        #address-cells = <1>; #size-cells = <0>;
        i2c@0 { reg = <0>; #address-cells = <1>; #size-cells = <0>;
            serializer@40 { compatible = "maxim,max96717f"; reg = <0x40>; gpio-controller; #gpio-cells = <2>;
                            /* i2c-atr with the camera, GPIO pin node for frame sync */ };
        };
        /* i2c@1 to i2c@3 */
    };
    ports { /* port@0 to port@3: GMSL links. port@4, port@5: CSI-2 outputs, data-lanes = <1 2 3 4>, bus-type D-PHY */ };
};
```

### 4.5 RK-NET, UART and GPIO

| Function | Module resource | Device tree work |
|---|---|---|
| I210 | PCIe C2, one lane | Enable controller C2 in the UPHY configuration. No child node needed |
| NVMe | PCIe C5, four lanes | As on the reference carrier |
| 10GBASE-T uplink | One MGBE port | Copy the MGBE node of the reference design. Delete the speed token of unused MGBE ports ([NVIDIA note](https://github.com/nvidia/skills/blob/main/skills/jetson-customize-uphy/SKILL.md)) |
| Five CAN controllers | SPI1 CS0 and CS1, SPI2 CS0, SPI3 CS0 and CS1 | One node per chip select, below |
| Switch management | I2C7, reset and interrupt, table below | None in the first image, see section 5.6 |
| RK-NAV | UART2 | Enable the high-speed UART node, 921600 baud |
| RK-PWR | UART5 | Same |
| PPS to the module | GPIO57, table below | `pps-gpio`, or a timestamping consumer. Should be an always-on (AON) pin, see section 8.6 |

RK-NET signals on the FMC+ connector. The RK-NET names and connector pins come from
[j1_signals.py](../electronics/rk-net/j1_signals.py), the module pins from the reference carrier's netlist, both read on 2026-12-23. The RK-NET schematic was not finished then, so check the table against it.

| RK-NET signal | J18 pin | Module pin, name on the carrier symbol |
|---|---|---|
| CAN_INT0 | H25 | J18, GPIO50 |
| CAN_INT1 | H26 | H5, GPIO59 |
| CAN_INT2 | C26 | K6, GPIO60 |
| CAN_INT3 | C27 | J5, GPIO63 |
| CAN_INT4 | G16 | G19, GPIO58 |
| PPS | G13 | G18, GPIO57 |
| SW_INT | G15 | H17, GPIO62 |
| SW_RST | G12 | H16, GPIO61 |

GPIO57, 58, 61 and 62 are the I2S3 port on the reference carrier. The pinmux must set them to plain GPIO. Which CAN channel, chip select and interrupt belong together is for the RK-NET schematic to say. The Linux
GPIO number of each pin comes from NVIDIA's pinmux spreadsheet.

```dts
clocks { can_osc: can-osc { compatible = "fixed-clock"; #clock-cells = <0>; clock-frequency = <40000000>; }; };  /* from RK-NET */

&spi_for_module_SPI2 {
    #address-cells = <1>; #size-cells = <0>;
    status = "okay";
    can@0 {                                              /* R0, front radar */
        compatible = "microchip,mcp251863", "microchip,mcp2518fd";
        reg = <0>;
        spi-max-frequency = <17000000>;
        clocks = <&can_osc>;
        interrupts-extended = <&gpio_main PIN IRQ_TYPE_LEVEL_LOW>;   /* port and line of CAN_INT0, from the pinmux sheet */
    };
};
```

`reg`, `interrupts` and `clocks` are required and `microchip,mcp251863` is a valid compatible in kernel 6.8
([binding](https://github.com/torvalds/linux/blob/v6.8/Documentation/devicetree/bindings/net/can/microchip,mcp251xfd.yaml)). The driver limits the SPI clock to
0.85 times half the oscillator ([source](https://github.com/torvalds/linux/blob/v6.8/drivers/net/can/spi/mcp251xfd/mcp251xfd-core.c)). That is 17 MHz for a 40 MHz
oscillator and 8.5 MHz for 20 MHz. Five radars with full target lists need about 4.4 Mbit/s of SPI traffic
in total (calculated, [data.json](../analysis/results/data.json)).

Pinmux: generate the pinmux and GPIO files for RK-CAR with NVIDIA's Thor pinmux spreadsheet, as the
[bring-up guide](https://docs.nvidia.com/jetson/archives/r39.2/DeveloperGuide/HR/JetsonModuleAdaptationAndBringUp/JetsonThorAdaptationBringUp.html) (*excerpt*)
describes. The carrier also needs a programmed ID EEPROM: a custom carrier without one stopped early in boot
([thread](https://forums.developer.nvidia.com/t/t4000-on-custom-carrier-board-boot-fails-at-cpubl-cvb-eeprom-not-found/389382), *excerpt*).

## 5. Driver status

| Part | Driver | Status on JetPack 7.2 | Work |
|---|---|---|---|
| MAX96724 + MAX96717F | None from NVIDIA. Mainline from Linux 7.4 | Vendor package or backport | High |
| ISX031 camera | Vendor packages, no mainline driver | Public packages for Thor | High, together with the row above |
| Ouster OS1 | `ouster_ros` | Supports Jazzy | Low, configuration |
| smartmicro 171, 169 | `umrr_ros2_driver` | Supports Jazzy. CAN FD support not confirmed | Medium |
| MCP251863 | `mcp251xfd` | In kernel 6.8. Check that the image has the module | Low to medium |
| I210 | `igb` | In kernel 6.8 | Low |
| KSZ9567 | None needed as a plain switch | Works without a driver | Low |
| GNSS receiver, IMU | RK-NAV firmware and `rk1_bridge` | To be written | Medium |

### 5.1 MAX96724 and MAX96717F

**Mainline.** The driver was merged for Linux 7.4. The directory `drivers/media/i2c/maxim-serdes` is in tag v7.4 and not in v7.3 (checked in the source tree). Its
[Kconfig](https://github.com/torvalds/linux/blob/v7.4/drivers/media/i2c/maxim-serdes/Kconfig) lists MAX96724 and MAX96717F. Older forum answers and the first project research say
there is no mainline driver. They are out of date.

It does not solve RK1 by itself, for three reasons:

1. JetPack 7.2 has kernel 6.8, so the driver and its V4L2 dependencies must be backported.
2. It is a media controller driver. The NVIDIA capture driver is outside the mainline tree, and nobody was found who has joined the two.
3. The [deserializer source](https://github.com/torvalds/linux/blob/v7.4/drivers/media/i2c/maxim-serdes/max96724.c) has no support for forwarding a frame sync input
   to the links. RK1 needs that. The [serializer binding](https://github.com/torvalds/linux/blob/v7.4/Documentation/devicetree/bindings/media/i2c/maxim,max96717.yaml) does describe GPIO
   forwarding on the camera side.

**NVIDIA.** A forum answer says there is no MAX96724 driver from NVIDIA and points to the MAX9295 and MAX9296 sources as a pattern
([thread](https://forums.developer.nvidia.com/t/sources-for-the-max96724-deser-driver/326033), *excerpt*).

**Vendor.** Sensing publishes Thor packages for its own eight-port board, with its ISX031 camera
([repository](https://github.com/SENSING-Technology/nvidia-jetson-camera-drivers), the JetPack 7.2.2 overlay was read). Its
[support table](https://github.com/SENSING-Technology/nvidia-jetson-camera-drivers/blob/HEAD/Jetson%20AGX%20Thor%20Devkit/TRD1_G2A/Readme.md) lists the ISX031 cameras for JetPack 7.0, 7.1, 7.2 and 7.2.2.

**Plan.** Take the vendor package, prove it on a development board, then change address, multiplexer, CSI routing, lane rate and frame sync for RK-CAM4. Keep the register
sequence for the deserializer in one table so that the mainline driver can replace it later. Ask the camera vendor for the source and its licence before the first
order. Start with V4L2, not with the SIPL framework. A user report shows SIPL giving no frames for GMSL UYVY on JetPack 7.2 while V4L2 worked
([thread](https://forums.developer.nvidia.com/t/jp7-2-thor-sipl-gmsl-yuv422-uyvy-icp-timeout-v4l2-ok-serdes-gold-aligned-passive-mode-still-0-frames/383949), *excerpt*). The evidence is mixed: the
Sensing table marks its ISX031 cameras as supported with SIPL on 7.2, but has no SIPL entry for them on 7.2.2. Its other column, named Argus, says yes for both versions. We take that to be the kernel driver path, because the overlay
we read is a kernel capture overlay. Ask Sensing.

### 5.2 ISX031 cameras

The camera has its own image processor and sends UYVY, so the Jetson ISP is not used and needs no tuning. No ISX031 entry exists in the mainline
[sensor list](https://github.com/torvalds/linux/blob/master/drivers/media/i2c/Kconfig). Advantech's index lists JetPack 7.2 ISX031 packages from Leopard and oToBrite for its own Thor computer
([list](https://github.com/advantech-edge-ai/MIC-AI-camera-driver/blob/main/internet_list.sh)), so other suppliers exist.

The driver must do more than start the stream:

- set external trigger mode and route FSYNC. In the Sensing camera the trigger enters through serializer pin MFP7
  (project research CAM-17 in the [source register](source-register.csv), *excerpt*),
- report GMSL link lock, CSI errors and dropped frames for each camera,
- read the camera EEPROM (serial number, factory intrinsics if present),
- recover one camera after a cable fault without stopping the other six.

### 5.3 Ouster lidar

[ouster-ros](https://github.com/ouster-lidar/ouster-ros/tree/ros2), branch `ros2`, supports Humble and Jazzy. Release 0.15.2 adds the Rev 8 sensors
([changelog](https://github.com/ouster-lidar/ouster-ros/blob/ros2/CHANGELOG.rst)). Parameters that matter for RK1, all from the driver's
[parameter file](https://github.com/ouster-lidar/ouster-ros/blob/ros2/ouster-ros/config/driver_params.yaml):

```yaml
ouster/os_driver:
  ros__parameters:
    sensor_hostname: '192.168.60.10'
    udp_dest: '192.168.60.1'
    lidar_mode: 1024x10
    timestamp_mode: TIME_FROM_PTP_1588
    ptp_utc_tai_offset: -37.0          # PTP time is TAI, ROS time is UTC
    phase_lock_enable: true
    phase_lock_offset: 0               # millidegrees. Set so that the beam passes the car's front at the PPS edge
    sensor_frame: lidar_top_base_link
    point_cloud_frame: lidar_top_base_link
    pub_static_tf: false               # the URDF owns the frames
    proc_mask: PCL|RAW|TLM
```

Phase lock holds the spin to 0.5 degrees, or 139 us at 10 Hz ([Ouster documentation](https://docs.ouster.com/sensor-docs/firmware/multi-sensor-synchronization), *excerpt*). The cameras run
at 30 Hz from the same PPS, so every third camera frame falls at the same beam angle.

Mount the lidar with its connector to the rear. Ouster's sensor frame has x forward and the connector in the negative x direction
([coordinate system](https://docs.ouster.com/sensor-docs/coordinate-system), *excerpt*; the excerpts are not fully consistent, so check with a target in front of the car).

### 5.4 smartmicro radars over CAN FD

[smartmicro_ros2_radars](https://github.com/smartmicro/smartmicro_ros2_radars), package `umrr_ros2_driver`, runs on Humble and Jazzy. The build downloads a closed library
(`smart_extract.sh`, with a licence prompt). It cannot be a plain package dependency, and the arm64 build needs a path change in its `CMakeLists.txt`.

Interface names, one radar per interface as the driver requires:

| Radar | Interface | SPI chip select (proposal, RK-NET decides) | Data rate of the radar | Driver model |
|---|---|---|---|---|
| R0 front, 171 | `radar0` | SPI2 CS0 | 2 Mbit/s ([product sheet](https://www.smartmicro.com/wp-content/uploads/2026/04/Product-Sheet-DRVEGRD-152-and-DRVEGRD-171.pdf), *excerpt*) | `umrra4_can_v2_0_0` |
| R1 front left, 169 | `radar1` | SPI1 CS0 | 5 Mbit/s ([product sheet](https://www.smartmicro.com/wp-content/uploads/2026/04/Product-Sheet-DRVEGRD-169.pdf), *excerpt*) | `umrr9f_can_v4_0_0` |
| R2 front right, 169 | `radar2` | SPI1 CS1 | 5 Mbit/s | same |
| R3 rear left, 169 | `radar3` | SPI3 CS0 | 5 Mbit/s | same |
| R4 rear right, 169 | `radar4` | SPI3 CS1 | 5 Mbit/s | same |

Bind names to chip selects, not to probe order. One file per interface, `/etc/systemd/network/10-radar0.link`:

```ini
[Match]
Path=platform-*.spi-cs-0        # exact value: udevadm info /sys/class/net/can0 | grep ID_PATH=
[Link]
Name=radar0
```

```bash
ip link set radar0 type can bitrate 500000 dbitrate 2000000 fd on restart-ms 100 berr-reporting on
ip link set radar1 type can bitrate 500000 dbitrate 5000000 fd on restart-ms 100 berr-reporting on
ip link set radar0 txqueuelen 100 up
```

The 500 kbit/s arbitration rate is assumed. Sample points must match the radar's documents.

Driver parameters for the first radar. The others repeat the pattern. Field names come from the driver's
[template](https://github.com/smartmicro/smartmicro_ros2_radars/blob/master/umrr_ros2_driver/param/radar.params.template.yaml):

```yaml
/smart_radar:
  ros__parameters:
    master_inst_serial_type: can_based
    master_data_serial_type: can_based
    adapters:
      adapter_0: {hw_type: "can", hw_dev_id: 10, hw_iface_name: "radar0", baudrate: 500000}
    sensors:
      sensor_0:
        link_type: "can"
        pub_type: "target"
        model: "umrra4_can_v2_0_0"       # R1 to R4: umrr9f_can_v4_0_0
        uifname: "umrra4_automotive"     # R1 to R4: umrr9f_t169_automotive, version 4.0.0
        uifmajorv: 2
        uifminorv: 0
        uifpatchv: 0
        id: 100
        dev_id: 10                       # the adapter above
        inst_type: "can_based"
        data_type: "can_based"
        frame_id: "radar_front_link"
        history_size: 10
```

The model name includes the interface version. The radar firmware must match it.

**Open risk.** The driver's readme and examples configure classic CAN at 500 kbit/s. A search of the repository (commit `12c8707e`) found no mention of CAN FD or a data bit rate. On classic
CAN at 500 kbit/s a full list of 255 targets needs 2.5 times the 55 ms cycle, and about 70 targets fit (calculated with 16 bytes per target, [data.json](../analysis/results/data.json)). Ask smartmicro in writing whether the
SocketCAN path runs CAN FD at 2 and 5 Mbit/s. If not, there are two ways out: write a decoder from the vendor's CAN interface document, or use the radar's Ethernet port with a different RK-NET.

Kernel notes: a forum post says a fix for SPI transmit with this CAN family was not in JetPack 7.1
([thread](https://forums.developer.nvidia.com/t/mcp2518fd-can-receive-works-sending-does-not-work/356562), *excerpt*). Check early that it is in 39.2, by sending as well as receiving.

### 5.5 I210 Ethernet

The `igb` driver gives a hardware clock with two external time stamp channels on four software definable pins (SDP)
([source](https://github.com/torvalds/linux/blob/v6.8/drivers/net/ethernet/intel/igb/igb_ptp.c)). PPS arrives on SDP0. Rename the port with a `.link` file to `sens0` and give it 192.168.60.1/24.
The I210 needs its non-volatile memory programmed at board test, with configuration and MAC address. Without it the chip does not come up as a normal network port (general
knowledge, check Intel's datasheet).

### 5.6 KSZ9567 switch

The kernel can run this switch as a managed switch (DSA). **Do not do that on rev A.** In kernel 6.8 the DSA code refuses hardware time stamping on the host port when the switch
itself supports PTP ([`conduit.c`](https://github.com/torvalds/linux/blob/v6.8/net/dsa/conduit.c)). The I210 could then not be the grandmaster. The switch clock cannot take its place, because
its driver has periodic outputs but no external time stamp input ([`ksz_ptp.c`](https://github.com/torvalds/linux/blob/v6.8/drivers/net/dsa/microchip/ksz_ptp.c)), so PPS cannot discipline it.

Rev A plan:

1. The switch starts from its straps as a plain switch. No device tree node, no driver.
2. PTP uses the default profile over UDP. The gPTP profile uses link-local frames that a plain switch does not forward.
3. A small tool on the management bus turns on the switch's end-to-end transparent clock, so that frames report their waiting time. The registers must be taken from the KSZ9567 datasheet, which was not opened.

Step 3 matters. One full Ethernet frame blocks a 1 Gbit/s port for 12.3 us, which is a clock error of up to 6.2 us when it hits one direction only (calculated). The lidar budget is 10 us.

### 5.7 GNSS receiver and IMU

The [RK-NAV design](../electronics/rk-nav) puts a Septentrio mosaic-G5 P3H and a TDK IIM-42652 IMU behind an STM32G474 microcontroller (read from `rk_nav.py` on 2026-12-23).
The host never talks to these chips. It gets decoded messages, defined in section 7.

- The public [septentrio_gnss_driver](https://github.com/septentrio-gnss/septentrio_gnss_driver) supports Jazzy and names the mosaic-G5 as tested. Use it on the bench with an
  evaluation board as a reference to check `rk1_bridge` against. It is not part of the kit image.
- The firmware asks the receiver for these binary blocks: PVTGeodetic, PosCovGeodetic, VelCovGeodetic, AttEuler, AttCovEuler, AuxAntPositions, ReceiverTime, xPPSOffset, ExtEvent, RFStatus, QualityInd and GALAuthStatus
  ([mosaic-G5 documents](https://github.com/sparkfun/SparkFun_GNSS_mosaic-G5_P3/tree/main/docs/assets/component_documentation)).
- Receiver settings that belong to the kit: multi-antenna attitude on, attitude offset +90 degrees because the heading antenna A1 is on the right of A0, PPS one per second, UTC, 100 ms wide, event A on the rising edge. With this antenna layout the
  receiver's "pitch" value is the roll of the car (same reference guide).
- IMU stream: the firmware reads the sensor at 1 kHz on its data-ready signal, averages five samples and sends 200 Hz. The time stamp is the middle of the averaged window, corrected for the sensor's filter delay. Axes are turned into `imu_link` before sending.

## 6. Frames and generated files

[generate.py](../software/generate.py) reads the spec and writes two files. It checks them every time it runs.

```bash
python3 generate.py            # write and check
python3 generate.py --check    # check only, for CI
```

**`rk1.urdf`** has `base_link`, `rk1_kit_link` and one frame for each sensor. Axes follow
[REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst): x forward, y left, z up. Each camera also has an `_optical` frame with z forward, x right and y down.
`base_link` lies on the ground below the kit origin, 1.765 m down on the reference vehicle. Everything above `base_link` (`odom`, `map`, `earth`) belongs to the user's localisation, as in
[REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst).

| Frame | Origin |
|---|---|
| `lidar_top_link` | Optical centre of the lidar |
| `lidar_top_base_link` | Mounting face, 37 mm lower. Point clouds use this frame |
| `radar_front_link`, `radar_front_left_link`, ... | Radar position in the spec |
| `camera_front_wide_link`, `camera_front_wide_optical`, ... | Camera position in the spec |
| `gnss_main_link`, `gnss_heading_link`, `imu_link` | Antennas and IMU |

The spec writes pitch as elevation, up positive. URDF pitch is positive downwards. The script changes the sign and says so in the file.

Check result of 2026-12-23: 24 sensor frames compared, worst position error 0.000 um, worst angle error 0.0000004 degrees, no missing or extra frames. The check walks the joints of the parsed URDF and compares each axis with a
direction calculated separately from the spec. A second, independent URDF parser (`yourdfpy`) also loaded the file: 26 links, 25 joints, one root.

These are design poses. The factory calibration replaces them, one file per serial number ([manufacturing plan, section 5](manufacturing-and-test.md)).

**`sensors.yaml`** lists topics, frames, ports, CSI mapping and intrinsics. The intrinsics are **nominal**: focal length from the horizontal field of view, centre of the image, no distortion.
Each entry says `nominal: true, calibrated: false`. `rk1_cameras` must publish them with zeroed `K` in `CameraInfo` until a calibration exists, which marks the camera as uncalibrated in ROS.

| Lens | Nominal focal length | Model | Vertical field: calculated, spec |
|---|---|---|---|
| 118 degrees | 932.3 px | equidistant | 94.4, 92 |
| 60 degrees | 1662.8 px | plumb_bob | 49.6, 47 |
| 30 degrees | 3582.8 px | plumb_bob | 24.2, 24 |

The small vertical differences are normal: a real lens is neither ideal model.

## 7. Serial protocol

One protocol for both links. It is new, defined here, and no firmware implements it yet.

| Link | Path | Settings |
|---|---|---|
| RK-NAV | UART2, RK-NET J7, RS-422, RK-NAV J1 | 921600 baud, 8N1, no flow control |
| RK-PWR | UART5, RK-NET J12, 3.3 V, RK-PWR J12 | Same |
| RK-CAB | Behind RK-PWR on the service CAN bus | RK-PWR forwards its data |

Why 921600: the RK-NAV messages below need 14.1 kB/s, which is 122 % of a 115200 baud link and 15 % of a 921600 baud link (calculated). The remaining room carries raw GNSS data and CAN frames.

### 7.1 Frame

All numbers are little endian. Floats are IEEE 754. There is no padding.

| Offset | Field | Type | Meaning |
|---|---|---|---|
| 0 | type | u8 | Message ID |
| 1 | version, flags | u8 | Bits 7 to 4: protocol version, now 1. Bit 0: time is locked to GNSS. Bit 1: time is in holdover. Other bits 0 |
| 2 | seq | u16 | Counts up by one per frame and direction. A gap means lost frames |
| 4 | time | u64 | Nanoseconds. TAI since 1970-01-01 if bit 0 or bit 1 is set, otherwise time since the board started |
| 12 | payload | 0 to 240 bytes | See the tables |
| end | crc | u32 | CRC-32 as in Ethernet and zlib, over all bytes before it. The check value for the text `123456789` is 0xCBF43926 |

The frame is then COBS encoded, which removes all zero bytes, and closed with one 0x00. The longest frame on the wire is 258 bytes. After an error the receiver skips to the next 0x00.

Rules:

- A receiver ignores unknown message types and extra bytes at the end of a known payload. New fields go at the end. Any other change raises the version.
- Commands (types with "ACK" in the table) are answered within 100 ms. The sender repeats with the same `seq` after 200 ms, three times. The receiver must treat a repeated `seq` as the same command.
- TAI has no leap seconds. The host converts to UTC with the offset in TIME_STATUS.
- RK-PWR has no PPS. The host finds its clock offset with TIME_REQ once per second. The frame time on the wire is below 0.5 ms, so an error below 1 ms is expected. Measure it.

### 7.2 Reference codec

This code was extracted from this document and run on 2026-12-23. It passed 7,200 random COBS cases against a second encoder, 241 frame round trips and 241 single bit error tests.

```python
import struct, zlib

def cobs(data):
    out, block = bytearray(), bytearray()
    for b in data + b"\0":              # the added zero closes the last block
        if b:
            block.append(b)
            if len(block) < 254:
                continue
        out += bytes([len(block) + 1]) + block
        block.clear()
    return bytes(out)

def uncobs(data):
    out, i = bytearray(), 0
    while i < len(data):
        n = data[i]
        if n == 0 or i + n > len(data):
            raise ValueError("bad COBS block")
        out += data[i + 1:i + n]
        i += n
        if n < 255 and i < len(data):
            out.append(0)
    return bytes(out)

def encode(msg_type, seq, time_ns, payload, flags=0):
    body = struct.pack("<BBHQ", msg_type, 0x10 | flags, seq, time_ns) + payload
    return cobs(body + struct.pack("<I", zlib.crc32(body))) + b"\0"

def decode(raw):                        # raw is one frame without the closing 0x00
    data = uncobs(raw)
    if len(data) < 16:
        raise ValueError("short frame")
    body, (crc,) = data[:-4], struct.unpack("<I", data[-4:])
    if zlib.crc32(body) != crc:
        raise ValueError("bad CRC")
    msg_type, vf, seq, t = struct.unpack("<BBHQ", body[:12])
    return msg_type, vf >> 4, vf & 15, seq, t, body[12:]
```

Example, switch radar R2 on (type 0x51, seq 7, time 0, payload `05 01`):

```text
04 51 10 07 01 01 01 01 01 01 01 01 07 05 01 aa d8 50 a1 00
```

### 7.3 Messages for both boards

Direction: "up" is board to host, "down" is host to board. Size is the payload.

| ID | Name | Direction, rate | Size | Fields |
|---|---|---|---|---|
| 0x01 | INFO | up, at start and every 10 s | 28 | board u8 (1 RK-NAV, 2 RK-PWR, 3 RK-CAB), hw_rev u8, reset_cause u8, boot_slot u8, fw_major u8, fw_minor u8, fw_patch u16, build_id u32, uid u8[12], uptime_s u32 |
| 0x02 | ACK | both | 4 | acked_type u8, result u8 (0 ok, 1 unknown, 2 bad value, 3 not allowed now, 4 busy, 5 failed), acked_seq u16 |
| 0x03 | LOG | up, on event | 1 to 240 | level u8, text in UTF-8 |
| 0x04 | TIME_REQ | down, 1 Hz | 8 | t1 u64, host TAI ns |
| 0x05 | TIME_RESP | up | 24 | t1 u64, t2 u64 receive, t3 u64 send, both in board time |
| 0x06 | GET | down | 4 | type u8 of the message to send once, reserved u8, param_id u16 |
| 0x07 | PARAM_SET | down, ACK | 8 | param_id u16, value_type u8, store u8 (1 writes flash), value 4 bytes |
| 0x08 | PARAM_VALUE | up | 8 | same as PARAM_SET |
| 0x09 | FW_BEGIN | down, ACK | 104 | target u8 (board number as in INFO), reserved u8[3], image_size u32, sha256 u8[32], signature u8[64] |
| 0x0A | FW_DATA | down, ACK | 5 to 236 | offset u32, data |
| 0x0B | FW_END | down, ACK | 1 | action u8 (0 abort, 1 verify and use at next start) |
| 0x0C | RESET | down, ACK | 1 | mode u8 (1 normal, 2 boot loader, 3 factory parameters) |

### 7.4 RK-NAV messages

| ID | Name | Direction, rate | Size | Fields and units |
|---|---|---|---|---|
| 0x10 | IMU | up, 200 Hz | 32 | gyro f32[3] rad/s, accel f32[3] m/s2, temperature i16 0.01 C, status u16, sample u32. At rest z reads about +9.81 |
| 0x11 | GNSS_PVT | up, 20 Hz | 88 | fix u8, satellites u8, flags u16, latitude f64 deg, longitude f64 deg, height i32 mm above the ellipsoid, velocity f32[3] m/s east north up, position covariance f32[6] m2, velocity covariance f32[6], correction_age u16 0.01 s, latency u16 ms |
| 0x12 | GNSS_HEADING | up, 20 Hz | 24 | mode u8 (0 none, 1 float, 2 fixed), satellites u8, flags u16, heading f32 rad clockwise from true north, roll f32 rad as sent by the receiver, heading_sd f32 rad, roll_sd f32 rad, baseline f32 m |
| 0x13 | TIME_STATUS | up, 1 Hz, within 50 ms after PPS | 24 | state u8 (0 free run, 1 acquiring, 2 locked, 3 holdover), flags u8, tai_minus_utc i8 s, leap_pending i8, pps_count u32, pps_error f32 ns, oscillator_offset f32 ppb, holdover_s u32, phase_error i32 ns. The header time is the PPS edge |
| 0x14 | CAM_TRIG | up, 30 Hz | 16 | frame u32, event_time u64 TAI ns measured by the receiver, 0 if none, width u16 us, flags u16. The header time is the planned edge |
| 0x15 | NAV_HEALTH | up, 1 Hz | 22 | input u16 mV, board temperature i16 0.01 C, IMU temperature i16 0.01 C, mean C/N0 u8 dBHz main, u8 heading antenna, rf_flags u16 (interference, spoofing), status u16, crc_errors u32, tx_dropped u32, receiver_cpu u8 %, receiver_error u8 |
| 0x16 | GNSS_RAW | up, on request | up to 240 | Unchanged receiver output in pieces, for recording and support |
| 0x20 | RTCM | down | up to 240 | Correction stream in pieces, passed to the receiver |
| 0x21 | TRIG_SET | down, ACK | 8 | enable u8, rate u8 Hz (10, 15, 20, 30), width u16 us, phase i32 ns after PPS |
| 0x22 | GNSS_TEXT | down, ACK | up to 240 | Receiver command. Only accepted in service mode |

Covariance order is ee, nn, uu, en, eu, nu. A value the board cannot give is NaN for floats and all ones for unsigned integers.

Edge k of the 30 triggers in one second is at round(k x 1e9 / 30) ns after the PPS plus `phase`. The error does not add up, because every PPS starts a new count.

The bridge converts heading once: ROS yaw = pi/2 minus heading (REP-103, 0 = east, counter-clockwise). The sign of `roll` must be checked on the bench by lifting one antenna.

### 7.5 RK-PWR messages

Channel numbers: 0 to 2 lidar A to C, 3 to 7 radar R0 to R4, 8 and 9 camera boards A and B, 10 carrier, 11 and 12 fans.

The measured values match what the RK-PWR draft can sense (`rk_pwr.py`, read on 2026-12-23): four voltages, current of the battery, both converter phases and all 13 outputs, and three
temperature sensors. There is no voltage reading per output.

| ID | Name | Direction, rate | Size | Fields and units |
|---|---|---|---|---|
| 0x30 | PWR_STATE | up, 2 Hz and on change | 12 | state u8 (0 off, 1 standby, 2 starting, 3 running, 4 stopping, 5 fault), reason u8, inputs u16 (bit 0 switch, 1 ignition, 2 stop loop closed, 3 motion permitted, 4 cabin unit present, 5 host alive), faults u32, timer u16 s to power off, reserved u16 |
| 0x31 | PWR_RAILS | up, 5 Hz | 20 | battery u16 10 mV, battery u16 mA, protected input u16 10 mV, bus u16 mV, phase A u16 mA, phase B u16 mA, camera bus u16 mV, reserved u16, energy f32 Wh since start. The 10 mV steps keep a 101 V load dump in range |
| 0x32 | PWR_CHANNELS | up, 2 Hz | 39 | 13 times, channel 0 first: current u16 mA, status u8 (0 off, 1 on, 2 tripped, 3 waiting to retry, 4 locked off) |
| 0x33 | PWR_THERMAL | up, 1 Hz | 16 | converter phase A i16, phase B i16, front end i16, supervisor chip i16, all 0.01 C, fan speed u16[2] rpm, fan duty u8[2] %, flags u16 |
| 0x34 | PWR_EVENT | up, on event | 8 | code u16, channel u8, severity u8, value i32 |
| 0x35 | VEHICLE_CAN | up, when enabled | 2 + 15 n | lost u8, count u8, then n times: age u16 10 us steps before header time, id u32 as in SocketCAN, length u8, data u8[8]. n is 1 to 15 |
| 0x36 | CAB_STATUS | up, 1 Hz | 12 | lights u8, link u8, marker_count u16, supply u16 mV, ambient light u16, can_errors u32 |
| 0x37 | MARKER | up, on press | 4 | count u32. The header time is the press |
| 0x50 | HOST_STATE | down, 1 Hz | 8 | state u8 (0 starting, 1 ready, 2 recording, 3 stopping), flags u8 (bit 0 time locked, bit 1 host fault), module temperature i16 0.01 C, module power u16 0.1 W, fan request u8 % (255 automatic), buzzer pattern u8 |
| 0x51 | CHANNEL_SET | down, ACK | 2 | channel u8, action u8 (0 off, 1 on, 2 clear a trip) |
| 0x52 | SHUTDOWN | down, ACK | 4 | action u8 (1 power off, 2 power off and on), reserved u8, timeout u16 s |
| 0x53 | CAN_CONFIG | down, ACK | 8 + 8 n | enable u8, first u8, count u8, reserved u8, bit rate u32, then n times: id u32, mask u32. n is 0 to 28 |

Behaviour:

- **Host silent.** With no HOST_STATE for 10 s RK-PWR clears "host alive", shows a fault and runs the fans at full speed. It does not cut power, because the recorder may still be writing.
- **Shutdown.** RK-PWR goes to "stopping" (switch, ignition or low battery, as in the [system design](system-design.md)). The bridge stops the recorder, syncs the disk, sends SHUTDOWN and calls
  `systemctl poweroff`. RK-PWR cuts the carrier when the heartbeat has stopped and the carrier current has stayed low for 3 s, or after 60 s.
- **Fans.** The spec keeps the fans off until the heat sink is above 5 C. RK-PWR has no heat sink sensor, so it uses the module temperature in HOST_STATE. While that is missing (start, host silent) it uses its own warmest converter sensor for the 5 C rule.
- **Limits.** The host cannot switch channels 10 to 12, clear an over-voltage fault or lower the fans below what RK-PWR's own temperature sensors ask for.
- **Lights.** The [RK-CAB design](../electronics/rk-cab) has POWER, READY, REC, FAULT, STOP and SYNC lights. READY, REC and SYNC follow HOST_STATE. The other three are set without the host.
- **Vehicle CAN.** A fully loaded 500 kbit/s bus gives about 3,700 to 4,500 frames per second and needs 66 to 80 % of the link (calculated). Use the filter list and stay below 50 %. Vehicle CAN FD is not supported on this path.

### 7.6 Parameters

| ID | Board | Parameter | Default |
|---|---|---|---|
| 0x0001 | RK-NAV | IMU output rate, Hz | 200 |
| 0x0002 | RK-NAV | PPS cable and buffer delay, ns | 0, set at board test |
| 0x0003 | RK-NAV | Raw GNSS output on or off | off |
| 0x0101 | RK-PWR | Time from ignition off to stop, s | 300 |
| 0x0102 | RK-PWR | Low battery stop voltage for 10 s, mV | 10000 |
| 0x0103 | RK-PWR | Channels to start, bit mask | 0x7F9 (lidar A, five radars, both camera boards, carrier) |

Defaults are assumed starting values.

## 8. Time synchronisation

### 8.1 Which clock follows which

| Clock | Time scale | Follows | Tool |
|---|---|---|---|
| RK-NAV timer | TAI | PPS of the GNSS receiver | RK-NAV firmware |
| I210 hardware clock | TAI | PPS on SDP0, second number from the bridge | `ts2phc` |
| Lidar clock | TAI | I210 | PTP, `ptp4l` as grandmaster |
| System clock | UTC | I210 | `chrony` |
| Cabin computers | UTC | System clock | NTP from `chrony` |
| RK-PWR, RK-CAB | uptime | System clock, by TIME_REQ | `rk1_bridge` |

Only one program may steer each clock. **Never let `phc2sys` and `chrony` both steer the system clock.** `phc2sys` is used only if a cabin device needs PTP on the 10 Gbit/s port. That port is not a PTP master in rev A, because users
report time stamp errors on Thor's own Ethernet ports ([thread 1](https://forums.developer.nvidia.com/t/does-jetson-thor-support-ptp-software-time-synchronization-ptp4l/371547),
[thread 2](https://forums.developer.nvidia.com/t/jetson-thor-t264-l4t-39-2-1-mgbe-rx-packet-reordering-and-loss-with-hw-timestamping-and-dma-coherent-enabled/388930), *excerpts*).

### 8.2 ts2phc

`/etc/linuxptp/ts2phc-rk1.conf`. The pulse width and polarity lines follow the
[example for the I210](https://github.com/richardcochran/linuxptp/blob/master/configs/ts2phc-generic.cfg). The I210 stamps both edges, so the pulse width must be right.

```ini
[global]
use_syslog                1
verbose                   0
logging_level             6
ts2phc.tod_source         nmea
ts2phc.nmea_remote_host   127.0.0.1
ts2phc.nmea_remote_port   10110
ts2phc.pulsewidth         100000000
leapfile                  /usr/share/zoneinfo/leap-seconds.list

[sens0]
ts2phc.channel            0
ts2phc.pin_index          0
ts2phc.extts_polarity     both
```

`rk1_bridge` serves one RMC sentence per second on TCP port 10110, local only. It builds it from TIME_STATUS. With polarity `both`, the sentence must arrive before the 100 ms pulse ends, or `ts2phc.nmea_delay` must be set
([manual page](https://github.com/richardcochran/linuxptp/blob/master/ts2phc.8)). That is the reason for the 50 ms limit on TIME_STATUS.

### 8.3 ptp4l

`/etc/linuxptp/ptp4l-rk1.conf`:

```ini
[global]
serverOnly                1
priority1                 10
domainNumber              0
time_stamping             hardware
network_transport         UDPv4
delay_mechanism           E2E
utc_offset                37
tx_timestamp_timeout      50

[sens0]
```

`ptp4l` does not know whether GNSS is locked. `rk1_bridge` tells it through `pmc` (GRANDMASTER_SETTINGS_NP): clock class 6 when locked, 7 in holdover, 248 when free running, with PTP time scale and UTC offset marked valid. Take the
exact values from IEEE 1588 when writing this. `utc_offset` 37 s is the current TAI to UTC difference and the program default ([manual page](https://github.com/richardcochran/linuxptp/blob/master/ptp4l.8)).

The three configuration files in sections 8.2 to 8.4 were parsed with linuxptp 4.0 and chrony 4.5, the versions in Ubuntu 24.04, on a PC. All options are known to the programs. Nothing was
synchronised, because the hardware does not exist.

### 8.4 chrony

`/etc/chrony/chrony.conf`:

```text
refclock PHC /dev/ptp_sens0 tai refid GNSS poll 0 dpoll -2 prefer
leapsectz right/UTC
makestep 1 3
rtcsync
driftfile /var/lib/chrony/chrony.drift
# cabin network
allow 192.168.50.0/24
local stratum 10
```

The `tai` option tells chrony that this clock runs on TAI. Version 4.5, the one in Ubuntu 24.04, then needs `leapsectz`
([documentation](https://github.com/mlichvar/chrony/blob/4.5/doc/chrony.conf.adoc)). The `right/UTC` zone is in the package `tzdata-legacy`, so install it. A missing zone would remove the 37 s correction.
Version 4.5 also wants a device path, so this udev rule gives the clock a fixed name:

```text
SUBSYSTEM=="ptp", DRIVERS=="igb", SYMLINK+="ptp_sens0"
```

**Start order.** At start `igb` sets the I210 clock from the system clock, in UTC ([source](https://github.com/torvalds/linux/blob/v6.8/drivers/net/ethernet/intel/igb/igb_ptp.c)). If chrony read it before `ts2phc` has corrected it, the system clock would
be wrong by 37 s. So a gate service, `rk1-time-ready.service`, waits until `ts2phc` reports an offset below 1 us for ten seconds:

```text
rk1-bridge -> ts2phc -> rk1-time-ready -> ptp4l, chrony, CAN up -> lidar, radar, cameras -> perception
```

After 120 s without GNSS the gate opens in degraded mode. The bridge then numbers the seconds from the system clock and RK-NAV makes its own PPS. All sensors still share one time base, but UTC can be wrong by a second or more. If GNSS arrives later, the time base is
**not** stepped while a recording runs.

**Holdover.** RK-NAV can switch the PPS line from the receiver to a pulse from its own timer (`PPS_SEL` in the design). FSYNC comes from the same timer, so camera and lidar stay aligned with each other. The bridge must keep sending valid RMC sentences in holdover, or
`ts2phc` stops following and the lidar drifts away from the cameras. Loss of UTC accuracy is shown in the clock class and in `/rk1/time/status`. With a remaining frequency error of 0.1 ppm (assumed) the 50 us camera budget lasts 500 s (calculated).

### 8.5 Camera time stamps

The stamp in the image header is the middle of the exposure in UTC. V4L2 gives only an arrival time, so `rk1_cameras` joins it with CAM_TRIG:

1. Keep the last 30 CAM_TRIG messages. Use `event_time` when it is not zero, otherwise the planned time.
2. Convert the V4L2 buffer time to UTC. Check on the device which clock and which edge (start or end of frame) the buffer time refers to.
3. Subtract the constant readout delay of that camera model. The right trigger is the nearest one. Accept it only within 5 ms.
4. Header stamp = trigger time + trigger delay + half the exposure time.
5. If there is no match, publish nothing and count the frame in the status topic. A frame with a wrong stamp is worse than a missing frame.

| Part of the delay | Value | Source |
|---|---|---|
| FSYNC through the deserializer to the camera | 15 us with delay compensation, 7 ns between links | [MAX96724 datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/max96724.pdf), *excerpt*. A 350 us figure also appears, so measure it |
| Camera input to start of exposure | Unknown | Ask the camera vendor, then measure |
| Rolling shutter | The ISX031 reads line by line ([vendor page](https://docs.waveshare.com/ISX031-GMSL-Camera-HX), *excerpt*) | Line time from the vendor. Publish it with the calibration |

Bench check for all three: let all cameras film an LED panel that is driven by PPS and an RK-NAV test timer.

### 8.6 Radar and CAN time stamps

The CAN driver stamps each frame with a counter in the chip, but it sets the start value once, from the system clock, when the interface comes up
([source](https://github.com/torvalds/linux/blob/v6.8/drivers/net/can/spi/mcp251xfd/mcp251xfd-timestamp.c)). After that it runs freely. With an oscillator error of 20 ppm it passes the 5 ms radar budget after 250 s (calculated). So:

- bring the CAN ports up only after the time gate,
- read both the hardware and the software time stamp of each frame, and track the smallest difference over ten seconds as the correction,
- check what time the radar driver puts in its header. It passes on a time stamp from the closed library, and the source does not show whether that is the arrival time or the radar's own clock.

The PPS line to a module GPIO is only a cross-check of the system clock. NVIDIA's advice for Thor is an always-on GPIO with hardware time stamping, not a camera sync pin
([thread](https://forums.developer.nvidia.com/t/inquiry-regarding-the-cam-frsync-feature-on-the-thor/392408), *excerpt*). RK-NET uses module pin GPIO57 for PPS. Nothing we opened says that this is an always-on pin, so check it before the RK-NET layout is released.

### 8.7 Budget

| Item | Budget (spec) | Main contributors |
|---|---|---|
| Lidar to UTC | 10 us | PPS to I210 (5 to 25 ns reported by [one community project](https://github.com/raindropmedia/ptp_GM)), waiting time in the switch (up to 6.2 us without transparent clock, calculated), lidar clock |
| Camera to UTC | 50 us | RK-NAV timer, GMSL forwarding, camera trigger delay after calibration |
| Radar to UTC | 5000 us | CAN transfer time (up to 26 ms for a full list at 2 Mbit/s, calculated), so the stamp must refer to the first frame of a cycle or to the radar's own cycle time |

## 9. Topics

Rates and bandwidth are calculated payload, 1 MB = 1e6 bytes. Names, frames and mapping are in [sensors.yaml](../software/sensors.yaml).
The launch file remaps the vendor drivers' own topic names (`/ouster/points`, `smart_radar/can_targets_0` and so on) to these names.

| Topic | Type | Rate | Bandwidth |
|---|---|---|---|
| `/rk1/camera/<name>/image_raw`, seven cameras | `sensor_msgs/Image`, `uyvy`, 1920 x 1536 | 30 Hz | 176.9 MB/s each, 1,239 MB/s in total |
| `/rk1/camera/<name>/image_half`, on demand | `sensor_msgs/Image`, `rgb8`, 960 x 768 | 30 Hz | 66.4 MB/s each |
| `/rk1/camera/<name>/camera_info` | `sensor_msgs/CameraInfo` | 30 Hz | small |
| `/rk1/lidar/top/points` | `sensor_msgs/PointCloud2` | 10 Hz | 62.9 MB/s (128 x 1024 points of [48 bytes](https://github.com/ouster-lidar/ouster-ros/blob/ros2/ouster-ros/include/ouster_ros/os_point.h)) |
| `/rk1/lidar/top/packets` | driver packet message | 640 Hz | 15.9 MB/s |
| `/rk1/radar/<name>/targets`, five radars | `sensor_msgs/PointCloud2` | about 18 Hz | up to 0.32 MB/s each (255 targets of about 70 bytes every 55 ms) |
| `/rk1/nav/imu/data_raw` | `sensor_msgs/Imu` | 200 Hz | 0.07 MB/s |
| `/rk1/nav/fix` | `sensor_msgs/NavSatFix` | 20 Hz | small |
| `/rk1/nav/velocity` | `geometry_msgs/TwistStamped` | 20 Hz | small |
| `/rk1/nav/heading` | `sensor_msgs/Imu`, orientation only | 20 Hz | small |
| `/rk1/camera/trigger` | `rk1_msgs/CameraTrigger` | 30 Hz | small |
| `/rk1/time/status` | `rk1_msgs/TimeStatus` | 1 Hz | small |
| `/rk1/power/state`, `/rk1/power/channels` | `rk1_msgs` | 2 Hz | small |
| `/rk1/events` | `rk1_msgs/KitEvent` (marker, stop loop, faults) | on event | small |
| `/rk1/vehicle_can` | `rk1_msgs/CanFrames` | on demand | below 0.1 MB/s |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | small |
| `/tf_static`, `/robot_description` | from `rk1.urdf` | once | small |

Notes:

- `data_raw` has no orientation. As [REP-145](https://github.com/ros-infrastructure/rep/blob/master/rep-0145.rst) asks, the first element of `orientation_covariance` is -1. The heading topic marks its rates and accelerations the same way.
- Images and point clouds use best effort with depth 1 or 2, as the stack does today. Status, events and calibration use reliable. Calibration and `robot_description` are transient local.
- The 10 Gbit/s uplink cannot carry seven raw UYVY streams plus lidar in ROS messages: 10.2 Gbit/s are needed and about 9.4 are usable ([data.json](../analysis/results/data.json)). Send scaled or compressed images to the cabin.
- Keep the kit graph on the module. Jazzy has `ROS_AUTOMATIC_DISCOVERY_RANGE` and `ROS_STATIC_PEERS` for this ([documentation](https://docs.ros.org/en/jazzy/Tutorials/Advanced/Improved-Dynamic-Discovery.html)). Use `LOCALHOST` by default and name the cabin computer when remote access is wanted. The current
  shared memory profile blocks all remote access, so a cabin computer also needs a UDP or `LARGE_DATA` transport ([Fast DDS documentation](https://eprosima-fast-rtps.readthedocs.io/en/latest/fastdds/use_cases/tcp/tcp_use_case.html), *excerpt*).

## 10. Compute budget method

No inference times are given here, because nobody has measured these networks on a T4000 or T5000. Fill the table by measurement.

What can be calculated is the input load. Seven cameras of 1920 x 1536 have 8.0 times as many pixels per frame set as today's two 1440 x 900 images. Networks work on a fixed input size, so their cost grows with the
**number of images**, not with camera resolution. Capture, scaling and colour conversion grow with pixels.

Method:

1. Build each engine on the kit, on the exact JetPack version, with precision and batch size fixed.
2. Set the power mode (`nvpmodel`) you will ship. Reported T4000 modes are MAXN as 0 and 70 W as 1, the default ([table](https://physicalfleet.io/jetson-tools/power-modes), *excerpt*). Run at the highest housing temperature allowed, for 30 minutes. Cold results are not valid.
3. Measure each network alone with `trtexec`, using real images. Record the 50 % and 99 % values of GPU time.
4. Measure the full graph with all sensors running. Record per node: time from header stamp to publish, 50 % and 99 %, plus GPU, CPU, memory, memory bandwidth and power (`tegrastats`).
5. Compare with the limits.

| Work item | Runs per second | GPU ms per run | GPU ms per second |
|---|---|---|---|
| Convert and scale, 7 cameras | 210 | measure | |
| `detect`, batch of 7 | 30 | measure | |
| `classify`, up to 20 crops | on sign detections | measure | |
| `lanedet` | 30 | measure | |
| Lidar projection, BEV | 10 to 30 | measure | |
| Sum | | | at most 600 |

Limits, chosen for this project:

- GPU busy at most 600 ms per second at the 99 % value. The rest covers thermal throttling, network changes and jitter.
- Exposure to detection result: 100 ms at the 99 % value. At 130 km/h the car moves 3.6 m in that time.
- Memory below 70 %. Video encoder below 80 %. Seven streams are 1.24 times one 3840 x 2160 stream at 60 Hz ([data.json](../analysis/results/data.json)). The T4000 has one encoder and the T5000 two ([NVIDIA](https://developer.nvidia.com/blog/accelerate-ai-inference-for-edge-and-robotics-with-nvidia-jetson-t4000-and-nvidia-jetpack-7-1), *excerpt*). Check first that one encoder can take seven streams.

If the sum is too high, cut in this order: side and rear cameras at 15 or 10 Hz, tele cameras only on demand, smaller detector, T5000.

## 11. Recording

Format: MCAP through rosbag2, the default file type since ROS 2 Iron ([release notes](https://docs.ros.org/en/jazzy/Releases/Release-Iron-Irwini.html)). Times below are from [data.json](../analysis/results/data.json) for a 4 TB drive.

| Profile | Cameras | Rate, all sensors | Time on 4 TB |
|---|---|---|---|
| `drive` (default) | H.265, about 22 Mbit/s each | 52 MB/s | 20.0 h |
| `review` | H.265, about 9 Mbit/s each | 40 MB/s | 25.7 h |
| `raw10` | UYVY at 10 Hz | 445 MB/s | 2.3 h |
| `raw` | UYVY at 30 Hz | 1,271 MB/s | 0.8 h |

- Record lidar **packets**, not point clouds. Packets need 15.9 MB/s and points 62.9 MB/s at 1024 x 10 Hz (calculated). The driver can replay a recorded bag into points ([readme](https://github.com/ouster-lidar/ouster-ros/blob/ros2/README.md)).
- Encode video in `rk1_cameras` and write compressed packets with the original header stamps.
- Always record `/tf_static`, `/robot_description`, the calibration, `sensors.yaml`, software versions, INFO of each board, time status, triggers, power state, events and `GNSS_RAW`.
- Split files every 60 s, so that a power loss costs at most the last file. rosbag2 has `-d` for this. Its snapshot mode can keep the last seconds before a marker press ([readme](https://github.com/ros2/rosbag2/blob/jazzy/README.md)).
- Record to a separate NVMe partition, never to the root file system. Stop at 95 % full. Test sustained write speed with a warm drive for a full hour, because many drives slow down after their cache fills.
- `raw` at 1.27 GB/s will not pass through DDS and rosbag2 without tuning. Write it from the camera process, zero copy.
- Recorded video shows people and number plates. Access control and retention rules are the customer's duty and must be in the manual.

Command for the first bench tests, before `rk1_cameras` has an encoder:

```bash
ros2 bag record -s mcap -d 60 -o /data/test /rk1/lidar/top/packets /rk1/radar/front/targets /rk1/nav/imu/data_raw /rk1/nav/fix /rk1/time/status /tf_static
```

## 12. First boot

The module has no eMMC. Boot firmware sits in a 64 MB QSPI flash and the system on NVMe ([thread](https://forums.developer.nvidia.com/t/bootloader-in-external-qspi-flash/366426), *excerpt*).

**At the factory**

1. Program the carrier ID EEPROM. Program the I210 memory. Load firmware into RK-PWR, RK-NAV and RK-CAB over SWD.
2. Put the module in recovery mode and flash QSPI and NVMe with NVIDIA's `l4t_initrd_flash.sh`, using the RK1 board configuration ([flashing guide](https://docs.nvidia.com/jetson/archives/r39.2/DeveloperGuide/SD/FlashingSupportJetsonThor.html), *excerpt*). Partition layout: two root file systems, one data partition, one recording partition.
3. Write the serial number, factory calibration and a device certificate to the data partition.

**At the first power-on by the customer**

| Step | Who | Pass |
|---|---|---|
| 1 | RK-PWR | Reaches "running", all channel currents in range |
| 2 | `rk1-firstboot.service` | Expands the recording partition, creates host keys, asks for a new password. No default password remains |
| 3 | `rk1_bridge` | INFO from RK-NAV, RK-PWR and RK-CAB, firmware versions match the image |
| 4 | Time | GNSS fix outdoors, state "locked", SYNC light on |
| 5 | Sensors | Every topic has the right rate, frame and stamp |
| 6 | Vehicle setup | User enters mounting height and position, then drives the short calibration route |
| 7 | Dashboard | Shows READY and a report that can be saved |

Steps 3 to 5 are one script, `rk1_selftest`. The [end of line test](manufacturing-and-test.md) uses the same script.

## 13. Updates and security

### 13.1 Updates

| Part | Method | Fallback |
|---|---|---|
| Boot firmware and root file system | Two copies (A and B) with NVIDIA's redundancy support ([guide](https://docs.nvidia.com/jetson/archives/r39.2.2/DeveloperGuide/SD/Bootloader/UpdateAndRedundancy.html), *excerpt*) | Boots the old copy if the new one fails |
| VisionSense and RK1 packages | Signed release bundle in the inactive copy, not `apt upgrade` in the field | Same |
| RK-NAV, RK-PWR, RK-CAB | FW_BEGIN, FW_DATA, FW_END, section 7.3. Ed25519 signature checked by the board's boot loader | Two flash slots, old one stays until the new one reports INFO |
| Lidar, radars, GNSS receiver | Vendor tools, only at service | Versions are recorded, not changed automatically |

NVIDIA's own tool for updating Thor over the network is a risk. A forum answer said image based updates were not supported in JetPack 7.0 ([thread](https://forums.developer.nvidia.com/t/image-based-over-the-air-ota-update-for-thor/351782), *excerpt*). The tools are listed
for 39.2.1 ([downloads](https://developer.nvidia.com/embedded/jetpack/downloads/archive-7.2.1), *excerpt*), and one user reported errors ([thread](https://forums.developer.nvidia.com/t/jetson-thor-ota-update-error/374648), *excerpt*). Prove an update and a forced failure on the bench before any kit ships.

Rules: update only in "running" with the car parked, battery above 12 V or a charger connected, no recording active and a confirmation from the user. Never update RK-PWR and the module at the same time, because RK-PWR holds the supply on. RK-PWR must keep its outputs
unchanged when it restarts into new firmware.

### 13.2 Security basics

| Risk | Measure |
|---|---|
| Changed boot chain | NVIDIA secure boot with fused keys ([Thor guide](https://docs.nvidia.com/jetson/archives/r39.2/DeveloperGuide/SD/Security/SecureBoot/QuickStartThor.html), *excerpt*). Fuses cannot be undone, so only from the pre-series on, with keys in a hardware store |
| Kit stolen from the roof | Encrypted recording partition ([disk encryption guide](https://docs.nvidia.com/jetson/archives/r39.2/DeveloperGuide/SD/Security/DiskEncryption/EncryptingRootfs.html), *excerpt*) |
| Open dashboard | Today it listens on 0.0.0.0:8080 (`node_dashboard.cpp:384`), no login was found, and it accepts a shutdown command (`:414`). Bind it to the cabin network and add login and TLS before a kit leaves the lab |
| Cabin and sensor networks mixed | Two networks, 192.168.50.0/24 cabin and 192.168.60.0/24 sensors. No forwarding between them. `nftables` drops everything except SSH, NTP, dashboard and the named ROS peer |
| AUX and lidar panel ports | Anyone with a cable reaches the sensor network. Services on `sens0` are limited to PTP and lidar data |
| ROS 2 graph | Local by default, section 9. For remote use, ROS 2 security with keys ([documentation](https://docs.ros.org/en/jazzy/Tutorials/Advanced/Security/Introducing-ros2-security.html)) |
| Vehicle CAN | RK-CAB cannot transmit while its solder link is open. Software has no send function for this bus |
| Remote login | SSH with keys only, no shared password |
| Spoofed GNSS | Flags in NAV_HEALTH go to `/rk1/time/status` and into the recording |

## 14. Bring-up order

Stages 1 to 4 need only development boards and can start now.

| Stage | Hardware | Work | Done when |
|---|---|---|---|
| 1 | Thor developer kit | Port `visionconnect` to Jazzy, rebuild engines, replay recorded video | All kept nodes run from a bag |
| 2 | Thor kit, vendor GMSL2 board, two then seven or eight cameras | Vendor driver, lane rate limit, external trigger | Seven cameras at 30 Hz for 24 h, no lost frame |
| 3 | PC or Thor kit with I210 card, GNSS evaluation board, OS1 | `ts2phc`, `ptp4l`, `chrony`, start order, pulled antenna test | Lidar offset inside 10 us, no 37 s error in 50 restarts |
| 4 | USB CAN FD adapter, one 171, one 169 | Radar driver at 2 and 5 Mbit/s, time stamps | Full target lists for 1 h, no error frames |
| 5 | RK-PWR, RK-CAB, bench supply | Protocol, states, shutdown | 100 start and stop cycles, no corrupt file system |
| 6 | RK-CAR with module | EEPROM, pinmux, boot, NVMe, uplink, UART | Boots 50 of 50 times |
| 7 | RK-NET on RK-CAR | PCIe, I210, switch, five CAN ports, PPS | Stages 3 and 4 repeated on RK-NET |
| 8 | RK-NAV | Protocol, IMU, heading, trigger, holdover | CAM_TRIG within 1 us of PPS grid, measured with an oscilloscope |
| 9 | RK-CAM4-A with one camera, then four, then board B | Overlay, frame sync, fault recovery | Stage 2 result repeated |
| 10 | Full kit on the bench | Recorder, compute budget, thermal | One hour at full load, budget table filled |
| 11 | Full kit on a car | Calibration, `bev` fixes, drive | Lidar points fall on objects in all seven images |

Commands for the first look at each part:

```bash
i2cdetect -y -r 9                              # bus number of multiplexer channel 0: expect 0x27
v4l2-ctl -d /dev/video0 --stream-mmap --stream-count=900 --stream-to=/dev/null
ethtool -T sens0                               # hardware time stamping and PTP clock number
journalctl -u ts2phc -f                        # offset in ns
pmc -u -b 0 'GET TIME_STATUS_NP'
chronyc sources -v ; chronyc tracking
ip -details -statistics link show radar0
candump -td -x radar0
```

## 15. What remains to be written

| Item | Needs first | Risk |
|---|---|---|
| RK-CAM4 overlay, deserializer driver changes, trigger, fault recovery | Vendor source, one camera, a development board | High |
| Port of `visionconnect` to Jazzy and the new CUDA and TensorRT | Thor developer kit | Medium |
| `rk1_msgs`, `rk1_bridge` | Section 7 agreed with the firmware authors | Low |
| `rk1_cameras`: capture, trigger matching, scaling, encoding | Camera driver | Medium |
| RK-NAV firmware: receiver setup, IMU, timer, trigger, holdover | GNSS and IMU evaluation boards | Medium |
| RK-PWR and RK-CAB firmware, and the service CAN protocol between them, which is not defined yet | RK-PWR schematic | Medium |
| Boot loader with signature check for the three boards | Key handling decided | Medium |
| Multi-camera `detect`, message version 2, `bev` changes | Calibrated cameras | Medium |
| Dashboard: seven cameras, status, login | `rk1_bridge` | Low |
| `rk1_bringup`: pinmux, services, networks, self test, first boot | RK-CAR and RK-NET schematics | Medium |
| Switch setup tool for the transparent clock | KSZ9567 datasheet, management bus of RK-NET | Medium |
| Radar decoder, only if the vendor driver lacks CAN FD | Answer from smartmicro | High if needed |
| Calibration tools | Calibration room, see the manufacturing plan | Medium |
| Image build, update and rollback, secure boot, disk encryption | Pinned Jetson Linux release | Medium |

Questions that block work, in order of cost:

1. Camera vendor: driver source and licence, trigger delay, line time, register access.
2. smartmicro: CAN FD in the SocketCAN path, meaning of the time stamp.
3. NVIDIA: SPI fix for the CAN controller in 39.2, whether GPIO57 is an AON pin with hardware time stamping, network update for T4000.
4. RK-NET: which chip select and interrupt belong to which radar, oscillator frequency, switch straps.
