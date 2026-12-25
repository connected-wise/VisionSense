# Linux support for the RK1 kit

Device tree, camera drivers and host setup for RK-CAR with a Jetson T4000 or T5000, two RK-CAM4, RK-NET, RK-PWR and RK-NAV.

**State: nothing here has run on hardware.** No board exists yet. The files compile and the logic runs against models on a PC. The section "What is checked" gives the details.

| Item | Value |
|---|---|
| Base system | JetPack 7.2, Jetson Linux R39.2, public sources with tag `jetson_39.2.2_GA` |
| Kernel | 6.8.12, Ubuntu 24.04 |
| ROS 2 | Jazzy |
| Serial link to the boards | [protocol](../../firmware/protocol/PROTOCOL.md), 921600 baud |

## Folders

| Path | Content |
|---|---|
| [dt/](dt) | Board tree for the T4000 and the T5000, camera overlays, [pin table](dt/pins/PINMUX.md), checks |
| [drivers/](drivers) | `rk_gmsl.ko` for MAX96724 and MAX20087, `rk_isx031.ko` for the camera modules |
| [host/](host) | Network, CAN, time, power and udev files, [install.sh](host/install.sh), `rk1-selftest` |

`make check` in this folder runs every check that needs no kit.

## What must be filled in first

A build from the files as they are has no cameras, no radars, no PPS and no management bus of the switch. This is on purpose, because the numbers below are not in any public document that was at hand.

| # | Missing | Where to get it | Where it goes |
|---|---|---|---|
| 1 | I2C controllers behind the module pins I2C3, I2C4, I2C5, I2C7, and the GPIO lines of the kit | Vendor's pinmux sheet for this module | [dt/pins/module-pins.csv](dt/pins/module-pins.csv), then `make -C dt` |
| 2 | Pin settings of all pins that differ from the developer kit | The same sheet generates the pinmux, GPIO and pad voltage files | Flash folder of the vendor |
| 3 | Registers of the ISX031 module: external trigger, start, stop | Register document of the camera maker | [drivers/rk_isx031_tables.h](drivers/rk_isx031_tables.h) |
| 4 | Data for the carrier EEPROM U54 | Vendor's platform document | Written at the end of line test |
| 5 | Image for the I210 flash U7 with a MAC address | Intel's tools | Written before assembly. An empty chip shows the PCI ID 8086:1531 and `igb` ignores it |

`make -C dt open` lists the open pins. A row with a value but without proof has the status `excerpt` or `assumed`. Confirm those too. A part of the tree appears as soon as its pins have values.

### Pins that differ from the developer kit

[PINMUX.md](dt/pins/PINMUX.md) has all 38 lines. These need the most care:

| Pin | Reason |
|---|---|
| GPIO61 | High holds the switch of RK-NET in reset. It must be an input or low from the first moment |
| GPIO57 | PPS input. Use this one and not CAN2_DIN. The public kernel driver has no GPIO port for the CAN2_DIN pad |
| SPI3 | The second chip select pad is number 3 of its controller. Radar R4 has `reg = <3>` for that reason |
| GPIO17, 37, 38, 42 | Memory straps. Leave them alone |
| UART2, UART5 | RK-NAV and RK-PWR may talk while the module starts. Forum excerpts report that the boot firmware can stop when a serial port gets data. Switch both ports off in the boot firmware's device tree |

## Device tree

```bash
make -C dt OUT=out T264_DTS=... TEGRA_DTS=... KERNEL=...   # folders of the public sources
make -C dt OUT=out check
```

Results: `rk-car-t4000.dtb`, `rk-car-t5000.dtb`, `rk-cam-a.dtbo` for one camera board, `rk-cam-ab.dtbo` for two.

| Function | Connection in the tree |
|---|---|
| NVMe J13 | PCIe C5, four lanes |
| I210 on RK-NET | PCIe C2, one lane |
| Radio card J14 | PCIe C1, off, because the kit has no such card |
| SFP+ cage J12 | MGBE0 at 10 Gbit/s, port `uplink0` |
| Radars R0 to R4 | SPI1 CS0, SPI1 CS1, SPI2 CS0, SPI3 CS0, SPI3 CS3 |
| Camera boards | I2C4, multiplexer 0x70, channel 0 for board A and 2 for board B |
| RK-PWR, RK-NAV, console | UART5, UART2, UART3 |
| Supplies of the camera cables | On from the start (`regulator-boot-on`), because the switches start on |

## Camera drivers

`rk_gmsl` runs the MAX96724, the serializers in the cameras and the camera supplies. `rk_isx031` is a sensor driver for the capture framework of the vendor kernel. The vendor's sources have drivers for other parts of the same family, but none for this pair of chips on this carrier.

```bash
make -C drivers test
make -C drivers modules symbols KERNEL_OUT=<prepared kernel> KERNEL_SRC=<kernel source> NV_OOT=<linux-nv-oot> BUILD=<folder>
```

| Function | How |
|---|---|
| Four links | One after the other. All serializers and cameras have the same address after power-up, so only one link may talk until it has its own alias |
| Lost camera | Only its own link and its own supply are touched. The other streams go on |
| Frame sync | The pulse of RK-NAV comes in at pin MFP2 and goes to all links |
| Video | YUV422 8 bit, 1920 x 1536, 30 per second, two cameras per CSI port on virtual channels 0 and 1 |
| 10 bit | The link driver can carry it (`rk1,data-type`). The capture framework has no 10 bit YUV format, so there is no video device for it |
| Counters | `/sys/bus/i2c/drivers/rk_gmsl/*/link0` to `link3`: `state`, `lock_losses`, `recoveries`, `power_cycles`, `setup_errors`, `video_lock`, `streaming`, `current_ma` |
| Board | `ready`, `board_losses`, `poc_status` in the folder above |

Register numbers come from public drivers of the Linux kernel and of the vendor, see [rk_gmsl_regs.h](drivers/rk_gmsl_regs.h). Not set, because no public source gives the values: the delay compensation of the trigger over the links, and the error counters of the link layer.

With empty camera tables the driver gives a warning and the cameras run on their own clock.

A kernel from the public sources with its plain arm64 `defconfig` lacks two drivers of this kit. Add `CONFIG_REGULATOR_MAX20086=m` and `CONFIG_TCG_TIS_I2C=m`. The configuration of the kernel package in the same sources has both.

## Flashing

The steps come from public documents, excerpts and forum reports. Nobody has run them with this board.

1. Unpack Jetson Linux R39.2 and its root file system on a PC with Ubuntu.
2. Fill in the pin table and generate the pinmux files.
3. Copy the board configuration of the vendor's developer kit to a new name. Change the device tree to `rk-car-t4000.dtb` or `rk-car-t5000.dtb` and the pinmux files to yours.
4. Choose the lane setting with PCIe C5 x4 and MGBE at 10 Gbit/s (`uphy1-config-7`). Give every unused MGBE port its token `mgbeN-speed-del`: 1 and 2 on a T4000, 1, 2 and 3 on a T5000. A missing token is reported to cause a boot loop.
5. Program the carrier EEPROM first. A T4000 is reported to stop with "CVB eeprom not found" without it.
6. Connect J3 to the PC and J7 for the console. Hold S6, press and release S1, release S6 after 2 s. `lsusb` must show the module in recovery mode.
7. Flash the NVMe disk with the vendor's `l4t_initrd_flash.sh`.
8. Add the camera overlay for the fitted boards to `/boot/extlinux/extlinux.conf` with an `OVERLAYS` line. This is how earlier releases did it. Check it for this one.

Do this before the pod is closed. S6 cannot be reached later.

## Host setup

```bash
./install.sh --dry-run                      # shows every step
sudo ./install.sh --modules <folder with the two .ko files>
sudo reboot
sudo rk1-selftest
```

`--root DIR` copies the files to another folder. `--remove` takes them out again. Edited settings in `/etc/rk1` stay.

### Names

| Name | Part |
|---|---|
| `sens0` | I210, 192.168.60.1/24. The lidar is 192.168.60.10 |
| `uplink0` | Cabin port. 192.168.50.1/24 is a proposal |
| `radar0` to `radar4` | CAN FD, 500 kbit/s and 2 Mbit/s for `radar0`, 5 Mbit/s for the others |
| `/dev/rk_pwr` | RK-PWR, through `rk1-powerd` |
| `/dev/rk_nav` | RK-NAV, the serial port itself |
| `/dev/rk_cam0` to `rk_cam5` | Cameras C0 to C5 |
| `/dev/ptp_sens0`, `/dev/pps_nav` | Clock of the I210, PPS on GPIO57 |
| `/dev/rk_i2c_sys`, `_net`, `_cam`, `_sfp` | I2C buses |

The 500 kbit/s and the sample points of the radars are not confirmed.

### Services

| Service | Work |
|---|---|
| `rk1-powerd` | Heartbeat, power limit, orderly stop. Details below |
| `rk1-switch` | After each start of the KSZ9567S: errata registers, transparent clock, unused ports off |
| `rk1-ts2phc` | I210 clock from the PPS. It needs the ROS node `rk_nav`, which gives the number of the second on TCP port 10110 |
| `rk1-time-ready` | Opens after ten seconds within 1 us. Without PPS it opens after 120 s with a free running clock. Result in `/run/rk1/time`: `locked` or `free` |
| `rk1-ptp4l`, `rk1-chrony`, `rk1-can` | Start after the gate |

Start the ROS node `rk_nav` early, not after the gate. Otherwise both wait for each other until the 120 s are over.

Only `chrony` sets the system clock. `phc2sys` is not used, because two programs must never steer the same clock. `rk1-ptp-class locked`, `holdover` or `free` tells the PTP clients how good the time is. The service calls it once. A program that reads TIME_STATUS should call it on every change.

### Power, stop and fans

`rk1-powerd` owns the serial port of RK-PWR and offers `/dev/rk_pwr` to one other program. The ROS node `rk_pwr` works on it as on the real port.

| Case | What the service does |
|---|---|
| No ROS node | Sends HOST_STATE once per second: STARTING, then READY when the system is up. RK-PWR switches the camera boards on after READY |
| ROS node runs | Passes its messages on. Fills in module type, temperature and power where the node does not know them |
| RK-PWR asks for a stop | A ROS node gets 40 s to close its files. Then, or at once without a node, the service sends SHUTDOWN and powers off |
| Somebody powers the module off | Tells RK-PWR, so that it does not see a silent host |
| PWR_LIMIT | Chooses the strongest mode of `nvpmodel` within the limit. If none fits, it takes the weakest and sets the fault flag |

Keep `limit_command` of the ROS node empty. The T5000 stays at 100 W or less until converter U11 has been measured, set in [host.conf](host/root/etc/rk1/host.conf). RK-PWR runs the fans of the pod with the module temperature that this service sends. `install.sh` switches the vendor's fan service off, because no fan is on J15.

## Self-test

`sudo rk1-selftest` prints PASS, FAIL or SKIP for 17 functions with a hint for the repair, in the order of a repair: tree, supplies, RK-PWR, RK-NAV, disk, TPM, Ethernet, switch, lidar, radars, PPS, time, cameras, uplink, USB, temperature and power mode, services. Stop the ROS nodes `rk_pwr` and `rk_nav` before the test of the two boards. Stop them after the time gate has opened. Without `rk_nav` before that, the time test fails.

The exit code is 1 if a function failed.

## What is checked

| Check | By | What it does not show |
|---|---|---|
| Trees compile against the public sources. Phandles, addresses, double use of pins, radars against `spec.yaml`, cameras against `sensors.yaml` | `make -C dt check`, eight rules. Each is also run on a damaged tree. Open pins get stand-in values here | That the pin values are right. That the module starts |
| Link logic: 15 cases with four cameras, among them loss and return of one camera | `make -C drivers test`, model of the chips | That the registers do on the chip what the model does |
| Both modules compile for arm64 | `make -C drivers modules` against prepared 6.8.12 sources | There was no `Module.symvers`, so the final link check of the kernel did not run. `check_symbols.sh` found an export in the sources for every symbol instead |
| Power service: 14 cases, among them lost answers, a silent client and noise | `host/tests/test_powerd.py`, simulated RK-PWR on a pseudo terminal | The real UART and the real `nvpmodel` |
| Switch tool, time gate, names against the tree, self-test with 30 faults, installation | `host/tests/test_host.py` | The switch. Its data sheet was not at hand |
| Settings are accepted by systemd 255, linuxptp 4.0 and chrony 4.5 | `host/tests/check_config.sh` | Any clock accuracy |

### Only hardware can show

1. Start of the module with this tree, all PCIe links at full speed, 10 Gbit/s at the SFP+ cage.
2. Camera links with the real cable, D-PHY timing at 1200 Mbit/s per lane, and the lane order of `serial_a`, `serial_c` and `serial_e`.
3. Frames on the trigger, and the delay between the pulse and each camera.
4. CAN FD at 5 Mbit/s with five radars at once, sending and receiving.
5. Offset of the I210 to the PPS and of the lidar to the I210 with full network load. This is also the proof for the transparent clock.
6. Orderly stop within the time of RK-PWR, and the power in each mode.

## What the newer system means for VisionSense

The present VisionSense package targets JetPack 6.2 with Ubuntu 22.04, ROS 2 Humble, CUDA 12.6 and GPU architecture 87. This module generation runs Ubuntu 24.04 and cannot run that system. ROS 2 Humble has no packages for Ubuntu 24.04.

| Topic | Consequence |
|---|---|
| ROS 2 | Build the package for Jazzy. All computers that exchange topics with the kit should run the same release, because ROS does not promise that Humble and Jazzy understand each other |
| CUDA | Compile for the new GPU architecture (110, from an excerpt) with CUDA 13 |
| Inference engines | Engine files of TensorRT are bound to the GPU and the version. Build them again from ONNX on the module |
| Cameras | The present IMX219 service and the stereo camera node do not fit the kit. The kit has six V4L2 devices `/dev/rk_cam0` to `rk_cam5` |
| Clocks | The kit gives time by PTP and PPS. Header stamps must come from the trigger and not from the moment of processing |

## Licences

Kernel modules with their test and device tree files: GPL-2.0-only. Everything else: Apache-2.0.
