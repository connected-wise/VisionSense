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

## Run the checks

```bash
make check T264_DTS=<folder> TEGRA_DTS=<folder> KERNEL=<folder>
```

This runs every check that needs no kit. Give the three folders with their full paths. Without one of them the command stops and names it.

| Variable | Public source, tag `jetson_39.2.2_GA` |
|---|---|
| `T264_DTS` | [t264-public-dts](https://gitlab.com/nvidia/nv-tegra/device/hardware/nvidia/t264-public-dts) |
| `TEGRA_DTS` | [tegra-public-dts](https://gitlab.com/nvidia/nv-tegra/device/hardware/nvidia/tegra-public-dts) |
| `KERNEL` | [linux-noble](https://gitlab.com/nvidia/nv-tegra/3rdparty/canonical/linux-noble). About 2 GB, also as a shallow clone: `git clone --depth 1 --branch jetson_39.2.2_GA <address>` |

Programs: `dtc` and `fdtoverlay` (package `device-tree-compiler`), `cpp`, `gcc`, Python 3 with PyYAML. The last step gives the settings to the real programs. It needs root and skips each program that is not installed.

## What must be filled in first

A build from the files as they are has no cameras, no radars, no PPS and no management bus of the switch. This is on purpose, because the numbers below are not in any public document that was at hand.

| # | Missing | Where to get it | Where it goes |
|---|---|---|---|
| 1 | I2C controllers behind the module pins I2C3, I2C4, I2C5, I2C7, and the GPIO lines of the kit | Vendor's pinmux sheet for this module | [dt/pins/module-pins.csv](dt/pins/module-pins.csv), then `make -C dt` |
| 2 | Pin settings of all pins that differ from the developer kit | The same sheet generates the pinmux, GPIO and pad voltage files | Flash folder of the vendor |
| 3 | Registers of the ISX031 module: external trigger, start, stop | Register document of the camera maker | [drivers/rk_isx031_tables.h](drivers/rk_isx031_tables.h) |
| 4 | Two settings for a carrier without an ID memory, see [Flashing](#flashing) | Section 11 of [rk-car/DESIGN.md](../../electronics/rk-car/DESIGN.md) | Board configuration in the flash folder of the vendor |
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
export T264_DTS=<folder> TEGRA_DTS=<folder> KERNEL=<folder>   # public sources, see "Run the checks"
make -C dt OUT=out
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
| Inside fan J15 | `pwm-fan` on module pin K62 with 50, 63, 75, 88 and 100 % (`cooling-levels`), tachometer on E54. The lowest level is on from the start of the kernel, also with a cold module |
| EEPROM U54 | 128 byte at 0x50 on I2C2, free for a serial number. The start software does not read it |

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

**As delivered, the cameras do not follow the trigger.** The register tables are empty, because the document of the camera maker was not at hand. The driver gives a warning, and the cameras run on their own clock. It shows this in `/sys/module/rk_isx031/parameters/external_trigger`: `N` with empty tables, `Y` with filled ones. The launch files read this file, and with `N` the images carry the time of the capture instead of the trigger. Without that, the camera nodes would drop most images. If a module comes from the maker with the external trigger switched on, load the driver with `external_trigger=1`.

A kernel from the public sources with its plain arm64 `defconfig` lacks two drivers of this kit. Add `CONFIG_REGULATOR_MAX20086=m` and `CONFIG_TCG_TIS_I2C=m`. The configuration of the kernel package in the same sources has both.

## Flashing

**Nobody has done this with real boards.** The steps come from public documents, excerpts and forum reports. The service hold of RK-PWR ran only against simulated boards. "From memory" marks what no document at hand proves.

| Place | Supply | Steps |
|---|---|---|
| First flash: RK-CAR alone on the bench | Laboratory supply at J2, no RK-PWR | A, then C |
| Kit or pod with all boards | RK-PWR with the service hold | A, then B, then C |

**Why a hold.** RK-PWR restarts a computer that is silent for 180 s (`HOST_START_LIMIT`) or that draws less than 0.3 A for 5 s, and locks it after three restarts. A module in recovery mode is silent. The service hold switches both rules off for 2 h at most (`SERVICE_HOLD_LIMIT`). **Without the hold do not flash on RK-PWR.** Service mode alone does not help. The rules of the hold are in [firmware/rk-pwr/README.md](../../firmware/rk-pwr/README.md#service-hold).

**A pod with its lid on cannot be flashed.** The USB socket J3 and the buttons S1 and S6 of RK-CAR are inside and not led out.

### A. Prepare on the PC

1. Unpack Jetson Linux R39.2 and its root file system on a PC with Ubuntu.
2. Fill in the pin table and generate the pinmux files.
3. Copy the board configuration of the vendor's developer kit to a new name. Change the device tree to `rk-car-t4000.dtb` or `rk-car-t5000.dtb` and the pinmux files to yours.
4. Choose the lane setting with PCIe C5 x4 and MGBE at 10 Gbit/s (`uphy1-config-7`). Give every unused MGBE port its token `mgbeN-speed-del`: 1 and 2 on a T4000, 1, 2 and 3 on a T5000. A missing token is reported to cause a boot loop.
5. Tell the start software that this carrier has no ID memory. It looks for a 256 byte EEPROM at 0x56 on I2C1. There is none on RK-CAR, and a flash can stop with "CVB eeprom not found". Set `cvb_eeprom_read_size = <0x0>;` in the MB2 board configuration of this carrier (the `tegra264-mb2-bct-misc` file), and `SKIP_EEPROM_CHECK=1` in its flash configuration. Nothing has to be programmed into U54.
6. Copy the whole folder `roof_kit` and the two `.ko` files to a USB stick, so that `install.sh` can run at once after the flash. It also needs a file from `firmware/`. Try `software/linux/host/install.sh --dry-run` from the stick on the PC first. It ends with an error if the copy is not complete. The line "this is not Jetson Linux R39" is normal there.

### B. Start the service hold

The lid has to come off, and the module gives its heat to the lid. Nobody has calculated an open pod. Let the module do nothing but the flash, blow air at it with a table fan, and stop if it gets hot.

You need a PC with Linux and one of these two connections. The tool is `firmware/rk-pwr/tools/service.py` of this repository.

| Connection | Parts | Place |
|---|---|---|
| Service CAN, the normal way | CAN FD adapter with an isolated USB side | J11 pins 3 and 4, in the plug of the pod |
| UART | 3.3 V serial adapter with 921600 baud | J12 pins 2 to 4 of RK-PWR, in the place of the cable to RK-NET. Leave pin 1 open |

1. The vehicle stands still, the drive computer is off.
2. Take the lid off and connect the adapter. For CAN: `ip link set can0 up type can bitrate 500000 dbitrate 2000000 fd on`.
3. Switch the kit off at J11 pin 7 or with the ignition. Wait until it is off, that can take some minutes. While the kit runs, RK-PWR refuses the hold.
4. Ask for the hold: `python3 service.py --can can0 hold`. With the UART: `python3 service.py --uart /dev/ttyUSB0 hold`.
5. Switch the kit on within 10 minutes. The tool says "the carrier is on and stays on", and the lamps RUN and ERR of RK-PWR blink in turn. Cameras, lidar and radars stay without power.
6. Look at the time that is left before you go on: `python3 service.py --can can0 status`. When it is over, the power goes off, also in the middle of a flash.

### C. Flash

1. On the bench only: feed J2 of RK-CAR with 23.5 V. Current limit 8 A, because the start takes about 6 A for a moment (calculated). RK-PWR must not be connected.
2. Connect J3 to the PC, and J7 for the console with 115200 baud.
3. Hold S6, press and release S1, release S6 after 2 s. `lsusb` on the PC must show the module in recovery mode. A running system can also go there with `sudo reboot --force forced-recovery`. This command is from memory.
4. Flash the NVMe disk with the vendor's `l4t_initrd_flash.sh`. The name of the script is from an excerpt, take its options from the guide of the release.
5. Let the new system start and finish its first setup on the console.
6. Add the camera overlay for the fitted boards to `/boot/extlinux/extlinux.conf` with an `OVERLAYS` line. This is how earlier releases did it. Check it for this one.
7. Install the kit software, see [Host setup](#host-setup). `systemctl is-active rk1-powerd` must say `active`. A running hold does not disturb it.
8. End the hold. This depends on the connection:
   - **CAN:** `python3 service.py --can can0 end`. RK-PWR lets the module shut down and starts the kit normally. A system without `rk1-powerd` is restarted 180 s later.
   - **UART:** first `sudo poweroff` on the console of the module, then `python3 service.py --uart /dev/ttyUSB0 end`. The adapter has the place of the module, so RK-PWR cannot ask the system to stop. It would cut the power after 60 s, also while the disk writes. The tool refuses as long as the carrier draws 0.3 A or more. For a module without a system: `end --force`.
9. After the UART way: put the cable from RK-NET back on J12 at once, before the kit is up again. Without it RK-PWR hears nothing and restarts the module after 180 s.
10. Run `sudo rk1-selftest`. Close the pod only if it is good. A failed flash inside the time of the hold can be repeated from step 3.

What a program has shown: `service.py` with the simulated RK-PWR over a pseudo terminal and over a pair of sockets that carries CAN frames, hold, status and end, both time limits, a module that starts to talk, and `rk1-powerd` that is installed during a hold ([test_service_hold.py](../ros2/rk1_hw/test/test_service_hold.py)). No CAN adapter, no serial adapter and no module was part of it.

### Work without the power service

The same limit of 180 s hits every system without `rk1-powerd`: a fresh Jetson Linux before `install.sh`, a system after `install.sh --remove`, and a system that hangs in its start. What helps:

- Start the service hold as in step B, or feed RK-CAR alone from a laboratory supply.
- Install at once, in two steps: first `sudo ./install.sh --no-packages` within the 180 s, later `sudo ./install.sh` again with a network. The first run needs no network and starts `rk1-powerd` as its last step. From then on RK-PWR has its host. Copying the files and typing the command must fit into the 180 s, so prepare them.
- When RK-PWR has locked the carrier, switch the ignition off and on. That clears the count.

## Host setup

```bash
./install.sh --dry-run                      # shows every step
sudo ./install.sh --modules <folder with the two .ko files>
sudo reboot
sudo rk1-selftest
```

| Option | Does |
|---|---|
| `--dry-run` | Shows every step and changes nothing. It ends with an error if a file of the kit software is missing |
| `--modules DIR` | Also installs `rk_gmsl.ko` and `rk_isx031.ko` from this folder |
| `--no-packages` | Does not call `apt-get`, so it needs no network. Run `install.sh` once more without it when there is one |
| `--root DIR` | Copies the files to another folder |
| `--cabin-port-ok` | Needed if you are logged in over the cabin port, see below |
| `--remove` | Takes everything out again, also after an installation that stopped in the middle. Switches those services on again that `install.sh` had switched off, for example the clock service of the system. Settings that you changed in `/etc/rk1` stay as `.saved` |

`install.sh` checks the system, the kernel version of the modules and your login before it changes the first file. A second run without `--modules` leaves the installed modules in place.

**The packages need a network**, among them `chrony` and `linuxptp`. If `apt-get` fails, the files still go in and `rk1-powerd` starts, so that RK-PWR has its host. Then `install.sh` says that packages are missing and ends with exit code 1. The clocks do not run until a second run with a network has added them.

**After `--remove` nothing answers RK-PWR.** Read [Work without the power service](#work-without-the-power-service) before you do that in a kit.

**Cabin port.** After the restart the SFP+ port has the name `uplink0`. It asks for an address by DHCP and has 192.168.61.1/24 in addition. An address that somebody set by hand on this port is gone. If your SSH session comes over this port, `install.sh` stops and tells you. Ways back in:

1. The address that the DHCP server of the cabin network gives. The kit asks with the MAC address of the port.
2. A computer with 192.168.61.2/24 on the same cable, then `ssh <user>@192.168.61.1`.
3. The console on J7 of RK-CAR with 115200 baud. The car cable leads it out to a USB-A plug.

If another device has 192.168.61.1, the kit does not use this address.

| Network | Range | Use |
|---|---|---|
| Cabin | 192.168.50.0/24, or what the cabin has | The kit gets an address by DHCP. A router there often has the .1, so the kit takes no fixed address in this range |
| Sensors | 192.168.60.0/24 | Port `sens0`, lidar |
| Way in | 192.168.61.0/24 | Only the fixed address of the kit and a computer on the same cable |

The three ranges are proposals. `chrony` answers in the first and the third. If the cabin network has another range, add it to `/etc/chrony/rk1.conf`.

### ROS nodes at the start

The clocks need the ROS node `rk_nav`. So the nodes must start with the kit. Put this into `/etc/rk1/host.conf`:

```ini
[ros]
workspace = /home/<user>/rk1_ws/install/setup.bash
user = <user>
launch = rk1_bringup kit.launch.py record:=sensors
```

`rk1-ros` then starts this launch file as this user. The user needs the groups `dialout` and `video`. Without a workspace the service ends at once, and each start of the kit ends with free running clocks, unless somebody starts `hw.launch.py` within 120 s.

#### Right to switch off

When the kit stops, the node `rk_pwr` runs `systemctl poweroff` as this user, without a login session. The command needs a polkit rule for this user (action `org.freedesktop.login1.power-off`). Without it `rk1-powerd` switches the computer off 20 s later. No recording is lost, the files are closed before.

`install.sh` does not write this rule. Example for `/etc/polkit-1/rules.d/50-rk1-poweroff.rules`, **not tried on a system**:

```javascript
polkit.addRule(function(action, subject) {
  if (subject.user == "<user>" && (action.id == "org.freedesktop.login1.power-off" ||
      action.id == "org.freedesktop.login1.power-off-multiple-sessions"))
    return polkit.Result.YES;
});
```

The second action counts while somebody else is logged in, for example over SSH. Test: run `systemctl poweroff` as this user from a service, not from your own login.

### Names

| Name | Part |
|---|---|
| `sens0` | I210, 192.168.60.1/24. The lidar is 192.168.60.10 |
| `uplink0` | Cabin port, DHCP and 192.168.61.1/24. The fixed address is a proposal |
| `radar0` to `radar4` | CAN FD, 500 kbit/s and 2 Mbit/s for `radar0`, 5 Mbit/s for the others |
| `/dev/rk_pwr` | RK-PWR, through `rk1-powerd` |
| `/dev/rk_nav` | RK-NAV, the serial port itself |
| `/dev/rk_cam0` to `rk_cam5` | Cameras C0 to C5 |
| `/dev/ptp_sens0`, `/dev/pps_nav` | Clock of the I210, PPS on GPIO57 |
| `/dev/rk_i2c_sys`, `_net`, `_cam`, `_sfp` | I2C buses |

The data rates are the same in all files of the kit: 2 Mbit/s for R0 (DRVEGRD 171) and 5 Mbit/s for R1 to R4 (DRVEGRD 169). The 500 kbit/s and the sample points of the radars are not confirmed.

### Services

| Service | Work |
|---|---|
| `rk1-powerd` | Heartbeat, power limit, orderly stop. Details below |
| `rk1-switch` | After each start of the KSZ9567S: errata registers, transparent clock, unused ports off |
| `rk1-ros` | The launch file from `host.conf` |
| `rk1-ts2phc` | I210 clock from the PPS. It needs the ROS node `rk_nav`, which gives the number of the second on TCP port 10110. Also takes care of the leap second list |
| `rk1-time-ready` | Opens after ten seconds within 1 us. Without PPS it opens after 120 s with a free running clock. Result in `/run/rk1/time`: `locked` or `free` |
| `rk1-ptp4l`, `rk1-chrony`, `rk1-can` | Start after the gate |
| `rk1-time-late` | After a start without GNSS: sets the clocks once GNSS is there. Ends when the clocks are locked |

### GNSS comes late

A car can stand in a garage at the start. Then the gate opens after 120 s, and all clocks of the kit run together on the time of the computer: the I210, the lidar, the radars and the cameras. Everything fits together, but the time is not GNSS time.

| Moment | What happens |
|---|---|
| RK-NAV gets its fix | The images go on. `rk_nav` sees that the computer clock does not follow GNSS, and moves its own times to the computer clock. The diagnostics of RK-NAV show an error with the offset, those of the cameras a warning |
| RK-NAV is locked for ten seconds and nothing records | `rk1-time-late` writes `/run/rk1/syncing` and restarts `rk1-ts2phc` and `rk1-time-ready`. All times make one step. This takes 15 s to 3 minutes. The recorder of the kit does not start in this time |
| A recording runs | Nothing is changed until it ends. Stamps in one recording never step |
| The fix is there but no PPS reaches the I210 | It tries again after 1, 2, 4 minutes and so on, at most once per hour |

The service knows the recorder of the kit, because `rk_pwr` tells it to `rk1-powerd`, which writes `/run/rk1/recording`. It does not know a `ros2 bag record` that you started yourself. Set `late_sync = no` in `host.conf` to switch the late step off. By hand:

```bash
sudo systemctl restart rk1-ts2phc rk1-time-ready
```

### Leap seconds

`ts2phc` needs a list of leap seconds and stops to set the clock when the end date of the list is over, also when no leap second came. The list of Ubuntu gets a new end date only with an update of the package `tzdata`. A kit without a network would lose its time on that day.

So `ts2phc` does not read the list of the system. `rk1-ts2phc` waits for `rk_nav`, compares the list with the offset that the satellites send, and writes `/run/rk1/leap-seconds.list`. If the end is less than 30 days away or an entry is missing, it corrects the list for this start. `rk1-time-ready` and `rk1-selftest` say from 180 days before the end that `tzdata` needs an update. After a real new leap second the update is needed, because `chrony` and the PTP settings take the offset from the system or as 37 s. Until then the diagnostics of RK-NAV show an error of 1 s.

Only `chrony` sets the system clock. `phc2sys` is not used, because two programs must never steer the same clock. `rk1-ptp-class locked`, `holdover` or `free` tells the PTP clients how good the time is. The service calls it once. A program that reads TIME_STATUS should call it on every change.

### Power, stop and fans

`rk1-powerd` owns the serial port of RK-PWR and offers `/dev/rk_pwr` to one other program. The ROS node `rk_pwr` works on it as on the real port.

| Case | What the service does |
|---|---|
| No ROS node | Sends HOST_STATE once per second: STARTING, then READY when the system is up. RK-PWR switches the camera boards on after READY |
| ROS node runs | Passes its messages on. Fills in module type, temperature and power where the node does not know them |
| RK-PWR asks for a stop | A ROS node gets 30 s to close its files. RK-PWR waits 60 s (its parameter SHUTDOWN_TIMEOUT), and the last 30 s belong to the operating system. With a longer wait there the node gets up to 40 s (`client_grace`). Then, or at once without a node, the service sends SHUTDOWN and powers off |
| Somebody powers the module off | Tells RK-PWR, so that it does not see a silent host |
| PWR_LIMIT | Chooses the strongest mode of `nvpmodel` within the limit. If none fits, it takes the weakest and sets the fault flag |
| RK-PWR is in the service hold | Writes it to the journal and goes on. The hold also takes back a stop that was not finished |

Keep `limit_command` of the ROS node empty.

**A mistake in `host.conf` does not stop the service.** Without its messages RK-PWR would restart the module and lock it off after three restarts. For a missing file, a wrong name or a wrong value the built-in values count, which are the ones of the delivered file. The mistake is in the journal, in `/run/rk1/heat`, in the check "heat estimate" of `rk1-selftest` and in the ROS diagnostics. Change the file, then `sudo systemctl restart rk1-powerd`. systemd starts the service again after every end, without a limit.

| Fan | Runs by |
|---|---|
| Two outside fans | RK-PWR, with the module temperature that this service sends |
| Inside fan on J15 of RK-CAR | The kernel, with the levels in the device tree: at least 50 %. It goes to 63, 75, 88 and 100 % at a module temperature of 74, 80, 85 and 94 degC (T4000) or 80, 86, 91 and 100 degC (T5000). These temperatures come from the public tree of the developer kit. `install.sh` switches the vendor's fan service off, because it would set its own speeds. If the fan stands still, `rk1-selftest` and the ROS diagnostics (`inside fan`) say so |

### Heat rules

RK-PWR watches its own three thermistors, the fans and the cold. Three parts have no owner there: the converter U11 on RK-CAR, which has no sensor, the drive, and the lidar. Their limits are in [cooling.md](../../mechanical/pod/cooling.md#what-the-firmware-has-to-do). That page is calculated. **Nothing was measured.** The logic is one file, [rk1_heat.py](host/root/usr/lib/rk1/rk1_heat.py), the settings are in the section `[heat]` of [host.conf](host/root/etc/rk1/host.conf).

| Reading | What happens | By |
|---|---|---|
| T5000, always | 100 W at most until the four tests in section 13 of the system design have passed. This is the built-in value too, so a missing `host.conf` or a mistake in it does not lift it. The service looks at `nvpmodel` every 30 s and takes back a stronger mode that somebody set by hand. A weaker one stays | `rk1-powerd` |
| U11 above 118 degC. Estimate: 0.95 x drive + 0.387 x module power - 3 | 5 W less every 30 s until it is below 115 degC. The first step goes down from the highest power of the last 30 s. Later 5 W more every 60 s | `rk1-powerd` |
| Drive above 79 degC | Half of the recorded images. If the drive is still above it after 5 minutes, 10 W less for the module | Recorder, `rk1-powerd` |
| Drive above 82 degC | The recording ends and the files are closed. No new one until the drive is below it | Recorder |
| RK-NAV above 82 degC | Lidar to standby. Its mode comes back below 79 degC | ROS node `heat_guard` |
| RK-NAV above 85 degC | Lidar off through RK-PWR. On again below 79 degC | ROS node `heat_guard` |
| T5000 and `pad_p14 = no` | 90 W and an error. Only for a bench test up to 45 degC | `rk1-powerd` |

- The limits, the steps in watt and the estimate come from cooling.md. The times, the 3 K of margin and the lowest limit of 30 W are proposals of this software and marked as such in the file.
- The drive sees the air of the box and the state of the fans, so both are in the estimate. The largest error against the model is 1.5 K. The model itself was never compared with a pod.
- `nvpmodel` has only a few modes. The service takes the strongest one within the limit, so a step of 5 W can change nothing or a lot.
- The drive temperature is `temp1_input` of the kernel sensor `nvme`. If it is missing, the last measures stay and the self-test and the diagnostics say so.
- Lidar standby was tried with a stand-in for the driver, never with a lidar.
- If the module power is missing, the limit stands in for it in the estimate. The self-test and the diagnostics say so.
- RK-PWR asks for the same 100 W by itself. This limit is a constant of its firmware (`POWER_T5000` in [limits.h](../../firmware/rk-pwr/src/limits.h)), no parameter changes it. Both have to change after the four tests in section 13 of the [system design](../../docs/system-design.md): `host.conf` and the firmware of RK-PWR.

`rk1-powerd` writes its state to `/run/rk1/heat` every second. The other two read it there.

The programs `nvpmodel` and `systemctl` can take seconds. The service does not wait for them, because RK-PWR takes the permission to move back after 3.5 s without a message.

## Self-test

`sudo rk1-selftest` prints PASS, FAIL or SKIP for 19 functions with a hint for the repair, in the order of a repair: tree, supplies, RK-PWR, RK-NAV, disk, TPM, Ethernet, switch, lidar, radars, PPS, time, cameras, uplink, USB, temperature and power mode, heat rules, inside fan, services.

Some tests need `rk_nav`, others need devices that ROS nodes use. So test in two steps:

```bash
sudo systemctl stop rk1-ros                 # frees the cameras
ros2 launch rk1_bringup hw.launch.py        # in a second shell, only the two board nodes
sudo rk1-selftest                           # RK-PWR and RK-NAV give SKIP here
# stop hw.launch.py with Ctrl-C, then
sudo rk1-selftest power_board nav_board
```

A camera that a program uses gives SKIP. The exit code is 1 if a function failed. RK-NAV gets its HOST_STATE only from `rk_nav`. While no ROS node runs it reports `HOST_SILENT` after a minute, and the test does not count that.

## What is checked

| Check | By | What it does not show |
|---|---|---|
| Trees compile against the public sources. Phandles, addresses, double use of pins, radars against `spec.yaml`, cameras against `sensors.yaml` | `make -C dt check`, nine rules. Each is also run on a damaged tree. Open pins get stand-in values here | That the pin values are right. That the module starts |
| Link logic: 15 cases with four cameras, among them loss and return of one camera | `make -C drivers test`, model of the chips | That the registers do on the chip what the model does |
| Both modules compile for arm64 | `make -C drivers modules` against prepared 6.8.12 sources | There was no `Module.symvers`, so the final link check of the kernel did not run. `check_symbols.sh` found an export in the sources for every symbol instead |
| Heat rules: 14 cases, the numbers of cooling.md, the steps down and up with a simple model of the pod, one low reading, old or missing readings, mistakes in the settings, a missing or broken file | `host/tests/test_heat.py` | Any real temperature |
| Power service: 25 cases, among them a missing or wrong `host.conf`, lost answers, a silent client, a stop that is taken back, slow system programs, noise, the service hold, 100 W for the T5000, a power mode that somebody changed and a hot drive | `host/tests/test_powerd.py`, simulated RK-PWR on a pseudo terminal | The real UART and the real `nvpmodel` |
| Switch tool, time gate, late GNSS, leap second list, names against the tree, the three address ranges, self-test with 43 faults, installation without a network, installation and removal: 36 cases | `host/tests/test_host.py` | The switch. Its data sheet was not at hand. The services themselves: `systemctl`, `chronyc` and `phc_ctl` are stand-ins |
| Settings are accepted by systemd 255, linuxptp 4.0 and chrony 4.5 | `host/tests/check_config.sh` | Any clock accuracy |

### Only hardware can show

1. Start of the module with this tree, all PCIe links at full speed, 10 Gbit/s at the SFP+ cage.
2. Camera links with the real cable, D-PHY timing at 1200 Mbit/s per lane, and the lane order of `serial_a`, `serial_c` and `serial_e`.
3. Frames on the trigger, and the delay between the pulse and each camera.
4. CAN FD at 5 Mbit/s with five radars at once, sending and receiving.
5. Offset of the I210 to the PPS and of the lidar to the I210 with full network load. This is also the proof for the transparent clock.
6. Orderly stop within the time of RK-PWR, and the power in each mode.
7. The step of all clocks after a late fix, and how the lidar takes it.
8. `ts2phc` with a corrected leap second list. Without a PTP clock the test PC could only show that it accepts the settings.
9. Speed of the inside fan at 50 %, and the names of its files in sysfs.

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
