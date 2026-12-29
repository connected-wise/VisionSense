# VisionSense RK1 roof pod

![The pod from the front, rendered from the CAD model](renders/pod-front.jpg)

This folder holds the design of a compact roof pod for testing automated driving. One sealed aluminium box of 420 x 400 mm sits on the crossbars of a car. It holds a lidar, six cameras, five radars, GNSS and a Jetson T4000 or T5000 module. Setup: pod on, two levers, sling, one cable.

**Change of direction, December 2026: the version on this page has too many costly parts. The current design is [revision F](rev-f/README.md): the shape of this pod, 500 instead of 400 mm wide and 25 mm lower, with seven cameras, four radars and the same lidar. It has its own [build guide](rev-f/build.md), [order list](rev-f/order.md), drawings and [print files](rev-f/print/README.md). [Revision E](rev-e/README.md), a taller unit, stays as the source for the bought parts. Do not order parts from the lists below.**

**State, December 2026: design on paper. Nothing has been built, measured or certified.** Boards, housing and cable exist as files. The firmware and the software ran only on a PC. A trained driver must stay in control of the car. No kit goes into a car before the tests in the [hardware audit](docs/hardware-audit.md) have passed.

**Not finished:**

- The camera module is not chosen, and its [register tables](software/linux/README.md#what-must-be-filled-in-first) are empty.
- The [pin table of the module](software/linux/README.md#what-must-be-filled-in-first) is empty.
- The [hole patterns](mechanical/README.md#open) of lidar, radars, antennas and camera module are open.
- The transport cradle and the vibration fixture are not designed.
- Not written: the node for H.265, the program for the calibration, the program that sends firmware updates to the boards.

Start with the [system design](docs/system-design.md). It has the reasons, the limits, the risks and the open decisions. The numbers for mass, power, height and range are in its [section 3](docs/system-design.md#3-main-numbers).

## Where to find what

| Question | File |
|---|---|
| How does the pod work, what are its limits? | [docs/system-design.md](docs/system-design.md) |
| Which number counts? | [spec/spec.yaml](spec/spec.yaml), the source for CAD, scripts and software. For a board its own document comes first |
| What was wrong on the boards, what is still open? | [docs/hardware-audit.md](docs/hardware-audit.md) |
| Boards | [RK-CAR](electronics/rk-car/DESIGN.md) computer carrier, [RK-NET](electronics/rk-net/DESIGN.md) network and clock, [RK-PWR](electronics/rk-pwr/DESIGN.md) supply, [RK-CAM4](electronics/rk-cam4/DESIGN.md) cameras, [RK-NAV](electronics/rk-nav/DESIGN.md) position and time |
| Housing, rails, assembly, parts | [mechanical/README.md](mechanical/README.md), [parts list](mechanical/pod/parts.csv), [drawings](mechanical/drawings/README.md) |
| Heat and strength | [cooling.md](mechanical/pod/cooling.md), [strength.md](mechanical/pod/strength.md) |
| Car connector, car cable, inside wiring | [mechanical/cable/README.md](mechanical/cable/README.md) |
| View, range, data, power, timing | [analysis/README.md](analysis/README.md) |
| Programs of the two microcontrollers | [firmware/README.md](firmware/README.md) |
| Linux and ROS 2 | [software/README.md](software/README.md), [software/linux/README.md](software/linux/README.md). [docs/software-integration.md](docs/software-integration.md) is the guide for the people who write the driving software: topics, frames, time, recording, updates and keys |
| How to build the first one, step by step | [prototype/README.md](prototype/README.md): guide with values and gates, and [print files](prototype/print/README.md) for the Bambu Lab H2C |
| What to buy, and when | [bom/README.md](bom/README.md) |
| How to order the boards | [electronics/ordering.md](electronics/ordering.md) |
| How to build and test a kit | [docs/manufacturing-and-test.md](docs/manufacturing-and-test.md) |
| How to put it on a car | [docs/installation-guide.md](docs/installation-guide.md) |
| Rules and safety | [docs/compliance-and-safety.md](docs/compliance-and-safety.md) |
| How it looks | [renders/README.md](renders/README.md): pictures of the pod, open, pulled apart and on a car |
| Where the outside facts come from | [docs/source-register.csv](docs/source-register.csv) has most of them. The rest are linked in the documents |

## Send to a board maker

Send these files from the `fab` folder of each board:

| File | To |
|---|---|
| `rk-*-gerbers.zip` and `rk-*-order-notes.txt` | board maker and assembler |
| `rk-*-bom.csv` and `rk-*-placement.csv` | assembler |

Do not send the KiCad files as order data. If the order notes and a data file disagree, the notes count. [ordering.md](electronics/ordering.md) has the order form, the questions to the maker and the checks before you pay.

Order RK-CAR and RK-NET first. More RK-NET and all other boards wait until step 8 of the [bring-up of RK-NET](electronics/rk-net/DESIGN.md) has passed. Only RK-PWR may be pulled forward.

## Do not order yet

In the lists of [bom](bom/README.md), buy only lines with `now` in the column `release`. These parts must wait:

| Part | Waits for |
|---|---|
| All bare boards | The connector pair between RK-CAR and RK-NET mated by hand, long lead parts secured, answers of the board maker |
| RK-CAR and RK-CAM4 in addition | Answer of the camera maker about the driver |
| RK-NET, RK-NAV and RK-PWR in addition | Maker drawings of their Nano-Fit headers |
| Metal housing, rails and other machined parts | Fit of the printed model, and the points that [mechanical/README.md](mechanical/README.md#open) wants settled first, for example the hole patterns of the sensors. The drawings are good for a quote, they are not released |
| Milled housing for the road, formed dome, coated windows | Heat, water and vibration checks of the workshop pod |
| Contacts and wire of the car cable | Maker drawing of insert 25-17 |
| More than one sensor of each kind | First tests on the bench |

## Run the checks

All commands start in this folder. They calculate and compare files. They do not replace a test on hardware.

| Check | Command | Time |
|---|---|---|
| Wiring between boards and cables | `python3 electronics/tests/system_netlist.py` | 3 s |
| Order files of the boards | `python3 electronics/tests/fab_check.py` | 40 s |
| Fast signals | `python3 electronics/tests/signal_integrity.py` | 5 min |
| Cable list against the boards | `python3 mechanical/cable/check_wires.py` | seconds |
| Model of the pod: gaps, views, water, screws | `python3 mechanical/pod/check.py` | 6 min |
| View, data, power, timing | `python3 analysis/run_all.py` | 3 min, up to 7 on a busy machine |
| Firmware, common part and protocol | `make -C firmware/common` | |
| Firmware of the two boards | `make -C firmware/rk-pwr` and `make -C firmware/rk-nav` | 8 min for RK-PWR |
| Linux part | `make -C software/linux check T264_DTS=<folder> TEGRA_DTS=<folder> KERNEL=<folder>`. It needs three folders with public sources, see [Run the checks](software/linux/README.md#run-the-checks) | |
| Buying lists | `python3 bom/build_bom.py` | seconds |

`analysis/run_all.py` and `build_bom.py` write their results into the folder again. The Python scripts need PyYAML, numpy, scipy, shapely, matplotlib and Pillow, the CAD scripts also CadQuery. The page of each folder has the details.

## Licences

This is what the files state today:

| Files | Licence |
|---|---|
| [RK-CAR](electronics/rk-car/DESIGN.md) and [RK-CAM4](electronics/rk-cam4/DESIGN.md), changed copies of open designs by Antmicro | Apache-2.0. Keep LICENSE and NOTICE with the files: [LICENSE](electronics/rk-car/LICENSE) and [NOTICE](electronics/rk-car/NOTICE) of RK-CAR, [LICENSE](electronics/rk-cam4/LICENSE) and [NOTICE](electronics/rk-cam4/NOTICE) of RK-CAM4 |
| `firmware/` and `software/` | The line `SPDX-License-Identifier` in each file counts. It says Apache-2.0, for the parts of the next row GPL-2.0-only. In `software/linux` the [page](software/linux/README.md#licences) names Apache-2.0 also for files without this line |
| Kernel modules with their test, device tree files, see [software/linux](software/linux/README.md#licences) | GPL-2.0-only |
| Wheels of the car in the [pictures](renders/README.md#licence-of-the-wheels) | CC BY 4.0 |

**For all other files no licence is chosen yet. The owner decides.** These are the mechanics, the print files, the documents, the scripts beside them, the boards RK-NET, RK-PWR and RK-NAV, and in `software/` the files without the line, for example `generate.py`. The part libraries of these three boards hold copies from others, which keep their own licences, see [electronics/NOTICE](electronics/NOTICE).
