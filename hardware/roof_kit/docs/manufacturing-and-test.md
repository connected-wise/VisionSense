# Manufacturing and test plan

How RK1 goes from this design to kits that can be shipped. Quantities assume 10 prototypes, 25 pre-series kits and then batches of
50 to 100. Times and costs are planning estimates until suppliers quote.

## 1. Build stages and gates

| Stage | Quantity | Purpose | Gate to the next stage |
|---|---|---|---|
| Bench | Development boards, no custom hardware | Prove camera driver, CSI rate, PCIe and SPI software on a T4000 | Seven cameras at 30 frames per second for 24 h with no dropped frames |
| EVT | 5 board sets, 2 roof units | Prove each board, the power stage, heat path and assembly fit | All bring-up steps passed, all pin tables checked against full datasheets, all critical findings closed |
| DVT | 10 kits | Final parts and processes, environmental and EMC pre-tests, vehicle miles | Test matrix in [compliance and safety](compliance-and-safety.md) passed on DVT hardware |
| PVT | 25 kits | Production line, fixtures, end of line tests, packing | First-pass yield above 90 percent, no open safety issue |
| Ship | Batches | | Release signed by hardware, software and safety owners |

The present release is the input to EVT. Do not order EVT boards before these are done:

1. Every open item listed in the board documents is closed against the complete vendor datasheets, including those under NDA.
2. Signal integrity simulation of PCIe, 1000BASE-T, CSI-2 and GMSL2 nets with the board house's real stackup.
3. Independent schematic review by an engineer who did not work on the design.
4. Written quotes and lead times for the module, lidar, radars, cameras and GNSS receiver.
5. Order code of the GNSS receiver confirmed. Two sources disagree on which code is the dual-antenna version (see the
   [source register](source-register.csv), G10).

## 2. Circuit boards

| Item | Requirement |
|---|---|
| Fabrication | IPC-6012 class 2, class 3 for plated holes on RK-PWR. Impedance control report for RK-CAR, RK-NET, RK-CAM4 |
| Finish | ENIG, 1.6 mm unless the board file says otherwise |
| Assembly | IPC-A-610 class 2, lead-free, X-ray for the Mirror Mezz connector, FMC+ connector, all QFN thermal pads and the power FETs |
| Cleaning and coating | Clean, then acrylic conformal coat on RK-PWR, RK-NET, RK-NAV and RK-CAB. Mask connectors, test points and thermal pads |
| Files | Gerber, drill, placement and BOM in the `fab` folder of each board. The KiCad project is the master |
| Traceability | Serial number label with 2D code on every board, written into the board's EEPROM or microcontroller at test |

Board test, in this order: optical inspection, X-ray where listed, flying probe or bed of nails for shorts and rails, then powered
functional test on a fixture.

| Board | Functional test | Main limits |
|---|---|---|
| RK-PWR | Electronic load on every output, input sweep 9 to 16 V, over-current trip on each channel, simulated 26 V input | 23.5 V +/-2 percent, trip points within the limits of its design document, standby current below 5 mA |
| RK-CAR | Boot from recovery USB on a test module, NVMe, 10GBASE-T link, CSI loopback with RK-CAM4 | Rails within the table in its design document |
| RK-CAM4 | Four test cameras, coax fault and short on each port | No CSI errors in 10 minutes, each port trips alone |
| RK-NET | Link and full rate traffic on four ports, five CAN loops at 2 Mbit/s, PPS and FSYNC delay | No lost packets in 10 minutes, PPS delay as calculated |
| RK-NAV | GNSS simulator or roof antenna splitter, IMU self-test, FSYNC period and phase | Fix, heading valid, FSYNC locked to PPS |
| RK-CAB | LED, button and buzzer test, isolation test of vehicle CAN, proof that it cannot transmit | No TXD activity on the bus with the link open |

## 3. Mechanical parts

| Part | Process at 10 to 100 units | Inspection |
|---|---|---|
| Compute box body and lid | CNC from 6061-T6 plate, chromate, powder coat with masked seal faces | Seal groove depth and flatness, thermal pedestal height and flatness, connector cut-outs |
| Frame | Cut and drilled tube, riveted or bolted plates, anodised | Hole pattern jig |
| Mast | CNC turned, anodised | Run-out and flatness of the lidar face |
| Sensor brackets | CNC or cast 6061, dowel holes reamed after coating | Dowel position |
| Skin | Thermoformed ASA/ABS, CNC trimmed | Trim template, shut line gap |
| Camera pods | CNC aluminium at first, die cast later | Window flatness, leak test |

Drawings and STEP files are in [mechanical](../mechanical/DESIGN.md).

## 4. Assembly line

1. **Box.** Fit boards in the order RK-PWR, RK-NET, RK-CAR with module, RK-CAM4 A and B. Fit thermal pads and paste, connect flat cables, close the lid
   in a cross pattern to the torque in the mechanical document.
2. **Leak test 1.** Pressure decay on the closed box through the vent port at 20 kPa. Limit set during EVT.
3. **Frame.** Mount longerons, cross members, feet and brackets on the assembly jig. The jig sets the sensor datum dowels.
4. **Mast and navigation.** Fit RK-NAV, antennas and coax. Then the lidar.
5. **Sensors.** Fit radars and camera pods. Torque and mark each screw.
6. **Cables.** Route in the longeron channels, clip every 150 mm, leave drip loops before each connector.
7. **Power-on test** on the line supply, without the skin.
8. **Skin.** Fit front and rear halves, check the shut line, check that nothing blocks a sensor.
9. **Calibration.**
10. **End of line test and burn-in.**
11. **Pack** with cabin unit, cables, feet, tools, documents and calibration file.

## 5. Factory calibration

| Step | Setup | Result | Accept |
|---|---|---|---|
| Camera intrinsics | Robot or turntable in front of a wide target wall, lens at 5 to 10 m focus | Focal length, centre, distortion for each camera | Mean reprojection error below 0.3 pixel |
| Camera to lidar | Room with coded targets of known position, visible to camera and lidar | Six-value pose for each camera | Below 0.1 degree and 5 mm against a surveyed check target |
| Radar alignment | Corner reflectors at surveyed points, 5 to 10 m, open floor | Yaw and elevation offset of each radar | Below 0.5 degree |
| IMU to lidar | Turn the kit through known angles on the turntable | Rotation between IMU and lidar | Below 0.1 degree |
| GNSS heading offset | Mounting jig fixes the antenna baseline | Constant offset stored | Checked on the first drive |

Accept limits are design targets. EVT data will show what the process can hold. The calibration file is stored in the kit and in the
production database under the serial number. After installation on a car, the customer only needs the vehicle pose step, which uses a
short drive on a level straight road.

## 6. End of line test

| Test | Method | Pass |
|---|---|---|
| Insulation and ground | Resistance from housing to battery minus and from vehicle CAN to kit ground | Values from the RK-PWR and RK-CAB documents |
| All sensors live | Automatic script checks every topic for rate, time stamp and frame name | All rates within 1 percent |
| Time sync | Compare camera trigger time marks, lidar PTP offset and PPS | Inside the budgets of the spec |
| Load test | Full compute load, 60 minutes at room temperature | Module below its limit with the margin found in EVT, no throttling |
| Burn-in | 24 h powered, five cold and hot restarts | No error in the log |
| Leak test 2 | Pressure decay after burn-in | Same limit as leak test 1 |
| Shake check | Short low-level random vibration on the finished kit, resonance compared with the first article | First mode within 5 percent |

## 7. Spares and service

Stock per 25 kits in the field: 2 camera sets, 1 lidar, 1 radar of each type, 2 RK-PWR, 1 of each other board, 3 fan pairs, seal kits, and
2 cable sets. Fans, vent and seals are wear parts. Replace fans after 20,000 hours or when the supervisor reports a speed error.

## 8. What decides the schedule

- The lidar and the module have the longest reported lead times. Order both before the board gate.
- The camera driver decides whether the bench stage ends on time. Start it first.
- Lab slots for EMC and vibration need booking 4 to 8 weeks ahead according to published lab guidance. Use one pre-scan with EVT hardware.
