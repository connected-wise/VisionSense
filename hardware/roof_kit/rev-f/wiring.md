# Wiring of revision F

State, 29 December 2026: plan on paper, currents and wires calculated with [wiring.py](wiring.py). Nothing has been built. Two small boards of our own do the work between the bought parts: [**RF-PWR**](../electronics/rf-pwr/DESIGN.md) in the power box and [**RF-IO**](../electronics/rf-io/DESIGN.md) in the computer box.

```mermaid
flowchart LR
  BAT["Car battery<br/>12 V"] -->|"fuse 30 or 40 A"| X1["X1<br/>car plug"]
  IGN["Ignition, CAN<br/>of the car"] --> X1
  LAP["Laptop in the car"] --- X2["X2<br/>M12 network"]
  subgraph PB["Power box"]
    PWR["RF-PWR<br/>protection, main switch,<br/>ignition, voltage, current"]
  end
  X1 --> PWR
  PWR -->|"12 V"| CONV["Converter<br/>24 V, 15 A"]
  CONV -->|"24 V"| PWR
  subgraph CB["Computer box"]
    IO["RF-IO<br/>fuses, 12 V for the radars,<br/>CAN"]
    CAR["Carrier board<br/>T4000 or T5000"]
    CAM["Two camera boards"]
  end
  PWR -->|"24 V, CAN"| IO
  IO -->|"24 V, CAN"| CAR
  CAR --- CAM
  X2 --- CAR
  IO -->|"12 V, CAN"| RAD["4 radars"]
  IO -->|"24 V"| FAN["2 fans"]
  IO -->|"24 V"| LID["Lidar"]
  CAR ---|"network"| LID
  CAM ---|"coax"| CAMS["7 cameras<br/>1 input free"]
  CAR ---|"USB"| NAV["Nav box<br/>GNSS, motion sensor"]
  CAR ---|"USB"| DRV["Data drive"]
```

## Power

<!-- loads -->
| Load in W | T4000 normal | T4000 worst | T5000 and lidar normal | T5000 and lidar worst |
|---|---|---|---|---|
| Jetson | 90 | 90 | 130 | 130 |
| Carrier board, memory, network | 20 | 28 | 24 | 32 |
| Cameras, 7 or 8 | 11 | 16 | 11 | 16 |
| Data drive, receiver, motion sensor | 7 | 10 | 7 | 10 |
| Radars, 4, over the 12 V converter | 11 | 18 | 11 | 18 |
| Fans, 2 | 5 | 17 | 8 | 17 |
| Lidar |  |  | 18 | 28 |
| **Sum at 24 V** | **144** | **179** | **209** | **251** |
| Current from the battery at 13.5 V, worst case |  | 15 A |  | 21 A |
| Current at 10.5 V, worst case |  | 20 A |  | 28 A |
| Fuse at the battery |  | 30 A |  | 40 A |
<!-- end loads -->

The worst case has the highest value of every load at the same time. Values of cameras, radars and drive are assumed, the makers give none or could not be read. The [lidar](https://cdn.shopify.com/s/files/1/0400/1752/6943/files/datasheet-rev7-v3p0-os1.pdf) takes 14 to 20 W, 28 W in deep cold.

- The converter has to take 9 to 20 V at its input and give 24 V with 15 A. The common type with 10 A is too small for the T5000 with lidar.
- The fuse sits within 0.2 m of the battery. The car cable has two wires of 4 mm² for each pole and is 5 m long at most.

## How it switches

| Event | What happens |
|---|---|
| Ignition on | RF-PWR waits until the battery has stayed above 12.0 V for 3 s, then it switches the converter on. The computer starts |
| Ignition off | RF-PWR tells the computer over CAN. The computer closes its files and shuts down. RF-PWR cuts the supply 10 s after the last sign of life, at the latest after 3 minutes |
| Battery below 11.0 V for 60 s, or below 9.5 V for 3 s | The same way down |
| Too much voltage, for example a jump start with 24 V | RF-PWR never lets more than 20 V through. Above 18 V it cuts and starts again when the battery is back below 16.5 V |
| Battery wires swapped | No current flows. RF-PWR blocks it |
| Engine starts while driving, start-stop | The battery can fall below 9 V and the computer restarts. Switch start-stop off, or use a car without it |
| Everything off | RF-PWR draws less than 2 mA |

The limits are in the [program of RF-PWR](../firmware/rf-pwr/README.md). The limit of 20 V, the limit of the current and the block against swapped wires are hardware and work without it.

## CAN

| Bus | On it | Port of the carrier board |
|---|---|---|
| CAN A | radars front left and front right, RF-PWR | 0 |
| CAN B | radars rear left and rear right | 1 |
| CAN of the car | only wired through, for listening | 2 with the T5000. The T4000 has two ports, use a USB adapter |

The two radars on one bus need different addresses. All branches are short, so CAN A and CAN B end in the middle, with 60 ohm on RF-IO. Jumpers there take the resistors out if a radar or the carrier board has its own.

## Cables

<!-- cables -->
| No. | From | To | What | Wire | Worst current in one wire | Length |
|---|---|---|---|---|---|---|
| W1 | Battery | X1 on the unit | plus 2 x, minus 2 x | 4.0 mm² | 16.8 A | 5 m |
| W1 | Fuse box of the car | X1 | ignition | 0.5 mm² | below 0.1 A | 5 m |
| W1 | Car | X1 | CAN of the car, twisted, open end | 0.35 mm² |  | 5 m |
| W2 | X1 | RF-PWR J1, J2, J3 | plus 2 x, minus 2 x, ignition, CAN of the car | 4.0 mm² | 16.8 A | 0.3 m |
| W3 | RF-PWR J4, J5 | Converter | 12 V, plus 2 x, minus 2 x | 2.5 mm² | 16.8 A | 0.45 m |
| W3 | Converter | RF-PWR J6 | 24 V, plus and minus | 2.5 mm² | 10.5 A | 0.45 m |
| W4 | RF-PWR J7 | RF-IO J1 | 24 V, plus and minus | 2.5 mm² | 10.5 A | 0.35 m |
| W4 | RF-PWR J8 | RF-IO J2 | CAN A and CAN of the car, two twisted pairs | 0.35 mm² |  | 0.35 m |
| W5 | RF-IO J3 | Carrier board, XT30 | 24 V, plus and minus | 1.5 mm² | 7.8 A | 0.25 m |
| W6 to W9 | RF-IO J4 to J7 | Radar front left, front right, rear left, rear right | 12 V and CAN, twisted | 0.35 mm² | 0.5 A | 0.5 m |
| W10 | RF-IO J8 and carrier board, RJ45 | Lidar | 24 V and Ethernet, cable of the maker | 0.5 mm² | 1.2 A | 0.6 m |
| W11, W12 | RF-IO J9, J10 | Fans | 24 V, speed, control | 0.22 mm² | 0.4 A | 0.2 m |
| W13 | Carrier board, USB | Nav box | USB | USB 2.0 |  | 0.6 m |
| W14 to W20 | Camera board | Cameras | coax, picture and supply in one | coax 50 ohm |  | 0.6 m |
| W21, W22 | Nav box | Antennas | coax | coax 50 ohm |  | 0.5 m |
| W23 | Carrier board, RJ45 | X2, M12 | Ethernet into the car | Cat 6A |  | 0.4 m |
| W24 | Front panel, USB | Data drive | USB | USB 3.2 |  | 0.1 m |
| W25 | Carrier board, fan plugs | RF-IO J11 | control and speed of the fans | 0.22 mm² |  | 0.25 m |
| W26 to W28 | RF-IO J12, J13, J14 | Carrier board, CAN plugs | CAN A, CAN B, CAN of the car, twisted | 0.22 mm² |  | 0.25 m |
<!-- end cables -->

The places of all cables are in the model, `cables()` in [unit.py](unit.py). W1 and W2 are automotive wire with thin wall, the rest has a jacket.

## Plugs

<!-- plugs -->
**X1, car plug, 7 contacts of 25 A**

| Contact | Signal |
|---|---|
| 1, 2 | +12 V battery, over the fuse at the battery |
| 3, 4 | battery minus |
| 5 | ignition |
| 6 | CAN of the car, high |
| 7 | CAN of the car, low |

**X2, M12 X-coded**

| Contact | Signal |
|---|---|
| 1 to 8 | Ethernet, 10GBASE-T, order of the standard |

**RF-PWR J1, J2, J4, J5, bolts M5**

| Contact | Signal |
|---|---|
| J1 | +12 V from X1 |
| J2 | minus from X1 |
| J4 | +12 V to the converter, switched |
| J5 | minus to the converter |

**RF-PWR J3, 3 contacts**

| Contact | Signal |
|---|---|
| 1 | ignition |
| 2 | CAN of the car, high |
| 3 | CAN of the car, low |

**RF-PWR J6 and J7, 4 contacts**

| Contact | Signal |
|---|---|
| 1, 2 | +24 V. J6 from the converter, J7 to the computer box |
| 3, 4 | minus |

**RF-PWR J8 and RF-IO J2, 4 contacts**

| Contact | Signal |
|---|---|
| 1 | CAN A, high |
| 2 | CAN A, low |
| 3 | CAN of the car, high |
| 4 | CAN of the car, low |

**RF-IO J1, 4 contacts**

| Contact | Signal |
|---|---|
| 1, 2 | +24 V |
| 3, 4 | minus |

**RF-IO J3, 2 contacts**

| Contact | Signal |
|---|---|
| 1 | +24 V to the carrier board |
| 2 | minus |

**RF-IO J4 to J7, radars, 4 contacts**

| Contact | Signal |
|---|---|
| 1 | +12 V |
| 2 | minus |
| 3 | CAN high |
| 4 | CAN low |

**RF-IO J8, lidar, 2 contacts**

| Contact | Signal |
|---|---|
| 1 | +24 V |
| 2 | minus |

**RF-IO J9, J10, fans, 4 contacts**

| Contact | Signal |
|---|---|
| 1 | minus |
| 2 | +24 V |
| 3 | speed |
| 4 | control |

**RF-IO J11, 4 contacts**

| Contact | Signal |
|---|---|
| 1 | minus |
| 2 | speed of fan 1 |
| 3 | speed of fan 2 |
| 4 | control |

**RF-IO J12, J13, J14, to the CAN plugs of the carrier board, 2 contacts**

| Contact | Signal |
|---|---|
| 1 | CAN high. J12: CAN A, J13: CAN B, J14: CAN of the car |
| 2 | CAN low |
<!-- end plugs -->

X1 on the unit has pins, the cable has sockets, because the cable is the live side.

| Place | Type | State |
|---|---|---|
| X1 | Weipu SP29, 7 contacts, IP68. Unit SP2912/P7, cable SP2910/S7. A shop names [25 A, 500 V and 4 mm² for the 7 contacts](https://piekarz.pl/en/sp29-series-industrial-connectors/3) | cut-out and pair of the two parts to confirm in the drawing |
| X2 | M12 X-coded, panel, IP67, with a cable to RJ45 inside | any maker |
| RF-PWR bolts | Würth 7466005R, M5, 70 A | used on [RK-PWR](../electronics/rk-pwr/DESIGN.md) too |
| J6, J7 on RF-PWR, J1 on RF-IO | Molex Mini-Fit Jr., 2 x 2 | two contacts for each pole |
| J3 on RF-IO | Mini-Fit Jr., 1 x 2, cable with XT30 at the other end | the carrier board has an [XT30 for 19 to 48 V](https://wiki.seeedstudio.com/jetson/recomputer_robotics_j601/getting_started/) |
| J3, J8 on RF-PWR, J2, J4 to J11 on RF-IO | Molex Micro-Fit 3.0 | mark both ends, several have the same shape |
| J12, J13, J14 on RF-IO | JST GH, 1.25 mm | as on the [carrier board](https://wiki.seeedstudio.com/recomputer_jetson_robotics_j601_interfaces_usage/) |

## Fuses

| Fuse | Protects | Type |
|---|---|---|
| at the battery | car cable | 30 A with the T4000, 40 A with the T5000 |
| RF-PWR | everything behind it | cuts by itself at 45 to 55 A, over the program above 40 A |
| RF-IO F1 | carrier board | mini blade, 15 A |
| RF-IO F2 | lidar | resets itself, 1.85 A |
| RF-IO F3 to F8 | each fan and each radar | resets itself, 1.1 A |

## Ground

- Minus of the battery goes to one place only, RF-PWR. From there it reaches all boxes over wires, and the base plate over the screws of the power box.
- **The unit must not touch the body of the car with metal.** The rubber feet of the crossbars insulate it. Measure before the first plug: more than 10 kiloohm between base plate and body.
- Measure the polarity at the car plug before you plug it in. With swapped wires the base plate would carry battery plus.
- The screens of all cables end at the boxes, not at the base plate.

## Checks

`python wiring.py` calculates current, voltage drop, fuses and contacts. `python wiring.py --write` also writes the tables on this page.
