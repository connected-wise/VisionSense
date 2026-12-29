# Order list of revision F

For one unit, without prices. The same list as a table for a spreadsheet: [order-list.csv](order-list.csv). Base is the version with the T4000, seven cameras and four radars. Full has the T5000 and the lidar on top.

Links lead to the page where the type was found. Most of them were read as search results only, not as a full page. Nothing has been ordered.

## Order in this sequence

1. **Ask first.** Lines with this state miss a drawing or an answer from the maker. Send the question in the note before you order. The answer moves holes in our parts.
2. Cameras, carrier board and radar: one of each for the bench. See that pictures and radar targets arrive on the Jetson.
3. The rest of the electronics and the two boards. Test them on the table with the [wiring plan](wiring.md).
4. Metal parts last, when all open holes are known. Then the [print files](print/README.md).

<!-- tables -->
## Computer

| Item | Type | Base | Full | State | Note |
|---|---|---:|---:|---|---|
| Jetson module | [NVIDIA Jetson T4000](https://www.arrow.com/en/products/900-13834-0000-001/nvidia.html) | 1 |  | chosen |  |
| Jetson module | [NVIDIA Jetson T5000](https://www.arrow.com/en/products/900-13834-0080-000/nvidia) |  | 1 | chosen |  |
| Carrier board | [Seeed reComputer J601](https://www.seeedstudio.com/reComputer-J601-Carrier-Board-for-Jetson-AGX-Thor-p-6937.html) | 1 | 1 | ask first | Drawing with the mounting holes. Does the camera board below fit it |
| Camera board for 4 cameras, GMSL2 | [Seeed reComputer Robotics GMSL board](https://www.seeedstudio.com/reComputer-Robotics-GMSL-board-p-6511.html) | 2 | 2 | ask first | Fit to the J601 |
| SSD M.2 2280, 1 TB, up to 85 °C |  | 1 | 1 | any maker |  |
| Computer box, die-cast, 275 x 175 x 67 mm, IP66 | [Hammond 1550WJ](https://www.newark.com/hammond/1550wjbk/enclosure-instrument-alum-black/dp/05T6385) | 1 | 1 | ask first | Thickness of the floor and whether it is flat inside |
| Fan 80 x 80 x 25 mm, 24 V, IP68, speed signal and control | [Sanyo Denki San Ace 9WPA0824P4G001](https://uk.rs-online.com/web/p/axial-fans/2176666) | 2 | 2 | chosen | Not the 9WPA0812: that is the 12 V type, the board gives 24 V |
| Gel pad 1 mm, 100 x 90 mm, 5 W/mK or more |  | 1 | 1 | any maker | Between module and floor of the box |
| Thermal paste, 10 g |  | 1 | 1 | any maker | Between box and heat sink |

## Sensors

| Item | Type | Base | Full | State | Note |
|---|---|---:|---:|---|---|
| Camera, Sony ISX031, GMSL2, IP67, lens 100 x 78 degrees | [Sensing SG3S-ISX031C](https://files.seeedstudio.com/Bazaar/product_pdf/101090101.pdf) | 2 | 2 | ask first | Drawing with the screw holes, order code of this lens, pair with the same settings |
| The same camera, lens 118 x 92 degrees | [Sensing SG3S-ISX031C](https://files.seeedstudio.com/Bazaar/product_pdf/101090101.pdf) | 5 | 5 | ask first | As above. One more for the option at the tailgate |
| Corner radar, 77 GHz, CAN FD, 150 degrees | [ZLY CTMRR-130Pro](https://www.zlyradar.com/product/ctmrr-130pro-120m-77ghz-can-fd-adas-corner-radar-sensor/) | 4 | 4 | ask first | Size, supply, four addresses, approval in your country, thickness of the cover |
| Lidar with its cable | [Ouster OS1, or RoboSense Fairy](https://cdn.shopify.com/s/files/1/0400/1752/6943/files/datasheet-rev7-v3p0-os1.pdf) |  | 1 | ask first | Pattern of the holes below. Drill the lidar plate after it |
| GNSS receiver with two antennas | [Holybro H-RTK UM982](https://docs.holybro.com/gps-and-rtk-system/h-rtk-unicore-um982/specification) | 1 | 1 | chosen | Reception below the dome has to be tested |
| Motion sensor with USB, 6 axes, 100 Hz or more |  | 1 | 1 | any maker | Has to fit beside the receiver in the nav box |
| Nav box, plastic, inside 88 x 60 x 30 mm, IP65 |  | 1 | 1 | ask first | The model has 92 x 64 x 34 mm outside. Choose a real one, then move its four holes |

## Power

| Item | Type | Base | Full | State | Note |
|---|---|---:|---:|---|---|
| Power box, die-cast, 153 x 83 x 50 mm, IP65 | [Hammond 1590WP1](https://www.hammfg.com/part/1590WP1) | 1 | 1 | chosen |  |
| [Converter 12 to 24 V, 15 A, potted](https://ampul.eu/en/voltage-converters/2373-voltage-converter-from-12v-to-24v-15a-360w-ip68) |  | 1 | 1 | ask first | Input 9 to 20 V. Distance of its holes, then drill the base plate |
| Our board RF-PWR, with parts | [electronics/rf-pwr/fab](../electronics/rf-pwr/DESIGN.md) | 1 | 1 | ask first | Smallest order is often 5 boards |
| Our board RF-IO, with parts | [electronics/rf-io/fab](../electronics/rf-io/DESIGN.md) | 1 | 1 | ask first | Smallest order is often 5 boards |
| Mini blade fuse 15 A for RF-IO |  | 2 | 2 | any maker | One as a spare |
| Gap pad 6 mm, 40 x 25 mm, 3 W/mK or more |  | 1 | 1 | any maker | Below the transistors of RF-PWR |

## Cables

| Item | Type | Base | Full | State | Note |
|---|---|---:|---:|---|---|
| Fuse holder for the battery, with fuses | 30 A | 1 |  | any maker |  |
| Fuse holder for the battery, with fuses | 40 A |  | 1 | any maker |  |
| Car plug on the unit, 7 pins, IP68 | [Weipu SP2912/P7](https://www.digikey.de/en/products/detail/weipu-connector/SP2910-P7II-1N/26794309) | 1 | 1 | ask first | Cut-out and that both parts fit together |
| Car plug on the cable, 7 sockets | [Weipu SP2910/S7](https://piekarz.pl/en/sp29-series-industrial-connectors/3) | 1 | 1 | ask first | With cap |
| Network socket M12, X-coded, for the panel, with cap, 0.4 m to RJ45 |  | 1 | 1 | any maker |  |
| Network cable, M12 X-coded to RJ45, 5 m |  | 1 | 1 | any maker |  |
| Cable entry for the computer box, 24 places | [icotek KEL-DPZ 24\|32, 43730](https://www.icotek.com/Produkte/PDFs/de_AT/KEL-DPZ.pdf) | 1 | 1 | chosen | Cut-out 112 x 36 mm, IP66 |
| [Camera cable, mini FAKRA with 4 plugs to FAKRA, 1 m](https://www.metabee.com/product-detail/metabee-mini-fakra-quad-z-coded-female-to-4-x-fakra-male-cable-hfm-high-speed-b-type-cable_24303) |  | 2 | 2 | ask first | Plug of the camera |
| Cable gland M12, IP68 |  | 5 | 5 | any maker | Three at the power box, two at the nav box |
| Automotive wire 4 mm², black and red | FLRY-B | 24 | 24 | any maker | Metres. Two for each pole, 5 m to the battery |
| Automotive wire 2.5 mm² | FLRY-B | 6 | 6 | any maker | Metres |
| Cable 4 x 0.35 mm², shielded |  | 5 | 5 | any maker | Metres. Radars and CAN |
| Plugs and contacts | [Molex Mini-Fit Jr., Micro-Fit 3.0, JST GH, XT30](wiring.md) | 1 | 1 | chosen | One set after the table in wiring.md |
| [USB cables, coax with SMA, cable ties, shrink tube](wiring.md) |  | 1 | 1 | any maker | One set after the table in wiring.md |
| Data drive, USB 3.2, 2 TB |  | 1 | 1 | any maker |  |

## Mounting

| Item | Type | Base | Full | State | Note |
|---|---|---:|---:|---|---|
| Heat sink profile 300 x 40 mm, 250 mm long | [Fischer SK 56](https://www.tme.eu/en/details/sk_56_1000_al/heatsinks/fischer-elektronik/sk-56-1000-al/) | 1 | 1 | chosen | For F-04. Sold in 200 mm or as a bar of 1 m, so order the bar and saw it |
| Aluminium tube 50 x 25 x 3 mm, 860 mm long | EN AW-6060 | 2 | 2 | any maker | For F-22 |
| End cap for the tube 50 x 25 mm |  | 4 | 4 | any maker |  |
| Clamp foot for the crossbar, with two T-bolts M8 |  | 4 | 4 | ask first | For the slot of your crossbars |
| Crossbars for your car, 100 kg |  | 1 | 1 | ask first | One pair, 1.27 m, with a slot on top |
| Knob M8, 32 mm, steel thread |  | 2 | 2 | any maker |  |
| Rubber 2 mm, 40 x 380 mm, EPDM |  | 2 | 2 | any maker | Between rails and base plate |
| Foam tape, EPDM, 5 x 10 mm |  | 4 | 4 | any maker | Metres. Below the box, below the dome, at the cables |
| Acrylic foam tape 1 mm, 10 mm wide |  | 3 | 3 | any maker | Metres. Windows and radar covers |
| Sealant for plastic, black |  | 1 | 1 | any maker | Cartridge |

## Material for the prints

| Item | Type | Base | Full | State | Note |
|---|---|---:|---:|---|---|
| ASA, white | [F-01, F-02, F-24, F-25](print/README.md) | 2 | 2 | chosen | Kilograms. The parts take 1.4, the rest is for a second try |
| ASA, black | [all other printed parts](print/README.md) | 1 | 1 | chosen | Kilograms. The parts take 0.4 |
| [Primer, white and grey paint for ASA](print/README.md) |  | 1 | 1 | any maker | Set. Grey for radar covers and hatch, without metal pigment |
| [Support material for ASA](print/README.md) |  | 1 | 1 | chosen | Spool |

## Screws

| Item | Type | Base | Full | State | Note |
|---|---|---:|---:|---|---|
| M6 x 80 countersunk, ISO 10642, 8.8, zinc flake |  | 4 | 4 | any maker | Heat sink on the base plate, 8 Nm |
| M5 x 12 countersunk, ISO 10642, A2 |  | 2 | 2 | any maker | Antenna posts |
| M5 x 16 countersunk, ISO 10642, A2 |  |  | 4 | any maker | Lidar plate. Only the full version |
| M5 x 25 round head, ISO 7380, A2 |  | 4 | 4 | any maker | Hooks on the rails |
| Rivet nut M5, aluminium, flat head |  | 4 | 4 | any maker | In the rails |
| M4 x 10 countersunk, ISO 10642, A2 |  | 20 | 20 | any maker | Through the base plate from below |
| M4 x 10 round head, ISO 7380, A2 |  | 24 | 24 | any maker | Dome, box on the heat sink with a sealing washer, fans |
| M4 sealing washer |  | 8 | 8 | any maker | Below the heads inside the box |
| M4 x 8 round head, ISO 7380, A2 |  | 8 | 8 | any maker | Power box and nav box |
| M4 x 6 round head, ISO 7380, A2 |  | 23 | 23 | any maker | Into the threads of the base plate |
| M4 nut, ISO 4032, A2 |  | 8 | 8 | any maker | Radar brackets |
| M3 x 10 round head, ISO 7380, A2 |  | 6 | 6 | any maker | Car plug, air guide |
| M3 nut, ISO 4032, A2 |  | 4 | 4 | any maker | Car plug |
| M3 x 8 round head, ISO 7380, A2 |  | 4 | 4 | any maker | Service hatch |
| M3 x 6 round head, ISO 7380, A2 |  | 22 | 22 | any maker | Cover sheet, intake mesh, cameras on their brackets |
| M2.5 x 8 round head, A2 |  | 14 | 14 | any maker | Cameras in their holders. Length after the drawing of the camera |
| Brass insert M4 x 8.1, hole 5.6 mm |  | 20 | 20 | any maker | Melted into the prints |
| Brass insert M3 x 5.7, hole 4.0 mm |  | 6 | 6 | any maker | Melted into the prints |
| Brass insert M3 x 4, hole 4.0 mm |  | 14 | 14 | any maker | Melted into the camera holders |
| Stud M8 x 60, A2 |  | 2 | 2 | any maker | Knobs at the rear |
| Hexagon spacer M3, brass, 4 long and 12 short |  | 12 | 12 | any maker | Below the boards. Lengths after the drawing of the carrier board |

## Our parts

| Part | Material | Base | Full | How |
|---|---|---:|---:|---|
| F-01 housing | ASA, 4 mm | 1 | 1 | print, formed in a series |
| F-02 dome | ASA, 3 mm | 1 | 1 | print, formed in a series |
| F-03 base plate | EN AW-5754, 5 mm | 1 | 1 | laser |
| F-04 heat sink | Fischer SK 56, 250 mm | 1 | 1 | saw, drill |
| F-05 cover sheet | EN AW-5754, 1 mm | 1 | 1 | laser, bend |
| F-06 fan plate | EN AW-5754, 2 mm | 1 | 1 | laser, bend |
| F-07 air guide | ASA | 1 | 1 | print |
| F-08 air guide top | ASA | 1 | 1 | print |
| F-09 lidar plate | EN AW-6082 |  | 1 | mill, turn |
| F-10 grille | ASA | 1 | 1 | print |
| F-11 camera bracket | EN AW-5754, 2.5 mm | 7 | 7 | laser, bend |
| F-12 radar bracket | EN AW-5754, 2.5 mm | 4 | 4 | laser, bend |
| F-13 drive holder | ASA | 2 | 2 | print |
| F-14 deck post | EN AW-6082, 16 mm round | 4 | 4 | turn |
| F-15 lidar post | EN AW-6082, 13 mm round |  | 4 | turn |
| F-16 antenna post | EN AW-6082 | 2 | 2 | mill |
| F-17 hook | EN AW-6082 | 2 | 2 | mill |
| F-18 clamp | EN AW-6082 | 2 | 2 | mill |
| F-19 connector plate | EN AW-5754, 2.5 mm | 1 | 1 | laser, bend |
| F-20 camera holder | ASA | 7 | 7 | print |
| F-21 camera hood | ASA | 7 | 7 | print |
| F-22 rail | EN AW-6060 tube 50 x 25 x 3 mm | 2 | 2 | saw, drill |
| F-23 lidar cap blind | ASA | 1 |  | print |
| F-24 radar cover | ASA, 2.35 mm | 4 | 4 | print |
| F-25 service hatch | ASA, 2.35 mm | 1 | 1 | print |
| F-26 dome post short | ASA | 4 | 4 | print |
| F-27 dome post long | ASA | 4 | 4 | print |
| F-28 window front | PMMA, 1.5 mm, clear | 3 | 3 | laser |
| F-29 window side | PMMA, 1.5 mm, clear | 4 | 4 | laser |
| F-30 intake mesh | ASA | 1 | 1 | print |
| F-31 dome cap | ASA | 8 | 8 | print |
<!-- end tables -->

`python order.py` writes the tables, `python order.py check` compares screws and inserts with the model.
