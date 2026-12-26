# Board tests

Four scripts check the finished board files of RK1. They read and calculate. No board has been built, so nothing here is a measurement.

| Script | What it tests | Results |
|---|---|---|
| [system_netlist.py](system_netlist.py) | Are the boards wired to each other and to the cables in the right way? | on the screen |
| [fab_check.py](fab_check.py) | Do gerber, drill, BOM and placement files match the boards, and can a common maker build them? | [signal-and-fab.md](signal-and-fab.md) |
| [signal_integrity.py](signal_integrity.py) | Do the fast tracks have the right impedance, length and loss? | [signal-and-fab.md](signal-and-fab.md) |
| [power_integrity.py](power_integrity.py) | Voltage drop, current in vias and pins, heat in the copper, supply impedance | [power_integrity.md](power_integrity.md) |

The findings of the whole audit are in [hardware-audit.md](../../docs/hardware-audit.md). What goes to the board maker is in [ordering.md](../ordering.md).

## What you need

| Script | Python packages | Other programs |
|---|---|---|
| system_netlist.py | PyYAML | kicad-cli of KiCad 10, only for `--sch` |
| fab_check.py | numpy, shapely | kicad-cli, only for `--replot` |
| signal_integrity.py | numpy, scipy, shapely, matplotlib | none |
| power_integrity.py | numpy, scipy, matplotlib, Pillow | a Python that can import `pcbnew` of KiCad 10. ngspice for `--spice` |

No script changes a board file. The two integrity scripts keep results in a folder for temporary files. The variables `RK1_TEST_CACHE` and `PI_CACHE` set another one. An empty folder forces a new calculation.

## Run them after a board change

```
cd hardware/roof_kit/electronics/tests
python3 system_netlist.py
python3 system_netlist.py --selftest
python3 fab_check.py
python3 signal_integrity.py
python3 power_integrity.py --run rk-pwr
```

Exit code 1 means a fault, 0 means none. power_integrity.py prints numbers and has no limits of its own, except in `--check`.

| Step | Time, measured on two cores of a shared computer |
|---|---|
| system_netlist.py | 3 s |
| system_netlist.py --selftest | 5 s |
| system_netlist.py --sch | 10 s |
| fab_check.py, all five boards | 30 to 45 s |
| signal_integrity.py, all five boards | 4.5 minutes with an empty results folder, 20 s after that |
| power_integrity.py, all steps | about 10 minutes |

## system_netlist.py, the wiring between the boards

[connections.yaml](connections.yaml) lists every connection between the boards and to the cables: signal, voltage, direction, highest current and the net at both ends. The script reads the nets from the board files, joins the boards through this table and checks:

- the right plug and contacts at both ends, supply on supply of the same voltage, ground on ground
- one driver for each line, transmit to receive, polarity of pairs, pull-ups
- current of each contact against its rating
- pin 1 and cable twist from the positions of the pads
- chip selects and interrupts against [spec.yaml](../../spec/spec.yaml), and I2C addresses
- plugs that fit a wrong place, see below
- signals that drive a chip without supply
- the plug codes of the cable list in [mechanical/cable](../../mechanical/cable/README.md)

`FAIL` is wrong wiring, or a table that no longer matches a board. `WARN` is right wiring with a risk for people, firmware or an order.

**Plugs in the wrong place.** The script reads the number of contacts, the colour and the plating from the order code of each Nano-Fit header (black or natural, tin or gold). Two connectors can be mixed up when their plugs have the same number of contacts and the same colour. For each such pair it compares the two pinouts contact by contact. More than 5 V on a contact that expects something else is a `FAIL`. The rule that natural and black do not mate is from the words of the maker in a search excerpt.

**Result of the present files:** 31 connections with 288 contacts, 1915 checks passed, 0 `FAIL`, 8 `WARN`. The selftest finds all 14 faults. `--sch` compares 9552 pins of five boards, none is different.

| WARN | What to do |
|---|---|
| 4 times: the I2C pull-ups of the camera ports are on before the chip U9 on RK-CAM4 | Rule for the driver, finding SYS-11 |
| 2 times: U7 on RK-CAM4 drives the camera lines of a module without power | Rule in the firmware of RK-PWR, finding SYS-4. The script reads boards, so it cannot see a rule in a program |
| 2 times: the free connectors J16 and J17 of RK-CAR take the plugs of W12 and W13 | Close them with a cap or tape |

| Option | Use |
|---|---|
| `-v` | show every check |
| `--selftest` | puts fourteen faults into the data in memory, for example two exchanged wires or an old connector, and shows that each one is found |
| `--sch` | also compares the schematics with the boards. `KICAD_CLI` gives the name of the program. If it runs in a container, set `KICAD_PATH_MAP=host=inside` and `SYSTEM_NETLIST_TMP` |
| `--root DIR` | tests a copy of the board folders |
| `--json FILE` | writes the result to a file |

After a board change, correct the net names in connections.yaml by hand and look at each changed line.

What it cannot show:

- The pin functions of chips marked MEM come from memory. A wrong pinout in our symbol passes this test.
- Contact ratings are derated estimates.
- Cable ends without a board (lidar, radar, fans, car connector) are only names in a table.
- It takes for granted that plugs with different numbers of contacts do not fit into each other.
- Contact 1 of J12 on RK-PWR has 3.3 V through 100 ohm on the board. The cable has no wire there, and the table says so.
- It knows nothing about time. Start, restart and shutdown need the bench.

## fab_check.py, the files for the makers

It compares the gerber and drill files in the zip with the board file, measures the smallest track, gap, drill and ring, looks for holes in solder pads, paste on large pads, fiducials and parts at the edge, and checks BOM and placement list line by line. `--json FILE` writes every number. `--replot DIR` compares the zips with a fresh plot, see [signal-and-fab.md](signal-and-fab.md).

What it cannot show:

- The limits of the makers come from search excerpts. The written answer of the maker counts.
- It does not check a footprint against the data sheet of the part.
- It does not know which way round an assembler counts the angles.
- It finds a missing order code, not a wrong or an old one. Stock and life cycle are not checked.

## signal_integrity.py, the fast tracks

It follows each fast net in steps of 0.1 mm, solves the electric field of the cross section and gives impedance, loss, skew, return loss and crosstalk. `--solver` runs only the check against 16 published values. A name of a board behind the script tests one board and leaves the pictures as they are.

What it cannot show:

- Connectors, flat cables, coax jacks and the chips are not modelled.
- The laminate is nominal, with an assumed loss and copper roughness.
- The limits of the interfaces come from memory.
- There is no eye diagram and no timing with models of the chips. The first board has to prove each link.

## power_integrity.py, the supply copper

It turns the copper of each supply net into a resistor grid and solves the direct current. The options, their times and the method are in [power_integrity.md](power_integrity.md). `--check` compares the solver with 11 known answers and with an older program of RK-PWR. `--spice` runs the simulations in `rk-pwr/sim` and `rk-car/sim` again and compares every stored number. `--report` writes the tables into the page.

What it cannot show:

- The heat of the parts. Only the loss in the copper is counted.
- Currents of switching edges, contact heating and solder joints.
- Real etching and real plating. The wall of the holes is assumed.
- Whether a converter is stable. The SPICE models describe the design equations, not the chips.

## What no script here shows

A board that passes all four can still fail. These points need a bench: the wake-up of the link on RK-NET, the loss of U11 on RK-CAR, the restart of RK-PWR, camera links with real cables, EMC, water and vibration. The bench test for each open point is in [hardware-audit.md](../../docs/hardware-audit.md).
