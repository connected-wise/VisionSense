# kigen: boards from Python

One Python file per board describes parts, nets, placement and copper. `kigen` writes a KiCad 10 project from it and checks
the result. The generated project opens in KiCad like any other and can be edited by hand from there.

    cd hardware/roof_kit/electronics/tools
    PYTHONPATH=. python3 -m kigen.build ../rk-nav/rk_nav.py --to sch      # seconds: schematic, netlist check, ERC, PDF
    PYTHONPATH=. python3 -m kigen.build ../rk-nav/rk_nav.py --to place    # placement images
    PYTHONPATH=. python3 -m kigen.build ../rk-nav/rk_nav.py --to route    # autoroute, pour, DRC, images
    PYTHONPATH=. python3 -m kigen.build ../rk-nav/rk_nav.py               # everything plus fab outputs

What a build does: writes the schematic, exports KiCad's own netlist and compares every net with the source, runs ERC,
places parts, routes the listed differential pairs, autoroutes the rest with Freerouting, pours copper, adds stitching
vias, runs DRC with schematic parity, then writes gerbers, drill, placement, BOM, schematic PDF and images.
`build-report.json` holds the results.

## Requirements

KiCad 10 with its libraries, the Antmicro hardware-components library, Freerouting 2.x with Java 25, and Python 3.11+ with
numpy, matplotlib and pillow. Paths come from the `KIGEN_*` environment variables at the top of `build.py` and `libs.py`.

The defaults of these variables are folders of our machine, set your own:

| Variable | Is the path of | Used by |
|---|---|---|
| `KIGEN_KICAD_ROOT` | the folder `share/kicad` of KiCad 10, with `symbols` and `footprints` | all boards made with these tools |
| `KIGEN_ANT` | Antmicro hardware-components | the same |
| `KIGEN_FREEROUTING` | the file `freerouting.jar` | the same |
| `RKCAM4_UPSTREAM`, `RKCAM4_ANT_HOST` | Antmicro gmsl-deserializer, hardware-components | `rk-cam4/scripts` |
| `RKCAR_UPSTREAM` | Antmicro jetson-agx-thor-baseboard. The folder hardware-components must lie beside it | `rk-car/scripts` |
| `CARRIER_PCB` | the board file `jetson-agx-thor-baseboard.kicad_pcb` | `rk-net/check_mating.py` |

The function `inner` in `build.py` also names two folders of our machine, for the wrapper below. Change them there if yours differ.

KiCad runs behind the command `k10`. It is our own wrapper and **not in this repository**. It shows the repository as `/work`, the Antmicro designs as `/ref` and one folder for
temporary files as `/scratch`. Name that folder before you build:

    export KIGEN_SCRATCH=/path/that/k10/mounts/as/scratch

Without the variable the tools use the folder `kigen-scratch` in the temporary folder of the system. They stop with a message if KiCad
does not see it.

## Finding parts

    python -m kigen.find sym 'ISO1044|TPS2660'      # symbols, KiCad and Antmicro ('ant:' prefix)
    python -m kigen.find fp 'SOIC-8.*EP'
    python -m kigen.find pins Interface_CAN_LIN:MCP251863T-E-9PX
    python -m kigen.find pads ant:HX5120NL

## Board file

```python
from kigen import Board, make_symbol, make_footprint

def build():
    b = Board('rk-nav', 'RK-NAV GNSS, IMU and time base', (60, 60), layers=4, stackup='4L',
              desc='One line about the board', notes=['Design note 1', 'Design note 2'])
    b.rail('+5V', '+3V3')                    # power nets: drawn as power symbols, never used to pull parts together
    b.sheet('Power', 'What this sheet does') # one schematic page
    b.block('Buck converter')                # framed group on the page
    b.part('U1', 'Regulator_Switching:TPS54202DDC', pins={'VIN': '+12V', 'GND': 'GND', ...}, nc=['PG'], at=(12, 10))
    b.R('10k 1%', '+3V3', 'FB', near=('U1', 'FB'))
    b.C('100n 50V X7R', '+12V', near=('U1', 'VIN'), size='0603')
```

- Coordinates: mm, x right, y down, origin at the top-left corner of the outline. Rotation is KiCad's (counter-clockwise).
- `pins` keys are pin numbers or pin names; a name covers every pin with that name. `'#7'` forces a number, `'@VDD'` a name.
  A tuple of keys shares one net. Every pin needs a net or an entry in `nc`, or the build stops and lists what is missing.
- A net with one pin stops the build. Net names are global across sheets.
- `at=(x, y)` fixes a part, `rot=` and `side='bottom'` as usual. `near=('U1', 'VIN')`, `near='U1'` or `near=(x, y)` lets the
  placer choose the closest free spot. Without either, the part goes near whatever its signal nets connect to. Fix
  connectors, ICs, inductors and power FETs by hand; leave small passives to the placer.
- `R`, `C`, `L`, `FB` take `size='0402'` (default) up to 2512 and any `part()` option (`mpn=`, `mfr=`, `dnp=True`, `fp=`).
- `pads={'33': 'GND'}` names pads that exist in the footprint but not in the symbol (exposed pads, shield tabs).
- Set `mpn` and `mfr` on everything that is not a generic resistor, capacitor or bead. Those take the order code from
  `kigen/passives.csv`, see below. Put rating, tolerance and dielectric in the value.
- `b.hole(x, y)` is an M3 hole with a 6.4 mm ground pad; keep it at least 3.8 mm from the board edge.
- `b.netclass('VIN', ['VIN', 'BAT*'], width=1.0, clearance=0.25, via=0.8, drill=0.4)`.
- `b.zone('GND', 'In1.Cu')` is a full plane. `b.zone('VIN', ['F.Cu'], poly=[(x, y), ...], priority=2, solid=True)` is a shaped
  pour that exists before routing. Full pours on F.Cu or B.Cu are added after routing.
- `b.via(net, x, y, d, drill)`, `b.via_grid(net, x0, y0, x1, y1, pitch)`, `b.track(net, points, width, layer)` are locked.
- `b.diff('NAME', 'NET_P', 'NET_N', ('U1', '12', '13'), ('J1', '3', '4'), width, gap, layer='F.Cu')` routes a coupled pair on one
  outer layer before the autorouter runs. Parts at both ends should have `at=`. It reports length, skew and failures. Only the
  first and last pad of a pair may sit under it, so split the pair where there are series capacitors.
- `b.stitching(pitch=5)` adds ground vias after routing. `b.keepout(poly, layers, ...)`, `b.no_parts(poly)`.
- `b.text('J1 BAT', x, y, 1.0)` puts silkscreen text. Reference designators of ICs and connectors are placed automatically.
- `b.ignore('erc' or 'drc', rule, reason)` lowers a rule and records why. Use it only with a real reason.
- `b.rules[...]` changes the minimums (track, clearance, via, drill, edge ...). Defaults: 0.15 mm track and gap, 0.5/0.25 via.
- `b.spacing` adds distance between automatically placed parts (default 0.1 mm). Raise it when routing fails.
- `make_symbol(...)` and `make_footprint(...)` define parts missing from both libraries, used as `local:NAME`. Cite the source
  of every pin table in the board file.
- Stackups: 4L, 4L-2oz, 6L, 6L-2oz, see `stackups.py`. `z=False` in a stackup says that no line needs a target impedance. The job file
  for the board maker then says so too. 4L-2oz has it.

## Order codes of passive parts

`kigen/passives.csv` gives the order code for each value text and size. `b.R()`, `b.C()`, `b.L()`, `b.FB()` and `b.part()` read
it when they get no `mpn`. The code and the maker then stand in the BOM, the schematic and the board file.

- The key is the kind (R, C, L, FB), the exact value text, the size and the grade. `10k` and `10k 1%` are two lines with the same code.
  A part of another kind, such as a pin header, has the kind `-` and its footprint name as size.
- An `mpn` in the board file always wins over the table.
- If one text needs two ratings, add a second line with a name in the column `Grade` and call `b.R('10k', ..., grade='power')`.
  The only such line today is `10k` 0402 `power`, 0.2 W. It is meant for R153 on RK-PWR: 58 mW for 60 s at a 26 V jump
  start, where the normal part may take 49 mW at 82 °C board temperature (CALC).
- The build stops before it writes any file when a fitted part has no order code. The message names the text, the size and the
  references. Parts that are not fitted may stay without one.
- Net ties, solder jumpers, holes, fiducials and test points are copper. They need no code and are not in the BOM.

Columns: `Rating` is the rating of the part, which can be higher than the text asks. `Max C` is the highest temperature of the part.
`Origin` says how sure the code is:

| Origin | Meaning |
|---|---|
| `rule` | Made with the coding system of the maker. The exact code was not looked up. |
| `search` | A maker or shop page in a search result shows this code with these ratings. The page itself was not opened. |
| `both` | Made with the coding system and seen in a search result. |

Second sources of resistors are made with the coding system, not looked up. Second sources of capacitors come from search results.
A line whose note says "the text says X7R, the part is X7S" uses the better available part. Both go to 125 °C. X7S may change by 22 %
over temperature instead of 15 %. Lines marked "(memory)" are not checked. Look at the stock and the life cycle status before an order.

To add a line: choose the part, add the line, then run

    python3 kigen/passives.py

It decodes the order codes of Bourns, YAGEO, Vishay, Panasonic, Murata, TDK, Samsung and KEMET and compares size, value, tolerance,
voltage and dielectric with the line. It exits with 1 on a difference and names the codes that it cannot read.

Rules for the choice: X7R, X7S, X7T or C0G, 125 °C. Ceramic capacitors rated at least 1.5 times the highest steady voltage. Resistors 1 % or
better. Resistors on the battery input are 1206 or 1210, 200 V. The same part for the same need on all boards.
