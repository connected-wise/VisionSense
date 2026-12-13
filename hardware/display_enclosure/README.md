# Slim enclosure — Hosyond 2.4" ESP32-32E display

Two-piece printed case for the Hosyond 2.4" ESP32 resistive-touch display
(Amazon ASIN B0D93LXTQB; 240×320 ILI9341, ESP32-WROOM-32E, USB-C).

![preview](preview.png)

**Outer size: 77.4 × 45.9 × 13.7 mm** — the PCB plus 1.5 mm per side
(0.3 mm clearance + 1.2 mm wall).

## Files

| File | What |
|---|---|
| `enclosure.py` | Parametric CadQuery source; all dimensions are constants at the top |
| `tray.stl` / `.step` | Front shell: bezel + walls, openings for USB-C and microSD |
| `tray_all_ports.stl` / `.step` | Same, plus notches for the five JST 1.25 headers |
| `lid.stl` / `.step` | Back plate with standoff posts, inner lip, USB tab, RESET/BOOT pinholes |
| `bracket.stl` / `.step` | Optional hollow 15° wedge on the front bezel; its tilted face holds magnets for the camera housing so the camera looks at the screen |

STLs are already in print orientation (flat face on the bed, no supports).
STEP files are in board coordinates.

## Board dimensions used

| Dimension | Value | Source |
|---|---|---|
| PCB | 74.4 × 42.9 mm | seller spec |
| Active area | 48.96 × 36.72 mm | seller spec |
| Mounting holes | Ø3.2, 4.0 mm from each edge (66.4 × 34.9 pattern) | scaled from photos |
| LCD panel | 60.3 mm long, centred, full board width | scaled from photos |
| Active-area centre | 35.0 mm from the antenna end, centred in width | scaled from photos |
| PCB front → top of touch glass | ≤ 4.2 mm | assumed |
| Tallest back component | ≤ 5.5 mm | first print: lid sat ~1 mm proud at 4.2 |
| USB-C, microSD, buttons, JST positions | see `enclosure.py` | scaled from photos |

The seller publishes only the first two rows. **Check the rest with calipers
against the real board before printing**, especially the two heights (they set
the case thickness) — then edit the constants and re-run `python3 enclosure.py`.
The script fails if the board model collides with the case.

## Stack-up (13.7 mm)

bezel 1.0 · air gap 0.2 · LCD 4.2 · PCB 1.6 · back components 5.5 · lid 1.2

## Print and assemble

- PLA/PETG, 0.2 mm layers, 0.4 mm nozzle, 3 perimeters. Tray prints bezel-down, lid prints outside-down.
- Hardware: 4 × M3×12 countersunk screws (self-tap into the 2.5 mm tray bosses); M3×14 when the bracket is fitted.
- Drop the board screen-down into the tray, place the lid, drive the screws
  from the back. The PCB is clamped between the tray's corner blocks and the
  lid posts; nothing presses on the touch panel.
- Bracket (optional): a thin-walled (1.6 mm) hollow wedge on the front bezel
  border, 20 mm tall at the thin long edge and about 32 mm at the thick one.
  An inward foot ring covers the whole bezel border around the screen and is
  screwed down from inside the bracket with 4 × M3×6 socket-head screws into
  pilots in the bezel border (the tray has them when `FRONT_MOUNT = True`). The
  tape flange has no holes, so drive the screws at a slight angle through the
  opening with a ball-end hex key. The tilted camera face has six recesses
  (three per short end) for 3/8 in (9.525 mm) disc magnets, 1.7 mm deep for
  1/16 in thick magnets
  (`MAG_T`); glue or press them in. The case itself still closes with
  4 × M3×12 from the back. `bracket.stl` prints camera-face down; the foot ring
  needs supports. `WEDGE_DEG`, `WEDGE_MIN_H` and
  `WEDGE_THIN_AT` set the angle, the camera-to-screen distance and which long
  edge is thin.
