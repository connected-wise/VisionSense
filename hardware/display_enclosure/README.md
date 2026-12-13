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
| `bracket.stl` / `.step` | Optional hollow 45° wedge on the front bezel; its small tilted face holds magnets for the camera housing so the camera looks at the screen |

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
- Hardware: 4 × M3×12 countersunk screws (self-tap into the 2.5 mm tray bosses).
- Drop the board screen-down into the tray, place the lid, drive the screws
  from the back. The PCB is clamped between the tray's corner blocks and the
  lid posts; nothing presses on the touch panel.
- Bracket (optional): a thin-walled (1.6 mm) hollow, pyramid-like wedge on the
  front bezel. Its foot ring sits on the bezel border and is screwed down from
  inside the bracket with 4 × M3×6 pan-head screws into blind pilots in the
  tray's bezel border (`FRONT_MOUNT`). The camera face is tilted 45° to the
  screen and is half the case size in both directions (38.7 × 33 mm), starting
  2 mm above the bottom long edge and rising to 25.4 mm; the walls taper in to
  it from the full case outline. It has six blind recesses (three per side of
  the 15 mm wide lens opening) for 3/8 in × 1/16 in disc magnets, each with a
  1 mm floor. The foot screws sit under the sloping end walls, so each has a
  6.4 mm vertical well through the wall for the head and a screwdriver. The
  case itself still closes with 4 × M3×12 from the back. `bracket.stl` prints
  camera-face down; the walls and foot ring need supports. `WEDGE_DEG`,
  `WEDGE_MIN_H`, `PAD_W` and `WEDGE_THIN_AT` set the angle, the low-edge
  height, the face length and which long edge the face starts from.
