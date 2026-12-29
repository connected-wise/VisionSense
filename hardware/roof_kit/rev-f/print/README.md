# Print files of revision F for the Bambu Lab H2C

All printed parts of the unit, laid out on plates. Housing and dome are larger than the printer, so each of them is cut into four pieces. The cut runs in steps of 8 mm: one half of the wall reaches over the other, so the pieces find their place by themselves and are glued.

**Nothing has been printed yet.** The files are checked by calculation and with PrusaSlicer. They were not opened in Bambu Studio.

![Housing and dome, pulled apart](pieces.jpg)

## Plates

![Plates](plates.jpg)

<!-- plates -->
| Plate | Pieces | Preset | Support | Height (mm) | Grams | Hours |
|---|---|---|---|---:|---:|---:|
| [F-01-test-first](plates/F-01-test-first.3mf) | F-91, F-90, F-92 | wall | yes | 52 | 23 | 1.6 |
| [F-02-housing-front-left](plates/F-02-housing-front-left.3mf) | F-01-A | wall | yes | 95 | 128 | 6.2 |
| [F-03-housing-front-right](plates/F-03-housing-front-right.3mf) | F-01-B | wall | yes | 95 | 127 | 6.2 |
| [F-04-housing-rear-left](plates/F-04-housing-rear-left.3mf) | F-01-C | wall | yes | 95 | 151 | 6.8 |
| [F-05-housing-rear-right](plates/F-05-housing-rear-right.3mf) | F-01-D | wall | yes | 95 | 146 | 6.7 |
| [F-06-dome-front](plates/F-06-dome-front.3mf) | F-02-A, F-02-B | dome | yes | 257 | 328 | 12.5 |
| [F-07-dome-rear](plates/F-07-dome-rear.3mf) | F-02-C, F-02-D | dome | yes | 257 | 338 | 12.8 |
| [F-08-covers](plates/F-08-covers.3mf) | F-25, F-24 x4 | small | no | 2 | 118 | 3.4 |
| [F-09-air-guide](plates/F-09-air-guide.3mf) | F-08-L, F-08-R, F-07-R, F-07-L, F-08-S | small | yes | 65 | 155 | 8.6 |
| [F-10-air-intake](plates/F-10-air-intake.3mf) | F-30-R, F-30-L, F-31-1 to F-31-8 | small | no | 10 | 12 | 1.0 |
| [F-11-small-parts](plates/F-11-small-parts.3mf) | F-23, F-10, F-20 x7, F-21 x7, F-26 x4, F-27 x4, F-13 x2 | small | yes | 32 | 226 | 8.3 |
| **11 plates** | | | | | **1750** | **74** |
<!-- end plates -->

Grams with support and brim. Grams and hours are an estimate with PrusaSlicer and the numbers of the H2C, Bambu Studio shows the real ones. All parts also lie in [stl.zip](stl.zip), turned as they are printed.

## Settings

Everything in **ASA**. White for plates F-01 to F-08, black for F-09 to F-11. The lidar cap F-23 and the dome caps F-31 are painted with the housing. PLA and PETG get soft on a roof in the sun. Printer, chamber and drying are described in the [settings of the first prototype](../../prototype/print/settings.md).

| Preset | Layer | Walls | Infill | Brim |
|---|---|---|---|---|
| wall | 0.20 mm | 5 | 25 % gyroid | 8 mm |
| dome | 0.20 mm | 4 | 25 % gyroid | 12 mm |
| small | 0.20 mm | 4 | 40 % gyroid | 5 mm, air guide 8 mm |

1. Open the 3MF file. Do not use the automatic orientation, the side on the plate is chosen for strength and for a smooth outside.
2. Chamber at 65 °C, plate at 100 °C, door shut. Let it cool down for two hours before you open it.
3. Support where the table says yes. Contact layers in the support material for ASA.
4. Seam on an inner corner.
5. Radar covers from white ASA, then painted grey without metal pigment. Black plastic often has carbon in it, and carbon and metal both weaken the radar.
6. PrusaSlicer gives a message on four plates: single support branches that end in the air on F-07, F-09 and F-11, thin bridges in the mesh on F-10. Look at the preview of these layers in Bambu Studio before you start.

## Print this first

Plate F-01 takes little time. Go on only when all three points fit:

| Test | Passed when |
|---|---|
| The two lap pieces go together | step outside 0.3 mm or less, no force needed |
| A front window F-28 in the test corner | goes in flush, gap 0.2 to 0.6 mm all around |
| Post F-26 through the hole of the test corner | slides through, no play above 0.4 mm |

If a gap is off, change the contour compensation in the slicer, not the files.

## Glue it together

1. Put the four housing pieces upside down on a flat table with baking paper. The left and the front pieces reach over the others outside.
2. Roughen the laps, clean with alcohol, ABS and ASA adhesive or methyl acrylate. Screw the housing dry onto the base plate, that keeps its shape while the glue sets.
3. The same for the dome, screwed onto the finished housing.
4. Fill the lines outside with ASA dissolved in acetone, sand, primer, paint.
5. Melt in the brass inserts: 10 M4 below in the housing, 4 M3 behind the hatch, 8 M4 in the dome posts, 2 M4 in the drive holders, 2 M3 in the air guide, 14 short M3 in the camera holders.
6. Pour water over the joints for ten minutes before anything electric goes in.

The joint of the two air guide halves gets the strap F-08-S inside. A thin line of sealant is enough there.

## Make the files again

`python make.py` makes and checks them from the model in [../unit.py](../unit.py), `python slice.py` fills the table. The checks compare the pieces with the part they come from.
