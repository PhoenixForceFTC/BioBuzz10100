# BIOBUZZ field reference

Field numbers the code uses, from the [ARENA section, version TU06](https://ftc-resources.firstinspires.org/ftc/game/manual-09) and the [Event Field Setup Guide](https://ftc-resources.firstinspires.org/ftc/archive/2027/field/eventfieldguide). The manual's dimensions are nominal, within about 1 in. `FieldGeometry` and `HiveTagGeometry` own them in Java.

## Coordinates

The origin is the field centre on the tiles. **+X** is the audience's right (blue), **+Y** is away from the audience, **+Z** is up. Headings are counter-clockwise from +X. The field is point-symmetric: turn red 180° about the centre to get blue. Camera and aiming code uses meters; Pedro and Zenith use inches.

## Hive

| Item | Value |
| --- | --- |
| Field interior | 144 × 144 in |
| Hive pivots | X = ±12.75 in, Y = 0, 43.95 in high |
| Raised opening, bottom / top | 53.5 / 65.6 in |
| Aim height (middle of the opening) | 59.55 in = 1.51257 m |
| Opening width / peak height / shoulder height | 20 / 14 / 7.61 in |
| Opening plane | 60° from horizontal |
| Cell floor, and the tag stickers on it | 30° from horizontal |
| Opening centre used for aiming | X = ±0.32385 m, Y = ±0.38323 m |

Each hive tips between two positions, so one cell is up at a time. At the start of a match, **red audience** and **blue far** are up. A tag ID names a cell, not whether it is raised.

## AprilTags

Family 36h11, 3.25 in. Positions are for each cell **when raised**, all at Z = 1.26761 m.

| Cell | Y (m) | Tags and X (m) |
| --- | --- | --- |
| Red far | +0.31383 | 33: -0.48895, 32: -0.39370, 31: -0.25400, 30: -0.15875 |
| Red audience | -0.31383 | 34: -0.48895, 35: -0.39370, 36: -0.25400, 37: -0.15875 |
| Blue audience | -0.31383 | 38: +0.15875, 39: +0.25400, 40: +0.39370, 41: +0.48895 |
| Blue far | +0.31383 | 45: +0.15875, 44: +0.25400, 43: +0.39370, 42: +0.48895 |

Within a cluster the tag centres are at -6.5, -2.75, +2.75 and +6.5 in, 7.188 in behind the front edge of the cell.

The Y values assume where the opening sits relative to the pivot, because the drawings don't give it. They were never checked against the [field CAD](https://ftc-resources.firstinspires.org/ftc/archive/2027/field/field-cad) or a surveyed field.

The FTC SDK's *cluster* pose uses a different origin near the opening. This robot reads individual tags from the Limelight, so the two must not be mixed.
