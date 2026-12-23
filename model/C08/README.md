# C08 · Two-ring head and jaw prototype

This is the historical 148 × 115 × 309 mm design. Use [C09](../C09/README.md) for the round head and current simulator. [Blender](GroenieC08.blend), [CAD](GroenieC08.step), [rigid placements](layout.json), [print files](STL/), [hardware list](BOM.csv) and [markings](Vinyl.svg) refer to this revision only.

## Print order

Begin with [the two gauges](00-Fit.3mf). The 13 distinct production STLs make 16 printed bodies. The left and right soles, shoe covers and eye rings are paired. The original trial used PETG at 0.2 mm layers, a 0.4 mm nozzle and a 220 × 220 mm bed, with TPU soles. A no-support test slice used about 96 m of 1.75 mm filament plus 1.94 m for the gauges. Select a printer profile and inspect bridges before printing.

1. [01-Jade](01-Jade.3mf) contains the shell and chest. [02-Jade](02-Jade.3mf) contains the rim with ears and both shoe covers.
2. [03-Graphite](03-Graphite.3mf) holds the mask, motor carrier, arm, shutter and both board clamps.
3. [04-Lime](04-Lime.3mf) holds two rings and the sprout. [05-TPU](05-TPU.3mf) holds the two soles.

## Dry fit

Use the [gauge and jaw procedure](../C09/README.md#assemble-without-power) for parts 90, 91 and 09–11. The carrier uses four M2×4 TAP screws with heads that fit Ø4.3 × 1.5 mm counterbores. The 3 mm arm uses four M2×6 TAP screws on a Ø12 mm circle, with up to 3 mm insertion into the horn. Two M2×8 TAP screws attach the shutter. Leave the servo unpowered and omit the jaw idler.

Fit four M3 inserts into the hood and two into the carrier. Check the roll motor on the four internal posts. Slide the jaw assembly in with the disk on the viewer's right and secure it through the rear wall with two M3×8 screws. Fit the RGB and ToF boards using clamps 12 and 13. Both optical centers sit at Z = 246 mm in HOME. Check cable slack and screw access.

C08 has a rectangular 114 × 40 mm front mounting pattern. Install the mask and rim using four M3×12 screws in a cross pattern. Check the shutter clearance before attaching the two rings, sprout and vinyl.

The historic fit study covered the HOME pose, 0–12° of jaw travel in 1° steps and six gaze poses. The original frame and electronics remain approximate. The current `make fit` target checks C09. The test suite checks both revisions' STL volumes, plate layout and Blender placement.
