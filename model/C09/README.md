# C09 · First head assembly

[Illustrated one-page guide for the Netherlands](Head-NL.pdf) · [Head kit](https://m7kss1.github.io/groenie/Groenie-C09-head.zip) · [Full bill of materials](BOM.csv) · [Blender](GroenieC09.blend) · [STEP](GroenieC09.step)

Start with **one unpowered jaw servo**. The first head kit has 14 printed parts and two gauges. The full set has 21 parts plus the gauges. The head kit omits the chest, foot covers, soles and two sensor clamps. The load-bearing legs, neck and foot connections, compute and battery mounts, LED board, wiring and power system still need physical development.

## Shopping list

1. One [ROBOTIS XL330-M288-T](https://www.generationrobots.com/en/403817-dynamixel-xl330-m288-t-servo-motor.html) comes with M2×6 TAP and M2×8 TAP screws. The jaw also uses four PHS M2×4 TAP screws. The [FPX330-S102 kit](https://www.generationrobots.com/en/403867-fpx330-s102-frame-for-dynamixel-x330.html) includes these plus other hardware. Check that the heads fit the Ø4.3 × 1.5 mm recesses.
2. Get ten [M3 heat-set inserts](https://www.amazon.nl/s?k=M3x5x4.6+heat+set+insert) with 4.6 mm outer diameter and 5 mm length, two M3×8 and four M3×12 [socket head screws](https://www.amazon.nl/s?k=M3+8mm+12mm+DIN+912+socket+head+set). Use the four spare inserts for practice.
3. One 500 g spool of [1.75 mm PETG](https://www.amazon.nl/s?k=PETG+filament+1.75+mm) is enough for the trial. Have an iron with a matching insert tip, calipers, PH and hex drivers and removable tape ready. Amazon.nl links open searches. Confirm the exact dimensions before ordering.

The [standard XL330](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/) has plastic gears. The [drawing](https://www.robotis.com/service/download.php?no=1986) shows a 23 mm case with a 3 mm horn. A rear idler adds 3 mm. Leave the jaw idler off to avoid the neighboring head drive. The five metal-gear channels in [the simulation](../servos/README.md) represent a Microduck configuration. Confirm parts and power before specifying the other fourteen motors.

## Choose a print set

Use `make head` in the repository root to regenerate the downloadable kit. Each 3MF contains geometry and placement only. Pick a machine profile in the slicer, keep 100% scale and inspect bridges and screw pockets for local supports. The trial setup used a 220 × 220 mm bed, at least 100 mm Z travel, 0.4 mm nozzle, 0.2 mm layers, three walls and four top and bottom layers. Use identical settings for the gauges and mating parts.

| Head kit | Parts | Suggested color |
| --- | --- | --- |
| A-Fit | 90 insert gauge, 91 horn gauge | Same material as the carrier |
| B-Jaw | 09 carrier, 10 arm, 11 shutter | Graphite |
| C-Hood | 01 shell, 08 stem, both 15 ears | Jade |
| D-Rim | 02 rim | Jade |
| E-Mask | 03 face, 14 patch | Graphite |
| F-Lime | 04 ring, both 16 inlays, 17 leaf | Lime |

For the **full print set**, use [00-Fit](00-Fit.3mf), [01-Jade](01-Jade.3mf), [02-Jade](02-Jade.3mf), [03-Graphite](03-Graphite.3mf), [04-Lime](04-Lime.3mf), [05-TPU](05-TPU.3mf) and [06-Jade](06-Jade.3mf) instead. These already include every head part. TPU 95A is a starting point for the soles. Print both parts marked `x2` twice if using individual [STLs](STL/). All other STL files print once. The assembled envelope is about 155 × 117 × 326 mm.

The hood prints on its back with the front open. Five cross sections define the curved cheeks. The side walls are roughly 2.1 mm thick. A 74 mm opening clears the neck. Each ear prints flat on its front. CuraEngine 5.0 trial slices without supports gave about 76 m of filament for the head kit with gauges, 112 m for the full assembly without gauges and 1.94 m for both gauges. Estimates use extrusion moves. Check your slicer's preview and allow for extra material.

## Assemble without power

1. **Check insert fit.** Face the through-hole of 90 to the right. From left to right the blind holes are Ø3.9, Ø4.1 and Ø4.3 mm, all 8 mm deep. Check the insert manufacturer's drawing and try the middle hole. Let the part cool. Check for cracks and twisting. If another diameter fits better, update the insert pockets in 01 and 09 in [cad.py](cad.py). Check the horizontal holes in 09 separately.
2. **Check the output horn.** Gauge 91 reproduces the 3 mm arm with four Ø2.34 holes on a Ø12 circle and Ø6.2 center access. Align it without force. An [M2×6 TAP screw](https://emanual.robotis.com/assets/images/dxl/x/x330/x330_horn_screw.png) must project no more than 3 mm past the printed gauge.
3. **Build the jaw outside the head.** Fit two inserts in the rear flange of 09. Attach the servo with four M2×4 TAP screws on the 30 × 16 mm pattern. Keep the heads flush with the pockets. Only 0.4 mm separates carrier and arm. Screw 11 onto 10 with two M2×8 TAP screws, then fit 10 to the horn with four M2×6 TAP screws. Put the coral decal on 11 near the upper edge of the smile. If alignment is wrong, remove the arm until the servo is calibrated. Never force the shaft.
4. **Install the module.** Dry fit 01–03. The top hole spacing is 114 mm, bottom spacing 128 mm, vertical pitch 40 mm. Fit four inserts in the front edge of 01. Slide the jaw module in through the front, horn on the viewer's right. Use two M3×8 screws through the rear shell. Verify shutter position behind the smile.
5. **Optional full set.** Check the head roll motor against the four posts in 01. The 0.5° tilt and 0.03 mm nominal relief come from the reference pose. Verify actual seating. The Ø21.3 mm left opening accepts a lens up to Ø20 mm on a 24 × 24 × 1.6 mm board held by 12. To the right and 8 mm higher, the 12 × 6.6 mm ToF opening assumes a 14 × 10 × 1 mm board and clamp 13. Check connectors and ribbon clearance.
6. **Close the face.** Fit 03 then 02, tightening four M3×12 screws in a cross pattern. The screws go through 5.2 mm of plastic into 8 mm pockets. Align 04 over the camera and the 18 × 8 mm opening in 14 over the ToF slot. Check the two 2 mm-deep screw recesses on the underside of 14. Keep the patch removable.
7. **Finish the ears and sprout.** Trial fit 16 to 15. Align the ear fronts with the mask seam. A 0.3 mm vertical gap allows for adhesive. Fit 08 into the top slot and attach 17. Tape the parts until the fit is confirmed. Apply [Vinyl.svg](Vinyl.svg) at actual size, crossing the two wrenches on the patch. Leave the optical windows and fasteners accessible.

## Regenerate geometry

These commands overwrite generated C09 files. Back up hand edits first. Use Blender 4.3. CAD uses millimeters. The [placement table](layout.json) maps print coordinates into HOME using rigid rotations and translations.

```bash
uv run --no-project --python 3.12 --with cadquery==2.7.0 python model/C09/cad.py
uv run --locked python model/C09/plates.py
blender -b --factory-startup --disable-autoexec --python-exit-code 1 -P model/C09/blender.py
blender -b model/C09/GroenieC09.blend --disable-autoexec --python-exit-code 1 -P model/C06/check_optics.py
make mass
# Update the five corresponding inertial elements in model/mujoco/groenie.xml.
make fit test motion demo
```

See the [engineering notes](../../docs/design.md) for what the checks cover and where physical measurements are needed.
