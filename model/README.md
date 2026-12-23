# Groenie design archive

Start with [C09](C09/README.md) for the current model, parts list and assembly instructions. Each revision has its own geometry. Match the plate and fastener layout to the revision you print.

| Revision | Files | Purpose |
| --- | --- | --- |
| C09 | [Blender](C09/GroenieC09.blend) · [STEP](C09/GroenieC09.step) · [Prints](C09/STL/) | Curved hood, separate ears, camera ring, range sensor under the patch, servo-driven shutter |
| C08 | [Build notes](C08/README.md) · [Render](../docs/GroenieC08.png) | First printable jaw with a two-ring face |
| C07 | [Blender](C07/GroenieC07.blend) · [Render](../docs/GroenieC07.png) | Visual study with headphones, two eyes, a scarf and a sprout |
| C06 | [Blender](C06/GroenieC06.blend) · [STEP](C06/GroenieC06.step) · [Render](../docs/GroenieC06.png) | Patch and temple revision, 12 printed bodies |
| C05 | [Blender](GroeniePirate.blend) · [STEP](GroeniePirate.step) · [Layout study](LayoutStudy.step) | Original pirate cat concept supplied for this project |

## C05 · Groenie Pirate

The original geometry lives in this directory. The [GLB](GroeniePirate.glb) is a lightweight preview. The layout study adds reference volumes for motors, electronics and a battery. [Components.csv](Components.csv) lists estimated centers in millimeters, with X to the viewer's right, Y toward the rear and Z up. Actual servo axes are listed in [Source/positions.json](Source/positions.json). The files under [Source](Source/) generate the CAD, hardware envelopes and Blender display model. The archive's documentation and component labels have been translated to English.

For a visual fit check, open [Plate-A](Plate-A.3mf) and [Plate-B](Plate-B.3mf) at actual size, or use the individual [STLs](STL/). Inspect the lens, patch, rear connector access, battery envelope and ankle clearances before making a full print. Cut [the markings](Markings-Cut.svg) at 100%. The external linkages, strap, fasteners and wiring are schematic. Motor and board reservations come from the [Microduck](https://github.com/pollen-robotics/microduck) layout and [ROBOTIS X330 dimensions](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/).

## C06 and C07

For C06 keep the original A plate, use [C06/Plate-B](C06/Plate-B.3mf) and add [Decals.svg](C06/Decals.svg). If printing from STLs, substitute [04_Patch](C06/04_Patch.stl) and add two [09_Temple](C06/09_Temple_x2.stl) parts. The slimmer patch clears the mouth and carries the crossed spanners. The temple discs are decorative. The C06 dimensions are approximately 150 × 121 × 318 mm.

[C07](C07/) is an appearance study with no matching print kit. Its bounding box is about 205 × 128 × 333 mm. Preserve the `Link / <body>` parents and the Signal material when editing Blender scenes. The loader converts GLB coordinates to the MuJoCo HOME frame. Update masses, sensor locations and collision primitives when changing the physical layout.
