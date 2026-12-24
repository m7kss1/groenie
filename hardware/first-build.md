# Groenie v01 / First build

Start with one loose servo, a printed gauge set and a caliper. The goal is to fit the left leg, check the screws and find out where the cables will actually go. Leave USB and motor power disconnected during mechanical fitting. Nothing has been physically tested yet.

## Order in the Netherlands

In either ZIP, open **Groenie-build.xlsx** for an editable order and measurement sheets. Blue cells in the order sheet set the quantities and prices. The [parts list](BOM.csv) separates purchases, kit contents, reusable tools and alternatives. Prices are catalogue examples in euros before VAT and delivery. A blank price needs a quote. Confirm stock, revision and shipping to your postcode. Amazon.nl links are searches for generic supplies.

| Choose one route | Contents | Listed subtotal |
| --- | --- | ---: |
| [ROBOTIS 902-0184-000](https://www.robotis.sk/176-openrb-150-starter-kit) if the shop ships to NL | OpenRB-150, one XL330-M288-T, 180 mm X3P cable, six M2×6 and ten M2×8 tapping screws. [Check the carton list](https://robotis.us/products/openrb-150-starter-kit). | €41.31 |
| Separate [servo](https://www.generationrobots.com/en/403817-dynamixel-xl330-m288-t-servo-motor.html) and [controller](https://www.generationrobots.com/en/404029-openrb-150-embedded-controller-arduino-compatible.html) | €33.50 and €36.23. Verify the [motor accessories](https://robotis.us/products/dynamixel-xl330-m288-t) before buying spares. | €69.73 |

Add only missing tools and the **01 Fit** rows. A print shop can supply the PETG. The controller can wait if buying separately. Defer the other 14 motors. At the example single-unit price those alone cost €469.00. The fixture uses an existing computer, with no battery or Jetson purchase.

## Plate 01 / Measure the interfaces

Run `make hardware-kit` from the checkout or unpack the first print set. Open `01-Fit.3mf` at 100% in a slicer. The bed layout assumes 220 × 220 mm. Use the individual STLs instead for a smaller printer. Try opaque PETG, a 0.4 mm nozzle, 0.16 mm layers and four walls. The files contain geometry only. Review your machine profile and measure after cooling. Use one process for the samples and brackets.

![Top views of the first print and a horn screw section](fit.svg)

1. **90** has three blind insert pockets, Ø3.9, 4.1 and 4.3 mm. The small Ø3.4 through-hole is on the right in the drawing. Try an M3 insert on a sample using its supplier's instructions. After cooling, test for rotation, cracking and pull-out. The body assumes Ø4.1. Change the pocket geometry if a different size wins.
2. **92 and 93** sit against the unpowered motor case with their flat faces inward. Check the 16 × 30 mm pattern, centre opening and the four shoulders. Compare the plain 2.8 mm seat to the recessed 1.3 mm seat. The case holes on the output side and rear are different. Do not drive screws into the motor to measure depth.
3. **91 and 94** match the rotating disc, called the horn. Lay a loose screw through each sample away from the motor. Measure the tip past the flat face with the head seated. Check the actual screw, washer, print and measurement uncertainty together. Reject any stack that could project more than **3.0 mm** into the horn per the [X330 drawing](https://forum.robotis.com/uploads/short-url/9QDrzEvoqdcQjVDOjEpBm22nIxr.pdf#page=1) and check the [current manual](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/). Check thread engagement separately.
4. **95** holds the case shaft-up for a dry fit. Confirm the plug latches, idler recess and strap clearance. The short lips leave a nominal 0.3 mm per side. Support the plate at the ends so the strap can pass underneath. A printed nest alone cannot secure a powered motor.
5. Record results in [acceptance.csv](acceptance.csv). Stop if screw heads rock, the disc rubs, a part cracks or a joint needs force. Check the actual drawing revision before choosing screws.

### Reading fasteners.csv

The build produces 30 interfaces, four holes each. The dimensions describe trial hardware. Verify all screw heads against a 4.0 mm outside diameter and 1.5 mm height envelope. At the yaw horns on 21_L and 21_R the head height budget is only 1.3 mm. Measure kit screws before assuming they fit. Use a smaller approved head or revise the recess and rerun the checks if needed.

| Interface | Trial stack under the head | Nominal projection |
| --- | --- | ---: |
| Typical horn | 6 mm screw, 0.4 mm shim, 2.8 mm plate | 2.8 mm |
| Yaw horn and jaw | 6 mm screw, 0.4 mm shim, 3.0 mm plate | 2.6 mm |
| Head roll horn | 6 mm screw, 0.4 mm shim, 2.8 mm plate, 0.25 mm spacer at disc | 2.55 mm |
| Case A, parts 20 and 21 | 8 mm sample, 1.3 mm shoulder | 6.7 mm |
| Case A, part 09 | 8 mm sample, 1.1 mm shoulder | 6.9 mm |
| Case B, links 23, 24, 26, 28 | 8 mm sample, 2.8 mm shoulder | 5.2 mm |
| Case B, hood 01 | 8 mm sample, 3.0 mm shoulder, 0.03 mm nominal gap | 4.97 mm |

**Case engagement remains open.** Details A and B show a change of bore diameter at 3.5 and 4.5 mm respectively. For example, 5.2 mm reaches just 0.7 mm past the B step. The table cannot establish pull-out strength, allowable tapping depth or torque. Confirm those with ROBOTIS for the actual case before fastening. Do not reuse the horn limit for the case. Verify the roll gap under clamp load.

## Plate 02 / Mock up the left leg

Open `Left-leg.glb` to see the brackets in green, four stationary blanks in grey and the real knee motor envelope in lime. Print `02-LeftLeg.3mf` only after the fit checks. Review supports on 20, 21, 22 and 25. This plate includes six body parts and four copies of 98. Keep the six body parts if they pass. The four alignment blocks have a fixed Ø16 output and loose pin holes. They omit the idler, connectors, motion and threads. Use soft restraints and blunt alignment pins on printed blocks only. Orient the block by its output disc. A fixed block may need to stay loose at an angled joint.

| ID | Joint | Case on | Horn on |
| ---: | --- | --- | --- |
| 1 | Hip yaw | 20 pelvis | 21_L |
| 2 | Hip roll | 21_L | 22_L |
| 3 | Hip pitch | 23_L thigh | 22_L |
| 4 | Knee | 23_L thigh | 24_L shin |
| 5 | Ankle | 24_L shin | 25_L foot |

Start with the real unit at the knee. Support each link independently. Move the loose motor and its unpowered plug through each of the five locations in turn. Check tool access, cable exit, mating faces and head clearance. Keep the yaw horn accessible until its fasteners are checked, then fit the roll case. Never force a servo to match a printed block. Use [axes.csv](axes.csv) to mirror the leg and identify the neck and jaw.

Run thread along the planned harness. Mark the route, service loop and termination allowance separately in `loom.csv`. The CAD distances run straight through space from the rear chest opening to each case centre. They exclude plugs and obstacles. Leave the cut column blank until the real route has been checked at both limits. Keep measurements outside the generated build directory.

## Separate sensor trial

Print 96 and 97 individually. Seat an [Alpha MF01A-N-221-A05](https://www.adafruit.com/product/5475) on the smooth bed, with its tail straight out of the slot. Turn 97 over and centre the Ø8 boss on the active area. Check that the cap clears the rim under load. Apply a guided compression gauge, keeping the force perpendicular. Begin with 0, 2, 4, 8, 12 and 16 N. If the stack remains aligned and the output has headroom, extend the test to 24 and 32 N on a guided stand. Log both channels on loading and unloading over three cycles. Check repeatability, saturation, drift and load bypass. Use the [USB fixture procedure](https://github.com/m7kss1/groenie/blob/main/hardware/v11.md) with motors disconnected.

The 100 Hz controller trace saw 14.44 N at one foot. The 500 Hz physics trace in `walk/loads.csv` in the full kit caught a 29.27 N impact during the same walk. A single resistive pad gives a rough contact estimate. The final sole still needs a load spreader, overload stop, tail strain relief and calibration within the foot. Keep 96 and 97 off the walking assembly.

## Before ordering more motors

Verify [one unloaded axis](https://github.com/m7kss1/groenie/blob/main/hardware/README.md) on an independently secured bench. Check the physical power cutoff, connector heating, repeatability and current. Resolve all case and head fit issues, then qualify a supported single joint under a measured load with a separate test fixture. Order at most four additional units for a single leg after that review. The free-standing prototype still needs a protected power distributor, instrumented feet, a measured harness and a validated multi-axis controller.
