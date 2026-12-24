# Groenie v01 · Tethered prototype

Start with the [first build guide](first-build.md) and [parts list for the Netherlands](BOM.csv). Print the gauges, measure one loose motor and mock up the left leg. All physical checks are pending. Run `make hardware-kit` for `build/Groenie-first-build.zip` and the full `build/Groenie-v01.zip`.

The v01 kit uses 15 stock XL330-M288-T envelopes. The [ID map](axes.csv) follows the C++ axis order. The motor numbers in the CAD file are separate zero-based envelope references. The measured tick and direction columns are intentionally blank. Never use a MuJoCo angle as an absolute servo position.

See the [v11 sensor fixture and passive observer](v11.md) for IMU, foot sensing and calibration. The [full-body controller tests](transfer.md) run on a CPU with simulated motors.

## Electrical fixture

![Two independent bench connections](wiring.svg)

[Point-to-point net list](wiring.csv) · [OpenRB-150 manual](https://emanual.robotis.com/docs/en/parts/controller/openrb-150/) · [DYNAMIXEL control table](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/)

1. Support the mechanism and remove the horn load. Disconnect power before changing connectors. Use an enclosed, isolated bench source with adjustable current limiting. Verify polarity, 5.0 V and cutoff operation with a meter before connecting a motor. A DC-rated latching disconnect physically opens motor supply positive. Mount F1 by the source. Check wire, connector, fuse and interrupt ratings against the actual source. No exposed mains work is required.
2. With the OpenRB jumper on **VIN (DXL)**, feed terminal VIN and return. Start with a 1.0 A bench limit for one unloaded axis. Brownout or current limiting ends the test. The library enables the DXL supply FET when starting Serial1. A powered bus and an enabled motor are separate states. USB provides the host link. The [OpenRB manual](https://emanual.robotis.com/docs/en/parts/controller/openrb-150/) lists 3 A for the DYNAMIXEL ports. Do not multiply this by the number of sockets. Use one keyed ROBOTIS TTL cable. Verify pins 1 ground, 2 VDD and 3 data from the manufacturer's view. Connect a normally open hold switch from D2 to GND.
3. At 5 V the [XL330 specification](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/#specifications) gives 1.47 A at stall. Fifteen times that is 22.05 A. That arithmetic indicates the scale of a fault. It does not specify a continuous supply or a permissible board current. **Connect one motor only on this fixture.** The [simulated full-body walk](v11.md#tether-layout-under-review) reached an estimated 4.13 A at one physics step. A full-body power distribution board, harness ampacity, transient logging and branch protection still require electrical validation. Leave the old NP-F550 space empty. Do not feed a two-cell pack directly into the XL330 rail.
4. The second USB cable goes to the [XIAO ESP32S3 Sense](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/). Install the supplied camera. Run D4/D5 to SDA/SCL on [Pololu 3417](https://www.pololu.com/product/3417). Its pull-ups follow VIN, so use 3.3 V on VIN. The breakout can draw 150 mA at peak. Verify the 3V3 rail under camera and depth load before closing the head.
5. The [12-pixel eye](https://www.adafruit.com/product/1643) has its own regulated 5 V rail. The [AHCT125N](https://www.ti.com/lit/ds/symlink/sn74ahct125.pdf) on the bench translates D0 from 3.3 V. Wire unused inputs and enables per the CSV. Join face grounds, keeping supply positives separate. Observe the [NeoPixel resistor, bypass, polarity and power sequencing guidance](https://learn.adafruit.com/adafruit-neopixel-uberguide/best-practices). Disconnect the data lead before powering the ring down if the controller stays powered.

## Dry routing

Keep motors unpowered. Mark each end with the ID from the map. Route the left bundle down the outside of 21_L, behind 22_L, along 23_L and up the outside of 24_L to the ankle case. Mirror on the right. Route the neck bundle along the fixed side of 26, with separate loops at both pitch pivots, yaw and roll. Terminate the jaw lead on 09, away from moving part 10. Run camera USB and face power through the rear hood opening with a removable strain relief. Keep I²C wiring inside the head and keep signal wiring away from the motor bundles. Secure to fixed plastic with removable ties, leaving free loops at joints. Use thread to measure required lengths in both end poses before cutting. Verify bend radius, connector access and slack against the real cable. These routes are for mock-up. No moving harness has been tested.

## Firmware and first power

Install [Arduino CLI](https://arduino.github.io/arduino-cli/) and run these commands from the repository root. The first installs pinned cores and libraries and compiles three sketches. Subsequent builds need only the second command.

```bash
bash hardware/build.sh --install
make hardware-fw
```

Connect one identified board at a time for flashing, with motors and LED power disconnected. Find its actual USB port with `arduino-cli board list`. Replace PORT below. Choose exactly one OpenRB sketch. Uploading the sensor sketch replaces the motor bench sketch. The final line is for the XIAO on its own port.

```bash
arduino-cli upload -p PORT --fqbn OpenRB-150:samd:OpenRB-150 --input-dir build/hardware/bench
# Sensor-only alternative for the same OpenRB board, with all motors disconnected
arduino-cli upload -p PORT --fqbn OpenRB-150:samd:OpenRB-150 --input-dir build/hardware/sensors
arduino-cli upload -p PORT --fqbn esp32:esp32:XIAO_ESP32S3:PSRAM=opi,CDCOnBoot=default --input-dir build/hardware/face
```

The [bench sketch](../firmware/bench/bench.ino) uses Protocol 2.0 at 57,600 baud. Verify the motor ID, zero homing offset, startup torque disabled, drive mode 0, position mode 3, 5 V and status return level 2 with ROBOTIS tools before attaching the arm. Assign unique IDs individually. A fresh motor may still have ID 1. The sketch never writes EEPROM. The [face sketch](../firmware/face/face.ino) uses local USB only.

```bash
uv run --locked --with pyserial==3.5 python -m tools.rig PORT --axis 1
uv run --locked --with pyserial==3.5 python -m tools.rig PORT --eye 1
uv run --locked --with pyserial==3.5 python -m tools.rig PORT --face
```

The first reads the selected single axis. Run the other two on the face port. Colors 0–5 select off, idle, curious, thinking, success and alert. The acquisition command saves a VGA JPEG and 64 ranges in millimeters under `build/face`. Invalid zones are −1. Confirm orientation with a target in each corner. No network service, microphone or chat is active.

**Unloaded test only.** Secure the loose servo, clear its path, keep the cutoff within reach and hold the D2 button. Append `--jog +` or `--jog -` to the axis command. The first movement is 10 encoder counts (about 0.88°) relative to the captured angle, followed by a return and torque-off request. Repeated commands within one arming interval cannot accumulate travel. Releasing the button, loss of host heartbeats for 240 ms, an invalid packet, a sensor fault or excessive error requests torque off. The separate 200 ms DYNAMIXEL bus watchdog stops the drive on bus silence. It cannot confirm torque has been removed. Cut external power if OFF is unconfirmed. Verify physical timeout, direction and cutoff before fitting the jaw. This firmware does not execute full-body walking.

Use [acceptance.csv](acceptance.csv) to record results. Halt on binding, visible cracking, heat, unusual noise, loss of communications, a missing reading or unexpected movement.
