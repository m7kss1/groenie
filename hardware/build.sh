#!/usr/bin/env bash
# Build binaries only. Flashing is always separate.
set -euo pipefail
cd "$(dirname "$0")/.."
cli=${ARDUINO_CLI:-arduino-cli}
boards=https://raw.githubusercontent.com/ROBOTIS-GIT/OpenRB-150/master/package_openrb_index.json,https://espressif.github.io/arduino-esp32/package_esp32_index.json
if [[ ${1:-} == --install ]]; then
    "$cli" core update-index --additional-urls "$boards"
    "$cli" core install --additional-urls "$boards" OpenRB-150:samd@0.2.1 esp32:esp32@3.2.1
    "$cli" lib install Dynamixel2Arduino@0.8.2 'SparkFun VL53L5CX Arduino Library@1.0.3' 'Adafruit NeoPixel@1.16.0'
fi
"$cli" compile --jobs 4 --fqbn OpenRB-150:samd:OpenRB-150 --output-dir build/hardware/bench firmware/bench
"$cli" compile --jobs 4 --fqbn OpenRB-150:samd:OpenRB-150 --output-dir build/hardware/sensors firmware/sensors
"$cli" compile --jobs 4 --fqbn OpenRB-150:samd:OpenRB-150 --build-property "compiler.cpp.extra_flags=-I$PWD/firmware/sensors" --output-dir build/hardware/body firmware/body
"$cli" compile --jobs 4 --fqbn esp32:esp32:XIAO_ESP32S3:PSRAM=opi,CDCOnBoot=default --output-dir build/hardware/face firmware/face
