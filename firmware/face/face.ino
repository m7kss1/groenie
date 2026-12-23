// Groenie v01 face. XIAO ESP32S3 Sense, USB CDC only. No radio or microphone.
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_NeoPixel.h>
#include <SparkFun_VL53L5CX_Library.h>
#include "esp_camera.h"

Adafruit_NeoPixel eye(12, D0, NEO_GRB + NEO_KHZ800);
TwoWire depthBus(1);
SparkFun_VL53L5CX ranger;
VL53L5CX_ResultsData ranges;
bool cameraOK, depthOK;

bool startCamera() {
    camera_config_t c = {};
    c.pin_pwdn = -1;
    c.pin_reset = -1;
    c.pin_xclk = 10;
    c.pin_sccb_sda = 40;
    c.pin_sccb_scl = 39;
    c.pin_d0 = 15; c.pin_d1 = 17; c.pin_d2 = 18; c.pin_d3 = 16;
    c.pin_d4 = 14; c.pin_d5 = 12; c.pin_d6 = 11; c.pin_d7 = 48;
    c.pin_vsync = 38;
    c.pin_href = 47;
    c.pin_pclk = 13;
    c.xclk_freq_hz = 20000000;
    c.ledc_timer = LEDC_TIMER_0;
    c.ledc_channel = LEDC_CHANNEL_0;
    c.pixel_format = PIXFORMAT_JPEG;
    c.frame_size = FRAMESIZE_VGA;
    c.jpeg_quality = 14;
    c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAMERA_GRAB_LATEST;
    return psramFound() && esp_camera_init(&c) == ESP_OK;
}

void setup() {
    Serial.begin(115200);
    eye.begin();
    eye.clear();
    eye.show();
    cameraOK = startCamera();
    depthOK = depthBus.begin(D4, D5, 400000) && ranger.begin(0x29, depthBus)
              && ranger.setResolution(64) && ranger.setRangingFrequency(10)
              && ranger.startRanging();
}

void loop() {
    if (!Serial.available()) { delay(2); return; }
    int cmd = Serial.read();
    if (cmd == 'S') {
        Serial.printf("FACE 1 camera=%d depth=%d\n", cameraOK, depthOK);
    } else if (cmd == 'J' && cameraOK) {
        camera_fb_t *frame = esp_camera_fb_get();
        if (!frame) { Serial.println("ERR camera"); return; }
        Serial.printf("JPEG %u\n", unsigned(frame->len));
        Serial.write(frame->buf, frame->len);
        esp_camera_fb_return(frame);
    } else if (cmd == 'T' && depthOK) {
        if (!ranger.isDataReady() || !ranger.getRangingData(&ranges)) {
            Serial.println("WAIT"); return;
        }
        Serial.print("MM");
        for (int i = 0; i < 64; ++i) {
            // Report only valid zones. Keep ST's native ordering until orientation is measured.
            Serial.print(' ');
            Serial.print(ranges.target_status[i] == 5 ? int(ranges.distance_mm[i]) : -1);
        }
        Serial.println();
    } else if (cmd >= '0' && cmd <= '5') {
        // Off, idle, curious, working, success, alert. Bound each component to 24/255.
        const uint8_t rgb[][3] = {{0,0,0},{18,24,2},{2,20,17},{5,12,24},{3,23,6},{24,6,1}};
        const uint8_t *color = rgb[cmd - '0'];
        eye.fill(eye.Color(color[0],color[1],color[2]));
        eye.show();
        Serial.println("OK");
    } else if (cmd != '\r' && cmd != '\n') {
        Serial.println("ERR unsupported or offline");
    }
}
