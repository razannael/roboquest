// RoboQuest USB capture: sends camera frames to the laptop over the USB cable.
// No Wi-Fi, so it runs on USB power alone. Use with tools/capture_server.py.
#include <Arduino.h>
#include "esp_camera.h"

bool cameraSetup() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_1;
  config.ledc_timer = LEDC_TIMER_1;
  config.pin_d0 = 4;   config.pin_d1 = 5;   config.pin_d2 = 18;  config.pin_d3 = 19;
  config.pin_d4 = 36;  config.pin_d5 = 39;  config.pin_d6 = 34;  config.pin_d7 = 35;
  config.pin_xclk = 21;
  config.pin_pclk = 22;
  config.pin_vsync = 25;
  config.pin_href = 23;
  config.pin_sccb_sda = 26;
  config.pin_sccb_scl = 27;
  config.pin_pwdn = -1;
  config.pin_reset = -1;
  config.xclk_freq_hz = 10000000;
  config.frame_size = FRAMESIZE_QVGA;         // 320 x 240
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 10;
  config.fb_count = 1;
  return esp_camera_init(&config) == ESP_OK;
}

void sendFrame() {
  // Throw away the frame that was waiting in the buffer, so the one we send is fresh
  camera_fb_t* fb = esp_camera_fb_get();
  if (fb) esp_camera_fb_return(fb);
  fb = esp_camera_fb_get();
  if (!fb) return;

  const uint8_t magic[4] = {0xA5, 0x5A, 'I', 'M'};
  uint32_t len = fb->len;
  Serial.write(magic, 4);
  Serial.write((uint8_t*)&len, 4);
  Serial.write(fb->buf, fb->len);
  esp_camera_fb_return(fb);
}

void setup() {
  Serial.begin(460800);
  cameraSetup();
}

void loop() {
  if (!Serial.available()) { delay(2); return; }
  int c = Serial.read();
  if (c == 'c') {
    sendFrame();
  } else if (c >= '0' && c <= '3') {          // orientation: bit 0 = vertical flip, bit 1 = mirror
    sensor_t* s = esp_camera_sensor_get();
    if (s) {
      s->set_vflip(s, (c - '0') & 1);
      s->set_hmirror(s, ((c - '0') >> 1) & 1);
    }
  }
}