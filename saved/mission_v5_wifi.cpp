// RoboQuest mission v5: line following + obstacle stop + stop-and-look treasure detection + PID alignment.
//
// Three things run at the same time, as FreeRTOS tasks:
//   visionTask  (core 0, low priority)  : camera frame -> AI model -> "what do I see, and where"
//   controlTask (core 1, high priority) : line sensors, ultrasonic, state machine, motors, buzzer
//   loop()      (Arduino task)          : status printing and the optional Wi-Fi status page
//
// The model needs about 0.65 s per picture and pictures taken while driving are blurred,
// so the robot uses "stop and look": any sighting while driving stops the car, and the
// decision (treasure, decoy or false alarm) is made from sharp pictures taken standing still.
#include <Arduino.h>
#include <Wire.h>
#include "esp_camera.h"
#include "Freenove_4WD_Car_For_ESP32.h"

// ---------------- Build switches ----------------
#define USE_MODEL        1   // 1 = run the Edge Impulse model, 0 = no model
#define FAKE_DETECTIONS  0   // only when USE_MODEL is 0: pretend to see an X every 20 s
#define ENABLE_WIFI      1   // 1 = start the Wi-Fi status page (needs batteries)

#if USE_MODEL
#include <roboquest_inferencing.h>
#endif
#if ENABLE_WIFI
#include <WiFi.h>
#include <WebServer.h>
#endif

extern PCA9685 pca9685;  // motor driver object created in the Freenove file

// ---------------- Pins and addresses ----------------
const uint8_t ADDR_TRACKER = 0x20;
const int PIN_TRIG = 12, PIN_ECHO = 15, PIN_BUZZER = 2;
const int M1_IN1 = 15, M1_IN2 = 14, M2_IN1 = 9, M2_IN2 = 8;
const int M3_IN1 = 12, M3_IN2 = 13, M4_IN1 = 10, M4_IN2 = 11;

// ---------------- Tuning ----------------
const int SPEED_FWD = 900, TURN_FAST = 2400, TURN_BACK = 1500;   // line following (out of 4095)
const int PIVOT_SPEED = 2200;                                     // turning on the spot while aligning
const unsigned long LOST_TIMEOUT_MS = 1000;
const float STOP_CM = 18.0, EMERGENCY_CM = 10.0, CLEAR_CM = 26.0; // obstacle distances

const float MIN_CONF = 0.50;        // ignore detections the model is less sure about than this
const int   CX_SIGN = 1;            // change to -1 if the robot turns AWAY from the card while aligning
const float ALIGN_TOL = 0.12;       // "centred" means within 12% of half the picture width
const float KP = 110.0, KI = 8.0, KD = 40.0;  // PID gains; output is a turn pulse length in milliseconds
const int PULSE_MIN_MS = 35, PULSE_MAX_MS = 120;
const int INSPECT_FRAMES = 4;                  // pictures taken standing still before deciding
const unsigned long ALIGN_TIMEOUT_MS = 12000;
const unsigned long COOLDOWN_MS = 5000;        // after a card is handled, drive on this long before looking again
const unsigned long FALSE_ALARM_MS = 1500;     // shorter pause after a sighting that was not confirmed
const unsigned long LOOK_EVERY_MS = 900;      // drive this long, then stop for a sharp look
const int LOOK_FRAMES = 2;                     // pictures per routine look when nothing is seen
const int MISSION_TARGET = 3;                  // treasures to find before the mission is complete

// ---------------- Shared data ----------------
enum Label : uint8_t { LBL_NONE = 0, LBL_X = 1, LBL_DECOY = 2 };
struct Detection {
  Label label;
  float cx;        // horizontal position of the card: -1 = left edge, 0 = centre, +1 = right edge
  float conf;      // model confidence, 0 to 1
  uint32_t frame;
  uint16_t inferMs;
};
QueueHandle_t detQ;              // holds only the newest detection; vision writes, control reads
volatile Detection lastDet = {LBL_NONE, 0, 0, 0, 0};

enum State { ST_FOLLOW, ST_INSPECT, ST_ALIGN, ST_FOUND, ST_RETURN, ST_COOLDOWN, ST_DONE };
const char* STATE_NAME[] = {"FOLLOW", "INSPECT", "ALIGN", "FOUND", "RETURN", "COOLDOWN", "DONE"};
volatile State state = ST_FOLLOW;
volatile int treasures = 0, decoys = 0, falseAlarms = 0;
volatile float sonarCm = -1;
volatile bool blocked = false;
bool cameraOk = false;

// ---------------- Low-level helpers ----------------
int readTracker() {
  if (Wire.requestFrom(ADDR_TRACKER, (uint8_t)1) != 1) return -1;
  return Wire.read() & 0x07;   // bit0 = left, bit1 = middle, bit2 = right; 1 = dark
}

float readSonarCm() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, 20000);
  return us == 0 ? -1.0f : us * 0.0343f / 2.0f;
}

void tone_(int freq, int ms) {
  ledcWriteTone(PIN_BUZZER, freq);
  vTaskDelay(pdMS_TO_TICKS(ms));
  ledcWriteTone(PIN_BUZZER, 0);
}

void setMotor(int in1, int in2, int speed, int direction) {
  speed = constrain(speed, -4095, 4095) * direction;
  if (speed > 0)      { pca9685.setChannelPulseWidth(in1, speed); pca9685.setChannelPulseWidth(in2, 0); }
  else if (speed < 0) { pca9685.setChannelPulseWidth(in1, 0);     pca9685.setChannelPulseWidth(in2, -speed); }
  else                { pca9685.setChannelPulseWidth(in1, 0);     pca9685.setChannelPulseWidth(in2, 0); }
}

void drive(int left, int right) {   // left pair, right pair; positive = forward
  setMotor(M1_IN1, M1_IN2, left,  MOTOR_1_DIRECTION);
  setMotor(M2_IN1, M2_IN2, left,  MOTOR_2_DIRECTION);
  setMotor(M3_IN1, M3_IN2, right, MOTOR_3_DIRECTION);
  setMotor(M4_IN1, M4_IN2, right, MOTOR_4_DIRECTION);
}

// Turn on the spot: dir = +1 turns right (clockwise), -1 turns left
void pivot(int dir) { drive(dir * PIVOT_SPEED, -dir * PIVOT_SPEED); }

// ---------------- Line following ----------------
enum Dir { STRAIGHT, LEFT, RIGHT };
Dir lastDir = STRAIGHT;
unsigned long lastSeenMs = 0;

void steer(Dir d) {
  if (d == LEFT)       drive(-TURN_BACK, TURN_FAST);
  else if (d == RIGHT) drive(TURN_FAST, -TURN_BACK);
  else                 drive(SPEED_FWD, SPEED_FWD);
}

void followLine() {
  int t = readTracker();
  if (t < 0 || t == 7)            { drive(0, 0); }
  else if (t == 2 || t == 5)      { lastDir = STRAIGHT; lastSeenMs = millis(); steer(STRAIGHT); }
  else if (t == 1 || t == 3)      { lastDir = LEFT;     lastSeenMs = millis(); steer(LEFT); }
  else if (t == 4 || t == 6)      { lastDir = RIGHT;    lastSeenMs = millis(); steer(RIGHT); }
  else if (millis() - lastSeenMs < LOST_TIMEOUT_MS) { steer(lastDir); }
  else                            { drive(0, 0); }
}

// ---------------- Obstacle check ----------------
unsigned long lastSonarMs = 0;
int nearCount = 0, clearCount = 0;

void updateObstacle() {
  if (millis() - lastSonarMs < 50) return;
  lastSonarMs = millis();
  float cm = readSonarCm();
  sonarCm = cm;
  bool valid = cm > 0;
  if (valid && cm < STOP_CM) nearCount++; else nearCount = 0;
  if (!valid || cm > CLEAR_CM) clearCount++; else clearCount = 0;

  if (!blocked && (nearCount >= 2 || (valid && cm < EMERGENCY_CM))) {
    blocked = true;
    drive(0, 0);
    tone_(2000, 80); vTaskDelay(pdMS_TO_TICKS(80)); tone_(2000, 80);
    clearCount = 0;
  } else if (blocked && clearCount >= 8) {
    blocked = false;
    lastSeenMs = millis();
    tone_(2000, 40);
  }
}

// ---------------- Control task: the state machine ----------------
void controlTask(void*) {
  int votesX = 0, votesDecoy = 0, framesSeen = 0;   // INSPECT: what the still pictures showed
  float integ = 0, prevErr = 0;                      // PID memory
  int okFrames = 0, lostFrames = 0, skipFrames = 0;
  long netTurnMs = 0;                                // how far we turned away from the line (+ = right)
  unsigned long stateSince = millis(), cooldownMs = COOLDOWN_MS;
  bool ignoreObstacle = false;                       // true while driving past a card we have identified
  bool routineLook = false;                          // true when we stopped on the timer, not for a sighting
  unsigned long lastLookMs = millis();
  lastSeenMs = millis();

  for (;;) {
    Detection d;
    bool newFrame = xQueueReceive(detQ, &d, 0) == pdTRUE;

    switch (state) {
      case ST_FOLLOW: {
        updateObstacle();
        bool sighting = newFrame && d.label != LBL_NONE;
        if (sighting || millis() - lastLookMs > LOOK_EVERY_MS) {   // stop and look properly
          routineLook = !sighting;
          drive(0, 0);
          if (sighting) tone_(1500, 40);
          // A sighting counts as the first vote. A routine look skips one picture taken while still moving.
          votesX = (sighting && d.label == LBL_X) ? 1 : 0;
          votesDecoy = (sighting && d.label == LBL_DECOY) ? 1 : 0;
          if (sighting && d.label == LBL_X) prevErr = d.cx;
          framesSeen = 0; skipFrames = sighting ? 0 : 1;
          state = ST_INSPECT; stateSince = millis();
        } else if (blocked) {
          drive(0, 0);
        } else {
          followLine();
        }
        break;
      }

      case ST_INSPECT:   // standing still; decide from several sharp pictures
        drive(0, 0);
        if (!newFrame) break;
        if (skipFrames > 0) { skipFrames--; break; }   // this picture was taken while still moving
        framesSeen++;
        if (d.label == LBL_X)     { votesX++; prevErr = d.cx; }
        if (d.label == LBL_DECOY) votesDecoy++;
        if (votesX >= 2) {                             // confirmed treasure: line up with it
          integ = 0; okFrames = 0; lostFrames = 0; skipFrames = 0; netTurnMs = 0;
          state = ST_ALIGN; stateSince = millis();
        } else if (votesDecoy >= 2) {                  // confirmed decoy: note it and drive on
          decoys = decoys + 1;
          tone_(400, 250);
          ignoreObstacle = true; cooldownMs = COOLDOWN_MS;
          lastSeenMs = millis();
          state = ST_COOLDOWN; stateSince = millis();
        } else if (routineLook && votesX + votesDecoy == 0 && framesSeen >= LOOK_FRAMES) {
          lastLookMs = millis(); lastSeenMs = millis();   // nothing there: drive on
          state = ST_FOLLOW; stateSince = millis();
        } else if (framesSeen >= INSPECT_FRAMES) {     // not confirmed: false alarm
          falseAlarms = falseAlarms + 1;
          ignoreObstacle = false; cooldownMs = FALSE_ALARM_MS;
          lastSeenMs = millis(); lastLookMs = millis();
          state = ST_COOLDOWN; stateSince = millis();
        }
        break;

      case ST_ALIGN:   // standing still; turn in short pulses until the card is centred in the picture
        if (millis() - stateSince > ALIGN_TIMEOUT_MS) { state = ST_RETURN; stateSince = millis(); break; }
        if (!newFrame) break;
        if (skipFrames > 0) { skipFrames--; break; }   // ignore a picture taken while we were turning
        if (d.label != LBL_X) {
          if (++lostFrames >= 4) { state = ST_RETURN; stateSince = millis(); }
          break;
        }
        lostFrames = 0;
        {
          float err = d.cx;                                // the error: how far the card is from centre
          if (fabsf(err) < ALIGN_TOL) {
            if (++okFrames >= 2) { state = ST_FOUND; stateSince = millis(); }
            break;
          }
          okFrames = 0;
          integ = constrain(integ + err, -3.0f, 3.0f);     // I: accumulated error, limited
          float deriv = err - prevErr;                     // D: change since the last picture
          prevErr = err;
          float u = KP * err + KI * integ + KD * deriv;    // PID output, in milliseconds of turning
          int dir = u >= 0 ? 1 : -1;
          int pulse = constrain((int)fabsf(u), PULSE_MIN_MS, PULSE_MAX_MS);
          pivot(dir);
          vTaskDelay(pdMS_TO_TICKS(pulse));
          drive(0, 0);
          netTurnMs += dir * pulse;
          skipFrames = 1;
        }
        break;

      case ST_FOUND:
        drive(0, 0);
        treasures = treasures + 1;
        tone_(1000, 100); tone_(1500, 100); tone_(2000, 200);
        state = (treasures >= MISSION_TARGET) ? ST_DONE : ST_RETURN;
        stateSince = millis();
        if (state == ST_DONE) { vTaskDelay(pdMS_TO_TICKS(300)); tone_(2000, 150); tone_(2500, 150); tone_(3000, 400); }
        break;

      case ST_RETURN: {  // turn back the other way until the middle sensor is over the line again
        int t = readTracker();
        bool onLine = t >= 0 && (t & 0x02);
        if (netTurnMs == 0 || onLine || millis() - stateSince > 3000) {
          drive(0, 0);
          lastDir = netTurnMs > 0 ? LEFT : (netTurnMs < 0 ? RIGHT : STRAIGHT);
          lastSeenMs = millis();
          ignoreObstacle = true; cooldownMs = COOLDOWN_MS;   // what is ahead is a card we know about
          state = ST_COOLDOWN; stateSince = millis();
        } else {
          pivot(netTurnMs > 0 ? -1 : 1);
        }
        break;
      }

      case ST_COOLDOWN:   // drive on without reacting to cards, so we get past the one just handled
        if (ignoreObstacle) {
          blocked = false; nearCount = 0;
          followLine();
        } else {
          updateObstacle();
          if (blocked) drive(0, 0); else followLine();
        }
        if (millis() - stateSince > cooldownMs) {
          ignoreObstacle = false; nearCount = 0; clearCount = 0;
          lastLookMs = millis();
          state = ST_FOLLOW; stateSince = millis();
        }
        break;

      case ST_DONE:
        drive(0, 0);
        break;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ---------------- Vision task ----------------
#if USE_MODEL
static camera_fb_t* gFb = nullptr;

// Edge Impulse asks for pixels through this function.
// The camera gives a 320x240 grey picture, the same size as the training photos. We take the
// centre 240x240 square and shrink it to 96x96, which is what Edge Impulse did to those photos
// ("fit shortest axis"), so the model sees the same kind of picture it learned from.
static int getPixels(size_t offset, size_t length, float* out) {
  const int W = gFb->width, H = gFb->height;
  const int side = H;                   // centre square
  const int x0 = (W - side) / 2;
  const uint8_t* p = gFb->buf;
  for (size_t i = 0; i < length; i++) {
    size_t idx = offset + i;
    int ix = idx % EI_CLASSIFIER_INPUT_WIDTH, iy = idx / EI_CLASSIFIER_INPUT_WIDTH;
    int sx = x0 + ix * side / EI_CLASSIFIER_INPUT_WIDTH;
    int sy = iy * side / EI_CLASSIFIER_INPUT_HEIGHT;
    int sx1 = sx + 1 < W ? sx + 1 : sx, sy1 = sy + 1 < H ? sy + 1 : sy;
    uint32_t g = (p[sy * W + sx] + p[sy * W + sx1] + p[sy1 * W + sx] + p[sy1 * W + sx1]) / 4;   // average 2x2
    out[i] = (float)((g << 16) | (g << 8) | g);
  }
  return 0;
}

void runModel(camera_fb_t* fb, Detection& d) {
  gFb = fb;
  signal_t signal;
  signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
  signal.get_data = &getPixels;
  ei_impulse_result_t result = {0};
  if (run_classifier(&signal, &result, false) != EI_IMPULSE_OK) return;
  for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
    ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
    if (bb.value < MIN_CONF || bb.value <= d.conf) continue;   // keep the most confident box
    d.conf = bb.value;
    d.label = (strcmp(bb.label, "x") == 0) ? LBL_X : LBL_DECOY;
    d.cx = CX_SIGN * (((bb.x + bb.width / 2.0f) / EI_CLASSIFIER_INPUT_WIDTH) * 2.0f - 1.0f);
  }
}
#endif

void visionTask(void*) {
  uint32_t frame = 0;
  for (;;) {
    if (!cameraOk) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
    Detection d = {LBL_NONE, 0, 0, ++frame, 0};
    uint32_t t0 = millis();
#if USE_MODEL
    runModel(fb, d);
#else
    vTaskDelay(pdMS_TO_TICKS(200));
  #if FAKE_DETECTIONS
    if (millis() % 20000 > 18000) { d.label = LBL_X; d.cx = 0.0f; d.conf = 0.99f; }
  #endif
#endif
    d.inferMs = millis() - t0;
    esp_camera_fb_return(fb);
    xQueueOverwrite(detQ, &d);
    lastDet.label = d.label; lastDet.cx = d.cx; lastDet.conf = d.conf;
    lastDet.frame = d.frame; lastDet.inferMs = d.inferMs;
    vTaskDelay(pdMS_TO_TICKS(20));   // pause briefly so the idle task can run (feeds the watchdog)
  }
}

bool cameraSetup() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_1;
  config.ledc_timer = LEDC_TIMER_1;
  config.pin_d0 = 4;   config.pin_d1 = 5;   config.pin_d2 = 18;  config.pin_d3 = 19;
  config.pin_d4 = 36;  config.pin_d5 = 39;  config.pin_d6 = 34;  config.pin_d7 = 35;
  config.pin_xclk = 21;  config.pin_pclk = 22;  config.pin_vsync = 25;  config.pin_href = 23;
  config.pin_sccb_sda = 26;  config.pin_sccb_scl = 27;
  config.pin_pwdn = -1;  config.pin_reset = -1;
  config.xclk_freq_hz = 10000000;
  config.frame_size = FRAMESIZE_QVGA;         // 320 x 240, the same as the training photos
  config.pixel_format = PIXFORMAT_GRAYSCALE;  // one byte per pixel
  config.grab_mode = CAMERA_GRAB_LATEST;      // always hand over the newest frame
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.fb_count = 2;
  if (esp_camera_init(&config) != ESP_OK) return false;
  sensor_t* s = esp_camera_sensor_get();
  s->set_vflip(s, 0);       // same orientation as the training photos
  s->set_hmirror(s, 0);
  return true;
}

// ---------------- Optional Wi-Fi status page ----------------
#if ENABLE_WIFI
WebServer server(80);
const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RoboQuest</title><style>body{font-family:sans-serif;background:#111;color:#eee;text-align:center}
td{padding:8px 18px;font-size:20px;text-align:left}</style></head><body><h2>RoboQuest mission</h2>
<table style="margin:auto"><tr><td>State</td><td id="s"></td></tr><tr><td>Treasures found</td><td id="t"></td></tr>
<tr><td>Decoys ignored</td><td id="d"></td></tr><tr><td>Distance ahead</td><td id="c"></td></tr>
<tr><td>Camera sees</td><td id="l"></td></tr><tr><td>Model time</td><td id="i"></td></tr></table>
<script>async function u(){try{const j=await(await fetch('/status?'+Date.now())).json();
s.textContent=j.state+(j.blocked?' (blocked)':'');t.textContent=j.treasures+' / '+j.target;d.textContent=j.decoys;
c.textContent=j.cm<0?'clear':j.cm.toFixed(0)+' cm';l.textContent=j.label;i.textContent=j.ms+' ms';}catch(e){}
setTimeout(u,500);}u();</script></body></html>)HTML";

void handleStatus() {
  const char* names[] = {"nothing", "X (treasure)", "decoy"};
  char buf[220];
  snprintf(buf, sizeof(buf),
    "{\"state\":\"%s\",\"blocked\":%s,\"treasures\":%d,\"target\":%d,\"decoys\":%d,\"cm\":%.1f,\"label\":\"%s\",\"ms\":%u}",
    STATE_NAME[state], blocked ? "true" : "false", (int)treasures, MISSION_TARGET, (int)decoys,
    (float)sonarCm, names[lastDet.label], (unsigned)lastDet.inferMs);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}
#endif

// ---------------- Start-up ----------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nRoboQuest mission v5");
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  ledcAttachChannel(PIN_BUZZER, 2000, 10, 0);
  ledcWriteTone(PIN_BUZZER, 0);
  PCA9685_Setup();

  cameraOk = cameraSetup();
  Serial.println(cameraOk ? "Camera ready" : "CAMERA FAILED - driving without vision");

#if ENABLE_WIFI
  WiFi.softAP("RoboQuest", "treasure123");
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/status", handleStatus);
  server.begin();
#endif

  detQ = xQueueCreate(1, sizeof(Detection));
  delay(3000);
  tone_(2000, 150);
  if (!cameraOk) { delay(150); tone_(500, 400); }

  xTaskCreatePinnedToCore(visionTask,  "vision",  16384, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(controlTask, "control", 4096,  nullptr, 3, nullptr, 1);
}

void loop() {
#if ENABLE_WIFI
  server.handleClient();
#endif
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 500) {
    lastPrint = millis();
    const char* names[] = {"-", "X", "decoy"};
    Serial.printf("%-8s%s sonar %5.1f | sees %-5s cx %+.2f conf %.2f | model %3u ms | treasures %d decoys %d false %d | heap %u\n",
      STATE_NAME[state], blocked ? " BLOCKED" : "", (float)sonarCm, names[lastDet.label],
      (float)lastDet.cx, (float)lastDet.conf, (unsigned)lastDet.inferMs, (int)treasures, (int)decoys, (int)falseAlarms, ESP.getFreeHeap());
  }
  delay(5);
}