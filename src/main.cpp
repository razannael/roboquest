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
#include "esp_sleep.h"
#include "driver/gpio.h"

// ---------------- Build switches ----------------
#define USE_MODEL        1   // 1 = run the Edge Impulse model, 0 = no model
#define FAKE_DETECTIONS  0   // only when USE_MODEL is 0: pretend to see an X every 20 s
#define ENABLE_WIFI      1   // 1 = start the Wi-Fi status page (needs batteries)
#define ENABLE_LEDS      1   // 1 = WS2812 ring feedback (set 0 to disable if the LED library misbehaves)

#if USE_MODEL
#include <roboquest_inferencing.h>
#endif
#if ENABLE_WIFI
#include <WiFi.h>
#endif
#if ENABLE_LEDS
#include "Freenove_WS2812_Lib_for_ESP32.h"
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
const float ALIGN_TOL = 0.20;       // "centred enough" — accept sooner so we don't lose the card hunting
const float KP = 80.0, KI = 8.0, KD = 40.0;   // PID gains; output is a turn pulse length in milliseconds
const int PULSE_MIN_MS = 35, PULSE_MAX_MS = 90;
const long MAX_ALIGN_TURN_MS = 900; // stop aligning once we've pivoted this much total, so we keep our bearings
const int INSPECT_FRAMES = 4;                  // pictures taken standing still before deciding
const unsigned long ALIGN_TIMEOUT_MS = 12000;
const unsigned long COOLDOWN_MS = 2000;        // after a card is handled, drive on this long before looking again (5000 was ~3/4 of a lap on the small oval, so the next cards were passed blind)
const unsigned long FALSE_ALARM_MS = 1500;     // shorter pause after a sighting that was not confirmed
const unsigned long LOOK_EVERY_MS = 500;      // drive this long, then stop for a sharp look (lower = looks more often, misses fewer cards but slower/jerkier; raise toward 800 if the run is too slow)
const int LOOK_FRAMES = 2;                     // pictures per routine look when nothing is seen
const long TURN_CLEAR_MS = 200;                // net steering time after a card that proves we now face a new direction
#define ENABLE_SLEEP 1                         // 1 = go into deep sleep some time after the mission is complete
const unsigned long SLEEP_AFTER_DONE_MS = 60000;   // how long the result stays on show before the robot sleeps
const int MISSION_TARGET = 2;                  // treasures to find before the mission is complete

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

// ---------------- LED ring (WS2812, 12 LEDs on GPIO 32) ----------------
#if ENABLE_LEDS
#define LEDS_COUNT 12
#define LEDS_PIN   32
Freenove_ESP32_WS2812 strip(LEDS_COUNT, LEDS_PIN, 0, TYPE_GRB);
void leds(int r, int g, int b) {
  for (int i = 0; i < LEDS_COUNT; i++) strip.setLedColorData(i, r, g, b);
  strip.show();
}
void showStateLeds(State s) {
  switch (s) {
    case ST_FOLLOW:   leds(0, 0, 120);   break;  // blue: searching
    case ST_INSPECT:  leds(150, 70, 0);  break;  // amber: looking
    case ST_ALIGN:    leds(150, 70, 0);  break;  // amber: aligning
    case ST_FOUND:    leds(0, 200, 0);   break;  // green: treasure
    case ST_RETURN:   leds(0, 0, 120);   break;  // blue
    case ST_COOLDOWN: leds(40, 40, 40);  break;  // dim white
    case ST_DONE:     leds(0, 200, 0);   break;  // green: complete
  }
}
#else
void leds(int, int, int) {}
void showStateLeds(State) {}
#endif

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
  // Only talk to the motor driver when the command changes (refreshed every 200 ms). Repeating the same
  // 8 I2C writes every 10 ms kept core 1 busy for nothing and left less time for the Wi-Fi status page.
  static int lastL = 99999, lastR = 99999;
  static unsigned long lastWr = 0;
  if (left == lastL && right == lastR && millis() - lastWr < 200) return;
  lastL = left; lastR = right; lastWr = millis();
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

// Net time spent steering left (-) or right (+) since the last handled card. Small corrections on a
// straight cancel out; going round a corner builds it up. Used to tell "same card again" from "new card".
volatile long turnBal = 0;
unsigned long lastSteerMs = 0;
Dir lastSteer = STRAIGHT;

void steer(Dir d) {
  unsigned long now = millis();
  long dt = (long)(now - lastSteerMs);
  if (dt < 100) { if (lastSteer == LEFT) turnBal -= dt; else if (lastSteer == RIGHT) turnBal += dt; }
  lastSteerMs = now; lastSteer = d;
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

bool lineVisible() { int t = readTracker(); return t > 0 && t < 7; }

// After turning on the spot the sensors may no longer be over the line. Sweep left and right
// in growing steps until the line is seen again, instead of driving off blind.
void reacquireLine() {
  for (int k = 1; k <= 8 && !lineVisible(); k++) {
    pivot((k % 2) ? -1 : 1);
    vTaskDelay(pdMS_TO_TICKS(50 * k));
    drive(0, 0);
    vTaskDelay(pdMS_TO_TICKS(60));
  }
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
// ---------------- Deep sleep after the mission ----------------
// During a mission the CPU can never sleep (sensors and motors need it every few ms). Once the mission is
// DONE there is nothing left to do, so after SLEEP_AFTER_DONE_MS the robot switches everything off and
// enters ESP32 deep sleep. No wake-up source is set: only the reset (EN) button starts it again.
volatile bool sleepRequested = false;
volatile long sleepInS = -1;           // seconds until sleep, shown on the dashboard (-1 = not counting)

#if ENABLE_SLEEP
void goToSleep() {
  Serial.println("Mission complete - entering deep sleep. Press RESET to run again.");
  Serial.flush();
  Motor_Move(0, 0, 0, 0);
  tone_(1500, 120); tone_(1000, 120); tone_(600, 250);     // falling notes: going to sleep
  leds(0, 0, 0);
  cameraOk = false;                    // the vision task stops touching the camera
  vTaskDelay(pdMS_TO_TICKS(300));
  esp_camera_deinit();                 // stops the camera clock
#if ENABLE_WIFI
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
#endif
  Wire.beginTransmission(0x5F);        // PCA9685 MODE1 = sleep: its oscillator stops, motor outputs stay off
  Wire.write(0x00); Wire.write(0x10);
  Wire.endTransmission();
  ledcDetach(PIN_BUZZER);              // keep the buzzer, sonar trigger and LED data lines low while asleep
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, LOW);
  digitalWrite(PIN_TRIG, LOW);
  gpio_hold_en(GPIO_NUM_2);
  gpio_hold_en(GPIO_NUM_12);
  gpio_hold_en(GPIO_NUM_32);
  gpio_deep_sleep_hold_en();
  esp_deep_sleep_start();              // does not return
}
#endif

void controlTask(void*) {
  int votesX = 0, votesDecoy = 0, framesSeen = 0;   // INSPECT: what the still pictures showed
  float integ = 0, prevErr = 0;                      // PID memory
  int okFrames = 0, lostFrames = 0, skipFrames = 0;
  long netTurnMs = 0;                                // how far we turned away from the line (+ = right)
  unsigned long stateSince = millis(), cooldownMs = COOLDOWN_MS;
  bool ignoreObstacle = false;                       // true while driving past a card we have identified
  bool routineLook = false;                          // true when we stopped on the timer, not for a sighting
  unsigned long lastLookMs = millis();
  bool mustClear = false;                            // true after a card: the same card must not be counted again
  Label lastCard = LBL_NONE;
  lastSeenMs = millis();

  for (;;) {
    static int lastLed = -1;
    if ((int)state != lastLed) { showStateLeds(state); lastLed = (int)state; }  // LED follows the state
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
        if (routineLook && votesX + votesDecoy == 0 && framesSeen >= LOOK_FRAMES) {
          lastLookMs = millis(); lastSeenMs = millis();   // routine look, nothing there: drive on
          mustClear = false;                              // the last card is out of view
          state = ST_FOLLOW; stateSince = millis();
        } else if (framesSeen >= INSPECT_FRAMES) {     // looked enough: let the majority label win
          Label seen = (votesX >= 2 && votesX > votesDecoy) ? LBL_X
                     : (votesDecoy >= 2 && votesDecoy > votesX) ? LBL_DECOY : LBL_NONE;
          if (mustClear && seen != LBL_NONE && seen == lastCard && labs(turnBal) < TURN_CLEAR_MS) {
            // same kind of card, still in view, and we have not turned since: it is the card we just handled
            ignoreObstacle = true; cooldownMs = FALSE_ALARM_MS;
            lastSeenMs = millis(); lastLookMs = millis();
            state = ST_COOLDOWN; stateSince = millis();
          } else if (votesX >= 2 && votesX > votesDecoy) {           // mostly X -> treasure
            integ = 0; okFrames = 0; lostFrames = 0; skipFrames = 0; netTurnMs = 0;
            state = ST_ALIGN; stateSince = millis();
          } else if (votesDecoy >= 2 && votesDecoy > votesX) { // mostly decoy -> note it, drive on
            decoys = decoys + 1;
            lastCard = LBL_DECOY; mustClear = true; turnBal = 0;
            leds(200, 0, 0);                             // red flash for a decoy
            tone_(400, 250);
            ignoreObstacle = true; cooldownMs = COOLDOWN_MS;
            lastSeenMs = millis();
            state = ST_COOLDOWN; stateSince = millis();
          } else {                                       // unsure (too few votes or a tie): no sound, move on
            if (!routineLook) falseAlarms = falseAlarms + 1;
            ignoreObstacle = false; cooldownMs = FALSE_ALARM_MS;
            lastSeenMs = millis(); lastLookMs = millis();
            state = ST_COOLDOWN; stateSince = millis();
          }
        }
        break;

      case ST_ALIGN:   // standing still; turn in short pulses to centre the card, then always count it
        if (millis() - stateSince > ALIGN_TIMEOUT_MS) { state = ST_FOUND; stateSince = millis(); break; }  // took too long: still count the confirmed treasure
        if (!newFrame) break;
        if (skipFrames > 0) { skipFrames--; break; }   // ignore a picture taken while we were turning
        if (d.label != LBL_X) {
          if (++lostFrames >= 8) { state = ST_FOUND; stateSince = millis(); }   // lost sight, but it was already confirmed: count it, don't abandon it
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
          if (labs(netTurnMs) > MAX_ALIGN_TURN_MS) { state = ST_FOUND; stateSince = millis(); break; }  // turned far enough; count it before we lose our bearings
          skipFrames = 1;
        }
        break;

      case ST_FOUND:
        drive(0, 0);
        treasures = treasures + 1;
        lastCard = LBL_X; mustClear = true; turnBal = 0;
        tone_(1000, 100); tone_(1500, 100); tone_(2000, 200);
        state = (treasures >= MISSION_TARGET) ? ST_DONE : ST_RETURN;
        stateSince = millis();
        if (state == ST_DONE) { vTaskDelay(pdMS_TO_TICKS(300)); tone_(2000, 150); tone_(2500, 150); tone_(3000, 400); }
        break;

      case ST_RETURN: {  // undo the alignment turn so we face our original heading again
        if (labs(netTurnMs) < 40 || millis() - stateSince > 3000) {
          drive(0, 0);
          reacquireLine();                     // make sure the sensors are back over the line before driving
          lastDir = STRAIGHT;
          lastSeenMs = millis();
          ignoreObstacle = true; cooldownMs = COOLDOWN_MS;   // what is ahead is a card we already handled
          state = ST_COOLDOWN; stateSince = millis();
        } else {
          int dir = netTurnMs > 0 ? -1 : 1;    // pivot opposite to the way we aligned
          pivot(dir);
          vTaskDelay(pdMS_TO_TICKS(60));
          drive(0, 0);
          netTurnMs += dir * 60;               // unwind the accumulated turn back toward zero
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
#if ENABLE_SLEEP
        {
          long leftMs = (long)SLEEP_AFTER_DONE_MS - (long)(millis() - stateSince);
          sleepInS = leftMs > 0 ? (leftMs + 999) / 1000 : 0;
          if (leftMs <= 0) sleepRequested = true;      // loop() does the actual shutdown
        }
#endif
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

// The model is the single biggest power/heat source on the board, so we only run it in the
// states that actually look at cards (FOLLOW, INSPECT, ALIGN). In FOUND/RETURN/COOLDOWN/DONE
// the camera core rests instead of classifying flat out. This cuts current draw (and the heat
// in the regulator under the ESP) whenever the robot is driving past a card or has finished.
static inline bool visionNeeded(State s) {
  return s == ST_FOLLOW || s == ST_INSPECT || s == ST_ALIGN;
}

void visionTask(void*) {
  uint32_t frame = 0;
  for (;;) {
    if (!cameraOk) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }

    if (!visionNeeded(state)) {            // nothing to look for right now: let the core idle
      Detection none = {LBL_NONE, 0, 0, ++frame, 0};
      xQueueOverwrite(detQ, &none);        // clear any stale sighting so FOLLOW doesn't re-trigger on it
      lastDet.label = LBL_NONE; lastDet.cx = 0; lastDet.conf = 0;
      lastDet.frame = none.frame; lastDet.inferMs = 0;
      vTaskDelay(pdMS_TO_TICKS(150));
      continue;
    }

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
// A very small web server of our own. The stock Arduino WebServer talks to ONE connection at a time and
// waits (up to seconds) on a connection that is open but silent, so a second device or a spare browser
// connection froze the dashboard. This one looks after several connections at once and never waits.
WiFiServer web(80);
const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>RoboQuest</title><style>
*{box-sizing:border-box;margin:0}body{font-family:-apple-system,system-ui,sans-serif;background:#0d1117;color:#e6edf3;padding:18px;max-width:520px;margin:auto}
h1{font-size:26px;font-weight:600}.live{float:right;font-size:12px;color:#2ea043;transition:opacity .3s}
.sub{color:#8b949e;font-size:13px;margin:2px 0 16px}
.badge{display:inline-block;padding:7px 18px;border-radius:999px;font-size:16px;font-weight:600;background:#1f6feb;color:#fff;transition:background .3s}
.bar{height:16px;background:#21262d;border-radius:999px;overflow:hidden;margin:16px 0 6px}.fill{height:100%;width:0;background:#2ea043;transition:width .4s}
.prog{font-size:13px;color:#8b949e}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:16px}
.cell{background:#161b22;border:1px solid #21262d;border-radius:12px;padding:12px 14px}
.k{font-size:12px;color:#8b949e}.v{font-size:22px;font-weight:600;margin-top:3px}
.chip{display:inline-block;padding:3px 12px;border-radius:999px;font-size:16px;font-weight:600}
.done{display:none;background:#2ea043;color:#fff;text-align:center;padding:16px;border-radius:12px;font-size:19px;font-weight:600;margin-top:16px;letter-spacing:1px}
</style></head><body>
<h1>RoboQuest<span class="live" id="live">LIVE</span></h1><div class="sub">Edge-AI autonomous treasure hunt</div>
<div><span class="badge" id="st">...</span></div>
<div class="bar"><div class="fill" id="fill"></div></div><div class="prog" id="prog"></div>
<div class="grid">
<div class="cell"><div class="k">Treasures found</div><div class="v" id="t">0</div></div>
<div class="cell"><div class="k">Decoys ignored</div><div class="v" id="d">0</div></div>
<div class="cell"><div class="k">Camera sees</div><div class="v"><span class="chip" id="see">-</span></div></div>
<div class="cell"><div class="k">Distance ahead</div><div class="v" id="cm">-</div></div>
<div class="cell"><div class="k">Model time</div><div class="v" id="ms">-</div></div>
<div class="cell"><div class="k">Uptime</div><div class="v" id="up">-</div></div>
</div>
<div class="done" id="done">MISSION COMPLETE</div>
<div class="prog" id="slp" style="text-align:center;margin-top:10px"></div>
<div class="prog" id="dbg" style="margin-top:14px"></div>
<script>
var C={FOLLOW:'#1f6feb',INSPECT:'#d29922',ALIGN:'#d29922',FOUND:'#2ea043',RETURN:'#1f6feb',COOLDOWN:'#6e7681',DONE:'#2ea043'};
function g(i){return document.getElementById(i)}
var wasDone=false,busy=false,okN=0,failN=0,lastOk=Date.now(),rt=0,rg=0,rs=0,rc=0;
function dbg(){g('dbg').textContent='link: reply '+rt+' ms | ok '+okN+' | failed '+failN+' | last update '+((Date.now()-lastOk)/1000).toFixed(1)+' s ago | robot gap '+rg+' ms | served '+rs+' | clients '+rc}
setInterval(dbg,200);
async function u(){if(busy)return;busy=true;var t0=Date.now();var ac=new AbortController();var to=setTimeout(function(){ac.abort()},4000);try{
var j=await(await fetch('/status?t='+Date.now(),{signal:ac.signal,cache:'no-store'})).json();
g('st').textContent=j.state+(j.blocked?' - blocked':'');
g('st').style.background=j.blocked?'#da3633':(C[j.state]||'#6e7681');
g('t').textContent=j.treasures;g('d').textContent=j.decoys;
g('fill').style.width=(100*j.treasures/j.target)+'%';
g('prog').textContent=j.treasures+' of '+j.target+' treasures   |   '+j.fa+' false alarms';
var s=g('see');
if(j.label=='X (treasure)'){s.textContent='X  '+(100*j.conf).toFixed(0)+'%';s.style.background='#2ea043';s.style.color='#fff'}
else if(j.label=='decoy'){s.textContent='decoy  '+(100*j.conf).toFixed(0)+'%';s.style.background='#d29922';s.style.color='#000'}
else{s.textContent='nothing';s.style.background='#21262d';s.style.color='#8b949e'}
g('cm').textContent=j.cm<0?'clear':j.cm.toFixed(0)+' cm';
g('ms').textContent=j.ms+' ms';g('up').textContent=j.up+' s';
g('done').style.display=j.state=='DONE'?'block':'none';wasDone=j.state=='DONE';
g('slp').textContent=(wasDone&&j.sl>=0)?'Robot goes to sleep in '+j.sl+' s. Press RESET to run again.':'';
g('live').style.opacity=1;okN++;lastOk=Date.now();rt=lastOk-t0;rg=j.gap;rs=j.srv;rc=j.sta;
}catch(e){g('live').style.opacity=0.15;failN++;if(wasDone)g('slp').textContent='Robot is asleep. Press RESET to run again.'}
clearTimeout(to);busy=false}
setInterval(u,250);u();
document.addEventListener('visibilitychange',function(){if(!document.hidden)u()});
</script></body></html>)HTML";

volatile uint32_t loopGapMax = 0;   // longest pause between two runs of loop() since the last status reply
uint32_t servedCount = 0;

void sendStatus(WiFiClient& c) {
  const char* names[] = {"nothing", "X (treasure)", "decoy"};
  char buf[440];
  int n = snprintf(buf, sizeof(buf),
    "{\"state\":\"%s\",\"blocked\":%s,\"treasures\":%d,\"target\":%d,\"decoys\":%d,\"fa\":%d,\"cm\":%.1f,\"label\":\"%s\",\"conf\":%.2f,\"ms\":%u,\"up\":%lu,\"gap\":%u,\"srv\":%u,\"sta\":%d,\"sl\":%ld}",
    STATE_NAME[state], blocked ? "true" : "false", (int)treasures, MISSION_TARGET, (int)decoys, (int)falseAlarms,
    (float)sonarCm, names[lastDet.label], (float)lastDet.conf, (unsigned)lastDet.inferMs, (unsigned long)(millis() / 1000),
    (unsigned)loopGapMax, (unsigned)(++servedCount), (int)WiFi.softAPgetStationNum(), (long)sleepInS);
  loopGapMax = 0;
  c.printf("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-store\r\nConnection: close\r\nContent-Length: %d\r\n\r\n", n);
  c.write((const uint8_t*)buf, n);
}

void sendPage(WiFiClient& c) {
  size_t n = strlen(PAGE);
  c.printf("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nCache-Control: no-store\r\nConnection: close\r\nContent-Length: %u\r\n\r\n", (unsigned)n);
  c.write((const uint8_t*)PAGE, n);
}

const int MAX_CONNS = 6;
struct Conn {
  WiFiClient c;
  bool used = false;
  unsigned long since = 0;
  char line[96];        // the first line of the request, e.g. "GET /status?t=123 HTTP/1.1"
  uint8_t len = 0;
  bool lineDone = false;
  uint8_t endRun = 0;   // counts the "\r\n\r\n" that ends the request headers
};
Conn conns[MAX_CONNS];

void serviceWeb() {
  for (;;) {                                   // take every waiting connection, never just one
    WiFiClient n = web.accept();
    if (!n) break;
    int slot = -1;
    for (int i = 0; i < MAX_CONNS; i++) if (!conns[i].used) { slot = i; break; }
    if (slot < 0) { n.stop(); break; }
    Conn& k = conns[slot];
    k.c = n; k.used = true; k.since = millis(); k.len = 0; k.lineDone = false; k.endRun = 0;
  }
  for (int i = 0; i < MAX_CONNS; i++) {
    Conn& k = conns[i];
    if (!k.used) continue;
    bool complete = false;
    while (k.c.available() && !complete) {
      char ch = (char)k.c.read();
      if (!k.lineDone) {
        if (ch == '\n') k.lineDone = true;
        else if (k.len < sizeof(k.line) - 1) k.line[k.len++] = ch;
      }
      if (ch == '\r' || ch == '\n') { if (++k.endRun >= 4) complete = true; } else k.endRun = 0;
    }
    if (complete) {
      k.line[k.len] = 0;
      if (strncmp(k.line, "GET /status", 11) == 0) sendStatus(k.c);
      else if (strncmp(k.line, "GET / ", 6) == 0 || strncmp(k.line, "GET /?", 6) == 0) sendPage(k.c);
      else k.c.print("HTTP/1.1 404 Not Found\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
      k.c.stop(); k.used = false;
    } else if (!k.c.connected() || millis() - k.since > 2000) {   // silent or gone: drop it, do not wait
      k.c.stop(); k.used = false;
    }
  }
}
#endif

// ---------------- Start-up ----------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nRoboQuest mission v5");
  gpio_deep_sleep_hold_dis();          // release the pins that were held low during deep sleep
  gpio_hold_dis(GPIO_NUM_2); gpio_hold_dis(GPIO_NUM_12); gpio_hold_dis(GPIO_NUM_32);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  ledcAttachChannel(PIN_BUZZER, 2000, 10, 0);
  ledcWriteTone(PIN_BUZZER, 0);
  PCA9685_Setup();

#if ENABLE_LEDS
  strip.begin();
  strip.setBrightness(20);   // a touch dimmer = less LED current; raise to 30-40 if you want punchier LEDs in the demo
  leds(0, 0, 120);   // blue: booting
#endif

  cameraOk = cameraSetup();
  Serial.println(cameraOk ? "Camera ready" : "CAMERA FAILED - driving without vision");

#if ENABLE_WIFI
  WiFi.softAP("RoboQuest", "treasure123");
  WiFi.setTxPower(WIFI_POWER_13dBm);   // was 8.5 dBm (the weakest); a stronger signal loses fewer packets
  web.begin();
  web.setNoDelay(true);
#endif

  detQ = xQueueCreate(1, sizeof(Detection));
  delay(3000);
  tone_(2000, 150);
  if (!cameraOk) { delay(150); tone_(500, 400); }

  xTaskCreatePinnedToCore(visionTask,  "vision",  16384, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(controlTask, "control", 4096,  nullptr, 3, nullptr, 1);
}

void loop() {
#if ENABLE_SLEEP
  if (sleepRequested) goToSleep();
#endif
#if ENABLE_WIFI
  static unsigned long lastLoopMs = 0;
  unsigned long nowMs = millis();
  if (lastLoopMs && nowMs - lastLoopMs > loopGapMax) loopGapMax = nowMs - lastLoopMs;
  lastLoopMs = nowMs;
  serviceWeb();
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