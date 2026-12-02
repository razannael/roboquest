// RoboQuest: line following (first version).
#include <Arduino.h>
#include <Wire.h>
#include "Freenove_4WD_Car_For_ESP32.h"

const uint8_t ADDR_TRACKER = 0x20;

const int SPEED_FWD = 1600;   // straight ahead (4095 is full power)
const int TURN_FAST = 3200;   // outer wheels during a turn
const int TURN_BACK = 2400;   // inner wheels run backward during a turn
const unsigned long LOST_TIMEOUT_MS = 800;  // how long to keep searching after losing the line

enum Dir { STRAIGHT, LEFT, RIGHT };
Dir lastDir = STRAIGHT;
unsigned long lastSeenMs = 0;
unsigned long lastPrintMs = 0;

// Returns the 3 sensor bits (bit0 = left, bit1 = middle, bit2 = right; 1 = dark), or -1 on error
int readTracker() {
  if (Wire.requestFrom(ADDR_TRACKER, (uint8_t)1) != 1) return -1;
  return Wire.read() & 0x07;
}

// Left pair and right pair of wheels; positive = forward
void drive(int left, int right) { Motor_Move(left, left, right, right); }

void steer(Dir d) {
  if (d == LEFT)       drive(-TURN_BACK, TURN_FAST);
  else if (d == RIGHT) drive(TURN_FAST, -TURN_BACK);
  else                 drive(SPEED_FWD, SPEED_FWD);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  PCA9685_Setup();  // stops motors, centres the head, starts I2C
  Serial.println("\nRoboQuest line following - starting in 3 s");
  delay(3000);
  lastSeenMs = millis();
}

void loop() {
  int t = readTracker();
  const char* action;

  if (t < 0 || t == 7) {             // sensor not answering, or all dark (car lifted / off the board)
    drive(0, 0);
    action = "STOP";
  } else if (t == 2 || t == 5) {     // line under the middle sensor
    lastDir = STRAIGHT; lastSeenMs = millis();
    steer(STRAIGHT);
    action = "forward";
  } else if (t == 1 || t == 3) {     // line is to the left
    lastDir = LEFT; lastSeenMs = millis();
    steer(LEFT);
    action = "left";
  } else if (t == 4 || t == 6) {     // line is to the right
    lastDir = RIGHT; lastSeenMs = millis();
    steer(RIGHT);
    action = "right";
  } else {                           // 0: no sensor sees the line
    if (millis() - lastSeenMs < LOST_TIMEOUT_MS) {
      steer(lastDir);                // keep going the way we were, to find it again
      action = "searching";
    } else {
      drive(0, 0);
      action = "LOST - stopped";
    }
  }

  if (millis() - lastPrintMs > 200) {
    lastPrintMs = millis();
    Serial.printf("L M R: %d %d %d  -> %s\n", t & 1, (t >> 1) & 1, (t >> 2) & 1, action);
  }
  delay(10);
}