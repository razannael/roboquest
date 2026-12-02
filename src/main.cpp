// RoboQuest mission v2: slower line following + reliable obstacle stop.
#include <Arduino.h>
#include <Wire.h>
#include "Freenove_4WD_Car_For_ESP32.h"

extern PCA9685 pca9685;  // motor driver object created in the Freenove file
// Motor driver channels on the PCA9685 chip (same values as in Freenove's code)
const int PIN_MOTOR_M1_IN1 = 15;
const int PIN_MOTOR_M1_IN2 = 14;
const int PIN_MOTOR_M2_IN1 = 9;
const int PIN_MOTOR_M2_IN2 = 8;
const int PIN_MOTOR_M3_IN1 = 12;
const int PIN_MOTOR_M3_IN2 = 13;
const int PIN_MOTOR_M4_IN1 = 10;
const int PIN_MOTOR_M4_IN2 = 11;

const uint8_t ADDR_TRACKER = 0x20;
const int PIN_TRIG = 12;
const int PIN_ECHO = 15;
const int PIN_BUZZER = 2;

// Speeds, out of 4095. If the car hums but does not move, raise SPEED_FWD by 100.
const int SPEED_FWD = 1100;
const int TURN_FAST = 2400;
const int TURN_BACK = 1500;
const unsigned long LOST_TIMEOUT_MS = 1000;

const float STOP_CM = 25.0;       // stop after two readings closer than this
const float EMERGENCY_CM = 12.0;  // stop at once on a single reading closer than this
const float CLEAR_CM = 32.0;      // path counts as clear beyond this

enum Dir { STRAIGHT, LEFT, RIGHT };
Dir lastDir = STRAIGHT;
unsigned long lastSeenMs = 0, lastSonarMs = 0, lastPrintMs = 0;
bool blocked = false;
int nearCount = 0, clearCount = 0;
float lastCm = -1;

int readTracker() {
  if (Wire.requestFrom(ADDR_TRACKER, (uint8_t)1) != 1) return -1;
  return Wire.read() & 0x07;
}

// Distance in cm, or -1 if no echo within about 3 m
float readSonarCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, 20000);
  if (us == 0) return -1;
  return us * 0.0343f / 2.0f;
}

void beep(int ms) {
  ledcWriteTone(PIN_BUZZER, 2000);
  delay(ms);
  ledcWriteTone(PIN_BUZZER, 0);
}

// One motor: speed from -4095 to 4095, positive = forward
void setMotor(int in1, int in2, int speed, int direction) {
  speed = constrain(speed, -4095, 4095) * direction;
  if (speed > 0)      { pca9685.setChannelPulseWidth(in1, speed);  pca9685.setChannelPulseWidth(in2, 0); }
  else if (speed < 0) { pca9685.setChannelPulseWidth(in1, 0);      pca9685.setChannelPulseWidth(in2, -speed); }
  else                { pca9685.setChannelPulseWidth(in1, 0);      pca9685.setChannelPulseWidth(in2, 0); }
}

// Left pair and right pair of wheels
void drive(int left, int right) {
  setMotor(PIN_MOTOR_M1_IN1, PIN_MOTOR_M1_IN2, left,  MOTOR_1_DIRECTION);
  setMotor(PIN_MOTOR_M2_IN1, PIN_MOTOR_M2_IN2, left,  MOTOR_2_DIRECTION);
  setMotor(PIN_MOTOR_M3_IN1, PIN_MOTOR_M3_IN2, right, MOTOR_3_DIRECTION);
  setMotor(PIN_MOTOR_M4_IN1, PIN_MOTOR_M4_IN2, right, MOTOR_4_DIRECTION);
}

void steer(Dir d) {
  if (d == LEFT)       drive(-TURN_BACK, TURN_FAST);
  else if (d == RIGHT) drive(TURN_FAST, -TURN_BACK);
  else                 drive(SPEED_FWD, SPEED_FWD);
}

void updateObstacle() {
  if (millis() - lastSonarMs < 50) return;
  lastSonarMs = millis();
  lastCm = readSonarCm();

  bool valid = lastCm > 0;
  if (valid && lastCm < STOP_CM) nearCount++; else nearCount = 0;
  if (!valid || lastCm > CLEAR_CM) clearCount++; else clearCount = 0;

  bool emergency = valid && lastCm < EMERGENCY_CM;
  if (!blocked && (nearCount >= 2 || emergency)) {
    blocked = true;
    drive(0, 0);
    beep(80); delay(80); beep(80);
    clearCount = 0;
  } else if (blocked && clearCount >= 8) {
    blocked = false;
    lastSeenMs = millis();
    beep(40);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  ledcAttachChannel(PIN_BUZZER, 2000, 10, 0);
  ledcWriteTone(PIN_BUZZER, 0);
  PCA9685_Setup();
  Serial.println("\nRoboQuest mission v2 - starting in 3 s");
  delay(3000);
  beep(150);
  lastSeenMs = millis();
}

void loop() {
  updateObstacle();
  const char* action;

  if (blocked) {
    drive(0, 0);
    action = "BLOCKED";
  } else {
    int t = readTracker();
    if (t < 0 || t == 7) {
      drive(0, 0);
      action = "STOP";
    } else if (t == 2 || t == 5) {
      lastDir = STRAIGHT; lastSeenMs = millis();
      steer(STRAIGHT);
      action = "forward";
    } else if (t == 1 || t == 3) {
      lastDir = LEFT; lastSeenMs = millis();
      steer(LEFT);
      action = "left";
    } else if (t == 4 || t == 6) {
      lastDir = RIGHT; lastSeenMs = millis();
      steer(RIGHT);
      action = "right";
    } else if (millis() - lastSeenMs < LOST_TIMEOUT_MS) {
      steer(lastDir);
      action = "searching";
    } else {
      drive(0, 0);
      action = "LOST";
    }
  }

  if (millis() - lastPrintMs > 250) {
    lastPrintMs = millis();
    Serial.printf("%s  sonar: %.1f cm\n", action, lastCm);
  }
  delay(10);
}