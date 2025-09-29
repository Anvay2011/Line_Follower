#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <Preferences.h>

// --- Motor pins ---
#define LF 14
#define LB 27
#define RF 13
#define RB 12

// --- Sensors ---
#define NUM_SENSORS 8
int seconds = 10;
int start_count = 0;
int L4 = 26;
int L3 = 25;
int L2 = 33;
int L1 = 32;
int R1 = 35;
int R2 = 34;
int R3 = 15;
int R4 = 2;
int l4;
int l3;
int l2;
int l1;
int r1;
int r2;
int r3;
int r4;
int sensorPins[NUM_SENSORS] = {L4, L3, L2, L1, R1, R2, R3, R4};
int sensorValues[NUM_SENSORS];

// --- IMU ---
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28);
float targetYaw = 0.0;

// --- NVS ---
Preferences prefs;
#define MAX_PATH 500
int pathInstr[MAX_PATH];
int pathLen = 0;

// --- State ---
bool started = false; // ensures we only do the startup search once

// --- Missing variables (added) ---
int value = 0;
bool executed = false;
unsigned long startTime = 0;

// --- Helpers ---
void readSensors() {
  l4 = !digitalRead(sensorPins[0]);
  l3 = !digitalRead(sensorPins[1]);
  l2 = !digitalRead(sensorPins[2]);
  l1 = !digitalRead(sensorPins[3]);
  r1 = !digitalRead(sensorPins[4]);
  r2 = !digitalRead(sensorPins[5]);
  r3 = !digitalRead(sensorPins[6]);
  r4 = !digitalRead(sensorPins[7]);
}

float getYaw() {
  sensors_event_t event;
  bno.getEvent(&event);
  return event.orientation.x; // heading (0–360)
}

float wrapAngle(float angle) {
  if (angle > 180) angle -= 360;
  if (angle < -180) angle += 360;
  return angle;
}

// --- Motor helpers (added missing ones) ---
void stopMotors() {
  digitalWrite(LF, LOW);
  digitalWrite(LB, LOW);
  digitalWrite(RF, LOW);
  digitalWrite(RB, LOW);
}

void spinRight() {
  digitalWrite(LF, HIGH); digitalWrite(LB, LOW);
  digitalWrite(RF, LOW);  digitalWrite(RB, HIGH);
}

void spinLeft() {
  digitalWrite(LF, LOW);  digitalWrite(LB, HIGH);
  digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
}

// --- Proportional gyro straight driving ---
void driveStraightGyro() {
  float yaw = getYaw();
  float error = wrapAngle(targetYaw - yaw);
  float Kp = 1.0;
  float correction = Kp * error;

  if (correction > 5) {
    // steer right
    digitalWrite(LF, HIGH); digitalWrite(LB, LOW);
    digitalWrite(RF, LOW);  digitalWrite(RB, LOW);
  } else if (correction < -5) {
    // steer left
    digitalWrite(LF, LOW);  digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
  } else {
    // go straight
    digitalWrite(LF, HIGH); digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
  }
}

// --- Turn Functions ---
void turnRightGyro90() {
  float startYaw = getYaw();
  float target = startYaw + 90;
  if (target >= 360) target -= 360;

  Serial.println("Turning RIGHT 90");
  int turnCount = 0;
  while (true) {
    float yaw = getYaw();
    float error = wrapAngle(target - yaw);
    spinRight();
    if (abs(error) < 3) break;
    if (++turnCount > 2000) break;
  }
  stopMotors();
  targetYaw = target;
}

void turnLeftGyro90() {
  float startYaw = getYaw();
  float target = startYaw - 90;
  if (target < 0) target += 360;

  Serial.println("Turning LEFT 90");
  int turnCount = 0;
  while (true) {
    float yaw = getYaw();
    float error = wrapAngle(target - yaw);
    spinLeft();
    if (abs(error) < 3) break;
    if (++turnCount > 2000) break;
  }
  stopMotors();
  targetYaw = target;
}

void turnUturnGyro180() {
  float startYaw = getYaw();
  float target = startYaw + 180;
  if (target >= 360) target -= 360;

  Serial.println("U-TURN 180");
  int turnCount = 0;
  while (true) {
    float yaw = getYaw();
    float error = wrapAngle(target - yaw);
    spinRight();
    if (abs(error) < 3) break;
    if (++turnCount > 4000) break;
  }
  stopMotors();
  targetYaw = target;
}

// --- Startup search for line ---
void startupSearch() {
  Serial.println("Start: searching for line...");
  while (true) {
    readSensors();
    if (l3 || l4 || r3 || r4) {
      Serial.println("Line found, starting normal logic");
      stopMotors();
      delay(200);
      started = true;
      return;
    }
    driveStraightGyro();
  }
}

// --- Setup ---
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  pinMode(LF, OUTPUT); pinMode(LB, OUTPUT);
  pinMode(RF, OUTPUT); pinMode(RB, OUTPUT);
  for (int i = 0; i < NUM_SENSORS; i++) {
    pinMode(sensorPins[i], INPUT);
  }
  if (!bno.begin()) {
    Serial.println("BNO055 not detected!");
    while (1);
  }
  bno.setExtCrystalUse(true);
  delay(1000);
  targetYaw = getYaw();

  prefs.begin("meshbot", false);
  Serial.println("=== DRY RUN MODE ONLY ===");
  startTime = millis(); // initialize startTime
}

// --- Loop ---
void loop() {
  r4 = !digitalRead(R4);
  r3 = !digitalRead(R3);
  r2 = !digitalRead(R2);
  r1 = !digitalRead(R1);
  l4 = !digitalRead(L4);
  l3 = !digitalRead(L3);
  l2 = !digitalRead(L2);
  l1 = !digitalRead(L1);

  /*if (start_count == 0) {
    while (true) {
      // Update sensor values inside the loop
      r4 = !digitalRead(R4);
      r3 = !digitalRead(R3);
      r2 = !digitalRead(R2);
      r1 = !digitalRead(R1);
      l4 = !digitalRead(L4);
      l3 = !digitalRead(L3);
      l2 = !digitalRead(L2);
      l1 = !digitalRead(L1);

      if (r3 == 0 && r4 == 0) {
        value = 1;
        Serial.println("right");
        break;
      } else if (l3 == 0 && l4 == 0) {
        value = 2;
        Serial.println("left");
        break;
      } else if (l3 == 0 || l2 == 0 || l4 == 0) { // normal left lf
        digitalWrite(LF, LOW);
        digitalWrite(LB, LOW);
        digitalWrite(RF, HIGH);
        digitalWrite(RB, LOW);
      } else if (r3 == 0 || r2 == 0 || r4 == 0) { // normal right lf
        digitalWrite(LF, HIGH);
        digitalWrite(LB, LOW);
        digitalWrite(RF, LOW);
        digitalWrite(RB, LOW);
      } else if (r3 == 1 && r2 == 1 && r4 == 1 &&
                 r1 == 1 && l3 == 1 && l2 == 1 &&
                 l1 == 1 && l4 == 1) { // go straight
        digitalWrite(LF, HIGH);
        digitalWrite(LB, LOW);
        digitalWrite(RF, HIGH);
        digitalWrite(RB, LOW);
      }
    }
    Serial.println("Straight");
    digitalWrite(LF, HIGH);
    digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH);
    digitalWrite(RB, LOW);
    delay(300);
    if (value == 1) {
      turnRightGyro90();
      value = 0;
    } else if (value == 2) {
      turnLeftGyro90();
      value = 0;
    }
    start_count = 1;
  } else*/ if (r4 == 0 && r3 == 0 && l3 == 0 && l4 == 0) { // stopping 
    driveStraightGyro();
    delay(200);
    if (r4 == 0 && r3 == 0 && l3 == 0 && l4 == 0) {
      digitalWrite(LF, LOW);
      digitalWrite(LB, LOW);
      digitalWrite(RF, LOW);
      digitalWrite(RB, LOW);
      if (!executed && millis() - startTime >= (seconds * 1000)) {
        executed = true;
      }
      delay(6000);
    }
  } else if (r4 == 1 && (l4 == 0 || l3 == 0)) { // left turn 
    driveStraightGyro();
    delay(400);
    turnLeftGyro90();
  } else if (l4 == 1 && (r4 == 0 || r3 == 0)) { // right turn
    driveStraightGyro();
    delay(400);
    r4 = !digitalRead(R4);
    r3 = !digitalRead(R3);
    r2 = !digitalRead(R2);
    r1 = !digitalRead(R1);
    l4 = !digitalRead(L4);
    l3 = !digitalRead(L3);
    l2 = !digitalRead(L2);
    l1 = !digitalRead(L1);
    if (r2 == 1 && r1 == 1 && l1 == 1 && l2 == 1) { // checking for straight
      turnRightGyro90();
    } else if (r1 == 0 || r2 == 0 || l2 == 0 || l1 == 0) {
      // continue;
    }
  } else if (r4 == 1 && r3 == 1 && r2 == 1 && r1 == 1 &&
             l4 == 1 && l3 == 1 && l2 == 1 && l1 == 1) {
    turnUturnGyro180();
  } else { // go straight
    driveStraightGyro();
  }
}
