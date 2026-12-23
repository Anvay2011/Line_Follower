#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

// --- Motor pins ---
#define LF 14
#define LB 27
#define RF 13
#define RB 12

// --- IMU ---
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28); // use 0x29 if ADR tied high

// --- Control ---
float targetYaw = 90;
float Kp = 1; // proportional gain

// ---------------- Motor Helpers ----------------
void stopMotors() {
  digitalWrite(LF, LOW); digitalWrite(LB, LOW);
  digitalWrite(RF, LOW); digitalWrite(RB, LOW);
}

void driveMotors(int left, int right) {
  // Basic on/off motor control
  if (left > 0) { digitalWrite(LF, HIGH); digitalWrite(LB, LOW); }
  else if (left < 0) { digitalWrite(LF, LOW); digitalWrite(LB, HIGH); }
  else { digitalWrite(LF, LOW); digitalWrite(LB, LOW); }

  if (right > 0) { digitalWrite(RF, HIGH); digitalWrite(RB, LOW); }
  else if (right < 0) { digitalWrite(RF, LOW); digitalWrite(RB, HIGH); }
  else { digitalWrite(RF, LOW); digitalWrite(RB, LOW); }
}

// ---------------- IMU Helpers ----------------
float getYaw() {
  sensors_event_t event;
  bno.getEvent(&event);
  return event.orientation.x; // heading (0-360)
}

float wrapAngle(float angle) {
  if (angle > 180) angle -= 360;
  if (angle < -180) angle += 360;
  return angle;
}

// ---------------- Proportional Straight Driving ----------------
void driveStraightGyro() {
  float yaw = getYaw();
  float error = wrapAngle(targetYaw - yaw);
  float correction = Kp * error;

  if (correction > 5) {
    // steer right
    driveMotors(1, 0);
  } else if (correction < -5) {
    // steer left
    driveMotors(0, 1);
  } else {
    // go straight
    driveMotors(1, 1);
  }
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22); // SDA=21, SCL=22

  pinMode(LF, OUTPUT); pinMode(LB, OUTPUT);
  pinMode(RF, OUTPUT); pinMode(RB, OUTPUT);

  if (!bno.begin()) {
    Serial.println("BNO055 not detected. Check wiring!");
    while (1);
  }

  bno.setExtCrystalUse(true);
  delay(1000);
  targetYaw = getYaw();
  Serial.println("BNO055 ready, straight driving with proportional control");
}

// ---------------- Loop ----------------
void loop() {
  driveStraightGyro();
}
