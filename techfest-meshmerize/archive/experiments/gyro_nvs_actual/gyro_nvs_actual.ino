
#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>
#include <Preferences.h>

// --- Motor pins ---
#define LF 14
#define LB 27
#define RF 13
#define RB 12

// --- Sensors ---
#define NUM_SENSORS 8
const int sensorPins[NUM_SENSORS] = {26, 25, 33, 32, 35, 34, 15, 2};
// {L4, L3, L2, L1, R1, R2, R3, R4}
int l4, l3, l2, l1, r1, r2, r3, r4;

// --- IMU ---
MPU6050 imu;
float targetYaw = 0.0;
float currentYaw = 0.0;

// --- NVS ---
Preferences prefs;
#define MAX_PATH 500
int pathInstr[MAX_PATH];
int pathLen = 0;

// --- Helpers ---
void readSensors() {
  l4 = digitalRead(sensorPins[0]);
  l3 = digitalRead(sensorPins[1]);
  l2 = digitalRead(sensorPins[2]);
  l1 = digitalRead(sensorPins[3]);
  r1 = digitalRead(sensorPins[4]);
  r2 = digitalRead(sensorPins[5]);
  r3 = digitalRead(sensorPins[6]);
  r4 = digitalRead(sensorPins[7]);
}

void stopMotors() {
  digitalWrite(LF, LOW);
  digitalWrite(LB, LOW);
  digitalWrite(RF, LOW);
  digitalWrite(RB, LOW);
}

void driveStraight() {
  digitalWrite(LF, HIGH); digitalWrite(LB, LOW);
  digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
}

// --- Gyro Turns ---
void turnRightGyro90() {
  imu.update();
  float startYaw = imu.getAngleZ();
  float target = startYaw + 90;
  if (target > 180) target -= 360;

  while (true) {
    imu.update();
    currentYaw = imu.getAngleZ();
    digitalWrite(LF, HIGH); digitalWrite(LB, LOW);
    digitalWrite(RF, LOW);  digitalWrite(RB, HIGH);

    float error = target - currentYaw;
    if (error > 180) error -= 360;
    if (error < -180) error += 360;

    if (abs(error) < 3) break;
  }
  stopMotors();
  targetYaw = target;
}

void turnLeftGyro90() {
  imu.update();
  float startYaw = imu.getAngleZ();
  float target = startYaw - 90;
  if (target < -180) target += 360;

  while (true) {
    imu.update();
    currentYaw = imu.getAngleZ();
    digitalWrite(LF, LOW);  digitalWrite(LB, HIGH);
    digitalWrite(RF, HIGH); digitalWrite(RB, LOW);

    float error = target - currentYaw;
    if (error > 180) error -= 360;
    if (error < -180) error += 360;

    if (abs(error) < 3) break;
  }
  stopMotors();
  targetYaw = target;
}

// ---------------- Dry Run ----------------
void dryRunLoop() {
  readSensors();

  // --- Detect Finish ---
  if (l1==0 && r1==0) {
    stopMotors();
    Serial.println("=== FINISH: Saving Path ===");
    prefs.putBool("dryDone", true);
    prefs.putInt("pathLen", pathLen);
    prefs.putBytes("pathData", pathInstr, pathLen * sizeof(int));
    delay(10000);
  }

  // --- T-junction: both left and right available ---
  else if ((l3==0 || l4==0) && (r3==0 || r4==0)) {
    driveStraight(); delay(160);
    turnLeftGyro90();
    pathInstr[pathLen++] = 1; // log left
  }

  // --- Right junction ---
  else if (r3==0 || r4==0) {
    driveStraight(); delay(160);
    turnRightGyro90();
    pathInstr[pathLen++] = 2;
  }

  // --- Left junction ---
  else if (l3==0 || l4==0) {
    driveStraight(); delay(160);
    turnLeftGyro90();
    pathInstr[pathLen++] = 1;
  }

  // --- Default: go forward ---
  else {
    driveStraight();
    pathInstr[pathLen++] = 0;
  }
}

// ---------------- Actual Run ----------------
void actualRun() {
  int len = prefs.getInt("pathLen", 0);
  prefs.getBytes("pathData", pathInstr, len * sizeof(int));

  Serial.println("=== ACTUAL RUN START ===");
  for (int i = 0; i < len; i++) {
    int instr = pathInstr[i];
    if (instr == 0) {
      driveStraight(); delay(200);
    }
    else if (instr == 1) {
      driveStraight(); delay(160);
      turnLeftGyro90();
    }
    else if (instr == 2) {
      driveStraight(); delay(160);
      turnRightGyro90();
    }
    else if (instr == 3) {
      turnRightGyro90();
      turnRightGyro90();
    }
    stopMotors(); delay(50);
  }
  Serial.println("=== ACTUAL RUN DONE ===");
  prefs.clear();
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);
  Wire.begin();

  pinMode(LF, OUTPUT); pinMode(LB, OUTPUT);
  pinMode(RF, OUTPUT); pinMode(RB, OUTPUT);
  for (int i = 0; i < NUM_SENSORS; i++) pinMode(sensorPins[i], INPUT);

  imu.initialize();
  if (!imu.testConnection()) {
    Serial.println("IMU connection failed!");
    while (1);
  }
  delay(2000);
  imu.update();
  targetYaw = imu.getAngleZ();

  prefs.begin("meshbot", false);
  bool dryDone = prefs.getBool("dryDone", false);

  if (!dryDone) {
    Serial.println("=== DRY RUN MODE ===");
  } else {
    Serial.println("=== ACTUAL RUN MODE ===");
    actualRun();
  }
}

// ---------------- Loop ----------------
void loop() {
  bool dryDone = prefs.getBool("dryDone", false);
  if (!dryDone) dryRunLoop();
}
