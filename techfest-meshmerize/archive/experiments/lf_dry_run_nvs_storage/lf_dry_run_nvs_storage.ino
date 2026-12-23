#include <Arduino.h>
#include "BluetoothSerial.h"
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <vector>
#include <Preferences.h>   // NVS storage

BluetoothSerial SerialBT;
std::vector<String> myList;   // path storage
Preferences prefs;

unsigned long startTime;
bool executed = false;
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28);

// --- Control ---
float targetYaw = 0.0;
#define lf 14
#define lb 27
#define rf 13
#define rb 12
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

int l4, l3, l2, l1;
int r1, r2, r3, r4;

int sensorPins[NUM_SENSORS] = {L4, L3, L2, L1, R1, R2, R3, R4};
int sensorValues[NUM_SENSORS];

// --- PID Params ---
int baseSpeed = 160;
int maxSpeed = 255;
float Kp = 500.0;

// === NVS helpers ===
void storePathToNVS() {
  String path = "";
  for (auto &s : myList) {
    path += s + "->";
  }
  prefs.begin("storage", false);
  prefs.putString("path", path);
  prefs.end();
  Serial.println("✅ Path stored in NVS: " + path);
}

String readPathFromNVS() {
  prefs.begin("storage", true);
  String storedPath = prefs.getString("path", "");
  prefs.end();
  return storedPath;
}

void clearNVS() {
  prefs.begin("storage", false);
  prefs.clear();
  prefs.end();
  Serial.println("🗑️ Cleared NVS data.");
}

void stopMotors() {
  analogWrite(lf, 0); analogWrite(lb , 0);
  analogWrite(rf, 0); analogWrite(rb, 0);
}

float getYaw() {
  sensors_event_t event;
  bno.getEvent(&event);
  return event.orientation.x; 
}

float wrapAngle(float angle) {
  if (angle > 180) angle -= 360;
  if (angle < -180) angle += 360;
  return angle;
}

void setup() {
  Serial.begin(115200);

  // Motor pins
  pinMode(lf, OUTPUT);
  pinMode(lb, OUTPUT);
  pinMode(rf, OUTPUT);
  pinMode(rb, OUTPUT);

  for (int i = 0; i < NUM_SENSORS; i++) {
    pinMode(sensorPins[i], INPUT);
  }

  SerialBT.begin("ESP32_BT_B");
  Serial.println("Bluetooth Ready!");
  Serial.print("Waiting for BT client... ");
  while (!SerialBT.hasClient()) {
    delay(200);
  }
  Serial.println("Connected!");

  // Init IMU
  if (!bno.begin()) {
    Serial.println("BNO055 not detected. Check wiring!");
    while (1);
  }
  bno.setExtCrystalUse(true);
  delay(1000);   // wait 1 sec for gyro
  targetYaw = getYaw();
  Serial.print("BNO055 ready, yaw baseline: ");
  Serial.println(targetYaw);

  // === Check if path already exists ===
  String storedPath = readPathFromNVS();
  if (storedPath != "") {
    Serial.println("📂 Found stored path in NVS. Sending over BT...");
    SerialBT.println("Stored Path: " + storedPath);
    Serial.println("📤 Sent path: " + storedPath);

    // ✅ Delete after sending
    clearNVS();

    while (1); // stop, no line follow
  }

  Serial.println("🚗 First run: will do line following and save path.");
}

void loop() {
  // === your full line following logic ===
  r4 = !digitalRead(R4);
  r3 = !digitalRead(R3);
  r2 = !digitalRead(R2);
  r1 = !digitalRead(R1);
  l4 = !digitalRead(L4);
  l3 = !digitalRead(L3);
  l2 = !digitalRead(L2);
  l1 = !digitalRead(L1);

  if (r3 == 0 && r4 == 0 && l3 == 0 && l4 == 0 && r2 == 0 && r1 == 0 && l2 == 0 && l1 == 0) {
    analogWrite(lf, 160);
    analogWrite(lb , 0);
    analogWrite(rf, 160);
    analogWrite(rb, 0);
    delay(600);

    r4 = !digitalRead(R4);
    r3 = !digitalRead(R3);
    r2 = !digitalRead(R2);
    r1 = !digitalRead(R1);
    l4 = !digitalRead(L4);
    l3 = !digitalRead(L3);
    l2 = !digitalRead(L2);
    l1 = !digitalRead(L1);

    if (r3 == 0 && r4 == 0 && l3 == 0 && l4 == 0 && r2 == 0 && r1 == 0 && l2 == 0 && l1 == 0) {
      analogWrite(lf, 0);
      analogWrite(lb , 0);
      analogWrite(rf, 0);
      analogWrite(rb, 0);
      SerialBT.println("Done");
      myList.push_back("End");

      // ✅ Store path into NVS
      storePathToNVS();

      Serial.print("Path: ");
      for (auto &s : myList) {
        SerialBT.print(s);
        SerialBT.print(" -> ");
      }
      Serial.println();
      delay(100000); // stop here
    } else {analogWrite(lf, 160);
    analogWrite(lb , 0);
    analogWrite(rf, 160);
    analogWrite(rb, 0);
    delay(600);
      float startYaw = getYaw();
      float target = startYaw - 90;
      if (target < 0) target += 360;
      while (true) {
        r4 = !digitalRead(R4);
        r3 = !digitalRead(R3);
        r2 = !digitalRead(R2);
        r1 = !digitalRead(R1);
        l4 = !digitalRead(L4);
        l3 = !digitalRead(L3);
        l2 = !digitalRead(L2);
        l1 = !digitalRead(L1);
        if (l3 == 0) break;
        analogWrite(lf, 0);
        analogWrite(lb, 160);
        analogWrite(rf, 160);
        analogWrite(rb, 0);
      }

      while (true) {
        r4 = !digitalRead(R4);
        r3 = !digitalRead(R3);
        r2 = !digitalRead(R2);
        r1 = !digitalRead(R1);
        l4 = !digitalRead(L4);
        l3 = !digitalRead(L3);
        l2 = !digitalRead(L2);
        l1 = !digitalRead(L1);
        if (r2 == 0) break;
        analogWrite(lf, 0);
        analogWrite(lb, 160);
        analogWrite(rf, 160);
        analogWrite(rb, 0);
      }
      float end_yaw = getYaw();
      float error = wrapAngle(end_yaw - target);
      if (abs(error) <= 10) {
        myList.push_back("L"); 
        SerialBT.println("L");
      }
    }
    return;
  } 

  else if (r3 == 1 && r4 == 1 && l3 == 0 && l4 == 0) {
    float startYaw = getYaw();
    float target = startYaw - 90;
    if (target < 0) target += 360;
    analogWrite(lf, 160);
    analogWrite(lb , 0);
    analogWrite(rf, 160);
    analogWrite(rb, 0);
    delay(1200);

    while (true) {
      r4 = !digitalRead(R4);
      r3 = !digitalRead(R3);
      r2 = !digitalRead(R2);
      r1 = !digitalRead(R1);
      l4 = !digitalRead(L4);
      l3 = !digitalRead(L3);
      l2 = !digitalRead(L2);
      l1 = !digitalRead(L1);
      if (l3 == 0) break;
      analogWrite(lf, 0);
      analogWrite(lb, 160);
      analogWrite(rf, 160);
      analogWrite(rb, 0);
    }

    while (true) {
      r4 = !digitalRead(R4);
      r3 = !digitalRead(R3);
      r2 = !digitalRead(R2);
      r1 = !digitalRead(R1);
      l4 = !digitalRead(L4);
      l3 = !digitalRead(L3);
      l2 = !digitalRead(L2);
      l1 = !digitalRead(L1);
      if (r2 == 0) break;
      analogWrite(lf, 0);
      analogWrite(lb, 160);
      analogWrite(rf, 160);
      analogWrite(rb, 0);
    }
    float end_yaw = getYaw();
    float error = wrapAngle(end_yaw - target);
    if (abs(error) <= 10) {
      SerialBT.println("L");
      myList.push_back("L");
    }
    return;
  }  

  else if (r3 == 0 && r4 == 0 && l3 == 1 && l4 == 1) {
    float startYaw = getYaw();
    SerialBT.println("Checking Right");
    analogWrite(lf, 160);
    analogWrite(lb , 0);
    analogWrite(rf, 160);
    analogWrite(rb, 0);
    delay(600);

    r4 = !digitalRead(R4);
    r3 = !digitalRead(R3);
    r2 = !digitalRead(R2);
    r1 = !digitalRead(R1);
    l4 = !digitalRead(L4);
    l3 = !digitalRead(L3);
    l2 = !digitalRead(L2);
    l1 = !digitalRead(L1);

    if (r3 == 1 && r4 == 1 && l3 == 1 && l4 == 1 && r2 == 1 && r1 == 1 && l2 == 1 && l1 == 1) {
      analogWrite(lf, 160);
    analogWrite(lb , 0);
    analogWrite(rf, 160);
    analogWrite(rb, 0);
    delay(600);
      float target = startYaw + 80;
      if (target < 0) target -= 360;
      while (true) {
        r4 = !digitalRead(R4);
        r3 = !digitalRead(R3);
        r2 = !digitalRead(R2);
        r1 = !digitalRead(R1);
        l4 = !digitalRead(L4);
        l3 = !digitalRead(L3);
        l2 = !digitalRead(L2);
        l1 = !digitalRead(L1);
        if (l2 == 0) break;
        analogWrite(lf, 160);
        analogWrite(lb , 0);
        analogWrite(rf, 0);
        analogWrite(rb, 160);
      }
      float end_yaw = getYaw();
      float error = wrapAngle(end_yaw - target);
      if (abs(error) <= 10) {
        SerialBT.println("R");
        myList.push_back("R");
      } 
    } else {
      float target = startYaw ;
      if (target < 0) target -= 360;
      float end_yaw = getYaw();
      float error = wrapAngle(end_yaw - target);
      if (abs(error) <= 10) {
        SerialBT.println("S");
        myList.push_back("S");
      } 
      return;
    }
    return;
  } 

  else if (r3 == 1 && r4 == 1 && l3 == 1 && l4 == 1 && r2 == 1 && r1 == 1 && l2 == 1 && l1 == 1) {
    analogWrite(lf, 160);
    analogWrite(lb , 0);
    analogWrite(rf, 160);
    analogWrite(rb, 0);
    delay(900);
    float startYaw = getYaw();
    float target = startYaw - 185;
    if (target < 0) target += 360;
    while (true) {
      r4 = !digitalRead(R4);
      r3 = !digitalRead(R3);
      r2 = !digitalRead(R2);
      r1 = !digitalRead(R1);
      l4 = !digitalRead(L4);
      l3 = !digitalRead(L3);
      l2 = !digitalRead(L2);
      l1 = !digitalRead(L1);
      if (r2 == 0) break;
      analogWrite(lf, 0);
      analogWrite(lb, 160);
      analogWrite(rf, 160);
      analogWrite(rb, 0);
    }
    analogWrite(lf, 0);
    analogWrite(lb , 0);
    analogWrite(rf, 0);
    analogWrite(rb, 0);
    delay(100);
    float end_yaw = getYaw();
    float error = wrapAngle(end_yaw - target);
    if (abs(error) <= 10) {
      SerialBT.println("U");
      myList.push_back("U");
    } 
    return;
  }

  // === P CONTROLLER LINE FOLLOWING ===
  else {
    int position = 0;
    int activeCount = 0;

    for (int i = 0; i < NUM_SENSORS; i++) {
      sensorValues[i] = !digitalRead(sensorPins[i]); // 1 = line detected
      if (sensorValues[i] == 1) {
        position += i * 1000;   // weighted position
        activeCount++;
      }
    }

    if (activeCount == 0) {
      analogWrite(lf, 80);
      analogWrite(rf, 80);
    } else {
      int avgPos = position / activeCount;
      int center = ((NUM_SENSORS - 1) * 1000) / 2;  // 3500
      int error = avgPos - center;

      int correction = (int)(Kp * error / 1000.0);
      int leftSpeed = baseSpeed - correction;
      int rightSpeed = baseSpeed + correction;

      // Clamp
      if (leftSpeed > maxSpeed) leftSpeed = maxSpeed;
      if (rightSpeed > maxSpeed) rightSpeed = maxSpeed;
      if (leftSpeed < 0) leftSpeed = 0;
      if (rightSpeed < 0) rightSpeed = 0;

      // Forward only
      analogWrite(lb , 0);
      analogWrite(rb, 0);
      analogWrite(lf, leftSpeed);
      analogWrite(rf, rightSpeed);

      Serial.print("Error: ");
      Serial.print(error);
      Serial.print(" | L: ");
      Serial.print(leftSpeed);
      Serial.print(" | R: ");
      Serial.println(rightSpeed);
    }
  }
}
