#include <Arduino.h>
#include "BluetoothSerial.h"
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <vector>
#include <Preferences.h>   // NVS storage

BluetoothSerial SerialBT;
std::vector<String> myList;   // path storage
Preferences prefs;

Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28);

// --- Motor pins ---
#define lf 14
#define lb 27
#define rf 13
#define rb 12
String shortestPath = "";  
int pathIndex = 0;
// --- Sensors ---
#define NUM_SENSORS 8
int L4 = 26, L3 = 25, L2 = 33, L1 = 32;
int R1 = 35, R2 = 34, R3 = 15, R4 = 2;
int run = 0;
int sensorPins[NUM_SENSORS] = {L4, L3, L2, L1, R1, R2, R3, R4};
int sensorValues[NUM_SENSORS];
int l4, l3, l2, l1, r1, r2, r3, r4;

// --- PID Params ---
int baseSpeed = 160;
int maxSpeed = 160;
float Kp = 500.0;

// --- Utils ---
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

void stopMotors() {
  analogWrite(lf, 0); analogWrite(lb, 0);
  analogWrite(rf, 0); analogWrite(rb, 0);
}

// === Simplification Logic ===
String simplifyPath(String path) {
  bool changed = true;
  while (changed) {
    changed = false;

    if (path.indexOf("LUL") != -1) {
      path.replace("LUL", "S");
      changed = true;
    }
    else if (path.indexOf("RUR") != -1) {
      path.replace("RUR", "S");
      changed = true;
    }
    else if (path.indexOf("LUR") != -1) {
      path.replace("LUR", "U");
      changed = true;
    }
    else if (path.indexOf("RUL") != -1) {
      path.replace("RUL", "U");
      changed = true;
    }
    else if (path.indexOf("LUS") != -1) {
      path.replace("LUS", "R");
      changed = true;
    }
    else if (path.indexOf("SUL") != -1) {
      path.replace("SUL", "R");
      changed = true;
    }
    else if (path.indexOf("RUS") != -1) {
      path.replace("RUS", "L");
      changed = true;
    }
    else if (path.indexOf("SUR") != -1) {
      path.replace("SUR", "L");
      changed = true;
    }
    else if (path.indexOf("SUS") != -1) {
      path.replace("SUS", "U");
      changed = true;
    }
  }
  return path;
}

// === NVS ===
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
  SerialBT.println("🗑️ Cleared NVS data.");
}
void lineFollowP() {
  int position = 0;
  int activeCount = 0;

  for (int i = 0; i < 8; i++) {
    sensorValues[i] = digitalRead(sensorPins[i]); // 0 = line, 1 = no line
    if (sensorValues[i] == 0) {                   // detect line
      position += i * 1000;   // weighted position
      activeCount++;
    }
  }

  if (activeCount == 0) {
    // Lost line → crawl forward
    analogWrite(lf, 80);
    analogWrite(rf, 80);
  } else {
    int avgPos = position / activeCount;
    int center = ((8 - 1) * 1000) / 2;  // = 3500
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
    analogWrite(lb, 0); analogWrite(rb, 0);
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
void updateSensors() {
  r4 = !digitalRead(R4);
  r3 = !digitalRead(R3);
  r2 = !digitalRead(R2);
  r1 = !digitalRead(R1);
  l4 = !digitalRead(L4);
  l3 = !digitalRead(L3);
  l2 = !digitalRead(L2);
  l1 = !digitalRead(L1);
}

void setup() {
  Serial.begin(115200);

  // Motor pins
  pinMode(lf, OUTPUT); pinMode(lb, OUTPUT);
  pinMode(rf, OUTPUT); pinMode(rb, OUTPUT);

  // Sensors
  for (int i = 0; i < NUM_SENSORS; i++) pinMode(sensorPins[i], INPUT);

  // Bluetooth
  SerialBT.begin("ESP32_BT_B");
  Serial.println("Bluetooth Ready!");
  SerialBT.println("Bluetooth Ready!");

  // === Check if path already exists ===
  String storedPath = readPathFromNVS();
  if (storedPath != "") {
    Serial.println("📂 Found stored path in NVS.");
    SerialBT.println("📂 Found stored path in NVS.");
    Serial.println("Waiting for Bluetooth client...");
    SerialBT.println("Waiting for Bluetooth client...");

    while (!SerialBT.hasClient()) delay(200);

    Serial.println("📤 Sending shortest path...");
    SerialBT.println("📤 Sending shortest path...");
    SerialBT.println("Shortest Path: " + storedPath);
    shortestPath = storedPath;
    run = 1;


    clearNVS();

  }

  // === If no path, do Dry Run ===
  Serial.println("🚗 No stored path. Waiting for BT before Dry Run...");
  SerialBT.println("🚗 No stored path. Waiting for BT before Dry Run...");
  while (!SerialBT.hasClient()) delay(200);

  // Init IMU after BT connected
  if (!bno.begin()) {
    Serial.println("BNO055 not detected. Check wiring!");
    SerialBT.println("BNO055 not detected. Check wiring!");
    while (1);
  }
  bno.setExtCrystalUse(true);
  delay(1000); // wait 1s for gyro

  Serial.println("BNO055 ready, starting line following...");
  SerialBT.println("BNO055 ready, starting line following...");
}

void loop() {
  // === Example: End Detection ===
  if(run == 0){
    updateSensors();
  if (r3 == 0 && r4 == 0 && l3 == 0 && l4 == 0 && r2 == 0 && r1 == 0 && l2 == 0 && l1 == 0) {
    analogWrite(lf, 160);
    analogWrite(lb , 0);
    analogWrite(rf, 160);
    analogWrite(rb, 0);
    delay(600);

    updateSensors();

    if (r3 == 0 && r4 == 0 && l3 == 0 && l4 == 0 && r2 == 0 && r1 == 0 && l2 == 0 && l1 == 0) {
      analogWrite(lf, 0);
      analogWrite(lb , 0);
      analogWrite(rf, 0);
      analogWrite(rb, 0);
      Serial.println("🏁 End reached!");
    SerialBT.println("🏁 End reached!");

    // Build raw path
    String rawPath = "";
    for (auto &s : myList) rawPath += s;

    Serial.println("Raw Path: " + rawPath);
    SerialBT.println("Raw Path: " + rawPath);

    // Simplify step-by-step
    String shortest = simplifyPath(rawPath);

    // Store shortest path in NVS
    prefs.begin("storage", false);
    prefs.putString("path", shortest);
    prefs.end();

    Serial.println("✅ Shortest Path stored: " + shortest);
    SerialBT.println("✅ Shortest Path stored: " + shortest);

    while (1); // stop
      // stop here
    } else {analogWrite(lf, 160);
    analogWrite(lb , 0);
    analogWrite(rf, 160);
    analogWrite(rb, 0);
    delay(400);
      float startYaw = getYaw();
      float target = startYaw - 90;
      if (target < 0) target += 360;
      while (true) {
        updateSensors();
        if (l3 == 0) break;
        analogWrite(lf, 0);
        analogWrite(lb, 160);
        analogWrite(rf, 160);
        analogWrite(rb, 0);
      }

      while (true) {
        updateSensors();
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
    delay(1000);

    while (true) {
      updateSensors();
      if (l3 == 0) break;
      analogWrite(lf, 0);
      analogWrite(lb, 160);
      analogWrite(rf, 160);
      analogWrite(rb, 0);
    }

    while (true) {
      updateSensors();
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

    updateSensors();

    if (r3 == 1 && r4 == 1 && l3 == 1 && l4 == 1 && r2 == 1 && r1 == 1 && l2 == 1 && l1 == 1) {
      analogWrite(lf, 160);
    analogWrite(lb , 0);
    analogWrite(rf, 160);
    analogWrite(rb, 0);
    delay(400);
      float target = startYaw + 80;
      if (target < 0) target -= 360;
      while (true) {
        updateSensors();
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
      updateSensors();
      if (r1 == 0) break;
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
    lineFollowP();
  }}
  else if(run == 1){
    if (pathIndex >= shortestPath.length()) {
    lineFollowP();

    if (l1 == 0 && l2 == 0 && l3 == 0 && l4 == 0 &&
        r1 == 0 && r2 == 0 && r3 == 0 && r4 == 0) {
          analogWrite(lf, 255);
      analogWrite(lb, 0);
      analogWrite(rf, 255);
      analogWrite(rb, 0);
      delay(300);
      run = 0;
      stopMotors();
      Serial.println("✅ End zone reached (all sensors = 0). Stopping.");
      while (1);
    }
  }

  updateSensors();

  // ---- Junction check (line at L3/L4/R3/R4 == 0) ----
  if (l3 == 0 || l4 == 0 || r3 == 0 || r4 == 0) {
    char move = shortestPath[pathIndex++];
    Serial.print("Junction! Next move = ");
    Serial.println(move);

    if (move == 'L') {
      Serial.println("Turning LEFT");
      analogWrite(lf, 160);
    analogWrite(lb , 0);
    analogWrite(rf, 160);
    analogWrite(rb, 0);
    delay(1000);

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
    }
    else if (move == 'R') {
      Serial.println("Turning RIGHT");
      analogWrite(lf, 160);
      analogWrite(lb, 0);
      analogWrite(rf, 160);
      analogWrite(rb, 0);
      delay(1000);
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
    }
    else if (move == 'S') {
      Serial.println("Going STRAIGHT");
      analogWrite(lf, 160);
      analogWrite(lb, 0);
      analogWrite(rf, 160);
      analogWrite(rb, 0);
      delay(600); // cross junction
    }
    else if (move == 'U') {
      Serial.println("U-TURN");
      analogWrite(lf, 0);
      analogWrite(lb, 160);
      analogWrite(rf, 160);
      analogWrite(rb, 0);
      delay(900);
      while (true) {
      r4 = !digitalRead(R4);
      r3 = !digitalRead(R3);
      r2 = !digitalRead(R2);
      r1 = !digitalRead(R1);
      l4 = !digitalRead(L4);
      l3 = !digitalRead(L3);
      l2 = !digitalRead(L2);
      l1 = !digitalRead(L1);
      if (r1 == 0) break;
      analogWrite(lf, 0);
      analogWrite(lb, 160);
      analogWrite(rf, 160);
      analogWrite(rb, 0);
    }
    analogWrite(lf, 0);
    analogWrite(lb , 0);
    analogWrite(rf, 0);
    analogWrite(rb, 0);
    delay(100); // ~2x 1200
    }
  } else {
    // ---- Normal P Line Following ----
    lineFollowP();
  }
  }
}
