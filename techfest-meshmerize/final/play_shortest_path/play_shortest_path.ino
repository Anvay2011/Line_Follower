#include <Arduino.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

// ---------------- CONFIG ----------------
#define lf 14
#define lb 27
#define rf 13
#define rb 12

#define L4 26
#define L3 25
#define L2 33
#define L1 32
#define R1 35
#define R2 34
#define R3 15
#define R4 2

int l4, l3, l2, l1, r1, r2, r3, r4;
int sensorPins[8] = {L4, L3, L2, L1, R1, R2, R3, R4};
int sensorValues[8];

Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28);

// === Path to execute (placeholder) ===
String shortestPath = "S";  
int pathIndex = 0;

// --- P Params ---
int baseSpeed = 160;
int maxSpeed = 160;
float Kp = 500.0;

// ---------------- UTILS ----------------
void stopMotors() {
  analogWrite(lf, 0); analogWrite(lb, 0);
  analogWrite(rf, 0); analogWrite(rb, 0);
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

// ---------------- P LINE FOLLOW ----------------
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

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);

  pinMode(lf, OUTPUT); pinMode(lb, OUTPUT);
  pinMode(rf, OUTPUT); pinMode(rb, OUTPUT);

  for (int i = 0; i < 8; i++) pinMode(sensorPins[i], INPUT);

  if (!bno.begin()) {
    Serial.println("BNO055 not detected!");
    while (1);
  }
  bno.setExtCrystalUse(true);
  delay(1000);

  Serial.print("Shortest Path: ");
  Serial.println(shortestPath);
}

// ---------------- LOOP ----------------
void loop() {
  if (pathIndex >= shortestPath.length()) {
    lineFollowP();

    if (l1 == 0 && l2 == 0 && l3 == 0 && l4 == 0 &&
        r1 == 0 && r2 == 0 && r3 == 0 && r4 == 0) {
          analogWrite(lf, 255);
      analogWrite(lb, 0);
      analogWrite(rf, 255);
      analogWrite(rb, 0);
      delay(300);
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
    }
    else if (move == 'R') {
      Serial.println("Turning RIGHT");
      analogWrite(lf, 160);
      analogWrite(lb, 0);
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
    delay(100); // ~2x 1200
    }
  } else {
    // ---- Normal P Line Following ----
    lineFollowP();
  }
}
