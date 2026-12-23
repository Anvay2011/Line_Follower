#include <Arduino.h>
#include "BluetoothSerial.h"

BluetoothSerial BT;
int l4, l3, l2, l1, r1, r2, r3, r4;

// ── Motor pins ──────────────────────────────────────────────
#define lf 14
#define lb 27
#define rf 13
#define rb 12

// ── Sensor pins ─────────────────────────────────────────────
#define NUM_SENSORS 8
int L4 = 26, L3 = 25, L2 = 33, L1 = 32;
int R1 = 35, R2 = 34, R3 = 15, R4 = 2;
int sensorPins[NUM_SENSORS] = {L4, L3, L2, L1, R1, R2, R3, R4};
int sensorValues[NUM_SENSORS];

#define LED_PIN 16

// ── Speed ───────────────────────────────────────────────────
int baseSpeed = 200;
int maxSpeed  = 255;
int minSpeed  = 100;

// ── PID ─────────────────────────────────────────────────────
float Kp = 2.0;
float Ki = 0.0;
float Kd = 5.0;

float integral       = 0.0;
float lastError      = 0.0;
int   lastKnownError = 0;
const float INTEGRAL_MAX = 3000.0;

// ── Slew ────────────────────────────────────────────────────
const int SLEW_LIMIT = 12;
int prevLeftSpeed    = 0;
int prevRightSpeed   = 0;

bool running = false;

// ============================================================
//  Motors
// ============================================================
void applyMotors(int leftPWM, int rightPWM) {
  leftPWM  = constrain(leftPWM,  -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  int dL = leftPWM - prevLeftSpeed;
  if      (dL >  SLEW_LIMIT) leftPWM  = prevLeftSpeed + SLEW_LIMIT;
  else if (dL < -SLEW_LIMIT) leftPWM  = prevLeftSpeed - SLEW_LIMIT;

  int dR = rightPWM - prevRightSpeed;
  if      (dR >  SLEW_LIMIT) rightPWM = prevRightSpeed + SLEW_LIMIT;
  else if (dR < -SLEW_LIMIT) rightPWM = prevRightSpeed - SLEW_LIMIT;

  if (leftPWM >= 0) { analogWrite(lf, leftPWM);  analogWrite(lb, 0); }
  else              { analogWrite(lf, 0);          analogWrite(lb, -leftPWM); }

  if (rightPWM >= 0) { analogWrite(rf, rightPWM); analogWrite(rb, 0); }
  else               { analogWrite(rf, 0);          analogWrite(rb, -rightPWM); }

  prevLeftSpeed  = leftPWM;
  prevRightSpeed = rightPWM;
}

void stopMotors() {
  analogWrite(lf, 0); analogWrite(lb, 0);
  analogWrite(rf, 0); analogWrite(rb, 0);
  prevLeftSpeed = prevRightSpeed = 0;
  integral  = 0.0;
  lastError = 0.0;
}

// ============================================================
//  PID Line Follow
// ============================================================
void lineFollow() {
  // Black line = LOW → invert so 1 = on line
  for (int i = 0; i < NUM_SENSORS; i++) {
    sensorValues[i] = !digitalRead(sensorPins[i]);
  }

  // Weighted centroid
  long numerator   = 0;
  int  activeCount = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (sensorValues[i]) {
      numerator   += (long)i * 1000L;
      activeCount++;
    }
  }

  // Lost line — gentle steer toward last known side
  if (activeCount == 0) {
    int steer = 0;
    if      (lastKnownError > 0) steer =  80;
    else if (lastKnownError < 0) steer = -80;

    int L = constrain(baseSpeed - steer, minSpeed, maxSpeed);
    int R = constrain(baseSpeed + steer, minSpeed, maxSpeed);
    applyMotors(L, R);
    return;
  }

  int   position = (int)(numerator / activeCount);
  float error    = (float)(position - 3500);

  lastKnownError = (int)error;

  // PID
  integral += error;
  integral  = constrain(integral, -INTEGRAL_MAX, INTEGRAL_MAX);
  float derivative = error - lastError;
  lastError = error;

  float gain       = (abs(error) > 2000) ? Kp * 2.0 : Kp;
  float correction = gain * error + Ki * integral + Kd * derivative;

  // Clamp to ±baseSpeed — wide enough to feel Kp differences
  // but prevents violent motor reversals
  int corrInt = constrain((int)correction, -baseSpeed, baseSpeed);

  // Slow down on curves
  int dynamicBase = baseSpeed;
  if (sensorValues[0] || sensorValues[7]) {
    dynamicBase = baseSpeed - 60;
    integral    = 0.0;
  } else if (sensorValues[1] || sensorValues[6]) {
    dynamicBase = baseSpeed - 30;
  }
  dynamicBase = max(dynamicBase, minSpeed);

  int leftSpeed  = constrain(dynamicBase + corrInt, minSpeed, maxSpeed);
  int rightSpeed = constrain(dynamicBase - corrInt, minSpeed, maxSpeed);

  applyMotors(leftSpeed, rightSpeed);
}

// ============================================================
//  Bluetooth
// ============================================================
void handleBluetooth() {
  if (!BT.available()) return;

  String cmd = BT.readStringUntil('\n');
  cmd.trim();
  cmd.toUpperCase();

  if (cmd == "S") {
    running = true;
    integral = 0.0; lastError = 0.0;
    analogWrite(LED_PIN, LOW);
    BT.println(">> STARTED");
    return;
  }
  if (cmd == "E") {
    running = false;
    stopMotors();
    BT.println(">> STOPPED");
    return;
  }
  if (cmd == "C") {
    BT.println(">> Enter Kp Ki Kd:");
    unsigned long t0 = millis();
    while (!BT.available()) {
      if (millis() - t0 > 5000) { BT.println(">> Timeout"); return; }
      delay(10);
    }
    String vals = BT.readStringUntil('\n');
    vals.trim();
    float newKp, newKi, newKd;
    if (sscanf(vals.c_str(), "%f %f %f", &newKp, &newKi, &newKd) == 3) {
      Kp = newKp; Ki = newKi; Kd = newKd;
      integral = 0.0; lastError = 0.0;
      BT.print(">> Kp="); BT.print(Kp);
      BT.print(" Ki=");   BT.print(Ki);
      BT.print(" Kd=");   BT.println(Kd);
    } else {
      BT.println(">> Error. Example: 2.0 0.0 5.0");
    }
    return;
  }
  if (cmd.startsWith("B ")) {
    int val = cmd.substring(2).toInt();
    if (val > 0 && val <= 255) {
      baseSpeed = val;
      BT.print(">> baseSpeed = "); BT.println(baseSpeed);
    }
    return;
  }
  BT.println("   S=start  E=stop  C=PID  B <n>=speed");
}

// ============================================================
//  setup & loop
// ============================================================
void setup() {
  Serial.begin(115200);

  pinMode(LED_PIN, OUTPUT);
  analogWrite(LED_PIN, LOW);

  pinMode(lf, OUTPUT); pinMode(lb, OUTPUT);
  pinMode(rf, OUTPUT); pinMode(rb, OUTPUT);
  stopMotors();

  for (int i = 0; i < NUM_SENSORS; i++) {
    pinMode(sensorPins[i], INPUT);
  }

  BT.begin("esp_pid_claude");

  for (int i = 0; i < 3; i++) {
    analogWrite(LED_PIN, HIGH); delay(200);
    analogWrite(LED_PIN, LOW);  delay(200);
  }
  BT.println("== Ready: S=start E=stop C=PID B<n>=speed ==");
}

void update() {
  r4 = digitalRead(R4);
  r3 = digitalRead(R3);
  r2 = digitalRead(R2);
  r1 = digitalRead(R1);
  l4 = digitalRead(L4);
  l3 = digitalRead(L3);
  l2 = digitalRead(L2);
  l1 = digitalRead(L1);
}

void loop() {
  update();
 update();
  
}