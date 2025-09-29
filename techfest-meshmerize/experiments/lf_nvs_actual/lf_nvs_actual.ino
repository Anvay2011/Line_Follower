
#include <Arduino.h>
#include "BluetoothSerial.h"
#include <Preferences.h>

Preferences prefs;

unsigned long startTime;
bool executed = false;

#define LF 14
#define LB 27
#define RF 13
#define RB 12
#define NUM_SENSORS 8

int seconds = 10;
int start_count = 0;

// Sensor pins
const int sensorPins[NUM_SENSORS] = {26, 25, 33, 32, 35, 34, 15, 2};
// Order: {L4, L3, L2, L1, R1, R2, R3, R4}

int l4, l3, l2, l1, r1, r2, r3, r4;

// Path storage
#define MAX_PATH 500
int pathInstr[MAX_PATH];
int pathLen = 0;

// ---------------- Helpers ----------------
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

void moveForward() {
  digitalWrite(LF, HIGH); digitalWrite(LB, LOW);
  digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
}

void stopMotors() {
  digitalWrite(LF, LOW); digitalWrite(LB, LOW);
  digitalWrite(RF, LOW); digitalWrite(RB, LOW);
}

// ---------------- Dry Run ----------------
void dryRunLoop() {
  readSensors();

 
   if (r4==0 && r3==0 && l3==0 && l4==0) {
    moveForward();
    delay(160);
    pathInstr[pathLen++] = 0;
    while (true) {
      readSensors();
      if (l4 == 0) break;
      digitalWrite(LF, LOW); digitalWrite(LB, HIGH);
      digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
    }
    while (true) {
      readSensors();
      if (r2 == 0) break;
      digitalWrite(LF, LOW); digitalWrite(LB, HIGH);
      digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
    }
  } else if (r4==1 && (l4==0 || l3==0)) { // left turn
    moveForward(); delay(160);
    if (l4==0 || l3==0) { moveForward(); delay(160); }
    pathInstr[pathLen++] = 1;
    while (true) {
      readSensors();
      if (l3 == 0) break;
      digitalWrite(LF, LOW); digitalWrite(LB, HIGH);
      digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
    }
    while (true) {
      readSensors();
      if (r2 == 0) break;
      digitalWrite(LF, LOW); digitalWrite(LB, HIGH);
      digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
    }
  } else if (l4==1 && (r4==0 || r3==0)) { // right turn
    moveForward(); delay(200);
    readSensors();
    if (r2==1 && r1==1 && l1==1 && l2==1) {
      moveForward(); delay(160);
      pathInstr[pathLen++] = 0;
      while (true) {
        readSensors();
        if (l1 == 0) break;
        digitalWrite(LF, HIGH); digitalWrite(LB, LOW);
        digitalWrite(RF, LOW); digitalWrite(RB, HIGH);
      }
    } else if (l4==0 || l3==0 || l2==0) {
      pathInstr[pathLen++] = 2;
      while (true) {
        readSensors();
        if (l3 == 1) break;
        digitalWrite(LF, LOW); digitalWrite(LB, HIGH);
        digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
      }
    }
  } else if (r4==1 && r3==1 && r2==1 && r1==1 && l4==1 && l3==1 && l2==1 && l1==1) {
    moveForward(); delay(350);
    if (r4==1 && r3==1 && r2==1 && r1==1 && l4==1 && l3==1 && l2==1 && l1==1) {
      digitalWrite(LF, LOW); digitalWrite(LB, HIGH);
      digitalWrite(RF, LOW); digitalWrite(RB, HIGH);
      delay(350);
      pathInstr[pathLen++] = 3;
      while (true) {
        readSensors();
        if (l2 == 0) break;
        digitalWrite(LF, LOW); digitalWrite(LB, HIGH);
        digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
      }
    }
  } else if (l3==0 || l2==0 || l4==0) {
    digitalWrite(LF, LOW); digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
  } else if (r3==0 || r2==0 || r4==0) {
    digitalWrite(LF, HIGH); digitalWrite(LB, LOW);
    digitalWrite(RF, LOW); digitalWrite(RB, LOW);
  } else if (r3==1 && r2==1 && r4==1 && r1==1 && l3==1 && l2==1 && l1==1 && l4==1) {
    moveForward(); pathInstr[pathLen++] = 0;
  } else {
    moveForward(); pathInstr[pathLen++] = 0;
  }
}

// ---------------- Actual Run ----------------
void actualRun() {
  int len = prefs.getInt("pathLen", 0);
  prefs.getBytes("pathData", pathInstr, len * sizeof(int));
  Serial.println("Executing stored path...");
  for (int i = 0; i < len; i++) {
    int instr = pathInstr[i];
    if (instr == 0) { moveForward(); delay(200); }
    else if (instr == 1) {
      digitalWrite(LF, LOW); digitalWrite(LB, LOW);
      digitalWrite(RF, HIGH); digitalWrite(RB, LOW);
      delay(200);
    } else if (instr == 2) {
      digitalWrite(LF, HIGH); digitalWrite(LB, LOW);
      digitalWrite(RF, LOW); digitalWrite(RB, LOW);
      delay(200);
    } else if (instr == 3) {
      digitalWrite(LF, HIGH); digitalWrite(LB, LOW);
      digitalWrite(RF, LOW); digitalWrite(RB, HIGH);
      delay(400);
    }
    stopMotors(); delay(100);
  }
  Serial.println("Actual Run complete. Clearing memory...");
  prefs.clear();
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(9600);
  for (int i = 0; i < NUM_SENSORS; i++) pinMode(sensorPins[i], INPUT);
  pinMode(LF, OUTPUT); pinMode(LB, OUTPUT);
  pinMode(RF, OUTPUT); pinMode(RB, OUTPUT);
  startTime = millis();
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
