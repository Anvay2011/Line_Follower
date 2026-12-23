#include <Arduino.h>
#include "BluetoothSerial.h"

BluetoothSerial SerialBT; // Bluetooth object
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

// ---------------- Setup ----------------
void setup() {
  Serial.begin(9600);

  // Initialize sensors
  for (int i = 0; i < NUM_SENSORS; i++) {
    pinMode(sensorPins[i], INPUT);
  }

  // Initialize motor pins
  pinMode(LF, OUTPUT);
  pinMode(LB, OUTPUT);
  pinMode(RF, OUTPUT);
  pinMode(RB, OUTPUT);

  // Initialize Bluetooth
  SerialBT.begin("ESP32_BT"); 
  Serial.println("Bluetooth Ready!");

  startTime = millis();
}

// ---------------- Loop ----------------
void loop() {
  readSensors();

  if (start_count == 0) {
    while (true) {
      readSensors();
      if (r3 == 1 || r2 == 1 || r4 == 1 ||
          r1 == 1 || l3 == 1 || l2 == 1 ||
          l1 == 1 || l4 == 1) {
        break;
      }
      digitalWrite(LF, HIGH);
      digitalWrite(LB, LOW);
      digitalWrite(RF, HIGH);
      digitalWrite(RB, LOW);
    }
    digitalWrite(LF, HIGH);
    digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH);
    digitalWrite(RB, LOW);
    delay(160);
    start_count = 1;
  }

  else if (r4 == 0 && r3 == 0 && l3 == 0 && l4 == 0) { // stopping
    digitalWrite(LF, HIGH);
    digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH);
    digitalWrite(RB, LOW);
    delay(200);
    if (r4 == 0 && r3 == 0 && l3 == 0 && l4 == 0) {
      digitalWrite(LF, LOW);
      digitalWrite(LB, LOW);
      digitalWrite(RF, LOW);
      digitalWrite(RB, LOW);

      if (!executed && millis() - startTime >= (seconds * 1000)) {
        SerialBT.printf("r4 = %d\n r3 = %d\n r2 = %d\n r1 = %d\n l1 = %d\n l2 = %d\n l3 = %d\n l4 = %d\n",
                        r4, r3, r2, r1, l1, l2, l3, l4);
        executed = true;
      }
      SerialBT.println("FINISH");
      delay(10000);
    }
  }

  else if (r4 == 0 && r3 == 0 && l3 == 0 && l4 == 0) {
    digitalWrite(LF, HIGH);
    digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH);
    digitalWrite(RB, LOW);
    delay(160);

    while (true) {
      readSensors();
      if (l4 == 0) break;
      digitalWrite(LF, LOW);
      digitalWrite(LB, HIGH);
      digitalWrite(RF, HIGH);
      digitalWrite(RB, LOW);
    }

    while (true) {
      readSensors();
      if (r2 == 0) break;
      digitalWrite(LF, LOW);
      digitalWrite(LB, HIGH);
      digitalWrite(RF, HIGH);
      digitalWrite(RB, LOW);
    }
  }

  else if (r4 == 1 && (l4 == 0 || l3 == 0)) { // left turn
    digitalWrite(LF, HIGH);
    digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH);
    digitalWrite(RB, LOW);
    delay(160);

    if (l4 == 0 || l3 == 0) {
      digitalWrite(LF, HIGH);
      digitalWrite(LB, LOW);
      digitalWrite(RF, HIGH);
      digitalWrite(RB, LOW);
      delay(160);
    }

    while (true) {
      readSensors();
      if (l3 == 0) break;
      digitalWrite(LF, LOW);
      digitalWrite(LB, HIGH);
      digitalWrite(RF, HIGH);
      digitalWrite(RB, LOW);
    }

    while (true) {
      readSensors();
      if (r2 == 0) break;
      digitalWrite(LF, LOW);
      digitalWrite(LB, HIGH);
      digitalWrite(RF, HIGH);
      digitalWrite(RB, LOW);
    }
  }

  else if (l4 == 1 && (r4 == 0 || r3 == 0)) { // right turn
    digitalWrite(LF, HIGH);
    digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH);
    digitalWrite(RB, LOW);
    delay(200);

    readSensors();
    if (r2 == 1 && r1 == 1 && l1 == 1 && l2 == 1) { // straight
      digitalWrite(LF, HIGH);
      digitalWrite(LB, LOW);
      digitalWrite(RF, HIGH);
      digitalWrite(RB, LOW);
      delay(160);

      while (true) {
        readSensors();
        if (l1 == 0) break;
        digitalWrite(LF, HIGH);
        digitalWrite(LB, LOW);
        digitalWrite(RF, LOW);
        digitalWrite(RB, HIGH);
      }
    }
    else if (l4 == 0 || l3 == 0 || l2 == 0) {
      while (true) {
        readSensors();
        if (l3 == 1) break;
        digitalWrite(LF, LOW);
        digitalWrite(LB, HIGH);
        digitalWrite(RF, HIGH);
        digitalWrite(RB, LOW);
      }
    }
  }

  else if (r4 == 1 && r3 == 1 && r2 == 1 && r1 == 1 &&
           l4 == 1 && l3 == 1 && l2 == 1 && l1 == 1) {
    digitalWrite(LF, HIGH);
    digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH);
    digitalWrite(RB, LOW);
    delay(350);

    if (r4 == 1 && r3 == 1 && r2 == 1 && r1 == 1 &&
        l4 == 1 && l3 == 1 && l2 == 1 && l1 == 1) {
      digitalWrite(LF, LOW);
      digitalWrite(LB, HIGH);
      digitalWrite(RF, LOW);
      digitalWrite(RB, HIGH);
      delay(350);

      while (true) {
        readSensors();
        if (l2 == 0) break;
        digitalWrite(LF, LOW);
        digitalWrite(LB, HIGH);
        digitalWrite(RF, HIGH);
        digitalWrite(RB, LOW);
      }
    }
  }

  else if (l3 == 0 || l2 == 0 || l4 == 0) { // normal left
    digitalWrite(LF, LOW);
    digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH);
    digitalWrite(RB, LOW);
  }

  else if (r3 == 0 || r2 == 0 || r4 == 0) { // normal right
    digitalWrite(LF, HIGH);
    digitalWrite(LB, LOW);
    digitalWrite(RF, LOW);
    digitalWrite(RB, LOW);
  }

  else if (r3 == 1 && r2 == 1 && r4 == 1 &&
           r1 == 1 && l3 == 1 && l2 == 1 &&
           l1 == 1 && l4 == 1) {
    digitalWrite(LF, HIGH);
    digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH);
    digitalWrite(RB, LOW);
  }

  else {
    digitalWrite(LF, HIGH);
    digitalWrite(LB, LOW);
    digitalWrite(RF, HIGH);
    digitalWrite(RB, LOW);
  }
}
