#include <Arduino.h>
#include "BluetoothSerial.h"
#include <vector>   // use lightweight vector instead of std::list

BluetoothSerial SerialBT;
std::vector<String> myList;   // store path as Arduino Strings

unsigned long startTime; // Variable to store the start time
bool executed = false;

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

void setup() {
    Serial.begin(9600);
    for (int i = 0; i < NUM_SENSORS; i++) {
        pinMode(sensorPins[i], INPUT);
    }

    // Set motor driver pins as OUTPUT
    pinMode(lf, OUTPUT);
    pinMode(lb, OUTPUT);
    pinMode(rf, OUTPUT);
    pinMode(rb, OUTPUT);

    SerialBT.begin("ESP32_BT_B"); 
    Serial.println("Bluetooth Ready!");
    while (!SerialBT.hasClient()) {
        delay(100); // wait for bluetooth connection
    }
    startTime = millis();
}

void loop() {
    r4 = !digitalRead(R4);
    r3 = !digitalRead(R3);
    r2 = !digitalRead(R2);
    r1 = !digitalRead(R1);
    l4 = !digitalRead(L4);
    l3 = !digitalRead(L3);
    l2 = !digitalRead(L2);
    l1 = !digitalRead(L1);

    if (r3 == 0 && r4 == 0 && l3 == 0 && l4 == 0 && r2 == 0 && r1 == 0 && l2 == 0 && l1 == 0) {
        digitalWrite(lf, HIGH);
        digitalWrite(lb, LOW);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW);
        delay(300);

        r4 = !digitalRead(R4);
        r3 = !digitalRead(R3);
        r2 = !digitalRead(R2);
        r1 = !digitalRead(R1);
        l4 = !digitalRead(L4);
        l3 = !digitalRead(L3);
        l2 = !digitalRead(L2);
        l1 = !digitalRead(L1);

        if (r3 == 0 && r4 == 0 && l3 == 0 && l4 == 0 && r2 == 0 && r1 == 0 && l2 == 0 && l1 == 0) {
            digitalWrite(lf, LOW);
            digitalWrite(lb, LOW);
            digitalWrite(rf, LOW);
            digitalWrite(rb, LOW);
            SerialBT.println("Done");
            myList.push_back("End"); 

            Serial.print("Path: ");
            for (auto &s : myList) {
                SerialBT.print(s);
                SerialBT.print(" -> "); // optional separator
            }
            Serial.println();
            delay(100000);
        } else {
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
                digitalWrite(lf, LOW);
                digitalWrite(lb, HIGH);
                digitalWrite(rf, HIGH);
                digitalWrite(rb, LOW);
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
                digitalWrite(lf, LOW);
                digitalWrite(lb, HIGH);
                digitalWrite(rf, HIGH);
                digitalWrite(rb, LOW);
            }
        }
        myList.push_back("Junction Left"); 
        SerialBT.println("Junction Left");
    } 

    else if (r3 == 1 && r4 == 1 && l3 == 0 && l4 == 0) {
        digitalWrite(lf, HIGH);
        digitalWrite(lb, LOW);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW);
        delay(300);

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
            digitalWrite(lf, LOW);
            digitalWrite(lb, HIGH);
            digitalWrite(rf, HIGH);
            digitalWrite(rb, LOW);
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
            digitalWrite(lf, LOW);
            digitalWrite(lb, HIGH);
            digitalWrite(rf, HIGH);
            digitalWrite(rb, LOW);
        }
        SerialBT.println("Left");
        myList.push_back("Left");
    }  

    else if (r3 == 0 && r4 == 0 && l3 == 1 && l4 == 1) {
        SerialBT.println("Checking Right");
        digitalWrite(lf, HIGH);
        digitalWrite(lb, LOW);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW);
        delay(300);

        r4 = !digitalRead(R4);
        r3 = !digitalRead(R3);
        r2 = !digitalRead(R2);
        r1 = !digitalRead(R1);
        l4 = !digitalRead(L4);
        l3 = !digitalRead(L3);
        l2 = !digitalRead(L2);
        l1 = !digitalRead(L1);

        if (r3 == 1 && r4 == 1 && l3 == 1 && l4 == 1 && r2 == 1 && r1 == 1 && l2 == 1 && l1 == 1) {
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
                digitalWrite(lf, HIGH);
                digitalWrite(lb, LOW);
                digitalWrite(rf, LOW);
                digitalWrite(rb, HIGH);
            }
            SerialBT.println("Right");
            myList.push_back("Right"); 
        } else {
            myList.push_back("Straight"); 
            SerialBT.println("Straight");
            return;
        }
    } 

    else if (r3 == 1 && r4 == 1 && l3 == 1 && l4 == 1 && r2 == 1 && r1 == 1 && l2 == 1 && l1 == 1) {
        digitalWrite(lf, HIGH);
        digitalWrite(lb, LOW);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW);
        delay(200);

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
            digitalWrite(lf, LOW);
            digitalWrite(lb, HIGH);
            digitalWrite(rf, HIGH);
            digitalWrite(rb, LOW);
        }
        digitalWrite(lf, LOW);
        digitalWrite(lb, LOW);
        digitalWrite(rf, LOW);
        digitalWrite(rb, LOW);
        delay(100);
        SerialBT.println("U turn");
        myList.push_back("U turn"); 
    }

    else if (l3 == 0 || l2 == 0 || l4 == 0) {
        digitalWrite(lf, LOW);
        digitalWrite(lb, LOW);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW);
    } 

    else if (r3 == 0 || r2 == 0 || r4 == 0) {
        digitalWrite(lf, HIGH);
        digitalWrite(lb, LOW);
        digitalWrite(rf, LOW);
        digitalWrite(rb, LOW);
    } 

    else {
        digitalWrite(lf, HIGH);
        digitalWrite(lb, LOW);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW);
    }
}
