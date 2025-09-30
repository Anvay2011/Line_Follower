#include <Arduino.h>// Create Bluetooth object
#include "BluetoothSerial.h"

BluetoothSerial SerialBT; // Create Bluetooth object
unsigned long startTime;  // Variable to store the start time
bool executed = false;   
#define lf 14
#define lb 27
#define rf 13
#define rb 12
#define NUM_SENSORS 8
int seconds = 10;
int start_count = 0;
int L4 = 26;
int L3= 25;
int L2= 33;
int L1 = 32;
int R1 = 35;
int R2 = 34;
int R3=15;
int R4= 2;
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
void setup() {
  Serial.begin(9600);
  for (int i = 0; i < NUM_SENSORS; i++) {
        pinMode(sensorPins[i], INPUT);
    }
    // **Set motor driver pins as OUTPUT**
    pinMode(lf, OUTPUT);
    pinMode(lb, OUTPUT);
    pinMode(rf, OUTPUT);
    pinMode(rb, OUTPUT);
    SerialBT.begin("ESP32_BT"); 
    Serial.println("Bluetooth Ready!");
    startTime = millis();

}
void loop() {
  r4 =  digitalRead(R4);
   r3 =  digitalRead(R3);
   r2 =  digitalRead(R2);
   r1 =  digitalRead(R1);
   l4 =  digitalRead(L4);
   l3 =  digitalRead(L3);
   l2 =  digitalRead(L2);
   l1 =  digitalRead(L1);
  if(start_count == 0){
    while (true) {
        // Update sensor values inside the loop
        r4 = digitalRead(R4);
        r3 = digitalRead(R3);
        r2 = digitalRead(R2);
        r1 = digitalRead(R1);
        l4 = digitalRead(L4);
        l3 = digitalRead(L3);
        l2 = digitalRead(L2);
        l1 = digitalRead(L1);

        // If no sensors detect the line, break the loop
        if ( r3 == 1 || r2 == 1 || r4 == 1 || 
           r1 == 1 || l3 == 1 || l2 == 1 || 
           l1 == 1 || l4 ==  1) {
            
            break;
        }

        // Move forward
        digitalWrite(lf, HIGH);
        digitalWrite(lb, LOW);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW); 
    }
    digitalWrite(lf, HIGH);
        digitalWrite(lb, LOW);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW);
        delay(160);
    start_count = 1;
    }
  else if(r4 == 0 && r3 == 0 && l3 == 0 && l4 == 0){ // stopping 
    digitalWrite(lf, HIGH);
    digitalWrite(lb, LOW);
    digitalWrite(rf, HIGH);
    digitalWrite(rb, LOW);
    delay(200);
    if(r4 == 0 && r3 == 0 && l3 == 0 && l4 == 0){
      digitalWrite(lf, LOW);
    digitalWrite(lb, LOW);
    digitalWrite(rf, LOW);
    digitalWrite(rb, LOW);
    if (!executed && millis() - startTime >= (seconds * 1000)) {
        SerialBT.print("r4 = ");
        SerialBT.println(r4);
        SerialBT.print(" r3 = ");
        SerialBT.println(r3);
        SerialBT.print(" r2 = ");
        SerialBT.println(r2);
        SerialBT.print(" r1 = ");
        SerialBT.println(r1);
        SerialBT.print(" l1 = ");
        SerialBT.println(l1);
        SerialBT.print(" l2 = ");
        SerialBT.println(l2);
        SerialBT.print(" l2 = ");
        SerialBT.println(l3);
        SerialBT.print("l4 = ");
        SerialBT.println(l4);
        executed = true;
   }
    SerialBT.println("FINISH");
    delay(10000);
    }
  }
  else if(r4 == 0 && r3 == 0 && l3 == 0 && l4 == 0){
    digitalWrite(lf, HIGH);
    digitalWrite(lb, LOW);
    digitalWrite(rf, HIGH);
    digitalWrite(rb, LOW);
    delay(160);
    while (true) {
        r4 = digitalRead(R4);
        r3 = digitalRead(R3);
        r2 = digitalRead(R2);
        r1 = digitalRead(R1);
        l4 = digitalRead(L4);
        l3 = digitalRead(L3);
        l2 = digitalRead(L2);
        l1 = digitalRead(L1);

        if (l4 == 0 ) {
            break;
        }

        digitalWrite(lf, LOW);
        digitalWrite(lb, HIGH);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW); 
    }
    while (true) {
        r4 = digitalRead(R4);
        r3 = digitalRead(R3);
        r2 = digitalRead(R2);
        r1 = digitalRead(R1);
        l4 = digitalRead(L4);
        l3 = digitalRead(L3);
        l2 = digitalRead(L2);
        l1 = digitalRead(L1);

        if (r2 == 0 ) {
            break;
        }

        digitalWrite(lf, LOW);
        digitalWrite(lb, HIGH);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW); 
    }
  }
  else if(r4==1 && (l4==0 || l3 == 0)){ // left turn 
    digitalWrite(lf, HIGH);
    digitalWrite(lb, LOW);
    digitalWrite(rf, HIGH);
    digitalWrite(rb, LOW);
    delay(160);
    if(l4==0 || l3 == 0){ // checkkng for weird left turn
      digitalWrite(lf, HIGH);
    digitalWrite(lb, LOW);
    digitalWrite(rf, HIGH);
    digitalWrite(rb, LOW);
    delay(160);
    }
    while (true) {
        r4 = digitalRead(R4);
        r3 = digitalRead(R3);
        r2 = digitalRead(R2);
        r1 = digitalRead(R1);
        l4 = digitalRead(L4);
        l3 = digitalRead(L3);
        l2 = digitalRead(L2);
        l1 = digitalRead(L1);

        if (l3 == 0 ) {
            break;
        }

        digitalWrite(lf, LOW);
        digitalWrite(lb, HIGH);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW); 
    }
    while (true) {
        r4 = digitalRead(R4);
        r3 = digitalRead(R3);
        r2 = digitalRead(R2);
        r1 = digitalRead(R1);
        l4 = digitalRead(L4);
        l3 = digitalRead(L3);
        l2 = digitalRead(L2);
        l1 = digitalRead(L1);

        if (r2 == 0 ) {
            break;
        }

        digitalWrite(lf, LOW);
        digitalWrite(lb, HIGH);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW); 
    }
  }
  else if(l4==1 && (r4==0 || r3 == 0)){ // right turn
    digitalWrite(lf, HIGH);
    digitalWrite(lb, LOW);
    digitalWrite(rf, HIGH);
    digitalWrite(rb, LOW);
    delay(200);
    r4 = digitalRead(R4);
        r3 = digitalRead(R3);
        r2 = digitalRead(R2);
        r1 = digitalRead(R1);
        l4 = digitalRead(L4);
        l3 = digitalRead(L3);
        l2 = digitalRead(L2);
        l1 = digitalRead(L1); 
    if(r2 == 1 && r1 == 1 && l1 == 1 && l2 == 1){ // checking for straight
      digitalWrite(lf, HIGH);
    digitalWrite(lb, LOW);
    digitalWrite(rf, HIGH);
    digitalWrite(rb, LOW);
    delay(160); 
      while (true) {
        r4 = digitalRead(R4);
        r3 = digitalRead(R3);
        r2 = digitalRead(R2);
        r1 = digitalRead(R1);
        l4 = digitalRead(L4);
        l3 = digitalRead(L3);
        l2 = digitalRead(L2);
        l1 = digitalRead(L1);

        digitalWrite(lf, HIGH);
        digitalWrite(lb, LOW);
        digitalWrite(rf, LOW);
        digitalWrite(rb, HIGH); 
        if ( l1 == 0) {
            break;
        }
        
    }
    }
    else if(l4 == 0 || l3 == 0 || l2 == 0){
      while (true) {
        r4 = digitalRead(R4);
        r3 = digitalRead(R3);
        r2 = digitalRead(R2);
        r1 = digitalRead(R1);
        l4 = digitalRead(L4);
        l3 = digitalRead(L3);
        l2 = digitalRead(L2);
        l1 = digitalRead(L1);

        digitalWrite(lf, LOW);
        digitalWrite(lb, HIGH);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW); 
        if ( l3 == 1) {
            break;
        }
        
    }
    }
    
  }
  else if(r4 == 1 && r3 == 1 && r2 == 1 && r1 == 1&& l4 == 1 && l3 == 1 && l2 == 1 && l1 == 1){
    digitalWrite(lf,HIGH);
    digitalWrite(lb,LOW);
    digitalWrite(rf,HIGH);
    digitalWrite(rb,LOW);
    delay(350);
    if(r4 == 1 && r3 == 1 && r2 == 1 && r1 == 1&& l4 == 1 && l3 == 1 && l2 == 1 && l1 == 1){
      digitalWrite(lf,LOW);
    digitalWrite(lb,HIGH);
    digitalWrite(rf,LOW);
    digitalWrite(rb,HIGH);
    delay(350);
    while (true) {
        // Update sensor values inside the loop
        r4 = digitalRead(R4);
        r3 = digitalRead(R3);
        r2 = digitalRead(R2);
        r1 = digitalRead(R1);
        l4 = digitalRead(L4);
        l3 = digitalRead(L3);
        l2 = digitalRead(L2);
        l1 = digitalRead(L1);

        // If no sensors detect the line, break the loop
        if (l2 == 0 ) {
            break;
        }

        // Move forward
        digitalWrite(lf, LOW);
        digitalWrite(lb, HIGH);
        digitalWrite(rf, HIGH);
        digitalWrite(rb, LOW); 
    }
    }
    }
  else if(l3==0 || l2==0|| l4==0){ // normal left lf
    digitalWrite(lf, LOW);
    digitalWrite(lb, LOW);
    digitalWrite(rf, HIGH);
    digitalWrite(rb, LOW);
  }
  else if(r3==0 || r2==0|| r4==0){ // normal right lf
    digitalWrite(lf, HIGH);
    digitalWrite(lb, LOW);
    digitalWrite(rf, LOW);
    digitalWrite(rb, LOW);
  }
  else if(r3 == 1 && r2 == 1 && r4 == 1 && 
           r1 == 1 && l3 == 1 && l2 == 1 && 
           l1 == 1 && l4 ==  1){ // go straight
    digitalWrite(lf, HIGH);
    digitalWrite(lb, LOW);
    digitalWrite(rf, HIGH);
    digitalWrite(rb, LOW);
  }
  else{ // go straight
    digitalWrite(lf, HIGH);
    digitalWrite(lb, LOW);
    digitalWrite(rf, HIGH);
    digitalWrite(rb, LOW);
  }
  
}
  



