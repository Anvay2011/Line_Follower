#include <Arduino.h>
#define lf 14
#define lb 27
#define rf 13
#define rb 12
#define NUM_SENSORS 8
int TrigPin = 22;
int EchoPin = 23;
int distance;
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
    pinMode(TrigPin, OUTPUT);
    pinMode(EchoPin, INPUT);
}
long readUltrasonicDistance(int triggerPin, int echoPin)
{
 
  digitalWrite(triggerPin, LOW);
  delayMicroseconds(2);
  // Sets the trigger pin to HIGH state for 10 microseconds
  digitalWrite(triggerPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(triggerPin, LOW);
  
  // Reads the echo pin, and returns the sound wave travel time in microseconds
  return pulseIn(echoPin, HIGH);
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
  distance = 0.01723 * readUltrasonicDistance(TrigPin, EchoPin);
  Serial.println(distance);
  if(distance<= 10){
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
  else if(r4==1 && (l4==0 || l3 == 0)){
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
        if (l2 == 1 ) {
            break;
        }

        // Move forward
        digitalWrite(lf, LOW);
      digitalWrite(lb, LOW);
      digitalWrite(rf, HIGH);
      digitalWrite(rb, LOW); 
    }
  }
  else if(l4==1 && (r4==0 || r3 == 0)){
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
        if ( r2 == 1) {
            break;
        }

        // Move forward
        digitalWrite(lf, HIGH);
      digitalWrite(lb, LOW);
      digitalWrite(rf, LOW);
      digitalWrite(rb, LOW); 
    }
  }
  else if(l3==0 || l2==0|| l4==0){
    digitalWrite(lf, LOW);
    digitalWrite(lb, LOW);
    digitalWrite(rf, HIGH);
    digitalWrite(rb, LOW);
  }
  else if(r3==0 || r2==0|| r4==0){
    digitalWrite(lf, HIGH);
    digitalWrite(lb, LOW);
    digitalWrite(rf, LOW);
    digitalWrite(rb, LOW);
  }
  else if(r3 == 1 && r2 == 1 && r4 == 1 && 
           r1 == 1 && l3 == 1 && l2 == 1 && 
           l1 == 1 && l4 ==  1){
    digitalWrite(lf, HIGH);
    digitalWrite(lb, LOW);
    digitalWrite(rf, HIGH);
    digitalWrite(rb, LOW);
  }
  else{
    digitalWrite(lf, HIGH);
    digitalWrite(lb, LOW);
    digitalWrite(rf, HIGH);
    digitalWrite(rb, LOW);
  }
  
}
  


