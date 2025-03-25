#include <Arduino.h>// Create Bluetooth object

#define lf 14
#define lb 27
#define rf 13
#define rb 12
#define NUM_SENSORS 8
int node_counter = 0;
#define A 21
#define B 19
#define C 18
#define D 5
int node_a;
int node_b;
int node_c;
int node_d;
String binary;
bool binary_val = false;
int start_count = 0;
int t_counter = 0;
int TrigPin = 22;
int EchoPin = 23;
int distance;
int ir_R = 23;
int ir_L = 4;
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
 // Create Bluetooth objec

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
     pinMode(A, INPUT);
    pinMode(B, INPUT);
    pinMode(C, INPUT);
    pinMode(D, INPUT);
     pinMode(ir_R, INPUT);
    pinMode(ir_L, INPUT);
    pinMode(TrigPin, OUTPUT);
    pinMode(EchoPin, INPUT);
}




String node(int a, int b, int c, int d) {
    if (a == 1 && b == 0 && c == 0 && d == 0) {
        return "1000";
    } else if (a == 0 && b == 1 && c == 0 && d == 0) {
        return "0100";
    } else if (a == 0 && b == 0 && c == 1 && d == 0) {
        return "0010";
    } else if (a == 0 && b == 0 && c == 0 && d == 1) {
        return "0001";
    } else if (a == 1 && b == 1 && c == 0 && d == 0) {
        return "1100";
    } else if (a == 1 && b == 0 && c == 1 && d == 0) {
        return "1010";
    } else if (a == 1 && b == 0 && c == 0 && d == 1) {
        return "1001";
    } else if (a == 0 && b == 1 && c == 1 && d == 0) {
        return "0110";
    } else if (a == 0 && b == 1 && c == 0 && d == 1) {
        return "0101";
    } else if (a == 0 && b == 0 && c == 1 && d == 1) {
        return "0011";
    } else if (a == 1 && b == 1 && c == 1 && d == 0) {
        return "1110";
    } else if (a == 1 && b == 1 && c == 0 && d == 1) {
        return "1101";
    } else if (a == 1 && b == 0 && c == 1 && d == 1) {
        return "1011";
    } else if (a == 0 && b == 1 && c == 1 && d == 1) {
        return "0111";
    } else if (a == 1 && b == 1 && c == 1 && d == 1) {
        return "1111";
    }
    else if(a==0&& b == 0 && c == 0 && d == 0 ){
      return "0000";
    }
}

void loop() {
  unsigned long currentMillis = millis();

    r4 = digitalRead(R4);
    r3 = digitalRead(R3);
    r2 = digitalRead(R2);
    r1 = digitalRead(R1);
    l4 = digitalRead(L4);
    l3 = digitalRead(L3);
    l2 = digitalRead(L2);
    l1 = digitalRead(L1);

    int a = digitalRead(A);
    int b = digitalRead(B);
    int c = digitalRead(C);
    int d = digitalRead(D);
    int ir_r = digitalRead(ir_R);
    int ir_l = digitalRead(ir_L);
    if(r1 ==0 && l1 == 0 && r3 == 1 && r4 == 1 && l3 == 1 && l4 == 1 && r2 ==1 && l2 == 1){
      if(ir_r == 1 || ir_l == 1){
        binary_val = false;
      }
      else if(c == 0 && d == 0 && a == 0 && d==0){
        binary_val = false;
      }
      else if(c == 1 && d == 1 && ir_l == 0 && ir_r == 0 ){
        binary_val = true;
      }
      else if(a == 1 && c== 1 && r2 == 0 ){
        binary_val = false;
        t_counter = 0;
      }
      else if(a == 1 && c== 1 && r2 == 1){
        binary_val = true;
      }
      else if(b == 1 && d== 1 && l2 == 0 ){
        binary_val = false;
        t_counter = 0 ;
      }
      else if(b == 1 && d== 1){
        binary_val = true;}
      else if(c == 1 && ir_l == 0){
        binary_val = true;
      }
      else if(c == 1 && ir_l == 1){
        binary_val = false;
      }
      else if(d == 1 && ir_r == 0){
        binary_val = true;
      }
      else if(d == 1 && ir_r == 1){
        binary_val = false;
      }
      else if(c==0 && d == 0 && ir_r == 0 && ir_l == 0 && a == 1 || b == 1){
        binary_val = true;
      }
      if(binary_val == true){
        t_counter = t_counter + 1;
        Serial.println(t_counter);
        if(t_counter >= 65){
          t_counter = 0;
        binary = node(a,b,c,d);
        Serial.println(binary);
        digitalWrite(lf, LOW);
    digitalWrite(lb, LOW);
    digitalWrite(rf, LOW);
    digitalWrite(rb, LOW);
    delay(1000);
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