#include <Arduino.h>

#define A 2 
#define B 3
#define C 4
#define D 5
int node_a;
int node_b;
int node_c;
int node_d;
String binary;
int node_counter = 0;
void setup() {
    Serial.begin(9600); // Initialize serial communication
    pinMode(A, INPUT);
    pinMode(B, INPUT);
    pinMode(C, INPUT);
    pinMode(D, INPUT);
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
    } else if (a == 0 && b == 0 && c == 0 && d == 0) {
        return "0000";
    }
    return "ERROR";  // In case of an invalid input
}


void loop() {
  int a = !digitalRead(A);
  int b = !digitalRead(B);
  int c = !digitalRead(C);
  int d = !digitalRead(D);
  if(c==1 && d == 0 && l3 == 1 & l4 == 1){
    node_a = a;
    node_b = b;
    node_c = c;
    node_d = d;
    node_counter = node_counter+1
    binary = node(node_a,node_b,node_c,node_d);
  } 
  else if(c==0 && d == 1 && r3 == 1 & r4 == 1){
    node_a = a;
    node_b = b;
    node_c = c;
    node_d = d;
    node_counter = node_counter+1
    binary = node(node_a,node_b,node_c,node_d);
  }  
  else if(c==0 && d == 0 && l3 == 1 & l4 == 1 && r3 == 1 & r4 == 1){
    if(a == 1 || b == 1){
      node_a = a;
      node_b = b;
      node_c = c;
      node_d = d;
      node_counter = node_counter+1
      binary = node(node_a,node_b,node_c,node_d);
    }
    else if(a == 0 && b == 0 && node_counter>1){
      node_a = a;
      node_b = b;
      node_c = c;
      node_d = d;
      node_counter = node_counter+1
      binary = node(node_a,node_b,node_c,node_d);
    }
  }  
}
