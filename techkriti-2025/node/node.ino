#include <Arduino.h>

#define A 21
#define B 19
#define C 18
#define D 5

void setup() {
    Serial.begin(9600); // Initialize serial communication
    pinMode(A, INPUT);
    pinMode(B, INPUT);
    pinMode(C, INPUT);
    pinMode(D, INPUT);
}

void loop() {
    int a = digitalRead(A);
    int b = digitalRead(B);
    int c = digitalRead(C);
    int d = digitalRead(D);
    
    if (a == 1 && b == 0 && c == 0 && d == 0) {
        Serial.println("1000");
    } else if (a == 0 && b == 1 && c == 0 && d == 0) {
        Serial.println("0100");
    } else if (a == 0 && b == 0 && c == 1 && d == 0) {
        Serial.println("0010");
    } else if (a == 0 && b == 0 && c == 0 && d == 1) {
        Serial.println("0001");
    } else if (a == 1 && b == 1 && c == 0 && d == 0) {
        Serial.println("1100");
    } else if (a == 1 && b == 0 && c == 1 && d == 0) {
        Serial.println("1010");
    } else if (a == 1 && b == 0 && c == 0 && d == 1) {
        Serial.println("1001");
    } else if (a == 0 && b == 1 && c == 1 && d == 0) {
        Serial.println("0110");
    } else if (a == 0 && b == 1 && c == 0 && d == 1) {
        Serial.println("0101");
    } else if (a == 0 && b == 0 && c == 1 && d == 1) {
        Serial.println("0011");
    } else if (a == 1 && b == 1 && c == 1 && d == 0) {
        Serial.println("1110");
    } else if (a == 1 && b == 1 && c == 0 && d == 1) {
        Serial.println("1101");
    } else if (a == 1 && b == 0 && c == 1 && d == 1) {
        Serial.println("1011");
    } else if (a == 0 && b == 1 && c == 1 && d == 1) {
        Serial.println("0111");
    } else if (a == 1 && b == 1 && c == 1 && d == 1) {
        Serial.println("1111");
    } else {
        Serial.println("0000");
    }
    
    delay(500); // Small delay to avoid spamming output
}
