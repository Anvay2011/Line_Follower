#include <Arduino.h>
#define lf 14
#define lb 27
#define rf 13
#define rb 12
int speed = 100;
// **PID Constants**
#define BASE_SPEED 100
void setup() {
  Serial.begin(9600);

    // **Set motor driver pins as OUTPUT**
    pinMode(27, OUTPUT);
    pinMode(14, OUTPUT);
    pinMode(12, OUTPUT);
    pinMode(13, OUTPUT);
}

void loop() {
  digitalWrite(lf,HIGH);
  digitalWrite(lb,LOW);
  digitalWrite(rf,LOW);
  digitalWrite(rb,LOW);
  delay(1000);
  digitalWrite(lf,LOW);
  digitalWrite(lb,HIGH);
  digitalWrite(rf,LOW);
  digitalWrite(rb,LOW);
  delay(1000);
  digitalWrite(lf,LOW);
  digitalWrite(lb,LOW);
  digitalWrite(rf,HIGH);
  digitalWrite(rb,LOW);
  delay(1000);
  digitalWrite(lf,LOW);
  digitalWrite(lb,LOW);
  digitalWrite(rf,LOW);
  digitalWrite(rb,HIGH);
  delay(1000);
  
  
}
