int ir0 = 34;
int ir1 = 35;
int ir2 = 32;
int ir3 = 33;
int ir4 = 25;
int ir5 = 26;
int ir6 = 27;
int ir7 = 14;

void setup() {
  pinMode(ir0, INPUT);
  pinMode(ir1, INPUT);
  pinMode(ir2, INPUT);
  pinMode(ir3, INPUT);
  pinMode(ir4, INPUT);
  pinMode(ir5, INPUT);
  pinMode(ir6, INPUT);
  pinMode(ir7, INPUT);
  Serial.begin(9600);
}

void loop() {
  if (digitalRead(ir1) == HIGH  ){
    Serial.println("ir1 is detecting black");
  }
  else if (digitalRead(ir2) == HIGH  ){
    Serial.println("ir2 is detecting black");
  }
  else if (digitalRead(ir3) == HIGH  ){
    Serial.println("ir3 is detecting black");
  }
  else if (digitalRead(ir4) == HIGH  ){
    Serial.println("ir4 is detecting black");
  }
  else if (digitalRead(ir5) == LOW  ){
    Serial.println("ir2 is detecting black");
  }
  else if (digitalRead(ir6) == HIGH  ){
    Serial.println("ir6 is detecting black");
  }
  else if (digitalRead(ir7) == HIGH  ){
    Serial.println("ir7 is detecting black");
  }
  else if (digitalRead(ir0) == HIGH  ){
    Serial.println("ir0 is detecting black");
  }
}
