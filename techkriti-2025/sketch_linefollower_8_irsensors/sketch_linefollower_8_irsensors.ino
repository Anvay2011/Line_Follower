const int rf = 13;
const int rb = 12;
const int lf = 14;
const int lb = 27;
//motor pins

const int ir1 = 26;
const int ir2 = 25;
const int ir3 = 33;
const int ir4 = 32;
const int ir5 = 35;
const int ir6 = 34;
const int ir7 = 15;
const int ir8 = 2;
//ir pins

void Forward(){
analogWrite(rf, 120);
analogWrite(rb, 0);
analogWrite(lf, 120);
analogWrite(lb, 0);
}
void Backward(){
analogWrite(rf, 0);
analogWrite(rb, 120);
analogWrite(lf, 0);
analogWrite(lb, 120);
}
void Right(){
analogWrite(rf, 0);
analogWrite(rb, 120);
analogWrite(lf, 120);
analogWrite(lb, 0);
}
void Left(){
analogWrite(rf, 120);
analogWrite(rb, 0);
analogWrite(lf, 0);
analogWrite(lb, 120);
}
void Stop(){
analogWrite(rf, 0);
analogWrite(rb, 0);
analogWrite(lf, 0);
analogWrite(lb, 0);
}
void setup() {
  // put your setup code here, to run once:
  pinMode(rf, OUTPUT);
  pinMode(rb, OUTPUT);
  pinMode(lf, OUTPUT);
  pinMode(lb, OUTPUT);

  pinMode(ir1, INPUT);
  pinMode(ir2, INPUT);
  pinMode(ir3, INPUT);
  pinMode(ir4, INPUT);
  pinMode(ir5, INPUT);
  pinMode(ir6, INPUT);
  pinMode(ir7, INPUT);
  pinMode(ir8, INPUT);

  Serial.begin(115200);
}

void loop() {
  // put your main code here, to run repeatedly:
//SINGLE IR CONDITIONS
if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Forward();
Serial.println("ALL HIGH");
}
else if (digitalRead(ir1) == LOW && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir1");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == LOW && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir2");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == LOW && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir3");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == LOW && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Forward();
Serial.println("ir4");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == LOW && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Forward();
Serial.println("ir5");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == LOW && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Right();
Serial.println("ir6");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == LOW && digitalRead(ir8) == HIGH){
Right();
Serial.println("ir7");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == LOW){
Right();
Serial.println("ir8");
}
//DOUBLE IR CONDITIONS
else if (digitalRead(ir1) == LOW && digitalRead(ir2) == LOW && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir1 & ir2");
}
else if (digitalRead(ir1) == LOW && digitalRead(ir2) == HIGH && digitalRead(ir3) == LOW && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir1 & ir3");
}
else if (digitalRead(ir1) == LOW && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == LOW && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir1 & ir4");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == LOW && digitalRead(ir3) == LOW && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir2 & ir3");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == LOW && digitalRead(ir3) == HIGH && digitalRead(ir4) == LOW && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir2 & ir4");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == LOW && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == LOW && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir2 & ir5");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == LOW && digitalRead(ir4) == LOW && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir3 & ir4");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == LOW && digitalRead(ir4) == HIGH && digitalRead(ir5) == LOW && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir3 & ir5");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == LOW && digitalRead(ir5) == HIGH && digitalRead(ir6) == LOW && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Right();
Serial.println("ir4 & ir6");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == LOW && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == LOW && digitalRead(ir8) == HIGH){
Right();
Serial.println("ir4 & ir7");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == LOW && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == LOW){
Right();
Serial.println("ir4 & ir8");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == LOW && digitalRead(ir6) == LOW && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Right();
Serial.println("ir5 & ir6");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == LOW && digitalRead(ir6) == HIGH && digitalRead(ir7) == LOW && digitalRead(ir8) == HIGH){
Right();
Serial.println("ir5 & ir7");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == LOW && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == LOW){
Right();
Serial.println("ir5 & ir8");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == LOW && digitalRead(ir7) == LOW && digitalRead(ir8) == HIGH){
Right();
Serial.println("ir6 & ir7");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == LOW && digitalRead(ir7) == HIGH && digitalRead(ir8) == LOW){
Right();
Serial.println("ir6 & ir8");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == LOW && digitalRead(ir8) == LOW){
Right();
Serial.println("ir7 & ir8");
}
//FOR 90 DEGREE TURNS (LEFT)
else if (digitalRead(ir1) == LOW && digitalRead(ir2) == LOW && digitalRead(ir3) == LOW && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir1,2,3");
}
else if (digitalRead(ir1) == LOW && digitalRead(ir2) == LOW && digitalRead(ir3) == LOW && digitalRead(ir4) == LOW && digitalRead(ir5) == HIGH && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir1,2,3,4");
}
else if (digitalRead(ir1) == LOW && digitalRead(ir2) == LOW && digitalRead(ir3) == LOW && digitalRead(ir4) == LOW && digitalRead(ir5) == LOW && digitalRead(ir6) == HIGH && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir1,2,3,4,5");
}
else if (digitalRead(ir1) == LOW && digitalRead(ir2) == LOW && digitalRead(ir3) == LOW && digitalRead(ir4) == LOW && digitalRead(ir5) == LOW && digitalRead(ir6) == LOW && digitalRead(ir7) == HIGH && digitalRead(ir8) == HIGH){
Left();
Serial.println("ir1,2,3,4,5,6");
}
//FOR 90 DEGREE TURNS (RIGHT)
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == HIGH && digitalRead(ir6) == LOW && digitalRead(ir7) == LOW && digitalRead(ir8) == LOW){
Right();
Serial.println("ir6,7,8");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == HIGH && digitalRead(ir5) == LOW && digitalRead(ir6) == LOW && digitalRead(ir7) == LOW && digitalRead(ir8) == LOW){
Right();
Serial.println("ir5,6,7,8");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == HIGH && digitalRead(ir4) == LOW && digitalRead(ir5) == LOW && digitalRead(ir6) == LOW && digitalRead(ir7) == LOW && digitalRead(ir8) == LOW){
Right();
Serial.println("ir4,5,6,7,8");
}
else if (digitalRead(ir1) == HIGH && digitalRead(ir2) == HIGH && digitalRead(ir3) == LOW && digitalRead(ir4) == LOW && digitalRead(ir5) == LOW && digitalRead(ir6) == LOW && digitalRead(ir7) == LOW && digitalRead(ir8) == LOW){
Right();
Serial.println("ir3,4,5,6,7,8");
}
//eeeee
else if (digitalRead(ir1) == LOW && digitalRead(ir2) == LOW && digitalRead(ir3) == LOW && digitalRead(ir4) == LOW && digitalRead(ir5) == LOW && digitalRead(ir6) == LOW && digitalRead(ir7) == LOW && digitalRead(ir8) == LOW){
int aneesh= random(3);
  if (aneesh==(1)) {
Right();
Serial.println("ALL LOW RIGHT");
  }
  else if (aneesh==(2))
Left();
Serial.println("ALL LOW LEFT");
}
else {
Forward();
Serial.println("FORWARD");
}
}
