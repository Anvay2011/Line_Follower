#include <Arduino.h>
#include "BluetoothSerial.h"
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <vector>
#include <Preferences.h>   // NVS storage

BluetoothSerial SerialBT;
std::vector<String> myList;   // path storage
Preferences prefs;

Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28);

// --- Motor pins ---
#define lf 14
#define lb 27
#define rf 13
#define rb 12
String shortestPath = "";  
int pathIndex = 0;
// --- Sensors ---
#define NUM_SENSORS 8
int stateVar = 0;              // variable you want to set
int lastButtonState = HIGH;  
int L4 = 26, L3 = 25, L2 = 33, L1 = 32;
int R1 = 35, R2 = 34, R3 = 15, R4 = 2;
int run = 0;
int end = 0;
int sensorPins[NUM_SENSORS] = {L4, L3, L2, L1, R1, R2, R3, R4};
int sensorValues[NUM_SENSORS];
int l4, l3, l2, l1, r1, r2, r3, r4;
float targetYaw = 0.0;   
// --- PID Params ---
int speed = 255;
int maxSpeed = speed;
int baseSpeed = 220;    // cruising forward speed when straight
int minSpeed = 150;     // minimum motor speed (avoid stalling)
int prevLeftSpeed = 0;
int prevRightSpeed = 0;
const int SLEW_LIMIT = 18;
float Kp = 10000000.0;
float Kp2 = 110.0;

// Behavior tuning
const int CENTER_DEADZONE = 200; // error units (0..7000) treated as "straight"
const int CENTER_LOW_INDEX = 3;  // index of left-center sensor
const int CENTER_HIGH_INDEX = 4; // index of right-center sensor

// Last known error (used for lost-line recovery)
int lastKnownError = 0;// --- Utils ---
float getYaw() {
  sensors_event_t event;
  bno.getEvent(&event);
  return event.orientation.x;
}

float wrapAngle(float angle) {
  if (angle > 180) angle -= 360;
  if (angle < -180) angle += 360;
  return angle;
}



// === Simplification Logic ===
String simplifyPath(String path) {
  bool changed = true;
  while (changed) {
    changed = false;

    if (path.indexOf("LUL") != -1) {
      path.replace("LUL", "S");
      changed = true;
    }
    else if (path.indexOf("RUR") != -1) {
      path.replace("RUR", "S");
      changed = true;
    }
    else if (path.indexOf("LUR") != -1) {
      path.replace("LUR", "U");
      changed = true;
    }
    else if (path.indexOf("RUL") != -1) {
      path.replace("RUL", "U");
      changed = true;
    }
    else if (path.indexOf("LUS") != -1) {
      path.replace("LUS", "R");
      changed = true;
    }
    else if (path.indexOf("SUL") != -1) {
      path.replace("SUL", "R");
      changed = true;
    }
    else if (path.indexOf("RUS") != -1) {
      path.replace("RUS", "L");
      changed = true;
    }
    else if (path.indexOf("SUR") != -1) {
      path.replace("SUR", "L");
      changed = true;
    }
    else if (path.indexOf("SUS") != -1) {
      path.replace("SUS", "U");
      changed = true;
    }
  }
  return path;
}

// === NVS ===
String readPathFromNVS() {
  prefs.begin("storage", true);
  String storedPath = prefs.getString("path", "");
  prefs.end();
  return storedPath;
}

void clearNVS() {
  prefs.begin("storage", false);
  prefs.clear();
  prefs.end();
  Serial.println("🗑️ Cleared NVS data.");
  SerialBT.println("🗑️ Cleared NVS data.");
}
void applyMotors(int leftPWM, int rightPWM) {
  leftPWM = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  // Slew limiter (smooth transitions)
  int dL = leftPWM - prevLeftSpeed;
  if (dL > SLEW_LIMIT) leftPWM = prevLeftSpeed + SLEW_LIMIT;
  else if (dL < -SLEW_LIMIT) leftPWM = prevLeftSpeed - SLEW_LIMIT;

  int dR = rightPWM - prevRightSpeed;
  if (dR > SLEW_LIMIT) rightPWM = prevRightSpeed + SLEW_LIMIT;
  else if (dR < -SLEW_LIMIT) rightPWM = prevRightSpeed - SLEW_LIMIT;

  // Drive left motor
  if (leftPWM >= 0) {
    analogWrite(lf, leftPWM);
    analogWrite(lb, 0);
  } else {
    analogWrite(lf, 0);
    analogWrite(lb, -leftPWM);
  }

  // Drive right motor
  if (rightPWM >= 0) {
    analogWrite(rf, rightPWM);
    analogWrite(rb, 0);
  } else {
    analogWrite(rf, 0);
    analogWrite(rb, -rightPWM);
  }

  prevLeftSpeed = leftPWM;
  prevRightSpeed = rightPWM;
}
void lineFollowP() {
for (int i = 0; i < 8; i++) {
    // invert so black line -> 1, white -> 0 (user requested that logic)
    sensorValues[i] = !digitalRead(sensorPins[i]);
  }
  // Weighted position (indices 0..7 => weights 0..7000)
  long numerator = 0;
  int activeCount = 0;
  for (int i = 0; i < 8; i++) {
    if (sensorValues[i]) {
      numerator += (long)i * 1000L;
      activeCount++;
    }
  }

  // If no sensors active -> lost line
  if (activeCount == 0) {
    // gentle search toward last known side (use lastKnownError sign)
    int steer = 0;
    if (lastKnownError > 0) steer = 80;    // steer right
    else if (lastKnownError < 0) steer = -80; // steer left
    else steer = 0; // unknown, go moderately forward

    int leftSpeed = baseSpeed - steer;
    int rightSpeed = baseSpeed + steer;

    // keep within min/max
    leftSpeed = constrain(leftSpeed, minSpeed, maxSpeed);
    rightSpeed = constrain(rightSpeed, minSpeed, maxSpeed);

    applyMotors(leftSpeed, rightSpeed);
    return;
  }

  int position = (int)(numerator / activeCount); // 0..7000
  const int center = 3500;
  int error = position - center; // negative -> line left, positive -> line right

  // Remember last known error for recovery
  lastKnownError = error;

  // If error is small => treat as straight line (no correction)
  if (abs(error) <= CENTER_DEADZONE) {
    int leftSpeed = baseSpeed;
    int rightSpeed = baseSpeed;
    applyMotors(leftSpeed, rightSpeed);
    return;
  }

  // Quick central-sensors shortcut: if only the two center sensors detect line, go straight
  bool onlyCenter = (sensorValues[CENTER_LOW_INDEX] && sensorValues[CENTER_HIGH_INDEX]);
  for (int i = 0; i < 8; i++) {
    if (i != CENTER_LOW_INDEX && i != CENTER_HIGH_INDEX && sensorValues[i]) {
      onlyCenter = false;
      break;
    }
  }
  if (onlyCenter) {
    int leftSpeed = baseSpeed;
    int rightSpeed = baseSpeed;
    applyMotors(leftSpeed, rightSpeed);
    return;
  }

  // Proportional correction (scale error so it maps well to PWM)
  // position range center..edge ~= 3500 -> use /3500 to normalize
  int rawCorrection = (int)(Kp * (float)error / 3500.0);

  // Constrain correction so P doesn't overshoot strongly on sharp errors
  int maxCorrection = baseSpeed - minSpeed; // prevent stopping one motor completely
  rawCorrection = constrain(rawCorrection, -maxCorrection, maxCorrection);

  // If the outer sensors are active, we can allow slightly larger corrections
  if (sensorValues[0] || sensorValues[7]) {
    // outermost sensor triggered -> increase correction margin slightly (still P-only)
    rawCorrection = constrain(rawCorrection, -maxCorrection, maxCorrection);
  }

  // Compute motor speeds
  int leftSpeed = baseSpeed - rawCorrection;
  int rightSpeed = baseSpeed + rawCorrection;

  // Ensure min and max
  leftSpeed = constrain(leftSpeed, minSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, minSpeed, maxSpeed);

  applyMotors(leftSpeed, rightSpeed);
}


void update() {
  r4 = !digitalRead(R4);
  r3 = !digitalRead(R3);
  r2 = !digitalRead(R2);
  r1 = !digitalRead(R1);
  l4 = !digitalRead(L4);
  l3 = !digitalRead(L3);
  l2 = !digitalRead(L2);
  l1 = !digitalRead(L1);
}
int conv(int spd){
  int k =160*200;
  int delay_time =k/spd;
  return delay_time;

}

void forward(int speed, int time){
  if ((time - 600)<0){
    time = 0;
  }
  else{
   time = time - 600;}
analogWrite(lf, speed);
    analogWrite(lb , 0);
    analogWrite(rf, speed);
    analogWrite(rb, 0);
    
    delay(time*(conv(speed)/1000.0));
}

void stop() {
  analogWrite(lf, 0); analogWrite(lb, 0);
  analogWrite(rf, 0); analogWrite(rb, 0);
}

void left2(int speed) {
  float startYaw = getYaw();
  float targetYawLocal = startYaw - 50.0f;
  if (targetYawLocal < 0) targetYawLocal += 360.0f;

  while (true) {
    float currentYaw = getYaw();
    float error = wrapAngle(targetYawLocal - currentYaw); // -180..+180 (signed shortest)
    float absError = fabs(error);

    // Done?
    if (absError <= 5.0f) break;

    // Slowdown profile (max = maxSpeed, min = 100)
    int turnSpeed;
    if (absError > 60)      turnSpeed = maxSpeed;
    else if (absError > 30) turnSpeed = (int)(maxSpeed * 0.7f);
    else if (absError > 10) turnSpeed = (int)(maxSpeed * 0.5f);
    else                    turnSpeed = 90;

    // Spin left: left reverse, right forward
    driveMotors(-turnSpeed, turnSpeed);
    delay(10);
  }
  while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  stop();
  update();
  if(r1 == 0 || l1 == 0){
    return ;
  }
  else if( r2 == 0 || r3 == 0 || r4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
  }
  else if( l2 == 0 || l3 == 0 || l4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  
  targetYaw = targetYawLocal;
  delay(50);
}

// ---- RIGHT (90° CW) ----
void right2(int speed) {
  float startYaw = getYaw();
  float targetYawLocal = startYaw + 50.0f;
  if (targetYawLocal >= 360.0f) targetYawLocal -= 360.0f;

  while (true) {
    float currentYaw = getYaw();
    float error = wrapAngle(targetYawLocal - currentYaw);
    float absError = fabs(error);

    if (absError <= 5.0f) break;

    int turnSpeed;
    if (absError > 60)      turnSpeed = maxSpeed;
    else if (absError > 30) turnSpeed = (int)(maxSpeed * 0.7f);
    else if (absError > 10) turnSpeed = (int)(maxSpeed * 0.5f);
    else                    turnSpeed = 90;

    // Spin right: left forward, right reverse
    driveMotors(turnSpeed, -turnSpeed);
    delay(10);
  }

  stop();
  while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
  stop();
   if(r1 == 0 || l1 == 0){
    return;
  }
  else if( r2 == 0 || r3 == 0 || r4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
  }
  else if( l2 == 0 || l3 == 0 || l4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  targetYaw = targetYawLocal;
  delay(50);
}
// ---- LEFT (90° CCW) ----
void left(int speed) {
  float startYaw = getYaw();
  float targetYawLocal = startYaw - 70.0f;
  if (targetYawLocal < 0) targetYawLocal += 360.0f;

  while (true) {
    float currentYaw = getYaw();
    float error = wrapAngle(targetYawLocal - currentYaw); // -180..+180 (signed shortest)
    float absError = fabs(error);

    // Done?
    if (absError <= 5.0f) break;

    // Slowdown profile (max = maxSpeed, min = 100)
    int turnSpeed;
    if (absError > 60)      turnSpeed = maxSpeed;
    else if (absError > 30) turnSpeed = (int)(maxSpeed * 0.7f);
    else if (absError > 10) turnSpeed = (int)(maxSpeed * 0.5f);
    else                    turnSpeed = 90;

    // Spin left: left reverse, right forward
    driveMotors(-turnSpeed, turnSpeed);
    delay(10);
  }
  
  stop();
  update();
  if(r1 == 0 || l1 == 0){
    return ;
  }
  else if( r2 == 0 || r3 == 0 || r4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
  }
  else if( l2 == 0 || l3 == 0 || l4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  
  targetYaw = targetYawLocal;
  delay(50);
}
void lineFollowP2(){
  int position = 0;
int activeCount = 0;
update(); // refresh sensor values

if (l4 == 0 || r4 == 0 || r3 == 0 || l3 == 0) {
    return;
}

// --- Use only L2, L1, R1, R2 ---
int smallSensorPins[4] = {L2, L1, R1, R2};
for (int i = 0; i < 4; i++) {
    int val = digitalRead(smallSensorPins[i]); // 0 = line, 1 = no line
    if (val == 0) { // detect line position
        position += i * 1000; // weighted position
        activeCount++;
    }
}

if (activeCount == 0) {
    // Lost line → crawl forward slowly
    analogWrite(lf, 80);
    analogWrite(rf, 80);
} else {
    int avgPos = position / activeCount;
    int center = ((4 - 1) * 1000) / 2; // center = 1500
    int error = avgPos - center;
    int correction = (int)(Kp2 * error / 1000.0);

    int leftSpeed = speed - correction;
    int rightSpeed = speed + correction;

    // Clamp speeds
    if (leftSpeed > maxSpeed) leftSpeed = maxSpeed;
    if (rightSpeed > maxSpeed) rightSpeed = maxSpeed;
    if (leftSpeed < 0) leftSpeed = 0;
    if (rightSpeed < 0) rightSpeed = 0;

    // Forward only
    analogWrite(lb, 0);
    analogWrite(rb, 0);
    analogWrite(lf, leftSpeed);
    analogWrite(rf, rightSpeed);

    delay(5);
}

}
// ---- RIGHT (90° CW) ----
void right(int speed) {
  float startYaw = getYaw();
  float targetYawLocal = startYaw + 70.0f;
  if (targetYawLocal >= 360.0f) targetYawLocal -= 360.0f;

  while (true) {
    float currentYaw = getYaw();
    float error = wrapAngle(targetYawLocal - currentYaw);
    float absError = fabs(error);

    if (absError <= 5.0f) break;

    int turnSpeed;
    if (absError > 60)      turnSpeed = maxSpeed;
    else if (absError > 30) turnSpeed = (int)(maxSpeed * 0.7f);
    else if (absError > 10) turnSpeed = (int)(maxSpeed * 0.5f);
    else                    turnSpeed = 90;

    // Spin right: left forward, right reverse
    driveMotors(turnSpeed, -turnSpeed);
    delay(10);
  }


  stop();
   if(r1 == 0 || l1 == 0){
    return;
  }
  else if( r2 == 0 || r3 == 0 || r4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
  }
  else if( l2 == 0 || l3 == 0 || l4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  targetYaw = targetYawLocal;
  delay(50);
}

// ---- U-TURN (180° shortest spin) ----
void u_turn(int speed) {
  float startYaw = getYaw();
  float targetYawLocal = startYaw + 160.0f;
  if (targetYawLocal >= 360.0f) targetYawLocal -= 360.0f;

  while (true) {
    float currentYaw = getYaw();
    float error = wrapAngle(targetYawLocal - currentYaw); // sign gives direction
    float absError = fabs(error);

    if (absError <= 5.0f) break;

    int turnSpeed;
    if (absError > 90)      turnSpeed = maxSpeed;
    else if (absError > 45) turnSpeed = (int)(maxSpeed * 0.7f);
    else if (absError > 15) turnSpeed = (int)(maxSpeed * 0.5f);
    else                    turnSpeed = 110;

    // Spin in direction of error (shortest path)
    if (error > 0)  driveMotors(turnSpeed, -turnSpeed);  // CW
    else            driveMotors(-turnSpeed, turnSpeed);  // CCW

    delay(10);
  }

  stop();
  targetYaw = targetYawLocal;
  delay(50);
}

void driveMotors(int leftPWM, int rightPWM) {
  // Clamp PWM values between -255 and 255
  leftPWM = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  if (leftPWM > 0) {
    analogWrite(lf, leftPWM);
    analogWrite(lb, 0);
  } else if (leftPWM < 0) {
    analogWrite(lf, 0);
    analogWrite(lb, -leftPWM);
  } else {
    analogWrite(lf, 0);
    analogWrite(lb, 0);
  }

  if (rightPWM > 0) {
    analogWrite(rf, rightPWM);
    analogWrite(rb, 0);
  } else if (rightPWM < 0) {
    analogWrite(rf, 0);
    analogWrite(rb, -rightPWM);
  } else {
    analogWrite(rf, 0);
    analogWrite(rb, 0);
  }
}


#define BUTTON_PIN 4  // your button connected to GPIO14 and GND

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP); // active-LOW button
SerialBT.begin("ESP32_BT_B");
  Serial.println("Bluetooth Ready!");
  SerialBT.println("Bluetooth Ready!");
  // --- Motor pins ---
  pinMode(23, OUTPUT);
  digitalWrite(23, HIGH);
  pinMode(lf, OUTPUT); 
  pinMode(lb, OUTPUT);
  pinMode(rf, OUTPUT); 
  pinMode(rb, OUTPUT);
  // --- Sensor pins ---
  for (int i = 0; i < NUM_SENSORS; i++) pinMode(sensorPins[i], INPUT);

  // --- Wait for button press before initializing IMU ---
  Serial.println("Waiting for button press to initialize IMU...");
  while (digitalRead(BUTTON_PIN) == HIGH) {
    delay(10);  // wait for press (LOW)
  }

  Serial.println("Button pressed! Initializing IMU...");
  if (!bno.begin()) {
    Serial.println("❌ Failed to initialize BNO055! Check wiring.");
    while (1);
  }
  bno.setExtCrystalUse(true);
  Serial.println("✅ IMU Initialized. Waiting 1 second...");
  delay(1000);

  stateVar = 0;  // reset the variable
  Serial.println("IMU Ready. Starting main process...");

  // --- Bluetooth setup delays (from your original code) ---
  delay(50);
  delay(5);
  delay(5);
 while (!SerialBT.hasClient()) delay(200);
  // --- Check if path already exists in NVS ---
  String storedPath = readPathFromNVS();
  if (storedPath != "") {
     Serial.println("📂 Found stored path in NVS.");
    SerialBT.println("📂 Found stored path in NVS.");
    Serial.println("Waiting for Bluetooth client...");
    SerialBT.println("Waiting for Bluetooth client...");

   

    Serial.println("📤 Sending shortest path...");
    SerialBT.println("📤 Sending shortest path...");
    SerialBT.println("Shortest Path: " + storedPath);
    shortestPath = storedPath;
    run = 1;
  }

  // --- Dry Run prep if no stored path ---
  delay(70);

  delay(50);
  digitalWrite(23, LOW);
}


void loop() {
shortestPath = "RRLRLLRLRLLSRSLRLL";
if (pathIndex >= shortestPath.length()) { 
          clearNVS(); 
     run = 0; 
        stop(); }


  update();

  // 🚨 Check if all sensors detect black → stop immediately
  bool allBlack = (l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1 &&
                   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1);

  if (allBlack) {
    stop();
    forward(speed,200);
    u_turn(speed);
    SerialBT.println("⚫ All sensors black — stopping and ending run.");
    Serial.println("⚫ All sensors black — stopping and ending run.");
    return;  // stop everything immediately
  }

  // 🌀 Check if current move is 'U' before junction logic
 

  // ---- Normal junction detection for L / R / S ----
  if ((l2 == 0 && l3 == 0 && l4 == 0) || (r2 == 0 && r3 == 0 && r4 == 0)) {
    if (pathIndex < shortestPath.length()) {
      char move = shortestPath[pathIndex++];

      if (move == 'L') {
                  SerialBT.println("left");

        forward(speed, 1100);
        left2(speed);

        if(r1 == 0 || l1 == 0){
    return;
  }
  else if( r2 == 0 || r3 == 0 || r4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
  }
  else if( l2 == 0 || l3 == 0 || l4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  delay(50);
      }
      else if (move == 'R') {
                  SerialBT.println("right");

        forward(speed, 900);
        right2(speed);

        if(r1 == 0 || l1 == 0){
    return;
  }
  else if( r2 == 0 || r3 == 0 || r4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
  }
  else if( l2 == 0 || l3 == 0 || l4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  delay(50);
      }
      else if (move == 'U') {
        forward(speed, 200);
        u_turn(speed);
      }
      else if (move == 'S') {
                  SerialBT.println("straight");

        forward(speed, 1000);
        stop();
      }
    }
  } 
  else {
    lineFollowP();
  }

}


