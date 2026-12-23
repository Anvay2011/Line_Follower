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
int speed = 120;
int maxSpeed = speed;
float Kp = 335.0;
float Kp2 = 500.0;

// --- Utils ---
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
void lineFollowP() {
  int position = 0;
  int activeCount = 0;
  update(); // refresh sensor values
  if (l4 == 0 ||  r4 == 0 || r3 == 0 || l3 == 0) {
    return;
  }
  
  
  // --- Use only L2, L1, R1, R2 ---
  int smallSensorPins[4] = {L2, L1, R1, R2};

  for (int i = 0; i < 4; i++) {
    int val = digitalRead(smallSensorPins[i]); // 0 = line, 1 = no line
    if (val == 0) { // detect line
      position += i * 1000;  // weighted position
      activeCount++;
    }
  }

  if (activeCount == 0) {
    // Lost line → crawl forward slowly
    analogWrite(lf, 80);
    analogWrite(rf, 80);
  } else {
    int avgPos = position / activeCount;
    int center = ((4 - 1) * 1000) / 2;  // center = 1500
    int error = avgPos - center;

    int correction = (int)(Kp * error / 1000.0);
    int leftSpeed = speed - correction;
    int rightSpeed = speed + correction;

    // Clamp speeds
    if (leftSpeed > maxSpeed) leftSpeed = maxSpeed;
    if (rightSpeed > maxSpeed) rightSpeed = maxSpeed;
    if (leftSpeed < 0) leftSpeed = 0;
    if (rightSpeed < 0) rightSpeed = 0;

    // Forward only
    analogWrite(lb, 0); analogWrite(rb, 0);
    analogWrite(lf, leftSpeed);
    analogWrite(rf, rightSpeed);

        delay(5);

     
  }
}
void lineFollow2() {
  int position = 0;
  int activeCount = 0;
  update();
  
  for (int i = 0; i < 8; i++) {
    sensorValues[i] = digitalRead(sensorPins[i]); // 0 = line, 1 = no line
    if (sensorValues[i] == 0) {                   // detect line
      position += i * 1000;   // weighted position
      activeCount++;
    }
  }

  if (activeCount == 0) {
    // Lost line → crawl forward
    analogWrite(lf, 80);
    analogWrite(rf, 80);
  } else {
    int avgPos = position / activeCount;
    int center = ((8 - 1) * 1000) / 2;  // = 3500
    int error = avgPos - center;

    int correction = (int)(Kp2 * error / 1000.0);
    int leftSpeed = speed - correction;
    int rightSpeed = speed + correction;

    // Clamp
    if (leftSpeed > maxSpeed) leftSpeed = maxSpeed;
    if (rightSpeed > maxSpeed) rightSpeed = maxSpeed;
    if (leftSpeed < 0) leftSpeed = 0;
    if (rightSpeed < 0) rightSpeed = 0;

    // Forward only
    analogWrite(lb, 0); analogWrite(rb, 0);
    analogWrite(lf, leftSpeed);
    analogWrite(rf, rightSpeed);
    delay(5);

  }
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


void left(int maxSpeed) {
  int minSpeed = 100;
  int currentSpeed = maxSpeed;

  // Phase 1: Turn until outer sensor L4 detects line
  while (true) {
    update();
    if (l4 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, currentSpeed);
    analogWrite(rf, currentSpeed);
    analogWrite(rb, 0);
  }

  // Phase 2: Gradually reduce speed until inner sensor L1 detects line
  while (true) {
    update();
    if (l1 == 0) break;

    // Calculate speed linearly between maxSpeed → minSpeed
    int distance = 1; // placeholder for progress, can be dynamic
    currentSpeed = max(minSpeed, currentSpeed - 10); // decrement gradually
    analogWrite(lf, 0);
    analogWrite(lb, currentSpeed);
    analogWrite(rf, currentSpeed);
    analogWrite(rb, 0);
  }

  stop();
}

void right(int maxSpeed) {
  int minSpeed = 100;
  int currentSpeed = maxSpeed;

  // Phase 1: Turn until outer sensor R4 detects line
  while (true) {
    update();
    if (r4 == 0) break;
    analogWrite(lf, currentSpeed);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, currentSpeed);
  }

  // Phase 2: Gradually reduce speed until inner sensor R1 detects line
  while (true) {
    update();
    if (r1 == 0) break;

    // Linearly reduce speed
    currentSpeed = max(minSpeed, currentSpeed - 20); // decrement gradually
    analogWrite(lf, currentSpeed);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, currentSpeed);
  }

  stop();
}

void u_turn(int maxSpeed){
  int minSpeed = 100;
  int currentSpeed = maxSpeed;

  // Perform first 90° turn (gyro-assisted)
  turnLeftGyro90();

  // Phase 1: Turn until outer sensor L4 detects line
  while (true) {
    update();
    if (l4 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, currentSpeed);
    analogWrite(rf, currentSpeed);
    analogWrite(rb, 0);
  }

  // Phase 2: Gradually reduce speed until inner sensor L1 detects line
  while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;

    currentSpeed = max(minSpeed, currentSpeed - 20);
    analogWrite(lf, 0);
    analogWrite(lb, currentSpeed);
    analogWrite(rf, currentSpeed);
    analogWrite(rb, 0);
  }

  stop();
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
void turnLeftGyro90() {
  float startYaw = getYaw();
  float target = startYaw - 90;
  if (target < 0) target += 360;

  while (true) {
    float yaw = getYaw();
    float error = wrapAngle(target - yaw);
    float absError = abs(error);

    // Slow down as you get close to target
    int dynamicSpeed = map(absError, 0, 45, 150, speed);
    dynamicSpeed = constrain(dynamicSpeed, 150, speed);

    // Spin left (counterclockwise)
    driveMotors(-dynamicSpeed, dynamicSpeed);

    delay(5);

    if (absError < 3) break;
    delay(20);
  }

  stop();
  targetYaw = target; // update to new heading
  Serial.println("Turn complete!");
}

#define BUTTON_PIN 4  // your button connected to GPIO14 and GND

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP); // active-LOW button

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

  // --- Check if path already exists in NVS ---
  String storedPath = readPathFromNVS();
  if (storedPath != "") {
    delay(340);
    shortestPath = storedPath;
    run = 1;
  }

  // --- Dry Run prep if no stored path ---
  delay(70);

  delay(50);
  digitalWrite(23, LOW);
}


void loop() {
  String storedPath = readPathFromNVS();
   int buttonState = digitalRead(BUTTON_PIN);

  // Detect button press (HIGH -> LOW transition)
   
  if(run == 0){
    if (end == 1){
      stop();
      delay(100);
digitalWrite(23,HIGH);
    if(storedPath == ""){
      String rawPath = "";
      for (auto &s : myList) rawPath += s;

      delay(10);
      // Simplify step-by-step
      String shortest = simplifyPath(rawPath);

      // Store shortest path in NVS
      prefs.begin("storage", false);
      prefs.putString("path", shortest);
      prefs.end();

      delay(10);
    }
    while (1); // stop
    }else{
    update();
  if (r3 == 0 && r4 == 0 && l3 == 0 && l4 == 0 && r2 == 0 && r1 == 0 && l2 == 0 && l1 == 0) {
    stop();
    forward(speed,1000);
    stop();

    update();

    if (r3 == 0 && r4 == 0 && l3 == 0 && l4 == 0 && r2 == 0 && r1 == 0 && l2 == 0 && l1 == 0) {
      end = 1;
delay(30);
   } else {
    
      float startYaw = getYaw();
      float target = startYaw - 90;
      if (target < 0) target += 360;
      left(speed);
      float end_yaw = getYaw();
      float error = wrapAngle(end_yaw - target);
      if (abs(error) <= 50) {
        myList.push_back("L"); 
delay(30);      }
    }
    return;
  } 

  else if (r3 == 1 && r4 == 1 && l3 == 0 && l4 == 0 && l2 == 0) {
    stop();
    forward(speed,1000);
    stop();
    update();

    if (r3 == 1 && r4 == 1 && l3 == 0 && l4 == 0 && l2 == 0){
delay(30);      end = 1;
    }
    else{
    float startYaw = getYaw();
    float target = startYaw - 90;
    if (target < 0) target += 360;
    left(speed);
    float end_yaw = getYaw();
    float error = wrapAngle(end_yaw - target);
    if (abs(error) <= 50) {
delay(30);       myList.push_back("L");
    }
    return;}
  }  

  else if (r3 == 0 && r4 == 0 && l3 == 1 && l4 == 1 && r2 == 0) {
    float startYaw = getYaw();
delay(30);     stop();
forward(speed,1000);
    stop();
    update();
    if(r3 == 0 && r4 == 0 && l3 == 1 && l4 == 1){
      end = 1;
delay(30);     }else{
    if (r3 == 1 && r4 == 1 && l3 == 1 && l4 == 1 && r2 == 1 && r1 == 1 && l2 == 1 && l1 == 1) {
      float target = startYaw + 80;
      if (target < 0) target -= 360;
      right(speed);
      float end_yaw = getYaw();
      float error = wrapAngle(end_yaw - target);
      if (abs(error) <= 40) {
delay(30);         myList.push_back("R");
      } 
    } else {
      float target = startYaw ;
      if (target < 0) target -= 360;
      float end_yaw = getYaw();
      float error = wrapAngle(end_yaw - target);
      if (abs(error) <= 20) {
delay(30);         myList.push_back("S");
      } 
      return;
    }
    return;
  } }

  else if (r3 == 1 && r4 == 1 && l3 == 1 && l4 == 1 && r2 == 1 && r1 == 1 && l2 == 1 && l1 == 1) {
    forward(speed,200);
    float startYaw = getYaw();
    float target = startYaw - 180;
    if (target < 0) target += 360;
    u_turn(speed);
    float end_yaw = getYaw();
    float error = wrapAngle(end_yaw - target);
    if (abs(error) <= 25) {
      delay(30);
      myList.push_back("U");
    } 
    return;
  }
 else if(
  // Far right only (R4 = 0, everything else = 1)
  
  // Far left only (L4 = 0, everything else = 1)
  (l4 == 0 && l3 == 1 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Slightly left (L3 = 0)
  (l3 == 0 && l4 == 1 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Mid-left (L2 & L3 = 0)
  (l2 == 0 && l3 == 0 && l4 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Diagonal left (L4 & L2 = 0, L3 = 1)
  (l4 == 0 && l3 == 1 && l2 == 0 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Both far-left sensors detect line (L4 & L3 = 0)
  (l4 == 0 && l3 == 0 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Far-left & inner-mid (L4 & L2 = 0)
  (l4 == 0 && l2 == 0 && l3 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // ✅ Both outermost detect line (L4 & R4 = 0, others 1)
  (l4 == 0 && r4 == 0 &&
   l3 == 1 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1) ||

  // ✅ Both mid-outer detect line (L3 & R3 = 0, others 1)
  (l3 == 0 && r3 == 0 &&
   l4 == 1 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r4 == 1)
)

{
    while (true) {
    update();
    if (l1 == 0) break;
 // placeholder for progress, can be dynamic// decrement gradually
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  else if(
  // Far right only (R4 = 0, everything else = 1)
  (
  // Far right only (R4 = 0, everything else = 1)
  (r4 == 0 && r3 == 1 && r2 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Slightly right (R3 = 0, rest 1)
  (r3 == 0 && r4 == 1 && r2 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Mid-right (R2 & R3 = 0)
  (r2 == 0 && r3 == 0 && r4 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Diagonal right (R4 & R2 = 0, R3 = 1)
  (r4 == 0 && r3 == 1 && r2 == 0 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Both far-right sensors detect line (R4 & R3 = 0)
  (r4 == 0 && r3 == 0 && r2 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Far-right & inner-mid detect line (R4 & R2 = 0)
  (r4 == 0 && r2 == 0 && r3 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1)
)

)
{
   while (true) {
    update();
    if (r1 == 0) break;

    // Linearly reduce speed/ decrement gradually
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
}
  // === P CONTROLLER LINE FOLLOWING ===
  else {
    lineFollowP();
  }}}
  else if (run == 1) {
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
    clearNVS();
    run = 0;
    SerialBT.println("⚫ All sensors black — stopping and ending run.");
    Serial.println("⚫ All sensors black — stopping and ending run.");
    return;  // stop everything immediately
  }

  // 🌀 Check if current move is 'U' before junction logic
 

  // ---- Normal junction detection for L / R / S ----
  if ((l3 == 0 && l4 == 0) || (r3 == 0 && r4 == 0)) {
    if (pathIndex < shortestPath.length()) {
      char move = shortestPath[pathIndex++];
delay(30);       SerialBT.println(move);

      if (move == 'L') {
        stop();
delay(30);         
forward(speed, 900);
        left(speed);
      }
      else if (move == 'R') {
        stop();
delay(30);         
forward(speed, 900);
        right(speed);
      }
      else if (move == 'U') {
        stop();
delay(30);         forward(speed, 200);
        u_turn(speed);
      }
      else if (move == 'S') {
        stop();
delay(30);         forward(speed, 400);
      }
    }
  } 
  else {
    lineFollowP();
  }
}

}


