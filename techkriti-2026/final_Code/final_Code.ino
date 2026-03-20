#include <Arduino.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <vector>
#include <Arduino.h>
int tspeed=150;
float distance;
#define TRIG_PIN 17  // TX2
#define ECHO_PIN 39  // VN
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28);
int l3_value;
int l4_value;
int l2_value;
int start = 0;
// === Encoder settings & pins ===
#define L_ENC_A 19
#define L_ENC_B 23
#define R_ENC_A 5
#define R_ENC_B 18

volatile long leftCount = 0;
volatile long rightCount = 0;

const int CPR = 1414;                    // counts per revolution (your measured value)
const float wheel_circumference_cm = 13.2; 
// --- Motor pins ---
#define lf 14
#define lb 27
#define rf 13
#define rb 12
// --- Sensors ---
#define NUM_SENSORS 8
int stateVar = 0;              // variable you want to set
int lastButtonState = HIGH;  
int L4 = 26, L3 = 25, L2 = 33, L1 = 32;
int R1 = 35, R2 = 34, R3 = 15, R4 = 2;
int end = 0;
int sensorPins[NUM_SENSORS] = {L4, L3, L2, L1, R1, R2, R3, R4};
int sensorValues[NUM_SENSORS];
int l4, l3, l2, l1, r1, r2, r3, r4;
float targetYaw = 0.0;   
// Weights: L4=-35  L3=-25  L2=-15  L1=-5  R1=+5  R2=+15  R3=+25  R4=+35
const int WEIGHT[NUM_SENSORS] = {-35, -25, -15, -5, 5, 15, 25, 35};
const float MAX_ERROR = 35.0f;   // normalisation divisor

// ─────────────────────────────────────────────
//  PD PARAMETERS  (tune via Bluetooth "C")
// ─────────────────────────────────────────────
float Kp = 350.4f;   // start here, increase until it tracks curves
float Kd = 120.0f;  // increase if it wiggles on straights
float lastError = 0.0f;

// ─────────────────────────────────────────────
//  SPEED SETTINGS
// ─────────────────────────────────────────────
int baseSpeed = 200;
int maxSpeed  = 255;
int minSpeed  = 100;
int speed = 255;

// Behavior tuning
const int CENTER_DEADZONE = 200; // error units (0..7000) treated as "straight"
const int CENTER_LOW_INDEX = 3;  // index of left-center sensor
const int CENTER_HIGH_INDEX = 4; // index of right-center sensor

// Last known error (used for lost-line recovery)
int lastKnownError = 0;// --- Utils --- --- Utils ---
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


void pdLineFollow() {
  float weightedSum = 0.0f;
  int   activeCount = 0;

  for (int i = 0; i < NUM_SENSORS; i++) {
    if (digitalRead(sensorPins[i]) == 0) {
      float w = (i - 3.5f) * 10.0f;
      weightedSum += w;
      activeCount++;
    }
  }

  float error;
  if (activeCount == 0) {
    error = lastError;
  } else {
    error = (weightedSum / activeCount) / MAX_ERROR;
  }

  float derivative = error - lastError;
  float correction = (Kp * error) + (Kd * derivative);
  lastError = error;

update();
  if ( l4 == 0||l3 == 0) {
    analogWrite(lf, 0);    // left motor reverse
    analogWrite(lb, 100);
    analogWrite(rf, 255);  // right motor full forward
    analogWrite(rb, 0);
    return;
  }

  // ── OUTER RIGHT (R3 or R4 on line) ──
  if ( r3 == 0 || r4 == 0) {
    analogWrite(lf, 255);  // left motor full forward
    analogWrite(lb, 0);
    analogWrite(rf, 0);    // right motor reverse
    analogWrite(rb, 100);
    return;
  }

  // ── INNER ZONE (L2 to R2) — normal PD ──
  int leftSpeed  = constrain((int)(baseSpeed + correction), 0, maxSpeed);
  int rightSpeed = constrain((int)(baseSpeed - correction), 0, maxSpeed);

  analogWrite(lf, leftSpeed);  analogWrite(lb, 0);
  analogWrite(rf, rightSpeed); analogWrite(rb, 0);
}



void update() {
  r4 = digitalRead(R4);
  r3 = digitalRead(R3);
  r2 = digitalRead(R2);
  r1 = digitalRead(R1);
  l4 = digitalRead(L4);
  l3 = digitalRead(L3);
  l2 = digitalRead(L2);
  l1 = digitalRead(L1);
}


// ---------- NEW forward(speed, distance_cm) using driveMotors ----------
void forward(int spd, float distance_cm) {

  // Reset encoder counts
  leftCount = 0;
  rightCount = 0;

  // Convert target distance → encoder counts
  long targetCounts = (long)((distance_cm / wheel_circumference_cm) * CPR);

  // Start motors forward
  driveMotors(spd, spd);

  // Move until BOTH wheels reach the target
  while ((leftCount < targetCounts) && (rightCount < targetCounts)) {
    // Do nothing → just wait until encoders reach distance
    delay(1);  
  }

  // Stop motors
  stop();

}

// ---------- STOP function ----------
void stop() {
  analogWrite(lf, 0); analogWrite(lb, 0);
  analogWrite(rf, 0); analogWrite(rb, 0);
}

// ---------- Encoder ISRs ----------
void IRAM_ATTR isr_left() {
  int A = digitalRead(L_ENC_A);
  int B = digitalRead(L_ENC_B);
  if (A == B) leftCount++;
  else leftCount--;
}

void IRAM_ATTR isr_right() {
  int A = digitalRead(R_ENC_A);
  int B = digitalRead(R_ENC_B);
  if (A == B) rightCount++;
  else rightCount--;
}

void turnToYaw(float targetYaw) {
  unsigned long startTime = millis();

  while (true) {
    float currentYaw = getYaw();
    float error = wrapAngle(targetYaw - currentYaw); // -180 .. +180
    float absError = abs(error);
    update();
    if((l1 == 0 || r1 == 0)&& absError <45){
      break;
    }
    // Stop condition
    if (absError <= 2.0) break;
    if (millis() - startTime > 4000) break;  // safety timeout

    // Proportional speed control
    int turnSpeed = (int)(absError * 3.0);   // KP ≈ 3
    turnSpeed = constrain(turnSpeed, 70, 220);

    // Direction based on sign of error
    if (error > 0) {
      // CW
      driveMotors(turnSpeed, -turnSpeed);
    } else {
      // CCW
      driveMotors(-turnSpeed, turnSpeed);
    }

    delay(10);
  }

  stop();
  delay(50);
}
void left(int speed) {
  float startYaw = getYaw();
  float targetYaw = startYaw - 110.0;
  if (targetYaw < 0) targetYaw += 360.0;

  turnToYaw(targetYaw);
}
void right(int speed) {
  float startYaw = getYaw();
  float targetYaw = startYaw + 110.0;
  if (targetYaw >= 360.0) targetYaw -= 360.0;

  turnToYaw(targetYaw);
}


// ---- U-TURN (180° shortest spin) ----
void u_turn(int speed) {
  float startYaw = getYaw();
  float targetYaw = startYaw - 170.0;
  if (targetYaw < 0) targetYaw += 360.0;

  // Force CCW rotation
  while (true) {
    float currentYaw = getYaw();
    float error = wrapAngle(targetYaw - currentYaw);
      if((l1 == 0 || l2 == 0)&& abs(error) <45){
      break;
    }
    if (abs(error) <= 2.0) break;

    int turnSpeed = constrain(abs(error) * 3.0, 80, 220);

    driveMotors(-turnSpeed, turnSpeed);  // CCW ONLY
    delay(10);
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

void alignToLine(int alignSpeed = 150) {
  update();

  // Already aligned
  if (l1 == 0 || r1 == 0) {
    return;
  }

  // Line detected on RIGHT side → rotate RIGHT
  if (r2 == 0 || r3 == 0 || r4 == 0) {
    while (true) {
      update();
      if (l1 == 0 || r1 == 0) break;

      analogWrite(lf, alignSpeed);
      analogWrite(lb, 0);
      analogWrite(rf, 0);
      analogWrite(rb, alignSpeed);
    }
  }
  // Line detected on LEFT side → rotate LEFT
  else if (l2 == 0 || l3 == 0 || l4 == 0) {
    while (true) {
      update();
      if (l1 == 0 || r1 == 0) break;

      analogWrite(lf, 0);
      analogWrite(lb, alignSpeed);
      analogWrite(rf, alignSpeed);
      analogWrite(rb, 0);
    }
  }
}

#define BUTTON_PIN 4  // your button connected to GPIO14 and GND

#define led 16
void blinkLED(int times) {
  for (int i = 0; i < times; i++) {
    digitalWrite(led, HIGH);
    delay(250);
    digitalWrite(led, LOW);
    delay(250);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(BUTTON_PIN, INPUT_PULLDOWN);   // active-HIGH button
  pinMode(led, OUTPUT);
  digitalWrite(led, LOW);


  // --- Motor pins ---
  pinMode(lf, OUTPUT);
  pinMode(lb, OUTPUT);
  pinMode(rf, OUTPUT);
  pinMode(rb, OUTPUT);

  // --- Encoder pins ---
  pinMode(L_ENC_A, INPUT_PULLUP);
  pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP);
  pinMode(R_ENC_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isr_left, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isr_right, CHANGE);

  // --- Sensor pins ---
  for (int i = 0; i < NUM_SENSORS; i++) {
    pinMode(sensorPins[i], INPUT);
  }

  // ===============================
  //  LOAD STORED PATH FROM NVS
  // ===============================
  end = 0;


  // Wait for button press
  while (digitalRead(BUTTON_PIN) == LOW) {
    delay(5);
  }
  blinkLED(1);
  if (!bno.begin()) {
    while (1); // IMU failure
  }

  bno.setExtCrystalUse(true);
  delay(1000); // allow gyro to stabilize

  stateVar = 0;

  delay(50);

   

}
int pathIndex =0;
String shortestPath = "LRTRLKRLR";
void loop() {
  update();
  if ((l2 == 0 && l3 == 0 && l4 == 0) || (r2 == 0 && r3 == 0 && r4 == 0)) {
    if (pathIndex < shortestPath.length()) {
      char move = shortestPath[pathIndex++];

      if (move == 'L') {
stop();
        forward(speed, 6);
        left(speed);

  delay(50);
      }
      else if (move == 'R') {
stop();

        forward(speed, 6);
        right(speed);

  delay(50);
      }
      else if (move == 'T') {
        stop();
forward(speed, 6);
        while (true){
          update();
          if(r2 == 0 && r3 == 0 && r4 == 0){
            stop();
            break;
          }
        pdLineFollow();
        }
      }
      else if (move == 'S') {
        stop();
forward(speed, 6);
  while (true){
          update();
          if(l2 == 0 && l3 == 0 && l4 == 0){
            stop();
            break;
          }
        pdLineFollow();
        }
      }
      else if (move == 'K') {
        stop();
forward(speed, 6);

      }
    }
  } 

  pdLineFollow();


}