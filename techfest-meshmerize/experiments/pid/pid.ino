#include <Arduino.h>
#include "BluetoothSerial.h"

// === BLUETOOTH ===
BluetoothSerial SerialBT;

// === MOTOR PINS ===
#define lf 14
#define lb 27
#define rf 13
#define rb 12

// === STATUS LED ===
#define STATUS_LED 23

// === SENSOR PINS ===
#define L4 26
#define L3 25
#define L2 33
#define L1 32
#define R1 35
#define R2 34
#define R3 15
#define R4 2

int sensorPins[8] = {L4, L3, L2, L1, R1, R2, R3, R4};
int sensorValues[8]; // 1 = line detected (black), 0 = no line

// === CONTROL VARIABLES ===
float Kp = 130.0;       // proportional gain (tune via BT)
bool running = false;
int inputStage = 0;

int baseSpeed = 220;    // cruising forward speed when straight
int maxSpeed = 255;     // absolute motor limit
int minSpeed = 150;     // minimum motor speed (avoid stalling)
int prevLeftSpeed = 0;
int prevRightSpeed = 0;
const int SLEW_LIMIT = 18;    // limit change per loop for smoothness

// Behavior tuning
const int CENTER_DEADZONE = 200; // error units (0..7000) treated as "straight"
const int CENTER_LOW_INDEX = 3;  // index of left-center sensor
const int CENTER_HIGH_INDEX = 4; // index of right-center sensor

// Last known error (used for lost-line recovery)
int lastKnownError = 0;

// === HELPERS ===
void updateSensors() {
  for (int i = 0; i < 8; i++) {
    // invert so black line -> 1, white -> 0 (user requested that logic)
    sensorValues[i] = !digitalRead(sensorPins[i]);
  }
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

void stopMotors() {
  applyMotors(0, 0);
}

// === P-ONLY LINE FOLLOWER (improved straight-line handling) ===
void lineFollowP() {
  updateSensors();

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

// === BLUETOOTH COMMANDS ===
void handleBluetooth() {
  if (!SerialBT.available()) return;
  String input = SerialBT.readStringUntil('\n');
  input.trim();

  if (running && input.equalsIgnoreCase("N")) {
    running = false;
    digitalWrite(STATUS_LED, LOW);
    stopMotors();
    SerialBT.println("🛑 Stopped. Enter new Kp:");
    inputStage = 1;
    return;
  }

  if (!running) {
    if (inputStage == 1) {
      float newKp = input.toFloat();
      if (newKp > 0) {
        Kp = newKp;
        SerialBT.printf("✅ Kp = %.2f\n", Kp);
      } else {
        SerialBT.println("Invalid Kp.");
      }
      inputStage = 0;
      return;
    }

    if (input.equalsIgnoreCase("S")) {
      running = true;
      lastKnownError = 0;
      prevLeftSpeed = prevRightSpeed = 0;
      digitalWrite(STATUS_LED, HIGH);
      SerialBT.printf("🚗 Started with Kp = %.2f\n", Kp);
      return;
    }

    if (input.equalsIgnoreCase("V")) {
      updateSensors();
      SerialBT.print("Sensors (0..7): ");
      for (int i = 0; i < 8; i++) {
        SerialBT.printf("%d ", sensorValues[i]);
      }
      SerialBT.println();
      return;
    }

    if (input.equalsIgnoreCase("P")) {
      SerialBT.printf("Kp = %.2f, baseSpeed = %d, minSpeed = %d\n", Kp, baseSpeed, minSpeed);
      return;
    }

    SerialBT.println("Commands:");
    SerialBT.println("S → Start following");
    SerialBT.println("N → Stop and edit Kp");
    SerialBT.println("P → Print Kp & speeds");
    SerialBT.println("V → View sensors (1=line)");
  }
}

// === SETUP ===
void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32_P_LINE_FOLLOWER");
  Serial.println("✅ Bluetooth P Line Follower Ready!");
  SerialBT.println("✅ Bluetooth P Line Follower Ready!");

  // motors
  pinMode(lf, OUTPUT);
  pinMode(lb, OUTPUT);
  pinMode(rf, OUTPUT);
  pinMode(rb, OUTPUT);

  // sensors
  for (int i = 0; i < 8; i++) pinMode(sensorPins[i], INPUT);

  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, LOW);

  stopMotors();
}

// === LOOP ===
void loop() {
  handleBluetooth();
  if (running) lineFollowP();
  else stopMotors();
  delay(6); // short loop delay
}
