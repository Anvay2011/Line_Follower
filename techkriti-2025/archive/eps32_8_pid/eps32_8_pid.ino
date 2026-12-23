#include <Arduino.h>

#define NUM_SENSORS 8

// **Motor Driver Pins** (Make sure these are connected correctly)
#define LEFT_MOTOR_FORWARD 14
#define LEFT_MOTOR_BACKWARD 27
#define RIGHT_MOTOR_FORWARD 13
#define RIGHT_MOTOR_BACKWARD 12

// **PWM Channels for ESP32**
#define LEFT_PWM_CHANNEL  0
#define RIGHT_PWM_CHANNEL 1
#define PWM_FREQ  1000   // 1 kHz PWM frequency
#define PWM_RESOLUTION 8 // 8-bit resolution (0-255)

// **PID Constants**
#define BASE_SPEED 100   // Adjust base speed as needed
#define Kp 2.5           // Reduced Proportional gain for smoother turns
#define Ki 0.00005       // Small integral effect to prevent drift
#define Kd 0.8           // Lower derivative gain to reduce oscillations
#define MIN_SPEED 50     // Prevents stopping one wheel

// **IR Sensor Pins** (GPIO 35 & 34 are fine for INPUT)
int sensorPins[NUM_SENSORS] = {26, 25, 33, 32, 35, 34, 15, 2};
int sensorValues[NUM_SENSORS];

// **PID Variables**
int lastError = 0;
int integral = 0;

void setup() {
    Serial.begin(9600);

    // **Set motor driver pins as OUTPUT**
    pinMode(LEFT_MOTOR_FORWARD, OUTPUT);
    pinMode(LEFT_MOTOR_BACKWARD, OUTPUT);
    pinMode(RIGHT_MOTOR_FORWARD, OUTPUT);
    pinMode(RIGHT_MOTOR_BACKWARD, OUTPUT);

    // **Configure PWM channels**
    ledcSetup(LEFT_PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(RIGHT_PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);

    // **Attach PWM channels to motor control pins**
    ledcAttachPin(LEFT_MOTOR_FORWARD, LEFT_PWM_CHANNEL);
    ledcAttachPin(RIGHT_MOTOR_FORWARD, RIGHT_PWM_CHANNEL);

    // **Set IR sensor pins as INPUT**
    for (int i = 0; i < NUM_SENSORS; i++) {
        pinMode(sensorPins[i], INPUT);
    }
}

// **Read IR Sensors & Compute Error**
int readSensors() {
    long weightedSum = 0;
    int sum = 0;

    for (int i = 0; i < NUM_SENSORS; i++) {
        sensorValues[i] = !digitalRead(sensorPins[i]);  // Invert so black = 1, white = 0
        weightedSum += sensorValues[i] * i * 100;      // Now black contributes
        sum += sensorValues[i];                        // Count active black sensors
    }

    if (sum == 0) {  
        return lastError;  // Prevent division by zero
    }

    int centerOffset = ((NUM_SENSORS - 1) * 100) / 2; // Dynamically find center
    int position = (int)((float)weightedSum / sum - centerOffset);

    lastError = position;
    return position;
}

// **Set motor speeds using ESP32 PWM (Fixed for Forward & Backward)**
void setMotorSpeed(int leftSpeed, int rightSpeed) {
    leftSpeed = constrain(leftSpeed, -255, 255);
    rightSpeed = constrain(rightSpeed, -255, 255);

    if (leftSpeed > 0) {
        digitalWrite(LEFT_MOTOR_BACKWARD, LOW);
        digitalWrite(LEFT_MOTOR_FORWARD, HIGH);
        ledcWrite(LEFT_PWM_CHANNEL, leftSpeed);
    } else {
        digitalWrite(LEFT_MOTOR_FORWARD, LOW);
        digitalWrite(LEFT_MOTOR_BACKWARD, HIGH);
        ledcWrite(LEFT_PWM_CHANNEL, -leftSpeed);
    }

    if (rightSpeed > 0) {
        digitalWrite(RIGHT_MOTOR_BACKWARD, LOW);
        digitalWrite(RIGHT_MOTOR_FORWARD, HIGH);
        ledcWrite(RIGHT_PWM_CHANNEL, rightSpeed);
    } else {
        digitalWrite(RIGHT_MOTOR_FORWARD, LOW);
        digitalWrite(RIGHT_MOTOR_BACKWARD, HIGH);
        ledcWrite(RIGHT_PWM_CHANNEL, -rightSpeed);
    }
}

void loop() {
    int position = readSensors();
    int error = position;

    integral += error;
    integral = constrain(integral, -5000, 5000);  // Prevent integral windup

    int derivative = error - lastError;
    int correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
    correction = constrain(correction, -100, 100); // Prevent excessive correction

    int leftSpeed = constrain(BASE_SPEED - correction, MIN_SPEED, 255);
    int rightSpeed = constrain(BASE_SPEED + correction, MIN_SPEED, 255);

    setMotorSpeed(leftSpeed, rightSpeed);

    Serial.print("Position: "); Serial.println(position);
    Serial.print("Error: "); Serial.println(error);
    Serial.print("Integral: "); Serial.println(integral);
    Serial.print("Derivative: "); Serial.println(derivative);
    Serial.print("Correction: "); Serial.println(correction);
    Serial.print("Left Speed: "); Serial.println(leftSpeed);
    Serial.print("Right Speed: "); Serial.println(rightSpeed);
}