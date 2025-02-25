#include <Arduino.h>

#define NUM_SENSORS 8
#define delay_time 0.002
// Motor Driver Pins (Modify as needed)
#define LEFT_MOTOR_FORWARD 26
#define LEFT_MOTOR_BACKWARD 27
#define RIGHT_MOTOR_FORWARD 14
#define RIGHT_MOTOR_BACKWARD 12


// PID Constants
#define BASE_SPEED 100   // Adjust base speed as needed


// IR Sensor Pins (Modify according to your wiring)
int sensorPins[NUM_SENSORS] = {32, 33, 25, 13, 4, 16, 17, 5};
int sensorValues[NUM_SENSORS];

void setup() {
    Serial.begin(115200); // ESP32 supports higher baud rates

    // Set motor driver pins as OUTPUT
    pinMode(LEFT_MOTOR_FORWARD, OUTPUT);
    pinMode(LEFT_MOTOR_BACKWARD, OUTPUT);
    pinMode(RIGHT_MOTOR_FORWARD, OUTPUT);
    pinMode(RIGHT_MOTOR_BACKWARD, OUTPUT);


    // Set IR sensor pins as INPUT
    for (int i = 0; i < NUM_SENSORS; i++) {
        pinMode(sensorPins[i], INPUT);
    }
}

// Read sensors and calculate error
int readSensors() {
    int weightedSum = 0;
    int sum = 0;

    for (int i = 0; i < NUM_SENSORS; i++) {
        sensorValues[i] = digitalRead(sensorPins[i]);  // Read each sensor
        weightedSum += sensorValues[i] * i * 100;      // Weighted sum for position
        sum += sensorValues[i];                        // Total active sensors
    }

    return (sum == 0) ? (0) : (weightedSum / sum - 350); // Normalize error
}


void turn_left() {
  analogWrite(RIGHT_MOTOR_FORWARD, BASE_SPEED);
  analogWrite(RIGHT_MOTOR_BACKWARD, 0);
  analogWrite(LEFT_MOTOR_BACKWARD, 0);
  analogWrite(LEFT_MOTOR_FORWARD, 0);
}

// Function to turn the bot right
void turn_right() {
  analogWrite(RIGHT_MOTOR_FORWARD, 0);
  analogWrite(RIGHT_MOTOR_BACKWARD, 0);
  analogWrite(LEFT_MOTOR_BACKWARD, 0);
  analogWrite(LEFT_MOTOR_FORWARD, BASE_SPEED);
}
void go_straight() {
  analogWrite(RIGHT_MOTOR_FORWARD, 0);
  analogWrite(RIGHT_MOTOR_BACKWARD, BASE_SPEED);
  analogWrite(LEFT_MOTOR_BACKWARD, 0);
  analogWrite(LEFT_MOTOR_FORWARD, BASE_SPEED);
}

void loop() {
  int position = readSensors();
  int time = delay_time*position;
  if (position > 0){
    turn_right();
    delay(time);
  }
  else if(postion<0){
    turn_left();
    delay(time);
  }
  else if(postion= 0){
    go_straight();
    delay(time);
  }
}
