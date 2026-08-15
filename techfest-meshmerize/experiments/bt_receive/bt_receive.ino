#include "BluetoothSerial.h"

BluetoothSerial SerialBT;  // Create Bluetooth Serial object

const int ledPin = 2;      // ESP32 built-in LED (GPIO2)

void setup() {
  Serial.begin(115200);          // Start hardware Serial monitor
  SerialBT.begin("ESP32_BT_test");    // Start Bluetooth with device name "ESP32_BT"
  pinMode(ledPin, OUTPUT);       // Set LED pin as OUTPUT

  Serial.println("Bluetooth Started! Connect to ESP32_BT");
  Serial.println("Send 'ON' to turn LED ON, 'OFF' to turn LED OFF.");
}

void loop() {
  if (SerialBT.available()) {              // Check if data is received
    String received = SerialBT.readString();  // Read full string

    received.trim();  // Remove any whitespace/newline characters
    Serial.print("Received: ");
    Serial.println(received);

    // Control LED based on received command
    if (received.equalsIgnoreCase("ON")) {
      digitalWrite(ledPin, HIGH);
      SerialBT.println("LED is ON");
    }
    else if (received.equalsIgnoreCase("OFF")) {
      digitalWrite(ledPin, LOW);
      SerialBT.println("LED is OFF");
    }
    else {
      SerialBT.println("Invalid Command! Send 'ON' or 'OFF'");
    }
  }
}
