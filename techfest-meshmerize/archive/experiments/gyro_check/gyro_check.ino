 
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

// Create IMU object (0x28 default address, 0x29 if ADR pin tied high)
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28); 

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22); // ESP32: SDA=21, SCL=22

  if (!bno.begin()) {
    Serial.println("BNO055 not detected. Check wiring!");
    while (1);
  }

  // Optional: use external crystal for more accuracy
  bno.setExtCrystalUse(true);

  Serial.println("BNO055 ready!");
}

void loop() {
  sensors_event_t event;
  bno.getEvent(&event);

  Serial.print("Yaw (Heading): ");
  Serial.print(event.orientation.x);
  Serial.print(" | Roll: ");
  Serial.print(event.orientation.y);
  Serial.print(" | Pitch: ");
  Serial.println(event.orientation.z);

  delay(100);
}
