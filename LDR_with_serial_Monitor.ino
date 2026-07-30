#include <ESP32Servo.h>

Servo servo_azimuth;
Servo servo_elevation;

void setup() {
  Serial.begin(115200);
  servo_azimuth.attach(13);    // GPIO 13
  servo_elevation.attach(14);  // GPIO 14
  
  // Move to center (90 degrees)
  servo_azimuth.write(90);
  servo_elevation.write(90);
  
  Serial.println("Servos moved to center (90°)");
}

void loop() {
  // Sweep azimuth servo
  for (int angle = 0; angle <= 180; angle += 10) {
    servo_azimuth.write(angle);
    delay(100);
  }
  for (int angle = 180; angle >= 0; angle -= 10) {
    servo_azimuth.write(angle);
    delay(100);
  }
}