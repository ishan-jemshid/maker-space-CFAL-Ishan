#include <Servo.h>

Servo myServo;

const int servoPin = 9;    // PWM signal wire connected to Digital Pin 9

// DS51160 Pulse Widths (500us to 2500us full range)
// Note: For the 180° model, 0° = 500us and 90° = 1500us.
// If you have the 270° model, change pos90 to 1167.
const int pos0 = 500;      // 0 degrees
const int pos90 = 1500;    // 90 degrees

const int waitTime = 1000; // Pause time at each end in milliseconds (1000ms = 1 second)

void setup() {
  myServo.attach(servoPin, 500, 2500); // Attach servo with exact pulse limits
  myServo.writeMicroseconds(pos0);     // Start at 0 degrees
  delay(1000);                         // Wait 1 second before starting loop
}

void loop() {
  // Move to 90 degrees
  myServo.writeMicroseconds(pos90);
  delay(waitTime);

  // Move back to 0 degrees
  myServo.writeMicroseconds(pos0);
  delay(waitTime);
}
