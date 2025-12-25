#include <ESP32Servo.h>

class ServoMotor {
public:
  static int speed;  // Lower = slower, Higher = faster (steps per update)
  int currentAngle, targetAngle;
  ServoMotor(int pin, int minA = 0, int maxA = 180)
    : pin(pin), minAngle(minA), maxAngle(maxA), currentAngle(90), targetAngle(90) {}

  void attach() {
    servo.attach(pin);
    servo.write(currentAngle);
  }

  void setTarget(int angle) {
    // clamp to allowed range
    if (angle < minAngle) angle = minAngle;
    if (angle > maxAngle) angle = maxAngle;
    targetAngle = angle;
  }

  void update() {
    if (currentAngle == targetAngle) return;

    if (currentAngle < targetAngle)
      currentAngle += speed;
    else if (currentAngle > targetAngle)
      currentAngle -= speed;

    // prevent overshoot
    if (abs(currentAngle - targetAngle) < speed)
      currentAngle = targetAngle;

    servo.write(currentAngle);
  }

private:
  int pin;
  int minAngle, maxAngle;

  Servo servo;
};

// ------------------------------------------------------
// GLOBAL SPEED (change this value anytime)
// ------------------------------------------------------
int ServoMotor::speed = 1;

// ------------------------------------------------------
// CREATE SERVOS
// ------------------------------------------------------
ServoMotor base(13, 20, 160);
ServoMotor elbow(12, 0, 180);
ServoMotor wrist(14, 10, 170);
ServoMotor grabber(27, 0, 120);

void setup() {
  Serial.begin(115200);

  base.attach();
  elbow.attach();
  wrist.attach();
  grabber.attach();
}

void loop() {
  while (true) {  // Example movements
    base.setTarget(150);
    elbow.setTarget(40);
    wrist.setTarget(120);
    grabber.setTarget(120);

    base.update();
    elbow.update();
    wrist.update();
    if (base.currentAngle == base.targetAngle && elbow.currentAngle == elbow.targetAngle && wrist.currentAngle == wrist.targetAngle && grabber.currentAngle == grabber.targetAngle) break;
    delay(10);  // controls smoothness (lower = smoother)}
  }
}
