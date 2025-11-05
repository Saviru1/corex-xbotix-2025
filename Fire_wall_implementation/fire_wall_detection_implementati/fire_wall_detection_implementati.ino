#include <ESP32Servo.h>
#include <Wire.h>
#include <Adafruit_TCS34725.h>

// Motor pins
#define MOTOR_A_IN1 32
#define MOTOR_A_IN2 33
#define MOTOR_B_IN1 25
#define MOTOR_B_IN2 26
#define MOTOR_A_PWM 12
#define MOTOR_B_PWM 13

// Sensor pins
#define TRIG_PIN 14
#define ECHO_PIN 27
#define FRONT_TRIG_PIN 15
#define FRONT_ECHO_PIN 4

// Servo and other components
#define SERVO_PIN 5
#define BUZZER_PIN 18
#define LED_PIN 19

// IR sensor array
#define IR_LEFT 34
#define IR_MIDDLE 35
#define IR_RIGHT 36

// Color sensor
Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_4X);

// Servo object
Servo gripperServo;

// Robot parameters
const int WALL_DISTANCE = 10; // cm
const int TOWER_DETECTION_DISTANCE = 10; // cm
const int GRIP_TIME = 2000; // ms

// Color detection thresholds
const int GREEN_THRESHOLD = 150; // Adjust based on your environment
const int RED_THRESHOLD = 150;

// Variables
int greenCount = 0;
int ballsCollected = 0;
bool pathStarted = false;
unsigned long lastGripTime = 0;
bool isGripping = false;

// PID variables for wall following
float Kp = 2.0, Ki = 0.01, Kd = 0.5;
float previousError = 0, integral = 0;

void setup() {
  Serial.begin(115200);
  
  // Initialize motor pins
  pinMode(MOTOR_A_IN1, OUTPUT);
  pinMode(MOTOR_A_IN2, OUTPUT);
  pinMode(MOTOR_B_IN1, OUTPUT);
  pinMode(MOTOR_B_IN2, OUTPUT);
  pinMode(MOTOR_A_PWM, OUTPUT);
  pinMode(MOTOR_B_PWM, OUTPUT);
  
  // Initialize sensor pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(FRONT_TRIG_PIN, OUTPUT);
  pinMode(FRONT_ECHO_PIN, INPUT);
  
  // Initialize other components
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  
  // Initialize IR sensors
  pinMode(IR_LEFT, INPUT);
  pinMode(IR_MIDDLE, INPUT);
  pinMode(IR_RIGHT, INPUT);
  
  // Initialize servo
  gripperServo.attach(SERVO_PIN);
  openGripper(); // Start with open gripper
  
  // Initialize color sensor
  if (tcs.begin()) {
    Serial.println("Color sensor found");
  } else {
    Serial.println("No TCS34725 found");
    while (1);
  }
  
  // Startup sound
  startupSound();
  
  Serial.println("Robot initialized. Ready to collect harmonic fragments!");
}

void loop() {
  if (ballsCollected < 5) {
    followWall();
    checkForTower();
    
    if (isGripping && (millis() - lastGripTime > GRIP_TIME)) {
      completeGripSequence();
    }
  } else {
    // All balls collected - display result
    displayHarmonyCode();
    stopMotors();
    delay(5000);
  }
}

void followWall() {
  float distance = getSideDistance();
  float error = WALL_DISTANCE - distance;
  
  // PID calculation
  integral += error;
  float derivative = error - previousError;
  float correction = Kp * error + Ki * integral + Kd * derivative;
  
  // Apply correction to motors
  int baseSpeed = 150;
  int leftSpeed = baseSpeed - correction;
  int rightSpeed = baseSpeed + correction;
  
  // Constrain speeds
  leftSpeed = constrain(leftSpeed, 0, 255);
  rightSpeed = constrain(rightSpeed, 0, 255);
  
  // Move robot
  setMotorSpeeds(leftSpeed, rightSpeed);
  
  previousError = error;
}

void checkForTower() {
  float frontDistance = getFrontDistance();
  
  if (frontDistance < TOWER_DETECTION_DISTANCE && frontDistance > 2) {
    stopMotors();
    delay(500);
    startGripSequence();
  }
}

void startGripSequence() {
  Serial.println("Tower detected! Starting grip sequence...");
  isGripping = true;
  lastGripTime = millis();
  
  // Close gripper
  closeGripper();
  
  // Move slightly forward to ensure grip
  moveForward(100);
  delay(300);
  stopMotors();
}

void completeGripSequence() {
  isGripping = false;
  
  // Check ball color
  bool isGreen = checkBallColor();
  
  if (isGreen) {
    greenCount++;
    Serial.println("Green ball collected!");
    digitalWrite(LED_PIN, HIGH);
    playSuccessSound();
  } else {
    Serial.println("Red ball collected!");
    digitalWrite(LED_PIN, LOW);
    playAlertSound();
  }
  
  ballsCollected++;
  
  // Open gripper to release ball (or keep closed based on your mechanism)
  openGripper();
  
  // Move back a bit
  moveBackward(100);
  delay(300);
  stopMotors();
  
  Serial.print("Balls collected: ");
  Serial.println(ballsCollected);
  Serial.print("Green balls: ");
  Serial.println(greenCount);
}

bool checkBallColor() {
  delay(500); // Allow sensor to stabilize
  
  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);
  
  Serial.print("Color values - R:");
  Serial.print(r);
  Serial.print(" G:");
  Serial.print(g);
  Serial.print(" B:");
  Serial.println(b);
  
  // Simple color detection - adjust thresholds as needed
  if (g > r && g > b && g > GREEN_THRESHOLD) {
    return true; // Green
  } else if (r > g && r > b && r > RED_THRESHOLD) {
    return false; // Red
  }
  
  return false; // Default to red if uncertain
}

void displayHarmonyCode() {
  Serial.println("=== HARMONY CODE ===");
  Serial.print("Green balls: ");
  Serial.println(greenCount);
  Serial.print("Binary code: ");
  
  // Convert to 3-bit binary
  for (int i = 2; i >= 0; i--) {
    int bit = (greenCount >> i) & 1;
    Serial.print(bit);
    // Visual feedback with LED
    digitalWrite(LED_PIN, bit);
    delay(500);
    digitalWrite(LED_PIN, LOW);
    delay(200);
  }
  Serial.println();
  
  playCompletionSound();
}

// Motor control functions
void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  // Motor A (Left)
  analogWrite(MOTOR_A_PWM, leftSpeed);
  digitalWrite(MOTOR_A_IN1, HIGH);
  digitalWrite(MOTOR_A_IN2, LOW);
  
  // Motor B (Right)
  analogWrite(MOTOR_B_PWM, rightSpeed);
  digitalWrite(MOTOR_B_IN1, HIGH);
  digitalWrite(MOTOR_B_IN2, LOW);
}

void moveForward(int speed) {
  setMotorSpeeds(speed, speed);
}

void moveBackward(int speed) {
  // Motor A (Left)
  analogWrite(MOTOR_A_PWM, speed);
  digitalWrite(MOTOR_A_IN1, LOW);
  digitalWrite(MOTOR_A_IN2, HIGH);
  
  // Motor B (Right)
  analogWrite(MOTOR_B_PWM, speed);
  digitalWrite(MOTOR_B_IN1, LOW);
  digitalWrite(MOTOR_B_IN2, HIGH);
}

void stopMotors() {
  digitalWrite(MOTOR_A_IN1, LOW);
  digitalWrite(MOTOR_A_IN2, LOW);
  digitalWrite(MOTOR_B_IN1, LOW);
  digitalWrite(MOTOR_B_IN2, LOW);
  analogWrite(MOTOR_A_PWM, 0);
  analogWrite(MOTOR_B_PWM, 0);
}

// Servo control
void openGripper() {
  gripperServo.write(90); // Adjust angle based on your mechanism
}

void closeGripper() {
  gripperServo.write(0); // Adjust angle based on your mechanism
}

// Sensor functions
float getSideDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  
  long duration = pulseIn(ECHO_PIN, HIGH);
  float distance = duration * 0.034 / 2;
  return distance;
}

float getFrontDistance() {
  digitalWrite(FRONT_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(FRONT_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(FRONT_TRIG_PIN, LOW);
  
  long duration = pulseIn(FRONT_ECHO_PIN, HIGH);
  float distance = duration * 0.034 / 2;
  return distance;
}

// Sound functions
void startupSound() {
  for (int i = 200; i <= 800; i += 100) {
    tone(BUZZER_PIN, i, 100);
    delay(100);
  }
  noTone(BUZZER_PIN);
}

void playSuccessSound() {
  tone(BUZZER_PIN, 1000, 300);
  delay(350);
}

void playAlertSound() {
  tone(BUZZER_PIN, 500, 300);
  delay(350);
}

void playCompletionSound() {
  for (int i = 0; i < 3; i++) {
    tone(BUZZER_PIN, 800, 200);
    delay(250);
    tone(BUZZER_PIN, 1200, 200);
    delay(250);
  }
  noTone(BUZZER_PIN);
}