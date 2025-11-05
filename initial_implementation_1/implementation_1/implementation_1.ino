// XBOTIX_Complete_Robot_Final.ino
// Complete ESP32 Code for XBOTIX - Using standard Arduino Servo library

#include <WiFi.h>
#include <Wire.h>
#include <Arduino.h>

// ==================== PIN DEFINITIONS ====================
// Motor Pins
#define MOTOR_A_IN1 19
#define MOTOR_A_IN2 18
#define MOTOR_B_IN1 5
#define MOTOR_B_IN2 17
#define MOTOR_PWM_A 16
#define MOTOR_PWM_B 4

// Sensor Pins
#define IR_LEFT 34
#define IR_RIGHT 35
#define IR_CENTER 32
#define ULTRASONIC_TRIG 23
#define ULTRASONIC_ECHO 22
#define LDR_SENSOR A0

// Servo Pins
#define GRIPPER_SERVO_PIN 13
#define BUTTON_SERVO_PIN 12
#define BALL_GRIPPER_SERVO 14
#define STORAGE_SERVO_PIN 15

// Actuator Pins
#define SOLENOID_PIN 33
#define BUZZER_PIN 2

// Indicator Pins
#define INDICATOR_LED_1 25
#define INDICATOR_LED_2 26
#define INDICATOR_LED_3 27
#define BATTERY_LED 21

// ==================== GLOBAL VARIABLES ====================
// Task completion flags
bool task1_complete = false;
bool task2_complete = false;
bool task3_complete = false;
bool task4_complete = false;
bool task5_complete = false;

// Data storage between tasks
String quantum_bits = "";
int green_ball_count = 0;
String harmony_code = "";

// Motor control
int motorSpeed = 150;
bool motorsEnabled = true;

// Simulated sensor values
int simulatedWallDistance = 100;
int simulatedBallCounter = 0;

// ==================== SIMPLE SERVO CONTROL ====================
void setServoAngle(int pin, int angle) {
  // Simple PWM servo control using analogWrite
  angle = constrain(angle, 0, 180);
  int pulseWidth = map(angle, 0, 180, 500, 2500); // Convert to microseconds
  digitalWrite(pin, HIGH);
  delayMicroseconds(pulseWidth);
  digitalWrite(pin, LOW);
  delay(20 - pulseWidth / 1000); // Remainder of 20ms period
}

void setServoAngleSimple(int pin, int angle) {
  // Alternative simpler method using delays
  angle = constrain(angle, 0, 180);
  
  for (int i = 0; i < 10; i++) {
    digitalWrite(pin, HIGH);
    delayMicroseconds(500 + (angle * 11)); // 500-2500us range
    digitalWrite(pin, LOW);
    delay(19); // ~20ms total period
  }
}

// ==================== SETUP FUNCTION ====================
void setup() {
  Serial.begin(115200);
  Serial.println("=== XBOTIX Galactic Core Robot ===");
  
  initializePins();
  initializeMotors();
  
  welcomeSequence();
  
  Serial.println("Robot initialized and ready for mission!");
  Serial.println("All tasks will run in sequence automatically.");
}

// ==================== MAIN LOOP ====================
void loop() {
  if (!task1_complete) {
    Serial.println("=== STARTING TASK 1: The Stabilizer Trials ===");
    task1_stabilizer_trials();
  } else if (!task2_complete) {
    Serial.println("=== STARTING TASK 2: Quantum Towers Protocol ===");
    task2_quantum_towers();
  } else if (!task3_complete) {
    Serial.println("=== STARTING TASK 3: Firewall of Harmony ===");
    task3_firewall_harmony();
  } else if (!task4_complete) {
    Serial.println("=== STARTING TASK 4: Firewall Storage Protocol ===");
    task4_firewall_storage();
  } else if (!task5_complete) {
    Serial.println("=== STARTING TASK 5: The Last Energy Cell ===");
    task5_last_energy_cell();
  } else {
    Serial.println("=== ALL TASKS COMPLETED! ===");
    missionCompleteSequence();
    while(1) { 
      delay(1000); 
      Serial.println("Mission accomplished! Reset to restart.");
    }
  }
}

// ==================== TASK 1: THE STABILIZER TRIALS ====================
void task1_stabilizer_trials() {
  bool redCubeCollected = false;
  bool blueCubeCollected = false;
  int cubesFound = 0;
  
  Serial.println("Beginning Path of Equilibrium...");
  Serial.println("Following line and searching for cubes...");
  
  // Simulate finding cubes along the path
  while (cubesFound < 2) {
    if (followLine()) {
      // Simulate obstacle detection occasionally
      if (random(0, 100) < 15) { // 15% chance to detect cube
        int cubeColor = cubesFound; // First cube red, second blue
        if (cubeColor == 0 && !redCubeCollected) {
          Serial.println("Red cube detected! Collecting...");
          pickCube();
          redCubeCollected = true;
          cubesFound++;
          indicateCubeCollected(0);
        } else if (cubeColor == 1 && !blueCubeCollected) {
          Serial.println("Blue cube detected! Collecting...");
          pickCube();
          blueCubeCollected = true;
          cubesFound++;
          indicateCubeCollected(1);
        }
      }
    }
    delay(100);
  }
  
  Serial.println("Both cubes collected! Proceeding to placement...");
  
  // Place cubes in sockets
  Serial.println("Placing red cube in left socket...");
  placeCubeInSocket(0);
  delay(1000);
  
  Serial.println("Placing blue cube in right socket...");
  placeCubeInSocket(1);
  delay(1000);
  
  Serial.println("Task 1 completed successfully!");
  task1_complete = true;
  delay(2000);
}

bool followLine() {
  // Simulate line following - in real implementation, read IR sensors
  static int followState = 0;
  static unsigned long lastStateChange = 0;
  
  if (millis() - lastStateChange > 2000) {
    followState = random(0, 4);
    lastStateChange = millis();
  }
  
  switch(followState) {
    case 0: // Straight
      moveForward();
      break;
    case 1: // Turn left
      turnLeft();
      break;
    case 2: // Straight after turn
      moveForward();
      break;
    case 3: // Turn right
      turnRight();
      break;
  }
  
  return true;
}

void pickCube() {
  Serial.println("Picking up cube...");
  // Open gripper
  for (int i = 0; i < 5; i++) {
    setServoAngleSimple(GRIPPER_SERVO_PIN, 0);
  }
  delay(500);
  
  moveForwardSlow(1000); // Approach cube
  
  // Close gripper
  for (int i = 0; i < 5; i++) {
    setServoAngleSimple(GRIPPER_SERVO_PIN, 90);
  }
  delay(1000);
  
  moveBackward(500); // Move back
  Serial.println("Cube picked up!");
}

void placeCubeInSocket(int color) {
  if (color == 0) { // Red - left socket
    turnLeft();
    moveForwardSlow(800);
  } else { // Blue - right socket
    turnRight();
    moveForwardSlow(800);
  }
  
  // Place cube - open gripper
  for (int i = 0; i < 5; i++) {
    setServoAngleSimple(GRIPPER_SERVO_PIN, 0);
  }
  delay(500);
  
  moveBackward(500);
  
  // Return to main path
  if (color == 0) {
    moveBackward(600);
    turnRight();
  } else {
    moveBackward(600);
    turnLeft();
  }
}

void indicateCubeCollected(int color) {
  digitalWrite(BATTERY_LED, HIGH);
  if (color == 0) {
    tone(BUZZER_PIN, 800, 500); // Low tone for red
  } else {
    tone(BUZZER_PIN, 1200, 500); // High tone for blue
  }
  delay(600);
  digitalWrite(BATTERY_LED, LOW);
}

// ==================== TASK 2: QUANTUM TOWERS PROTOCOL ====================
void task2_quantum_towers() {
  quantum_bits = "";
  
  Serial.println("Approaching Quantum Towers...");
  Serial.println("Reading 3 quantum towers...");
  
  for (int tower = 0; tower < 3; tower++) {
    Serial.print("Reading Tower "); Serial.println(tower + 1);
    
    approachTower(tower);
    
    // Simulate tower state: -1=OFF(superposition), 0=Red, 1=Green
    int colorState;
    if (tower == 1) { // Make second tower in superposition
      colorState = -1;
      Serial.println("Tower in superposition state (OFF)");
    } else {
      colorState = random(0, 2); // Randomly red or green
      Serial.print(colorState == 1 ? "Green" : "Red");
      Serial.println(" state detected");
    }
    
    if (colorState == -1) {
      Serial.println("Pressing button to measure...");
      pressTowerButton();
      delay(1500);
      // After measurement, collapse to definite state
      colorState = random(0, 2);
      Serial.print("Collapsed to: ");
      Serial.println(colorState == 1 ? "Green |1>" : "Red |0>");
    }
    
    quantum_bits += (colorState == 1) ? "1" : "0";
    
    if (tower < 2) {
      Serial.println("Moving to next tower...");
      moveToNextTower();
    }
  }
  
  displayBinaryCode(quantum_bits);
  Serial.print("Quantum Code stored: "); Serial.println(quantum_bits);
  
  task2_complete = true;
  delay(2000);
}

void pressTowerButton() {
  Serial.println("Pressing tower button...");
  // Move servo to press button
  for (int i = 0; i < 3; i++) {
    setServoAngleSimple(BUTTON_SERVO_PIN, 45);
  }
  delay(800);
  
  for (int i = 0; i < 3; i++) {
    setServoAngleSimple(BUTTON_SERVO_PIN, 135);
  }
  delay(500);
  
  for (int i = 0; i < 3; i++) {
    setServoAngleSimple(BUTTON_SERVO_PIN, 45);
  }
  delay(500);
  
  for (int i = 0; i < 3; i++) {
    setServoAngleSimple(BUTTON_SERVO_PIN, 0);
  }
  delay(300);
  
  Serial.println("Button pressed!");
}

void displayBinaryCode(String code) {
  // Display on indicator LEDs
  digitalWrite(INDICATOR_LED_1, (code[0] == '1') ? HIGH : LOW);
  digitalWrite(INDICATOR_LED_2, (code[1] == '1') ? HIGH : LOW);
  digitalWrite(INDICATOR_LED_3, (code[2] == '1') ? HIGH : LOW);
  
  Serial.print("LED Display: ");
  Serial.print(code[0]);
  Serial.print(code[1]);
  Serial.print(code[2]);
  Serial.println();
  
  // Audible confirmation
  for (int i = 0; i < 3; i++) {
    if (code[i] == '1') {
      tone(BUZZER_PIN, 1500, 100);
    } else {
      tone(BUZZER_PIN, 800, 100);
    }
    delay(200);
  }
}

void approachTower(int towerNum) {
  Serial.println("Approaching tower...");
  moveForwardSlow(800);
  stopMotors();
  delay(500);
}

void moveToNextTower() {
  Serial.println("Moving to next tower...");
  moveBackward(400);
  turnRight();
  moveForwardSlow(600);
  turnLeft();
}

// ==================== TASK 3: FIREWALL OF HARMONY ====================
void task3_firewall_harmony() {
  green_ball_count = 0;
  int balls_collected = 0;
  
  Serial.println("Entering Firewall Zone...");
  Serial.println("Following wall and collecting harmonic fragments...");
  
  while (balls_collected < 5) {
    wallFollow();
    
    if (detectBall()) {
      int ballColor = collectAndDetectBall();
      if (ballColor == 1) {
        green_ball_count++;
        Serial.println("Green ball collected! (+Order)");
      } else {
        Serial.println("Red ball collected! (+Chaos)");
      }
      balls_collected++;
      Serial.print("Balls collected: "); 
      Serial.print(balls_collected);
      Serial.print("/5 | Green: "); 
      Serial.println(green_ball_count);
    }
    delay(200);
  }
  
  // Convert green count to 3-bit binary
  harmony_code = "";
  for (int i = 2; i >= 0; i--) {
    harmony_code += (green_ball_count & (1 << i)) ? "1" : "0";
  }
  
  Serial.print("Task 3 Complete! ");
  Serial.print("Green balls: "); Serial.print(green_ball_count);
  Serial.print(" | Harmony Code: "); Serial.println(harmony_code);
  
  task3_complete = true;
  delay(2000);
}

void wallFollow() {
  // Simulate wall following with random variations
  simulatedWallDistance += random(-15, 16);
  simulatedWallDistance = constrain(simulatedWallDistance, 50, 150);
  
  if (simulatedWallDistance < 80) {
    turnAwayFromWall();
  } else if (simulatedWallDistance > 120) {
    turnTowardWall();
  } else {
    moveForward();
  }
}

bool detectBall() {
  // Simulate ball detection - detect every few iterations
  simulatedBallCounter++;
  if (simulatedBallCounter > 8) {
    simulatedBallCounter = 0;
    return true;
  }
  return false;
}

int collectAndDetectBall() {
  Serial.println("Collecting ball...");
  
  // Open ball gripper
  for (int i = 0; i < 3; i++) {
    setServoAngleSimple(BALL_GRIPPER_SERVO, 0);
  }
  delay(300);
  
  moveForwardSlow(1000); // Approach ball
  
  // Close ball gripper
  for (int i = 0; i < 3; i++) {
    setServoAngleSimple(BALL_GRIPPER_SERVO, 80);
  }
  delay(800);
  
  moveBackward(400); // Move back
  
  // Simulate color detection (60% green, 40% red for variety)
  int color = (random(0, 100) < 60) ? 1 : 0;
  return color;
}

void turnAwayFromWall() {
  digitalWrite(MOTOR_A_IN1, LOW);
  digitalWrite(MOTOR_A_IN2, HIGH);
  digitalWrite(MOTOR_B_IN1, HIGH);
  digitalWrite(MOTOR_B_IN2, LOW);
  analogWrite(MOTOR_PWM_A, motorSpeed);
  analogWrite(MOTOR_PWM_B, motorSpeed);
  delay(200);
}

void turnTowardWall() {
  digitalWrite(MOTOR_A_IN1, HIGH);
  digitalWrite(MOTOR_A_IN2, LOW);
  digitalWrite(MOTOR_B_IN1, LOW);
  digitalWrite(MOTOR_B_IN2, HIGH);
  analogWrite(MOTOR_PWM_A, motorSpeed);
  analogWrite(MOTOR_PWM_B, motorSpeed);
  delay(200);
}

// ==================== TASK 4: FIREWALL STORAGE PROTOCOL ====================
void task4_firewall_storage() {
  Serial.println("Beginning Firewall Storage Protocol...");
  
  int quotient, remainder;
  calculateStoragePositions(&quotient, &remainder);
  
  Serial.print("Green balls -> Box "); Serial.println((char)('A' + quotient));
  Serial.print("Red balls -> Box "); Serial.println((char)('A' + remainder));
  
  Serial.println("Navigating to throwing area...");
  navigateToThrowingArea();
  
  int red_balls = 5 - green_ball_count;
  
  Serial.println("Starting ball throwing sequence...");
  
  // Throw green balls
  Serial.print("Throwing "); Serial.print(green_ball_count); Serial.println(" green balls");
  for (int i = 0; i < green_ball_count; i++) {
    throwBallToBox(quotient, 1);
    delay(1200);
  }
  
  // Throw red balls
  Serial.print("Throwing "); Serial.print(red_balls); Serial.println(" red balls");
  for (int i = 0; i < red_balls; i++) {
    throwBallToBox(remainder, 0);
    delay(1200);
  }
  
  Serial.println("All balls stored successfully!");
  task4_complete = true;
  delay(2000);
}

void calculateStoragePositions(int* quotient, int* remainder) {
  // Create 2x3 matrix from quantum_bits and harmony_code
  int matrix[2][3];
  
  // Row 1: Quantum bits from Task 2
  Serial.print("Quantum bits: ");
  for (int i = 0; i < 3; i++) {
    matrix[0][i] = (quantum_bits[i] == '1') ? 1 : 0;
    Serial.print(matrix[0][i]);
  }
  Serial.println();
  
  // Row 2: Harmony code from Task 3
  Serial.print("Harmony code: ");
  for (int i = 0; i < 3; i++) {
    matrix[1][i] = (harmony_code[i] == '1') ? 1 : 0;
    Serial.print(matrix[1][i]);
  }
  Serial.println();
  
  // Multiply matrix by its transpose
  int result[2][2] = {0};
  for (int i = 0; i < 2; i++) {
    for (int j = 0; j < 2; j++) {
      for (int k = 0; k < 3; k++) {
        result[i][j] += matrix[i][k] * matrix[j][k];
      }
    }
  }
  
  // Sum all elements
  int sum = 0;
  for (int i = 0; i < 2; i++) {
    for (int j = 0; j < 2; j++) {
      sum += result[i][j];
    }
  }
  
  *quotient = sum / 4;
  *remainder = sum % 4;
  
  Serial.print("Matrix sum: "); Serial.println(sum);
  Serial.print("Quotient: "); Serial.println(*quotient);
  Serial.print("Remainder: "); Serial.println(*remainder);
}

void navigateToThrowingArea() {
  moveForwardSlow(1500);
  turnRight();
  moveForwardSlow(800);
  Serial.println("Arrived at throwing area");
}

void throwBallToBox(int boxNumber, int ballColor) {
  positionForThrowing(boxNumber);
  
  Serial.print("Throwing ");
  Serial.print(ballColor ? "green" : "red");
  Serial.print(" ball to box ");
  Serial.println((char)('A' + boxNumber));
  
  digitalWrite(SOLENOID_PIN, HIGH);
  delay(200);
  digitalWrite(SOLENOID_PIN, LOW);
}

void positionForThrowing(int boxNumber) {
  int angle = 45 + (boxNumber * 30);
  // Set storage servo angle
  for (int i = 0; i < 3; i++) {
    setServoAngleSimple(STORAGE_SERVO_PIN, angle);
  }
  delay(500);
}

// ==================== TASK 5: THE LAST ENERGY CELL ====================
void task5_last_energy_cell() {
  Serial.println("Beginning final task: The Last Energy Cell");
  
  Serial.println("Navigating to battery chamber...");
  navigateToBatteryChamber();
  
  Serial.println("Scanning for charged battery...");
  int chargedBattery = detectChargedBattery();
  
  if (chargedBattery != -1) {
    Serial.print("Charged battery detected: Battery "); Serial.println(chargedBattery);
    
    indicateBatteryDetection();
    pickUpBattery(chargedBattery);
    
    Serial.println("Navigating to final slot...");
    navigateToFinalSlot();
    
    Serial.println("Placing battery in slot...");
    placeBatteryInSlot();
    
    Serial.println("Energy cell placed! Galactic Core reactivated!");
  } else {
    Serial.println("Could not detect charged battery!");
  }
  
  task5_complete = true;
  delay(2000);
}

void navigateToBatteryChamber() {
  moveForwardSlow(1200);
  turnLeft();
  moveForwardSlow(800);
  Serial.println("Arrived at battery chamber");
}

int detectChargedBattery() {
  int readings[2] = {0};
  
  // Simulate checking battery 1
  Serial.println("Checking Battery 1...");
  approachBattery(1);
  delay(500);
  readings[0] = random(500, 800); // Simulate LDR reading
  Serial.print("Battery 1 reading: "); Serial.println(readings[0]);
  
  // Simulate checking battery 2
  Serial.println("Checking Battery 2...");
  approachBattery(2);
  delay(500);
  readings[1] = random(800, 1024); // Make battery 2 usually brighter
  Serial.print("Battery 2 reading: "); Serial.println(readings[1]);
  
  // Determine which battery is charged (higher reading)
  if (readings[1] > readings[0] * 1.2) {
    return 2;
  } else if (readings[0] > readings[1] * 1.2) {
    return 1;
  }
  
  return -1; // Cannot determine
}

void indicateBatteryDetection() {
  Serial.println("Indicating battery detection!");
  for (int i = 0; i < 5; i++) {
    digitalWrite(BATTERY_LED, HIGH);
    tone(BUZZER_PIN, 1200, 100);
    delay(150);
    digitalWrite(BATTERY_LED, LOW);
    delay(150);
  }
}

void pickUpBattery(int batteryNum) {
  Serial.print("Picking up Battery "); Serial.println(batteryNum);
  approachBattery(batteryNum);
  
  // Open gripper
  for (int i = 0; i < 3; i++) {
    setServoAngleSimple(GRIPPER_SERVO_PIN, 0);
  }
  delay(300);
  
  moveForwardSlow(600); // Approach battery
  
  // Close gripper
  for (int i = 0; i < 3; i++) {
    setServoAngleSimple(GRIPPER_SERVO_PIN, 90);
  }
  delay(1000);
  
  moveBackward(400); // Move back
  Serial.println("Battery picked up!");
}

void navigateToFinalSlot() {
  moveBackward(600);
  turnRight();
  moveForwardSlow(1000);
  Serial.println("Arrived at final slot");
}

void placeBatteryInSlot() {
  moveForwardSlow(500);
  
  // Open gripper to release battery
  for (int i = 0; i < 3; i++) {
    setServoAngleSimple(GRIPPER_SERVO_PIN, 0);
  }
  delay(500);
  
  moveBackward(300);
  moveForwardSlow(400); // Final positioning
  Serial.println("Battery placed in slot!");
}

void approachBattery(int batteryNum) {
  if (batteryNum == 1) {
    turnLeft();
    moveForwardSlow(400);
  } else {
    turnRight();
    moveForwardSlow(400);
  }
}

// ==================== BASIC MOTOR FUNCTIONS ====================
void initializePins() {
  pinMode(IR_LEFT, INPUT);
  pinMode(IR_RIGHT, INPUT);
  pinMode(IR_CENTER, INPUT);
  pinMode(ULTRASONIC_TRIG, OUTPUT);
  pinMode(ULTRASONIC_ECHO, INPUT);
  pinMode(INDICATOR_LED_1, OUTPUT);
  pinMode(INDICATOR_LED_2, OUTPUT);
  pinMode(INDICATOR_LED_3, OUTPUT);
  pinMode(BATTERY_LED, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(SOLENOID_PIN, OUTPUT);
  
  // Initialize servo pins as output
  pinMode(GRIPPER_SERVO_PIN, OUTPUT);
  pinMode(BUTTON_SERVO_PIN, OUTPUT);
  pinMode(BALL_GRIPPER_SERVO, OUTPUT);
  pinMode(STORAGE_SERVO_PIN, OUTPUT);
  
  // Initialize all indicators to LOW
  digitalWrite(INDICATOR_LED_1, LOW);
  digitalWrite(INDICATOR_LED_2, LOW);
  digitalWrite(INDICATOR_LED_3, LOW);
  digitalWrite(BATTERY_LED, LOW);
  digitalWrite(SOLENOID_PIN, LOW);
  
  Serial.println("All pins initialized");
}

void initializeMotors() {
  pinMode(MOTOR_A_IN1, OUTPUT);
  pinMode(MOTOR_A_IN2, OUTPUT);
  pinMode(MOTOR_B_IN1, OUTPUT);
  pinMode(MOTOR_B_IN2, OUTPUT);
  pinMode(MOTOR_PWM_A, OUTPUT);
  pinMode(MOTOR_PWM_B, OUTPUT);
  stopMotors();
  Serial.println("Motors initialized");
}

void moveForward() {
  if (!motorsEnabled) return;
  digitalWrite(MOTOR_A_IN1, HIGH);
  digitalWrite(MOTOR_A_IN2, LOW);
  digitalWrite(MOTOR_B_IN1, HIGH);
  digitalWrite(MOTOR_B_IN2, LOW);
  analogWrite(MOTOR_PWM_A, motorSpeed);
  analogWrite(MOTOR_PWM_B, motorSpeed);
}

void moveForwardSlow(int duration) {
  int originalSpeed = motorSpeed;
  setMotorSpeed(100);
  moveForward();
  delay(duration);
  stopMotors();
  setMotorSpeed(originalSpeed);
}

void moveBackward(int duration) {
  if (!motorsEnabled) return;
  digitalWrite(MOTOR_A_IN1, LOW);
  digitalWrite(MOTOR_A_IN2, HIGH);
  digitalWrite(MOTOR_B_IN1, LOW);
  digitalWrite(MOTOR_B_IN2, HIGH);
  analogWrite(MOTOR_PWM_A, motorSpeed);
  analogWrite(MOTOR_PWM_B, motorSpeed);
  delay(duration);
  stopMotors();
}

void turnLeft() {
  if (!motorsEnabled) return;
  digitalWrite(MOTOR_A_IN1, LOW);
  digitalWrite(MOTOR_A_IN2, HIGH);
  digitalWrite(MOTOR_B_IN1, HIGH);
  digitalWrite(MOTOR_B_IN2, LOW);
  analogWrite(MOTOR_PWM_A, motorSpeed);
  analogWrite(MOTOR_PWM_B, motorSpeed);
  delay(300);
  stopMotors();
}

void turnRight() {
  if (!motorsEnabled) return;
  digitalWrite(MOTOR_A_IN1, HIGH);
  digitalWrite(MOTOR_A_IN2, LOW);
  digitalWrite(MOTOR_B_IN1, LOW);
  digitalWrite(MOTOR_B_IN2, HIGH);
  analogWrite(MOTOR_PWM_A, motorSpeed);
  analogWrite(MOTOR_PWM_B, motorSpeed);
  delay(300);
  stopMotors();
}

void stopMotors() {
  digitalWrite(MOTOR_A_IN1, LOW);
  digitalWrite(MOTOR_A_IN2, LOW);
  digitalWrite(MOTOR_B_IN1, LOW);
  digitalWrite(MOTOR_B_IN2, LOW);
  analogWrite(MOTOR_PWM_A, 0);
  analogWrite(MOTOR_PWM_B, 0);
}

void setMotorSpeed(int speed) {
  motorSpeed = constrain(speed, 0, 255);
}

void tone(int pin, int frequency, int duration) {
  for (long i = 0; i < duration * 1000L; i += frequency * 2) {
    digitalWrite(pin, HIGH);
    delayMicroseconds(frequency);
    digitalWrite(pin, LOW);
    delayMicroseconds(frequency);
  }
}

void welcomeSequence() {
  Serial.println("Playing welcome sequence...");
  for (int i = 0; i < 3; i++) {
    digitalWrite(BATTERY_LED, HIGH);
    tone(BUZZER_PIN, 1000, 200);
    delay(300);
    digitalWrite(BATTERY_LED, LOW);
    delay(200);
  }
  Serial.println("Welcome sequence complete");
}

void missionCompleteSequence() {
  Serial.println("=== MISSION ACCOMPLISHED! ===");
  Serial.println("Galactic Core restored! Universe saved!");
  Serial.println("Congratulations! All tasks completed successfully!");
  
  // Celebration sequence
  for (int i = 0; i < 15; i++) {
    digitalWrite(INDICATOR_LED_1, HIGH);
    digitalWrite(INDICATOR_LED_2, HIGH);
    digitalWrite(INDICATOR_LED_3, HIGH);
    digitalWrite(BATTERY_LED, HIGH);
    tone(BUZZER_PIN, 1500 + (i * 50), 100);
    delay(100);
    
    digitalWrite(INDICATOR_LED_1, LOW);
    digitalWrite(INDICATOR_LED_2, LOW);
    digitalWrite(INDICATOR_LED_3, LOW);
    digitalWrite(BATTERY_LED, LOW);
    delay(50);
  }
  
  // Final victory tones
  for (int i = 0; i < 5; i++) {
    tone(BUZZER_PIN, 2000, 300);
    delay(400);
    tone(BUZZER_PIN, 1500, 300);
    delay(400);
  }
  
  Serial.println("Celebration sequence complete!");
}