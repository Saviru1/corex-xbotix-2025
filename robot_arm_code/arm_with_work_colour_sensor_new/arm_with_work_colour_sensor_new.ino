
#include <Servo.h>  // Use standard Servo library for Arduino Mega

// Color Sensor Pins (Updated for Mega)
#define outPin A11  // Analog pin A11
#define s0 53
#define s1 51
#define s2 49
#define s3 47

// ------------------------------------------------------
// SERVO CLASS
// ------------------------------------------------------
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

  bool isMoving() {
    return currentAngle != targetAngle;
  }

private:
  int pin;
  int minAngle, maxAngle;
  Servo servo;
};

// ------------------------------------------------------
// GLOBAL VARIABLES
// ------------------------------------------------------
int ServoMotor::speed = 2;

// Create servos with calibration variables
ServoMotor base(13, 20, 160);
ServoMotor elbow(12, 0, 180);
ServoMotor wrist(14, 10, 170);
ServoMotor grabber(27, 0, 120);

// Color detection variables
int red, grn, blu;
int avgValue;
int diffR, diffG, diffB;
int maxDiff;
String color = "";
String previousColor = "";
bool colorChanged = false;

// Arm positions for calibration
int homeBase = 90;
int homeElbow = 90;
int homeWrist = 90;
int homeGrabber = 120;  // Open position

// Blue cube positions
int bluePickBase = 150;
int bluePickElbow = 40;
int bluePickWrist = 120;
int bluePlaceBase = 30;    // Calibrate this for blue placement
int bluePlaceElbow = 100;  // Calibrate this
int bluePlaceWrist = 80;   // Calibrate this

// Red cube positions
int redPickBase = 30;      // Calibrate this for red pickup
int redPickElbow = 40;     // Calibrate this
int redPickWrist = 120;    // Calibrate this
int redPlaceBase = 150;    // Calibrate this for red placement
int redPlaceElbow = 100;   // Calibrate this
int redPlaceWrist = 80;    // Calibrate this

// State machine
enum ArmState {
  STATE_HOME,
  STATE_DETECTING,
  STATE_PICKING,
  STATE_PLACING,
  STATE_RETURNING
};

ArmState currentState = STATE_HOME;
String targetColor = "";
bool cubeDetected = false;

// ------------------------------------------------------
// SETUP FUNCTION
// ------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial3.begin(115200);  // For additional serial communication on Mega

  // Initialize color sensor pins
  pinMode(s0, OUTPUT);
  pinMode(s1, OUTPUT);
  pinMode(s2, OUTPUT);
  pinMode(s3, OUTPUT);
  pinMode(outPin, INPUT);
  
  // Setting frequency scaling to 100%
  digitalWrite(s0, HIGH);
  digitalWrite(s1, HIGH);
  
  // Attach servos
  base.attach();
  elbow.attach();
  wrist.attach();
  grabber.attach();
  
  // Move to home position
  moveToHome();
  
  Serial.println("====================================");
  Serial.println("     COLOR SENSOR + ROBOTIC ARM");
  Serial.println("====================================");
  Serial.println("System Ready!");
  Serial.println("Waiting for color detection...");
  Serial.println("====================================");
}

// ------------------------------------------------------
// MAIN LOOP
// ------------------------------------------------------
void loop() {
  switch (currentState) {
    case STATE_HOME:
      // Move to home position and wait for detection
      moveToHome();
      currentState = STATE_DETECTING;
      break;
      
    case STATE_DETECTING:
      detectColor();
      if (cubeDetected) {
        Serial.print("Detected Color: ");
        Serial.println(color);
        Serial3.print("Detected Color: ");
        Serial3.println(color);
        
        if (color == "BLUE") {
          targetColor = "BLUE";
          Serial.println(">>> Starting BLUE cube pickup <<<");
          Serial3.println(">>> Starting BLUE cube pickup <<<");
        } else if (color == "RED") {
          targetColor = "RED";
          Serial.println(">>> Starting RED cube pickup <<<");
          Serial3.println(">>> Starting RED cube pickup <<<");
        }
        
        if (targetColor != "") {
          currentState = STATE_PICKING;
        }
      }
      break;
      
    case STATE_PICKING:
      pickCube();
      break;
      
    case STATE_PLACING:
      placeCube();
      break;
      
    case STATE_RETURNING:
      returnToHome();
      break;
  }
  
  // Always update servos
  updateAllServos();
  delay(10);
}

// ------------------------------------------------------
// COLOR DETECTION FUNCTIONS
// ------------------------------------------------------
void readRGB() {
  red = 0, grn = 0, blu = 0;
  
  int n = 10;
  for (int i = 0; i < n; ++i) {
    // read red component
    digitalWrite(s2, LOW);
    digitalWrite(s3, LOW);
    red = red + pulseIn(outPin, LOW);
  
    // read green component
    digitalWrite(s2, HIGH);
    digitalWrite(s3, HIGH);
    grn = grn + pulseIn(outPin, LOW);
    
    // read blue component
    digitalWrite(s2, LOW);
    digitalWrite(s3, HIGH);
    blu = blu + pulseIn(outPin, LOW);
  }
  red = red / n;
  grn = grn / n;
  blu = blu / n;
}

void detectColor() {
  readRGB();
  
  // Calculate average
  avgValue = (red + grn + blu) / 3;
  
  // Calculate differences
  diffR = avgValue - red;
  diffG = avgValue - grn;
  diffB = avgValue - blu;
  
  // Find MAXIMUM difference (most positive)
  maxDiff = max(max(diffR, diffG), diffB);
  
  String newColor = "UNKNOWN";
  
  // Simplified color detection for RED and BLUE only
  if (red >= 3 && red <= 6 && grn >= 15 && grn <= 20 && blu >= 12 && blu <= 15) {
    if (grn > red * 3 && grn > blu && blu > red) {
      newColor = "RED";
    }
  }
  // BLUE Detection - Based on your calibration: R=9-11, G=11-12, B=5-6
  else if (red >= 8 && red <= 12 && grn >= 10 && grn <= 13 && blu >= 4 && blu <= 7) {
    if (abs(red - grn) <= 2 && blu < red && blu < grn) {
      newColor = "BLUE";
    }
  }
  
  // Check if color has changed to RED or BLUE
  if (newColor == "RED" || newColor == "BLUE") {
    if (color != newColor) {
      colorChanged = true;
      color = newColor;
      cubeDetected = true;
      
      // Print raw values for debugging
      Serial.print("Raw Values - R:");
      Serial.print(red);
      Serial.print(" G:");
      Serial.print(grn);
      Serial.print(" B:");
      Serial.println(blu);
      
      Serial3.print("Raw Values - R:");
      Serial3.print(red);
      Serial3.print(" G:");
      Serial3.print(grn);
      Serial3.print(" B:");
      Serial3.println(blu);
    } else {
      cubeDetected = false;
    }
  } else {
    cubeDetected = false;
  }
}

// ------------------------------------------------------
// ARM MOVEMENT FUNCTIONS
// ------------------------------------------------------
void updateAllServos() {
  base.update();
  elbow.update();
  wrist.update();
  grabber.update();
}

bool allServosStopped() {
  return !base.isMoving() && !elbow.isMoving() && !wrist.isMoving() && !grabber.isMoving();
}

void moveToHome() {
  base.setTarget(homeBase);
  elbow.setTarget(homeElbow);
  wrist.setTarget(homeWrist);
  grabber.setTarget(homeGrabber);
}

void returnToHome() {
  moveToHome();
  if (allServosStopped()) {
    currentState = STATE_HOME;
    targetColor = "";
    cubeDetected = false;
    Serial.println(">>> Returned to HOME position <<<");
    Serial3.println(">>> Returned to HOME position <<<");
  }
}

void pickCube() {
  static bool pickingStarted = false;
  
  if (!pickingStarted) {
    Serial.print("Moving to pick ");
    Serial.print(targetColor);
    Serial.println(" cube...");
    
    Serial3.print("Moving to pick ");
    Serial3.print(targetColor);
    Serial3.println(" cube...");
    
    if (targetColor == "BLUE") {
      // Move to blue cube position
      base.setTarget(bluePickBase);
      elbow.setTarget(bluePickElbow);
      wrist.setTarget(bluePickWrist);
      Serial.println("Blue pick position set");
      Serial3.println("Blue pick position set");
    } else if (targetColor == "RED") {
      // Move to red cube position
      base.setTarget(redPickBase);
      elbow.setTarget(redPickElbow);
      wrist.setTarget(redPickWrist);
      Serial.println("Red pick position set");
      Serial3.println("Red pick position set");
    }
    pickingStarted = true;
  }
  
  if (allServosStopped() && pickingStarted) {
    // Close grabber to pick cube
    delay(500);
    Serial.println("Closing grabber...");
    Serial3.println("Closing grabber...");
    
    grabber.setTarget(0);  // Close grabber
    
    // Wait for grabber to close
    delay(1000);
    
    // Lift the cube
    Serial.println("Lifting cube...");
    Serial3.println("Lifting cube...");
    
    elbow.setTarget(homeElbow);
    wrist.setTarget(homeWrist);
    
    pickingStarted = false;
    currentState = STATE_PLACING;
  }
}

void placeCube() {
  static bool placingStarted = false;
  
  if (!placingStarted) {
    Serial.print("Moving to place ");
    Serial.print(targetColor);
    Serial.println(" cube...");
    
    Serial3.print("Moving to place ");
    Serial3.print(targetColor);
    Serial3.println(" cube...");
    
    if (targetColor == "BLUE") {
      // Move to blue placement position
      base.setTarget(bluePlaceBase);
      elbow.setTarget(bluePlaceElbow);
      wrist.setTarget(bluePlaceWrist);
      Serial.println(">>> Placing BLUE cube <<<");
      Serial3.println(">>> Placing BLUE cube <<<");
    } else if (targetColor == "RED") {
      // Move to red placement position
      base.setTarget(redPlaceBase);
      elbow.setTarget(redPlaceElbow);
      wrist.setTarget(redPlaceWrist);
      Serial.println(">>> Placing RED cube <<<");
      Serial3.println(">>> Placing RED cube <<<");
    }
    placingStarted = true;
  }
  
  if (allServosStopped() && placingStarted) {
    // Open grabber to release cube
    delay(500);
    Serial.println("Opening grabber to release cube...");
    Serial3.println("Opening grabber to release cube...");
    
    grabber.setTarget(homeGrabber);  // Open grabber
    
    // Wait for grabber to open
    delay(1000);
    
    placingStarted = false;
    currentState = STATE_RETURNING;
  }
}

// ------------------------------------------------------
// CALIBRATION AND TESTING FUNCTIONS
// ------------------------------------------------------
void processCalibrationCommand(String cmd) {
  if (cmd.startsWith("B")) {
    int angle = cmd.substring(1).toInt();
    base.setTarget(angle);
    Serial.print("Base set to: ");
    Serial.println(angle);
    Serial3.print("Base set to: ");
    Serial3.println(angle);
  }
  else if (cmd.startsWith("E")) {
    int angle = cmd.substring(1).toInt();
    elbow.setTarget(angle);
    Serial.print("Elbow set to: ");
    Serial.println(angle);
    Serial3.print("Elbow set to: ");
    Serial3.println(angle);
  }
  else if (cmd.startsWith("W")) {
    int angle = cmd.substring(1).toInt();
    wrist.setTarget(angle);
    Serial.print("Wrist set to: ");
    Serial.println(angle);
    Serial3.print("Wrist set to: ");
    Serial3.println(angle);
  }
  else if (cmd.startsWith("G")) {
    int angle = cmd.substring(1).toInt();
    grabber.setTarget(angle);
    Serial.print("Grabber set to: ");
    Serial.println(angle);
    Serial3.print("Grabber set to: ");
    Serial3.println(angle);
  }
  else if (cmd == "C") {
    Serial.print("Current angles - Base:");
    Serial.print(base.currentAngle);
    Serial.print(" Elbow:");
    Serial.print(elbow.currentAngle);
    Serial.print(" Wrist:");
    Serial.print(wrist.currentAngle);
    Serial.print(" Grabber:");
    Serial.println(grabber.currentAngle);
    
    Serial3.print("Current angles - Base:");
    Serial3.print(base.currentAngle);
    Serial3.print(" Elbow:");
    Serial3.print(elbow.currentAngle);
    Serial3.print(" Wrist:");
    Serial3.print(wrist.currentAngle);
    Serial3.print(" Grabber:");
    Serial3.println(grabber.currentAngle);
  }
  else if (cmd == "SB") {
    bluePickBase = base.currentAngle;
    bluePickElbow = elbow.currentAngle;
    bluePickWrist = wrist.currentAngle;
    Serial.println("Saved as Blue Pick position");
    Serial3.println("Saved as Blue Pick position");
  }
  else if (cmd == "SR") {
    redPickBase = base.currentAngle;
    redPickElbow = elbow.currentAngle;
    redPickWrist = wrist.currentAngle;
    Serial.println("Saved as Red Pick position");
    Serial3.println("Saved as Red Pick position");
  }
  else if (cmd == "PB") {
    bluePlaceBase = base.currentAngle;
    bluePlaceElbow = elbow.currentAngle;
    bluePlaceWrist = wrist.currentAngle;
    Serial.println("Saved as Blue Place position");
    Serial3.println("Saved as Blue Place position");
  }
  else if (cmd == "PR") {
    redPlaceBase = base.currentAngle;
    redPlaceElbow = elbow.currentAngle;
    redPlaceWrist = wrist.currentAngle;
    Serial.println("Saved as Red Place position");
    Serial3.println("Saved as Red Place position");
  }
  else if (cmd == "TESTB") {
    Serial.println("Testing Blue Cube Sequence...");
    Serial3.println("Testing Blue Cube Sequence...");
    targetColor = "BLUE";
    currentState = STATE_PICKING;
  }
  else if (cmd == "TESTR") {
    Serial.println("Testing Red Cube Sequence...");
    Serial3.println("Testing Red Cube Sequence...");
    targetColor = "RED";
    currentState = STATE_PICKING;
  }
  else if (cmd == "HOME") {
    Serial.println("Moving to Home position...");
    Serial3.println("Moving to Home position...");
    moveToHome();
  }
}

// Serial command processing
void serialEvent() {
  while (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    processCalibrationCommand(cmd);
  }
}