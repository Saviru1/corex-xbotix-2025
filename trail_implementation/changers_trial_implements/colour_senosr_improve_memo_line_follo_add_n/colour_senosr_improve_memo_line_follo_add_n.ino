// ===================================================================
//               LINE FOLLOWER WITH COLOR DETECTION
// ===================================================================
// Features:
// 1. Line following with PID control
// 2. Junction detection and path memory
// 3. Color detection (Red/Blue)
// 4. Stop and print when detecting Red/Blue
// ===================================================================

// ===================================================================
//                          CONFIGURATION
// ===================================================================

bool debug = 1;
const int numSensors = 10;
const int analogPins[numSensors] = { A0, A1, A2, A3, A4, A5, A6, A7, A8, A9 };  // Right to left

// Marginal values for white and black colors
const int whiteThresholds[10] = { 443, 70, 68, 67, 62, 63, 61, 59, 65, 71 };
const int blackThresholds[10] = { 730, 750, 809, 801, 709, 732, 740, 669, 752, 803 };

// ===================================================================
//                     COLOR SENSOR CONFIGURATION
// ===================================================================

// Color Sensor Pins (Updated for Mega)
#define outPin A11  // Analog pin A11
#define s0 53
#define s1 51
#define s2 49
#define s3 47

// Color Sensor Variables
int redColor, grnColor, bluColor;
int avgValue;
int diffR, diffG, diffB;
int maxDiff;
String detectedColor = "";
String previousColor = "";
bool colorChanged = false;

// Color Detection State
bool colorDetectionActive = true;
bool colorStopTriggered = false;
unsigned long colorStopStartTime = 0;
const unsigned long COLOR_STOP_DURATION = 10000; // 10 seconds

// ===================================================================
//                          ENUMERATIONS
// ===================================================================

enum JunctionType {
  NO_JUNCTION = 0,
  T_JUNCTION = 1,
  FOUR_WAY = 2,
  LEFT_TURN = 3,
  RIGHT_TURN = 4,
  DEAD_END = 5
};

enum Direction {
  UNKNOWN = 0,
  STRAIGHT = 1,
  LEFT = 2,
  RIGHT = 3,
  BACK = 4
};

enum RobotState {
  EXPLORING = 0,
  RETURNING = 1,
  AT_JUNCTION = 2,
  TURNING = 3,
  COLOR_STOP = 4
};

// ===================================================================
//                          STRUCTURES
// ===================================================================

struct PathNode {
  JunctionType junctionType;
  Direction takenDirection;
  bool explored[4];  // 0:Straight, 1:Left, 2:Right, 3:Back
  bool visited;
  unsigned long timestamp;
  int nodeID;
};

// ===================================================================
//                          GLOBAL VARIABLES
// ===================================================================

// GLOBAL SENSOR VARIABLES
int sensorValues[numSensors] = { 0 };
int sensorColors[numSensors] = { 0 };
int totalBlackSensors = 0;
int leftBlackSensors = 0;   // Sensors A5-A9
int rightBlackSensors = 0;  // Sensors A0-A4

// LINE POSITION VALUES
int pos0 = 60, pos1 = 50, pos2 = 45, pos3 = 40, pos4 = 35;
int pos[10] = { pos0, pos1, pos2, pos3, pos4, -pos4, -pos3, -pos2, -pos1, -pos0 };

// PID VALUES
float Kp = 5, Kd = 2, Ki = 0;
int redLED = 32, greenLED = 30, blueLED = 28;

// MOTOR PINS
const int pwmLeft = 5, LeftIN1 = 22, LeftIN2 = 23;
const int pwmRight = 6, RightIN1 = 24, RightIN2 = 25;

// MOTOR SPEED PARAMETERS
int maxSpeed = 220, base_speed = 130;
int min_effective_speed = 110;
float leftSpeed = 0, rightSpeed = 0;
float lastError = 0, intgralError = 0;

// TURN PARAMETERS
const int turnSpeed = 250;
const unsigned long turnTimeout = 3000;

// BUTTON CONTROL
const int buttonPin = 26;
bool run = 0;

// ===================================================================
//                      PATH MEMORY SYSTEM
// ===================================================================

const int MAX_PATH_MEMORY = 50;
PathNode pathMemory[MAX_PATH_MEMORY];
int currentPathIndex = 0;
int lastJunctionIndex = -1;
int nodeCounter = 0;

// Navigation state
RobotState currentState = EXPLORING;
Direction lastMovementDirection = STRAIGHT;
Direction lastJunctionDirectionTaken = UNKNOWN;
JunctionType lastJunctionType = NO_JUNCTION;
bool isFirstJunction = true;

// Junction detection debouncing
unsigned long lastJunctionTime = 0;
const unsigned long junctionDebounceTime = 1500;  // ms between junction detections
int sameJunctionCount = 0;
int lastJunctionID = -1;

// Dead end detection
bool deadEndDetected = false;
unsigned long lineLostTime = 0;
const unsigned long lineLostTimeout = 500;

// ===================================================================
//                          FUNCTION PROTOTYPES
// ===================================================================

// Setup functions
void MotorPinSetup();
void Button_LEDSetup();
void ColorSensorSetup();
void setup();

// Main loop functions
void loop();
void handleButton();
void readSerial3();
void handleColorDetection();

// Sensor functions
void readAllSensors();
void printArray();
void calibrateThresholds();

// Color Sensor functions
void readRGB();
void getColor();
void processColorDetection();

// Motor functions
void setMotorSpeeds(int left, int right);
int applyMinSpeed(int speed, int min_effective_speed);

// PID functions
void followLine();
float calculatePID();

// Turn functions
void performLeftTurn();
void performRightTurn();
void executeTurn(Direction direction);
void execute180Turn();
void fineTuneAlignment();

// Junction detection
JunctionType detectJunctionType();
bool confirmJunctionType(JunctionType suspectedType);
bool isDeadEnd();
bool isLineLost();

// Memory functions
void initializeMemory();
void recordJunction(JunctionType type, Direction taken);
Direction chooseNextDirection(JunctionType junction, int junctionIndex);
bool isDirectionExplored(int junctionIndex, Direction direction);
void markDirectionExplored(int junctionIndex, Direction direction);
void returnToLastJunction();
void handleDeadEnd();
void printPathMemory();

// Navigation functions
void handleJunction(JunctionType type);
void exploreForward();
void navigate();

// Monitoring functions
void monitorFunction(const char* funcName, bool success, const char* details = "");
void monitorSensorReadings();
void monitorMotorSpeeds();
void monitorStateTransition(RobotState oldState, RobotState newState);
void monitorJunctionDetection(JunctionType detectedType);

// ===================================================================
//                          SETUP FUNCTIONS
// ===================================================================

void MotorPinSetup() {
  Serial3.println("[MotorPinSetup] Setting up motor pins...");
  pinMode(pwmLeft, OUTPUT);
  pinMode(LeftIN1, OUTPUT);
  pinMode(LeftIN2, OUTPUT);
  pinMode(pwmRight, OUTPUT);
  pinMode(RightIN1, OUTPUT);
  pinMode(RightIN2, OUTPUT);
  monitorFunction("MotorPinSetup", true, "Motor pins configured");
}

void Button_LEDSetup() {
  Serial3.println("[Button_LEDSetup] Setting up button and LEDs...");
  pinMode(buttonPin, INPUT_PULLUP);
  pinMode(redLED, OUTPUT);
  pinMode(greenLED, OUTPUT);
  pinMode(blueLED, OUTPUT);
  monitorFunction("Button_LEDSetup", true, "Button and LEDs configured");
}

void ColorSensorSetup() {
  Serial3.println("[ColorSensorSetup] Setting up color sensor...");
  
  // Initialize color sensor pins
  pinMode(s0, OUTPUT);
  pinMode(s1, OUTPUT);
  pinMode(s2, OUTPUT);
  pinMode(s3, OUTPUT);
  pinMode(outPin, INPUT);
  
  // Setting frequency scaling to 100%
  digitalWrite(s0, HIGH);
  digitalWrite(s1, HIGH);
  
  Serial3.println("====================================");
  Serial3.println("     COLOR SENSOR INITIALIZED");
  Serial3.println("====================================");
  Serial3.println("Color Sensor Pins:");
  Serial3.println("S0=53, S1=51, S2=49, S3=47");
  Serial3.println("OUT=A11");
  Serial3.println("====================================");
  monitorFunction("ColorSensorSetup", true, "Color sensor configured");
}

void setup() {
  Serial3.begin(115200);
  Serial.begin(115200);
  Serial3.println("[setup] Starting setup...");
  
  MotorPinSetup();
  Button_LEDSetup();
  ColorSensorSetup();
  
  // Initialize memory system
  initializeMemory();
  
  // Startup sequence
  for(int i = 0; i < 3; i++) {
    digitalWrite(blueLED, HIGH);
    delay(100);
    digitalWrite(blueLED, LOW);
    delay(100);
  }
  
  Serial3.println("=== LINE FOLLOWER WITH COLOR DETECTION ===");
  Serial3.println("System initialized");
  Serial3.println("Press button to start/stop");
  monitorFunction("setup", true, "Setup completed successfully");
}

// ===================================================================
//                      COLOR SENSOR FUNCTIONS
// ===================================================================

void readRGB() {
  redColor = 0, grnColor = 0, bluColor = 0;
  
  int n = 10;
  for (int i = 0; i < n; ++i) {
    // read red component
    digitalWrite(s2, LOW);
    digitalWrite(s3, LOW);
    redColor = redColor + pulseIn(outPin, LOW);
  
    // read green component
    digitalWrite(s2, HIGH);
    digitalWrite(s3, HIGH);
    grnColor = grnColor + pulseIn(outPin, LOW);
    
    // read blue component
    digitalWrite(s2, LOW);
    digitalWrite(s3, HIGH);
    bluColor = bluColor + pulseIn(outPin, LOW);
  }
  redColor = redColor / n;
  grnColor = grnColor / n;
  bluColor = bluColor / n;
}

void getColor() {
  readRGB();
  
  // Calculate average
  avgValue = (redColor + grnColor + bluColor) / 3;
  
  // Calculate differences
  diffR = avgValue - redColor;
  diffG = avgValue - grnColor;
  diffB = avgValue - bluColor;
  
  // Find MAXIMUM difference (most positive)
  maxDiff = max(max(diffR, diffG), diffB);
  
  // Check for WHITE (all values are equal or very close)
  if (redColor >= 2 && redColor <= 6 && grnColor >= 2 && grnColor <= 6 && bluColor >= 2 && bluColor <= 6) {
    if (abs(redColor - grnColor) <= 1 && abs(redColor - bluColor) <= 1 && abs(grnColor - bluColor) <= 1) {
      detectedColor = "WHITE";
      return;
    }
  }
  
  // Check for BLACK
  if (redColor >= 25 && redColor <= 65 && grnColor >= 30 && grnColor <= 70 && bluColor >= 25 && bluColor <= 65) {
    if (redColor > 25 && grnColor > 25 && bluColor > 25 && 
        abs(redColor - grnColor) < 15 && abs(redColor - bluColor) < 15 && abs(grnColor - bluColor) < 15) {
      detectedColor = "BLACK";
      return;
    }
  }
  
  // Use the maximum difference logic for primary colors
  if (abs(diffR - diffG) <= 1 && abs(diffR - diffB) <= 1 && abs(diffG - diffB) <= 1) {
    if (redColor < 10 && grnColor < 10 && bluColor < 10) {
      detectedColor = "WHITE";
    } else {
      if (redColor > 10 && grnColor > 10 && bluColor < redColor/2 && bluColor < grnColor/2) {
        detectedColor = "YELLOW";
      }
      else if (redColor > 10 && bluColor > 10 && grnColor < redColor/2 && grnColor < bluColor/2) {
        detectedColor = "MAGENTA";
      }
      else if (grnColor > 10 && bluColor > 10 && redColor < grnColor/2 && redColor < bluColor/2) {
        detectedColor = "CYAN";
      }
      else {
        detectedColor = "UNKNOWN";
      }
    }
  } 
  else {
    if (maxDiff == diffR && diffR > diffG + 2 && diffR > diffB + 2) {
      detectedColor = "RED";
    } 
    else if (maxDiff == diffG && diffG > diffR + 2 && diffG > diffB + 2) {
      detectedColor = "GREEN";
    } 
    else if (maxDiff == diffB && diffB > diffR + 2 && diffB > diffG + 2) {
      detectedColor = "BLUE";
    }
    else {
      // Check your original calibration ranges
      if (redColor >= 3 && redColor <= 6 && grnColor >= 15 && grnColor <= 20 && bluColor >= 12 && bluColor <= 15) {
        if (grnColor > redColor * 3 && grnColor > bluColor && bluColor > redColor) {
          detectedColor = "RED";
        } else {
          detectedColor = "UNKNOWN";
        }
      }
      else if (redColor >= 12 && redColor <= 30 && grnColor >= 2 && grnColor <= 6 && bluColor >= 6 && bluColor <= 20) {
        if (redColor > grnColor * 3 && bluColor > grnColor) {
          detectedColor = "GREEN";
        } else {
          detectedColor = "UNKNOWN";
        }
      }
      else if (redColor >= 8 && redColor <= 12 && grnColor >= 10 && grnColor <= 13 && bluColor >= 4 && bluColor <= 7) {
        if (abs(redColor - grnColor) <= 2 && bluColor < redColor && bluColor < grnColor) {
          detectedColor = "BLUE";
        } else {
          detectedColor = "UNKNOWN";
        }
      }
      else {
        if (redColor < 10 && grnColor < 10 && bluColor < 10) {
          detectedColor = "WHITE";
        }
        else if (redColor > 25 && grnColor > 25 && bluColor > 25) {
          detectedColor = "BLACK";
        }
        else {
          detectedColor = "UNKNOWN";
        }
      }
    }
  }
}

void processColorDetection() {
  if (!colorDetectionActive) return;
  
  getColor();
  
  // Check if color changed
  colorChanged = (detectedColor != previousColor);
  
  // Check for Red or Blue detection
  if ((detectedColor == "RED" || detectedColor == "BLUE") && 
      !colorStopTriggered && 
      currentState != COLOR_STOP) {
    
    // Stop the robot
    setMotorSpeeds(0, 0);
    
    // Record color detection time
    colorStopStartTime = millis();
    colorStopTriggered = true;
    
    // Change state to COLOR_STOP
    RobotState oldState = currentState;
    currentState = COLOR_STOP;
    monitorStateTransition(oldState, currentState);
    
    // Print detection to both Serial and Serial3
    Serial.print("Detected Color: ");
    Serial.println(detectedColor);
    
    Serial3.print("Detected Color: ");
    Serial3.println(detectedColor);
    
    // Visual feedback
    if (detectedColor == "RED") {
      digitalWrite(redLED, HIGH);
      digitalWrite(greenLED, LOW);
      digitalWrite(blueLED, LOW);
    } else if (detectedColor == "BLUE") {
      digitalWrite(redLED, LOW);
      digitalWrite(greenLED, LOW);
      digitalWrite(blueLED, HIGH);
    }
    
    Serial3.print("Robot stopped for color detection: ");
    Serial3.println(detectedColor);
  }
  
  // Handle color stop duration
  if (currentState == COLOR_STOP) {
    unsigned long currentTime = millis();
    
    // Check if 10 seconds have passed
    if (currentTime - colorStopStartTime >= COLOR_STOP_DURATION) {
      // Resume normal operation
      colorStopTriggered = false;
      
      // Reset LEDs
      digitalWrite(redLED, LOW);
      digitalWrite(greenLED, LOW);
      digitalWrite(blueLED, LOW);
      
      // Return to previous state (or exploring if unknown)
      RobotState oldState = currentState;
      currentState = EXPLORING;
      monitorStateTransition(oldState, currentState);
      
      Serial3.println("Color detection stop complete. Resuming navigation.");
    } else {
      // Print remaining time occasionally
      static unsigned long lastPrintTime = 0;
      if (currentTime - lastPrintTime > 1000) {
        unsigned long remainingTime = COLOR_STOP_DURATION - (currentTime - colorStopStartTime);
        Serial3.print("Color stop - Remaining: ");
        Serial3.print(remainingTime / 1000);
        Serial3.println(" seconds");
        lastPrintTime = currentTime;
      }
    }
  }
  
  // Update previous color
  previousColor = detectedColor;
}

void handleColorDetection() {
  static unsigned long lastColorCheck = 0;
  const unsigned long COLOR_CHECK_INTERVAL = 100; // Check every 100ms
  
  unsigned long currentTime = millis();
  
  // Only check color if not in COLOR_STOP state and interval has passed
  if (currentState != COLOR_STOP && currentTime - lastColorCheck >= COLOR_CHECK_INTERVAL) {
    processColorDetection();
    lastColorCheck = currentTime;
  }
  
  // If in COLOR_STOP state, continuously process color
  if (currentState == COLOR_STOP) {
    processColorDetection();
  }
}

// ===================================================================
//                          SENSOR FUNCTIONS
// ===================================================================

void readAllSensors() {
  totalBlackSensors = 0;
  leftBlackSensors = 0;
  rightBlackSensors = 0;

  for (int i = 0; i < numSensors; i++) {
    sensorValues[i] = analogRead(analogPins[i]);
    
    // Dynamic threshold calculation
    int threshold = float(whiteThresholds[i] + blackThresholds[i]) * 4 / 10;
    
    // Determine color (1=black, 0=white)
    sensorColors[i] = (sensorValues[i] > threshold) ? 1 : 0;

    // Update counters
    if (sensorColors[i] == 1) {
      totalBlackSensors++;
      if (i < numSensors / 2) {
        rightBlackSensors++;
      } else {
        leftBlackSensors++;
      }
    }
  }
}

void printArray() {
  if (debug) {
    Serial3.print("[printArray] Sensors: ");
    for (int i = numSensors - 1; i >= 0; i--) {
      Serial3.print(sensorColors[i] ? "B" : "_");
    }
    Serial3.print(" | L:");
    Serial3.print(leftBlackSensors);
    Serial3.print(" R:");
    Serial3.print(rightBlackSensors);
    Serial3.print(" T:");
    Serial3.println(totalBlackSensors);
  }
}

void monitorSensorReadings() {
  Serial3.print("[MONITOR] Sensors: ");
  for (int i = 0; i < numSensors; i++) {
    Serial3.print(sensorColors[i]);
    Serial3.print(" ");
  }
  Serial3.print("| Values: ");
  for (int i = 0; i < numSensors; i++) {
    Serial3.print(sensorValues[i]);
    Serial3.print(" ");
  }
  Serial3.print("| L:"); Serial3.print(leftBlackSensors);
  Serial3.print(" R:"); Serial3.print(rightBlackSensors);
  Serial3.print(" T:"); Serial3.println(totalBlackSensors);
}

// ===================================================================
//                          MOTOR FUNCTIONS
// ===================================================================

void setMotorSpeeds(int left, int right) {
  // Don't set motor speeds if in COLOR_STOP state
  if (currentState == COLOR_STOP) {
    return;
  }
  
  // LEFT MOTOR
  if (left > 0) {
    digitalWrite(LeftIN1, HIGH);
    digitalWrite(LeftIN2, LOW);
  } else if (left == 0) {
    digitalWrite(LeftIN1, LOW);
    digitalWrite(LeftIN2, LOW);
  } else {
    digitalWrite(LeftIN1, LOW);
    digitalWrite(LeftIN2, HIGH);
  }
  analogWrite(pwmLeft, abs(left));

  // RIGHT MOTOR
  if (right > 0) {
    digitalWrite(RightIN1, HIGH);
    digitalWrite(RightIN2, LOW);
  } else if (right == 0) {
    digitalWrite(RightIN1, LOW);
    digitalWrite(RightIN2, LOW);
  } else {
    digitalWrite(RightIN1, LOW);
    digitalWrite(RightIN2, HIGH);
  }
  analogWrite(pwmRight, abs(right));
}

int applyMinSpeed(int speed, int min_effective_speed) {
  int result = speed;
  
  if (speed != 0 && abs(speed) < min_effective_speed) {
    result = (speed > 0) ? min_effective_speed : -min_effective_speed;
  }
  
  return result;
}

void monitorMotorSpeeds() {
  Serial3.print("[MONITOR] Motor Speeds - Left: ");
  Serial3.print(leftSpeed);
  Serial3.print(" Right: ");
  Serial3.print(rightSpeed);
  Serial3.print(" Base: ");
  Serial3.print(base_speed);
  Serial3.print(" Max: ");
  Serial3.println(maxSpeed);
}

// ===================================================================
//                          PID FUNCTIONS
// ===================================================================

float calculatePID() {
  int sum = 0;
  for (int i = 0; i < numSensors; i++) {
    sum += sensorColors[i] * pos[i];
  }
  
  int linePosError;
  if (totalBlackSensors > 0) {
    linePosError = sum / totalBlackSensors;
  } else {
    linePosError = 0;
  }
  
  float error = map(linePosError, -pos0, pos0,
                    -(maxSpeed - base_speed),
                    (maxSpeed - base_speed));
  
  float derivative = error - lastError;
  intgralError += error;
  
  // Limit integral windup
  intgralError = constrain(intgralError,
                           -(maxSpeed - base_speed),
                           (maxSpeed - base_speed));
  
  float correction = Kp * error + Kd * derivative + Ki * intgralError;
  lastError = error;
  
  return correction;
}

void followLine() {
  // Don't follow line if in COLOR_STOP state
  if (currentState == COLOR_STOP) {
    setMotorSpeeds(0, 0);
    return;
  }
  
  float correction = calculatePID();
  
  leftSpeed = base_speed - 5 + correction;
  rightSpeed = base_speed - correction;
  
  leftSpeed = applyMinSpeed(constrain(leftSpeed, -maxSpeed, maxSpeed), min_effective_speed);
  rightSpeed = applyMinSpeed(constrain(rightSpeed, -maxSpeed, maxSpeed), min_effective_speed);
  
  setMotorSpeeds(leftSpeed, rightSpeed);
}

// ===================================================================
//                          TURN FUNCTIONS
// ===================================================================

void performLeftTurn() {
  monitorFunction("performLeftTurn", true, "Starting left turn");
  
  digitalWrite(greenLED, HIGH);
  
  // Step 1: Stop briefly
  setMotorSpeeds(0, 0);
  delay(100);
  
  // Step 2: Turn left until right sensors see line
  unsigned long turnStart = millis();
  bool lineFound = false;
  
  setMotorSpeeds(-turnSpeed, turnSpeed);  // Left turn
  
  while (millis() - turnStart < turnTimeout && !lineFound) {
    readAllSensors();
    
    // Line found when right sensors see black
    if (rightBlackSensors >= 2 && leftBlackSensors <= 1) {
      lineFound = true;
      monitorFunction("performLeftTurn", true, "Line found during turn");
    }
    
    delay(10);
  }
  
  // Step 3: Fine-tune alignment
  fineTuneAlignment();
  
  // Step 4: Stop and reset
  setMotorSpeeds(0, 0);
  delay(100);
  
  digitalWrite(greenLED, LOW);
  
  // Reset PID
  intgralError = 0;
  lastError = 0;
  
  monitorFunction("performLeftTurn", true, "Left turn completed");
}

void performRightTurn() {
  monitorFunction("performRightTurn", true, "Starting right turn");
  
  digitalWrite(greenLED, HIGH);
  
  // Step 1: Stop briefly
  setMotorSpeeds(0, 0);
  delay(100);
  
  // Step 2: Turn right until left sensors see line
  unsigned long turnStart = millis();
  bool lineFound = false;
  
  setMotorSpeeds(turnSpeed, -turnSpeed);  // Right turn
  
  while (millis() - turnStart < turnTimeout && !lineFound) {
    readAllSensors();
    
    // Line found when left sensors see black
    if (leftBlackSensors >= 2 && rightBlackSensors <= 1) {
      lineFound = true;
      monitorFunction("performRightTurn", true, "Line found during turn");
    }
    
    delay(10);
  }
  
  // Step 3: Fine-tune alignment
  fineTuneAlignment();
  
  // Step 4: Stop and reset
  setMotorSpeeds(0, 0);
  delay(100);
  
  digitalWrite(greenLED, LOW);
  
  // Reset PID
  intgralError = 0;
  lastError = 0;
  
  monitorFunction("performRightTurn", true, "Right turn completed");
}

void executeTurn(Direction direction) {
  monitorFunction("executeTurn", true, "Starting turn execution");
  
  RobotState oldState = currentState;
  currentState = TURNING;
  monitorStateTransition(oldState, currentState);
  
  switch(direction) {
    case LEFT:
      performLeftTurn();
      lastMovementDirection = LEFT;
      break;
      
    case RIGHT:
      performRightTurn();
      lastMovementDirection = RIGHT;
      break;
      
    case STRAIGHT:
      monitorFunction("executeTurn", true, "Moving straight through junction");
      setMotorSpeeds(150, 150);
      delay(300);
      lastMovementDirection = STRAIGHT;
      break;
      
    case BACK:
      execute180Turn();
      lastMovementDirection = BACK;
      break;
      
    default:
      monitorFunction("executeTurn", false, "Unknown direction, defaulting to straight");
      setMotorSpeeds(150, 150);
      delay(300);
      lastMovementDirection = STRAIGHT;
      break;
  }
  
  oldState = currentState;
  currentState = EXPLORING;
  monitorStateTransition(oldState, currentState);
  
  monitorFunction("executeTurn", true, "Turn execution completed");
}

void execute180Turn() {
  monitorFunction("execute180Turn", true, "Starting 180 degree turn");
  
  digitalWrite(redLED, HIGH);
  
  // Stop first
  setMotorSpeeds(0, 0);
  delay(200);
  
  // Rotate 180 degrees
  setMotorSpeeds(-turnSpeed, turnSpeed);  // Left rotation
  delay(650);
  
  // Fine-tune to find line
  unsigned long alignStart = millis();
  bool lineFound = false;
  
  while (millis() - alignStart < 1000 && !lineFound) {
    readAllSensors();
    if (totalBlackSensors > 0) {
      lineFound = true;
      fineTuneAlignment();
      break;
    }
    delay(10);
  }
  
  setMotorSpeeds(0, 0);
  delay(100);
  
  digitalWrite(redLED, LOW);
  
  // Update last movement direction
  if (lastMovementDirection == LEFT) lastMovementDirection = RIGHT;
  else if (lastMovementDirection == RIGHT) lastMovementDirection = LEFT;
  else if (lastMovementDirection == STRAIGHT) lastMovementDirection = BACK;
  else if (lastMovementDirection == BACK) lastMovementDirection = STRAIGHT;
}

void fineTuneAlignment() {
  // Small forward movement to center on line
  setMotorSpeeds(80, 80);
  delay(150);
  
  // Check alignment and adjust if needed
  readAllSensors();
  
  // If still not centered, make small adjustments
  if (leftBlackSensors > rightBlackSensors + 2) {
    // Too far left, adjust right
    setMotorSpeeds(50, 100);
    delay(50);
  } else if (rightBlackSensors > leftBlackSensors + 2) {
    // Too far right, adjust left
    setMotorSpeeds(100, 50);
    delay(50);
  }
  
  setMotorSpeeds(0, 0);
  delay(50);
}

// ===================================================================
//                      JUNCTION DETECTION
// ===================================================================

JunctionType detectJunctionType() {
  readAllSensors();
  
  // Check for no line (potential dead end)
  if (totalBlackSensors == 0) {
    return DEAD_END;
  }
  
  // Check for major junction (many sensors see black)
  if (totalBlackSensors >= 7) {
    Serial3.println("[detectJunctionType] Major junction detected, moving forward to confirm...");
    
    // Move forward a bit to check pattern
    setMotorSpeeds(150, 150);
    delay(300);
    readAllSensors();
    
    if (totalBlackSensors == 0) {
      // This is a T-junction (line perpendicular after moving)
      setMotorSpeeds(-150, -150);
      delay(300);
      return T_JUNCTION;
    } else if (totalBlackSensors >= 6) {
      // This is likely a 4-way junction
      setMotorSpeeds(150, 150);
      delay(200);
      readAllSensors();
      
      if (totalBlackSensors >= 5) {
        setMotorSpeeds(-150, -150);
        delay(500);
        return FOUR_WAY;
      }
    }
    
    // Move back to original position
    setMotorSpeeds(-150, -150);
    delay(300);
    readAllSensors();
  }
  
  // Check for 90-degree turns
  if (leftBlackSensors >= 4 && rightBlackSensors <= 1) {
    return LEFT_TURN;
  }
  
  if (rightBlackSensors >= 4 && leftBlackSensors <= 1) {
    return RIGHT_TURN;
  }
  
  return NO_JUNCTION;
}

bool confirmJunctionType(JunctionType suspectedType) {
  // Additional confirmation for junction types
  switch(suspectedType) {
    case T_JUNCTION:
      Serial3.println("[confirmJunctionType] Confirming T-junction...");
      setMotorSpeeds(150, 150);
      delay(400);
      readAllSensors();
      bool isT = (totalBlackSensors == 0);
      setMotorSpeeds(-150, -150);
      delay(400);
      return isT;
      
    case FOUR_WAY:
      Serial3.println("[confirmJunctionType] Confirming 4-way junction...");
      setMotorSpeeds(150, 150);
      delay(500);
      readAllSensors();
      bool isFourWay = (totalBlackSensors >= 5);
      setMotorSpeeds(-150, -150);
      delay(500);
      return isFourWay;
      
    default:
      return true;
  }
}

bool isDeadEnd() {
  readAllSensors();
  
  if (totalBlackSensors == 0) {
    // Try to find line by rotating
    for (int attempt = 0; attempt < 3; attempt++) {
      // Rotate left a bit
      setMotorSpeeds(-100, 100);
      delay(200);
      readAllSensors();
      if (totalBlackSensors > 0) {
        return false;
      }
      
      // Rotate right a bit more
      setMotorSpeeds(100, -100);
      delay(400);
      readAllSensors();
      if (totalBlackSensors > 0) {
        return false;
      }
      
      // Return to original position
      setMotorSpeeds(-100, 100);
      delay(200);
    }
    
    return true;
  }
  
  return false;
}

bool isLineLost() {
  return (totalBlackSensors == 0);
}

// ===================================================================
//                      MEMORY FUNCTIONS
// ===================================================================

void initializeMemory() {
  for (int i = 0; i < MAX_PATH_MEMORY; i++) {
    pathMemory[i].junctionType = NO_JUNCTION;
    pathMemory[i].takenDirection = UNKNOWN;
    pathMemory[i].visited = false;
    pathMemory[i].timestamp = 0;
    pathMemory[i].nodeID = -1;
    for (int j = 0; j < 4; j++) {
      pathMemory[i].explored[j] = false;
    }
  }
  currentPathIndex = 0;
  lastJunctionIndex = -1;
  nodeCounter = 0;
  
  currentState = EXPLORING;
  lastMovementDirection = STRAIGHT;
  deadEndDetected = false;
}

void recordJunction(JunctionType type, Direction taken) {
  if (currentPathIndex >= MAX_PATH_MEMORY) {
    return;
  }
  
  // Check if this is the same junction we just recorded (debouncing)
  if (lastJunctionIndex >= 0 && 
      millis() - pathMemory[lastJunctionIndex].timestamp < junctionDebounceTime) {
    // Update the existing junction
    pathMemory[lastJunctionIndex].takenDirection = taken;
    markDirectionExplored(lastJunctionIndex, taken);
    return;
  }
  
  // Create new junction record
  pathMemory[currentPathIndex].junctionType = type;
  pathMemory[currentPathIndex].takenDirection = taken;
  pathMemory[currentPathIndex].visited = true;
  pathMemory[currentPathIndex].timestamp = millis();
  pathMemory[currentPathIndex].nodeID = nodeCounter++;
  
  // Mark the taken direction as explored
  markDirectionExplored(currentPathIndex, taken);
  
  lastJunctionIndex = currentPathIndex;
  lastJunctionType = type;
  lastJunctionDirectionTaken = taken;
  
  currentPathIndex++;
}

Direction chooseNextDirection(JunctionType junction, int junctionIndex) {
  // If we're returning to a junction, use memory to choose unexplored path
  if (currentState == RETURNING && junctionIndex >= 0) {
    // Check for unexplored directions (priority: Right, Straight, Left, Back)
    if (!isDirectionExplored(junctionIndex, RIGHT)) {
      return RIGHT;
    } else if (!isDirectionExplored(junctionIndex, STRAIGHT)) {
      return STRAIGHT;
    } else if (!isDirectionExplored(junctionIndex, LEFT)) {
      return LEFT;
    } else if (!isDirectionExplored(junctionIndex, BACK)) {
      return BACK;
    }
  }
  
  // Exploration mode: Use right-hand rule
  Direction chosen;
  switch(junction) {
    case T_JUNCTION:
      // At T-junction, prefer RIGHT, then STRAIGHT (if coming from left)
      if (lastMovementDirection == LEFT || isFirstJunction) {
        chosen = RIGHT;
      } else {
        chosen = STRAIGHT;
      }
      break;
      
    case FOUR_WAY:
      // At 4-way, use right-hand rule: Right -> Straight -> Left -> Back
      chosen = RIGHT;
      break;
      
    case LEFT_TURN:
      // At left turn, go left
      chosen = LEFT;
      break;
      
    case RIGHT_TURN:
      // At right turn, go right
      chosen = RIGHT;
      break;
      
    case DEAD_END:
      // At dead end, turn back
      chosen = BACK;
      break;
      
    default:
      // Default: go straight
      chosen = STRAIGHT;
      break;
  }
  
  return chosen;
}

bool isDirectionExplored(int junctionIndex, Direction direction) {
  if (junctionIndex < 0 || junctionIndex >= currentPathIndex) {
    return false;
  }
  
  int dirIndex = direction - 1;
  if (dirIndex >= 0 && dirIndex < 4) {
    return pathMemory[junctionIndex].explored[dirIndex];
  }
  
  return false;
}

void markDirectionExplored(int junctionIndex, Direction direction) {
  if (junctionIndex < 0 || junctionIndex >= currentPathIndex) {
    return;
  }
  
  int dirIndex = direction - 1;
  if (dirIndex >= 0 && dirIndex < 4) {
    pathMemory[junctionIndex].explored[dirIndex] = true;
  }
}

void handleDeadEnd() {
  // Record the dead end as a junction
  recordJunction(DEAD_END, BACK);
  
  // Execute 180 turn
  execute180Turn();
  
  // Start returning to last junction
  RobotState oldState = currentState;
  currentState = RETURNING;
  monitorStateTransition(oldState, currentState);
  
  deadEndDetected = true;
}

void returnToLastJunction() {
  if (lastJunctionIndex < 0) {
    RobotState oldState = currentState;
    currentState = EXPLORING;
    monitorStateTransition(oldState, currentState);
    return;
  }
  
  digitalWrite(blueLED, HIGH);
  
  // Follow line back to junction
  unsigned long returnStart = millis();
  bool junctionFound = false;
  int checkCount = 0;
  
  while (millis() - returnStart < 10000 && !junctionFound) {
    followLine();
    checkCount++;
    
    // Check for junction periodically
    if (checkCount % 10 == 0) {
      JunctionType detected = detectJunctionType();
      if (detected != NO_JUNCTION && detected != DEAD_END) {
        if (confirmJunctionType(detected)) {
          junctionFound = true;
          
          // Move onto the junction
          setMotorSpeeds(150, 150);
          delay(400);
          setMotorSpeeds(0, 0);
          delay(100);
        }
      }
    }
    
    // Check for timeout
    if (millis() - returnStart > 10000) {
      break;
    }
    
    delay(10);
  }
  
  digitalWrite(blueLED, LOW);
  
  if (junctionFound) {
    // We're back at a junction, choose next unexplored direction
    RobotState oldState = currentState;
    currentState = AT_JUNCTION;
    monitorStateTransition(oldState, currentState);
    deadEndDetected = false;
  } else {
    // Couldn't find junction, continue exploring
    RobotState oldState = currentState;
    currentState = EXPLORING;
    monitorStateTransition(oldState, currentState);
  }
}

void printPathMemory() {
  Serial3.println("=== PATH MEMORY DUMP ===");
  Serial3.println("ID | Type          | Taken   | Explored(S,L,R,B) | Timestamp");
  Serial3.println("---|---------------|---------|------------------|-----------");
  
  for (int i = 0; i < currentPathIndex; i++) {
    if (pathMemory[i].junctionType != NO_JUNCTION) {
      // Print ID
      Serial3.print(pathMemory[i].nodeID);
      Serial3.print(" | ");
      
      // Print type
      switch(pathMemory[i].junctionType) {
        case T_JUNCTION: Serial3.print("T-JUNCTION    "); break;
        case FOUR_WAY: Serial3.print("4-WAY         "); break;
        case LEFT_TURN: Serial3.print("LEFT_TURN     "); break;
        case RIGHT_TURN: Serial3.print("RIGHT_TURN    "); break;
        case DEAD_END: Serial3.print("DEAD_END      "); break;
        default: Serial3.print("UNKNOWN       "); break;
      }
      Serial3.print(" | ");
      
      // Print taken direction
      switch(pathMemory[i].takenDirection) {
        case LEFT: Serial3.print("LEFT   "); break;
        case RIGHT: Serial3.print("RIGHT  "); break;
        case STRAIGHT: Serial3.print("STRAIGHT"); break;
        case BACK: Serial3.print("BACK   "); break;
        default: Serial3.print("UNKNOWN"); break;
      }
      Serial3.print(" | ");
      
      // Print explored directions
      Serial3.print("[");
      Serial3.print(pathMemory[i].explored[0] ? "1" : "0");
      Serial3.print(pathMemory[i].explored[1] ? "1" : "0");
      Serial3.print(pathMemory[i].explored[2] ? "1" : "0");
      Serial3.print(pathMemory[i].explored[3] ? "1" : "0");
      Serial3.print("]");
      
      // Print timestamp
      Serial3.print(" | ");
      Serial3.print(pathMemory[i].timestamp);
      
      Serial3.println();
    }
  }
  
  Serial3.print("Total nodes: ");
  Serial3.println(currentPathIndex);
  Serial3.print("Last junction index: ");
  Serial3.println(lastJunctionIndex);
  Serial3.println("========================");
}

// ===================================================================
//                      NAVIGATION FUNCTIONS
// ===================================================================

void handleJunction(JunctionType type) {
  if (type == DEAD_END) {
    handleDeadEnd();
    return;
  }
  
  // Stop at junction
  setMotorSpeeds(0, 0);
  delay(200);
  
  // Choose direction based on current state and memory
  Direction chosenDirection;
  
  if (currentState == RETURNING) {
    // We're returning to a junction, choose unexplored path
    chosenDirection = chooseNextDirection(type, lastJunctionIndex);
    
    // Mark this direction as explored in the junction's memory
    if (lastJunctionIndex >= 0) {
      markDirectionExplored(lastJunctionIndex, chosenDirection);
    }
    
    // Switch back to exploration mode
    RobotState oldState = currentState;
    currentState = EXPLORING;
    monitorStateTransition(oldState, currentState);
  } else {
    // Normal exploration
    chosenDirection = chooseNextDirection(type, lastJunctionIndex);
  }
  
  // Record the junction before executing turn
  recordJunction(type, chosenDirection);
  
  // Execute the chosen direction
  executeTurn(chosenDirection);
  
  // Update state
  if (type == T_JUNCTION || type == FOUR_WAY) {
    isFirstJunction = false;
  }
}

void navigate() {
  // Check current state
  switch(currentState) {
    case EXPLORING:
      // Normal line following
      followLine();
      
      // Check for junctions periodically
      static unsigned long lastCheck = 0;
      if (millis() - lastCheck > 100) {
        JunctionType detected = detectJunctionType();
        if (detected != NO_JUNCTION) {
          handleJunction(detected);
        }
        lastCheck = millis();
      }
      break;
      
    case RETURNING:
      // Returning to last junction
      returnToLastJunction();
      break;
      
    case AT_JUNCTION:
      // At junction, choose direction
      readAllSensors();
      JunctionType type = detectJunctionType();
      if (type != NO_JUNCTION) {
        handleJunction(type);
      } else {
        RobotState oldState = currentState;
        currentState = EXPLORING;
        monitorStateTransition(oldState, currentState);
      }
      break;
      
    case TURNING:
      // Currently turning, do nothing
      break;
      
    case COLOR_STOP:
      // Robot is stopped for color detection
      setMotorSpeeds(0, 0);
      break;
  }
  
  // Check for dead end while exploring
  if (currentState == EXPLORING) {
    if (isLineLost()) {
      if (lineLostTime == 0) {
        lineLostTime = millis();
      } else if (millis() - lineLostTime > lineLostTimeout) {
        handleDeadEnd();
        lineLostTime = 0;
      }
    } else {
      lineLostTime = 0;
    }
  }
}

// ===================================================================
//                      MONITORING FUNCTIONS
// ===================================================================

void monitorFunction(const char* funcName, bool success, const char* details) {
  Serial3.print("[FUNCTION] ");
  Serial3.print(funcName);
  Serial3.print(" - ");
  Serial3.print(success ? "SUCCESS" : "FAILURE");
  if (strlen(details) > 0) {
    Serial3.print(": ");
    Serial3.print(details);
  }
  Serial3.println();
}

void monitorStateTransition(RobotState oldState, RobotState newState) {
  if (oldState != newState) {
    Serial3.print("[STATE] Transition: ");
    switch(oldState) {
      case EXPLORING: Serial3.print("EXPLORING"); break;
      case RETURNING: Serial3.print("RETURNING"); break;
      case AT_JUNCTION: Serial3.print("AT_JUNCTION"); break;
      case TURNING: Serial3.print("TURNING"); break;
      case COLOR_STOP: Serial3.print("COLOR_STOP"); break;
    }
    Serial3.print(" -> ");
    switch(newState) {
      case EXPLORING: Serial3.println("EXPLORING"); break;
      case RETURNING: Serial3.println("RETURNING"); break;
      case AT_JUNCTION: Serial3.println("AT_JUNCTION"); break;
      case TURNING: Serial3.println("TURNING"); break;
      case COLOR_STOP: Serial3.println("COLOR_STOP"); break;
    }
  }
}

void monitorJunctionDetection(JunctionType detectedType) {
  Serial3.print("[JUNCTION] Detected: ");
  switch(detectedType) {
    case NO_JUNCTION: Serial3.println("NO_JUNCTION"); break;
    case T_JUNCTION: Serial3.println("T_JUNCTION"); break;
    case FOUR_WAY: Serial3.println("FOUR_WAY"); break;
    case LEFT_TURN: Serial3.println("LEFT_TURN"); break;
    case RIGHT_TURN: Serial3.println("RIGHT_TURN"); break;
    case DEAD_END: Serial3.println("DEAD_END"); break;
    default: Serial3.println("UNKNOWN"); break;
  }
}

// ===================================================================
//                      MAIN LOOP & HELPERS
// ===================================================================

void loop() {
  handleButton();
  readSerial3();
  
  if (!run) {
    setMotorSpeeds(0, 0);
    delay(1);
    return;
  }
  
  // Read sensors
  readAllSensors();
  
  // Handle color detection
  handleColorDetection();
  
  // Main navigation (won't run if in COLOR_STOP state)
  navigate();
  
  // Debug output
  static unsigned long lastDebugTime = 0;
  if (debug && millis() - lastDebugTime > 1000) {
    Serial3.println("=== SYSTEM STATUS ===");
    Serial3.print("State: ");
    switch(currentState) {
      case EXPLORING: Serial3.print("EXPLORING"); break;
      case RETURNING: Serial3.print("RETURNING"); break;
      case AT_JUNCTION: Serial3.print("AT_JUNCTION"); break;
      case TURNING: Serial3.print("TURNING"); break;
      case COLOR_STOP: Serial3.print("COLOR_STOP"); break;
    }
    Serial3.print(" | LastDir: ");
    switch(lastMovementDirection) {
      case LEFT: Serial3.print("LEFT"); break;
      case RIGHT: Serial3.print("RIGHT"); break;
      case STRAIGHT: Serial3.print("STRAIGHT"); break;
      case BACK: Serial3.print("BACK"); break;
      default: Serial3.print("UNKNOWN"); break;
    }
    Serial3.print(" | Memory: ");
    Serial3.print(currentPathIndex);
    Serial3.print("/");
    Serial3.print(MAX_PATH_MEMORY);
    Serial3.print(" | Color: ");
    Serial3.print(detectedColor);
    Serial3.print(" | BlackSensors: L:");
    Serial3.print(leftBlackSensors);
    Serial3.print(" R:");
    Serial3.print(rightBlackSensors);
    Serial3.print(" T:");
    Serial3.println(totalBlackSensors);
    Serial3.println("======================");
    
    lastDebugTime = millis();
  }
}

void handleButton() {
  static unsigned long lastDebounceTime = 0;
  static const unsigned long debounceDelay = 50;
  static bool lastButtonState = HIGH, buttonState = HIGH;
  int reading = digitalRead(buttonPin);
  
  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }
  
  if ((millis() - lastDebounceTime) > debounceDelay) {
    if (reading != buttonState) {
      buttonState = reading;
      
      if (buttonState == LOW) {
        run = !run;
        
        if (run) {
          Serial3.println("=== ROBOT STARTED ===");
          digitalWrite(greenLED, HIGH);
          delay(200);
          digitalWrite(greenLED, LOW);
        } else {
          Serial3.println("=== ROBOT STOPPED ===");
          digitalWrite(redLED, HIGH);
          delay(200);
          digitalWrite(redLED, LOW);
          
          // Print path memory when stopped
          printPathMemory();
          
          // Reset PID
          lastError = 0;
          intgralError = 0;
        }
      }
    }
  }
  
  lastButtonState = reading;
}

void readSerial3() {
  static String input = "";
  
  while (Serial3.available()) {
    char c = Serial3.read();
    
    if (c == '\n') {
      input.trim();
      
      // PID PARAMETERS
      if (input.startsWith("kp:")) {
        Kp = input.substring(3).toFloat();
        Serial3.print("[PARAM] Kp set to: ");
        Serial3.println(Kp);
      }
      else if (input.startsWith("kd:")) {
        Kd = input.substring(3).toFloat();
        Serial3.print("[PARAM] Kd set to: ");
        Serial3.println(Kd);
      }
      else if (input.startsWith("ki:")) {
        Ki = input.substring(3).toFloat();
        Serial3.print("[PARAM] Ki set to: ");
        Serial3.println(Ki);
      }
      
      // POSITION PARAMETERS
      else if (input.startsWith("p0:")) pos0 = input.substring(3).toInt();
      else if (input.startsWith("p1:")) pos1 = input.substring(3).toInt();
      else if (input.startsWith("p2:")) pos2 = input.substring(3).toInt();
      else if (input.startsWith("p3:")) pos3 = input.substring(3).toInt();
      else if (input.startsWith("p4:")) pos4 = input.substring(3).toInt();
      
      // SPEED PARAMETERS
      else if (input.startsWith("base:")) base_speed = input.substring(5).toInt();
      else if (input.startsWith("max:")) maxSpeed = input.substring(4).toInt();
      
      // COLOR DETECTION COMMANDS
      else if (input == "color on") {
        colorDetectionActive = true;
        Serial3.println("[COMMAND] Color detection enabled");
      }
      else if (input == "color off") {
        colorDetectionActive = false;
        Serial3.println("[COMMAND] Color detection disabled");
      }
      
      // MEMORY COMMANDS
      else if (input == "mem") {
        printPathMemory();
      }
      else if (input == "clear") {
        initializeMemory();
        Serial3.println("[COMMAND] Memory cleared");
      }
      else if (input == "state") {
        Serial3.print("[COMMAND] Current state: ");
        switch(currentState) {
          case EXPLORING: Serial3.println("EXPLORING"); break;
          case RETURNING: Serial3.println("RETURNING"); break;
          case AT_JUNCTION: Serial3.println("AT_JUNCTION"); break;
          case TURNING: Serial3.println("TURNING"); break;
          case COLOR_STOP: Serial3.println("COLOR_STOP"); break;
        }
      }
      else if (input == "debug") {
        debug = !debug;
        Serial3.print("[COMMAND] Debug mode: ");
        Serial3.println(debug ? "ON" : "OFF");
      }
      else if (input == "sensors") {
        readAllSensors();
        printArray();
      }
      else if (input == "color") {
        processColorDetection();
        Serial3.print("[COMMAND] Current color: ");
        Serial3.println(detectedColor);
      }
      
      // GET ALL VALUES
      else if (input == "getall") {
        String out = "";
        out += "Kp:" + String(Kp) + ",";
        out += "Kd:" + String(Kd) + ",";
        out += "Ki:" + String(Ki) + ",";
        out += "pos0:" + String(pos0) + ",";
        out += "pos1:" + String(pos1) + ",";
        out += "pos2:" + String(pos2) + ",";
        out += "pos3:" + String(pos3) + ",";
        out += "pos4:" + String(pos4) + ",";
        out += "base:" + String(base_speed) + ",";
        out += "max:" + String(maxSpeed) + ",";
        out += "debug:" + String(debug) + ",";
        out += "state:" + String(currentState) + ",";
        out += "color:" + detectedColor + ",";
        out += "color_detection:" + String(colorDetectionActive) + ",";
        out += "memory:" + String(currentPathIndex) + "/" + String(MAX_PATH_MEMORY);
        
        Serial3.println(out);
      }
      
      // HELP COMMAND
      else if (input == "help" || input == "?") {
        Serial3.println("=== COMMANDS ===");
        Serial3.println("kp:value, kd:value, ki:value - Set PID");
        Serial3.println("p0:value, p1:value, etc. - Set position weights");
        Serial3.println("base:value - Set base speed");
        Serial3.println("max:value - Set max speed");
        Serial3.println("color on/off - Enable/disable color detection");
        Serial3.println("color - Check current color");
        Serial3.println("mem - Print path memory");
        Serial3.println("clear - Clear memory");
        Serial3.println("state - Show current state");
        Serial3.println("debug - Toggle debug mode");
        Serial3.println("sensors - Print sensor readings");
        Serial3.println("getall - Get all parameters");
        Serial3.println("help/? - Show this help");
        Serial3.println("=================");
      }
      
      // UPDATE pos[] ARRAY
      pos[0] = pos0;
      pos[1] = pos1;
      pos[2] = pos2;
      pos[3] = pos3;
      pos[4] = pos4;
      pos[5] = -pos4;
      pos[6] = -pos3;
      pos[7] = -pos2;
      pos[8] = -pos1;
      pos[9] = -pos0;
      
      input = "";
    } else {
      input += c;
    }
  }
}