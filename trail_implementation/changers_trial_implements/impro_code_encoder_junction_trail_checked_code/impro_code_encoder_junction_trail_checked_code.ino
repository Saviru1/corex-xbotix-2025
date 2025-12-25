/*
 * COMPLETE LINE FOLLOWER WITH NAVIGATION MEMORY
 * Features:
 * 1. T-junction vs 4-way junction identification
 * 2. Path memory with encoder-based location tracking
 * 3. Right-first exploration strategy
 * 4. Dead end detection and 180° rotation
 * 5. Intelligent return navigation
 * 6. Serial commands for control and debugging
 */

// ===================== LIBRARIES =====================
#include <Encoder.h>  // Install via Library Manager: "Encoder" by Paul Stoffregen

// ===================== DEBUG SETTINGS =====================
bool debug = 1;  // Set to 0 to disable debug messages
bool serialDebug = 1;  // Print to USB Serial
bool serial3Debug = 1; // Print to HC12 Serial3

// ===================== PRINT MACROS =====================
// Macro to print to both Serial and Serial3
#define PRINT_BOTH(x) if(serialDebug) Serial.print(x); if(serial3Debug) Serial3.print(x);
#define PRINTLN_BOTH(x) if(serialDebug) Serial.println(x); if(serial3Debug) Serial3.println(x);
#define PRINT_BOTH_DEC(x) if(serialDebug) Serial.print(x, DEC); if(serial3Debug) Serial3.print(x, DEC);
#define PRINTLN_BOTH_DEC(x) if(serialDebug) Serial.println(x, DEC); if(serial3Debug) Serial3.println(x, DEC);
#define PRINT_BOTH_FLOAT(x, y) if(serialDebug) Serial.print(x, y); if(serial3Debug) Serial3.print(x, y);
#define PRINTLN_BOTH_FLOAT(x, y) if(serialDebug) Serial.println(x, y); if(serial3Debug) Serial3.println(x, y);

// ===================== SENSOR CONFIGURATION =====================
const int numSensors = 10;
const int analogPins[numSensors] = { A0, A1, A2, A3, A4, A5, A6, A7, A8, A9 };  // Right to left

// Thresholds for white and black (calibrate these for your surface)
const int whiteThresholds[10] = { 62, 59, 55, 56, 57, 57, 61, 62, 59, 205 };
const int blackThresholds[10] = { 846, 807, 737, 780, 791, 772, 854, 832, 810, 860 };

// ===================== ENCODER SETUP =====================
// Left encoder connected to pins 2 and 3 (interrupt capable)
// Right encoder connected to pins 18 and 19 (interrupt capable)
Encoder leftEncoder(2, 3);
Encoder rightEncoder(18, 19);

// ===================== GLOBAL VARIABLES =====================
// Sensor readings
int sensorValues[numSensors] = { 0 };
int sensorColors[numSensors] = { 0 };  // 0=white, 1=black
int totalBlackSensors = 0;
int leftBlackSensors = 0;   // Sensors A5-A9
int rightBlackSensors = 0;  // Sensors A0-A4

// Line position weights (changeable via HC12)
int pos0 = 60, pos1 = 50, pos2 = 45, pos3 = 40, pos4 = 35;
int pos[10] = { pos0, pos1, pos2, pos3, pos4, -pos4, -pos3, -pos2, -pos1, -pos0 };

// PID values (changeable via HC12)
float Kp = 5.0, Kd = 2.0, Ki = 0.0;
int red = 32, green = 30, blue = 28;  // LED pins

// Motor control pins
const int pwmLeft = 5, LeftIN1 = 22, LeftIN2 = 23;
const int pwmRight = 6, RightIN1 = 24, RightIN2 = 25;

// Speed parameters
int maxSpeed = 220, base_speed = 130;
int min_effective_speed = 110;
float leftSpeed = 0, rightSpeed = 0;
float lastError = 0, integralError = 0;

// Turn parameters
const int turnSpeed = 250;
const unsigned long turnTimeout = 3000;  // ms
const unsigned long deadEndConfirmTime = 500;  // ms to confirm dead end

// Button control
const int buttonPin = 26;
bool run = false;

// ===================== NAVIGATION MEMORY SYSTEM =====================
// Structure to store junction information
struct Junction {
  long encoderLeft;      // Left encoder count when junction was detected
  long encoderRight;     // Right encoder count when junction was detected
  int junctionType;      // 1 = T-junction, 2 = 4-way junction
  int decisionsTaken[3]; // -1=left, 0=straight, 1=right
  int decisionCount;     // Number of decisions taken at this junction
  bool fullyExplored;    // All paths explored from this junction
};

const int MAX_MEMORY = 50;  // Maximum junctions to remember
Junction memory[MAX_MEMORY];
int memoryIndex = 0;  // Number of junctions stored

// Navigation states
enum NavigationMode {
  MODE_EXPLORING,     // Exploring new paths (right-first)
  MODE_RETURNING,     // Returning after dead end
  MODE_COMPLETED      // Finished exploring all paths
};
NavigationMode navMode = MODE_EXPLORING;

// Robot states
enum RobotState {
  STATE_LINE_FOLLOWING,
  STATE_AT_JUNCTION,
  STATE_EXECUTING_TURN,
  STATE_ROTATING_180,
  STATE_ALIGNING
};
RobotState currentState = STATE_LINE_FOLLOWING;

// Encoder tracking
long leftEncoderTotal = 0;
long rightEncoderTotal = 0;
long lastLeftEncoder = 0;
long lastRightEncoder = 0;

// Encoder constants (adjust based on your robot)
const long ENCODER_CPR = 600;  // Counts Per Revolution
const long COUNTS_PER_180_DEG = ENCODER_CPR * 0.48;  // Adjust this value
const long JUNCTION_TOLERANCE = 100;  // Encoder count tolerance for junction recognition

// Current junction being processed
int currentJunctionIndex = -1;
int currentDecision = 0;

// ===================== ENCODER FUNCTIONS =====================
/**
 * Updates encoder distances and calculates total travel
 */
void updateEncoderDistances() {
  long currentLeft = leftEncoder.read();
  long currentRight = rightEncoder.read();
  
  // Add absolute difference to totals (ignore direction)
  leftEncoderTotal += abs(currentLeft - lastLeftEncoder);
  rightEncoderTotal += abs(currentRight - lastRightEncoder);
  
  lastLeftEncoder = currentLeft;
  lastRightEncoder = currentRight;
}

/**
 * Gets average distance traveled in encoder counts
 */
long getAverageDistance() {
  return (leftEncoderTotal + rightEncoderTotal) / 2;
}

/**
 * Resets encoder counters
 */
void resetEncoders() {
  leftEncoder.write(0);
  rightEncoder.write(0);
  leftEncoderTotal = 0;
  rightEncoderTotal = 0;
  lastLeftEncoder = 0;
  lastRightEncoder = 0;
}

// ===================== SENSOR FUNCTIONS =====================
/**
 * Reads all sensors and updates color detection
 */
void readAllSensors() {
  totalBlackSensors = 0;
  leftBlackSensors = 0;
  rightBlackSensors = 0;
  
  for (int i = 0; i < numSensors; i++) {
    // Read raw sensor value
    sensorValues[i] = analogRead(analogPins[i]);
    
    // Calculate dynamic threshold (40% between white and black)
    int threshold = (whiteThresholds[i] + blackThresholds[i]) * 0.4;
    
    // Determine color (1 = black, 0 = white)
    sensorColors[i] = (sensorValues[i] > threshold) ? 1 : 0;
    
    // Update counters
    if (sensorColors[i] == 1) {
      totalBlackSensors++;
      
      // Left side sensors (A5-A9)
      if (i >= numSensors / 2) {
        leftBlackSensors++;
      } 
      // Right side sensors (A0-A4)
      else {
        rightBlackSensors++;
      }
    }
  }
}

/**
 * Prints sensor array for debugging
 */
void printSensorArray() {
  if (!debug) return;
  
  String sensorStr = "";
  for (int i = numSensors - 1; i >= 0; i--) {
    if (sensorColors[i] == 1) {
      sensorStr += "B ";
    } else {
      sensorStr += "_ ";
    }
  }
  PRINTLN_BOTH(sensorStr);
}

// ===================== JUNCTION IDENTIFICATION =====================
/**
 * Identifies junction type: 0=none, 1=T-junction, 2=4-way junction
 */
int identifyJunctionType() {
  if (totalBlackSensors < 7) {
    return 0;  // Not a junction
  }
  
  if (debug) PRINTLN_BOTH("Possible junction detected, identifying type...");
  
  // Save current encoder position
  long savedLeftEnc = leftEncoderTotal;
  long savedRightEnc = rightEncoderTotal;
  
  // Save initial sensor state
  int initialColors[numSensors];
  for (int i = 0; i < numSensors; i++) {
    initialColors[i] = sensorColors[i];
  }
  
  // Move forward a short distance to check what's ahead
  setMotorSpeeds(150, 150);
  unsigned long startTime = millis();
  
  // Move for fixed time or until sensors change
  while (millis() - startTime < 300) {
    readAllSensors();
    
    // If we lose the line quickly, it might be a T-junction
    if (totalBlackSensors < 4) {
      setMotorSpeeds(0, 0);
      delay(50);
      
      // Move back to original position
      setMotorSpeeds(-150, -150);
      delay(300);
      setMotorSpeeds(0, 0);
      
      if (debug) PRINTLN_BOTH("Identified: T-JUNCTION (line lost ahead)");
      return 1;  // T-junction
    }
    delay(10);
  }
  
  setMotorSpeeds(0, 0);
  delay(50);
  
  // Read final sensor state
  readAllSensors();
  
  // Check if all sensors still see black
  bool allBlack = true;
  for (int i = 0; i < numSensors; i++) {
    if (sensorColors[i] == 0) {
      allBlack = false;
      break;
    }
  }
  
  // Move back to original position
  setMotorSpeeds(-150, -150);
  delay(320);  // Slightly longer to account for overshoot
  setMotorSpeeds(0, 0);
  delay(50);
  
  // Restore sensor readings
  for (int i = 0; i < numSensors; i++) {
    sensorColors[i] = initialColors[i];
  }
  
  // Update counters
  totalBlackSensors = 0;
  leftBlackSensors = 0;
  rightBlackSensors = 0;
  for (int i = 0; i < numSensors; i++) {
    if (sensorColors[i] == 1) {
      totalBlackSensors++;
      if (i >= numSensors / 2) leftBlackSensors++;
      else rightBlackSensors++;
    }
  }
  
  if (allBlack) {
    if (debug) PRINTLN_BOTH("Identified: 4-WAY JUNCTION");
    return 2;  // 4-way junction
  } else {
    if (debug) PRINTLN_BOTH("Identified: T-JUNCTION");
    return 1;  // T-junction
  }
}

// ===================== MEMORY MANAGEMENT =====================
/**
 * Finds if current location matches a known junction
 * Returns index if found, -1 if not found
 */
int findJunctionInMemory() {
  long currentLeft = leftEncoderTotal;
  long currentRight = rightEncoderTotal;
  
  for (int i = 0; i < memoryIndex; i++) {
    long leftDiff = abs(memory[i].encoderLeft - currentLeft);
    long rightDiff = abs(memory[i].encoderRight - currentRight);
    
    // If within tolerance, it's the same junction
    if (leftDiff < JUNCTION_TOLERANCE && rightDiff < JUNCTION_TOLERANCE) {
      if (debug) {
        PRINT_BOTH("Found junction in memory at index ");
        PRINTLN_BOTH_DEC(i);
      }
      return i;
    }
  }
  
  return -1;  // Not found
}

/**
 * Adds current location as a new junction to memory
 */
void addJunctionToMemory(int junctionType) {
  if (memoryIndex >= MAX_MEMORY) {
    if (debug) PRINTLN_BOTH("Memory full! Cannot add new junction.");
    return;
  }
  
  memory[memoryIndex].encoderLeft = leftEncoderTotal;
  memory[memoryIndex].encoderRight = rightEncoderTotal;
  memory[memoryIndex].junctionType = junctionType;
  memory[memoryIndex].decisionCount = 0;
  memory[memoryIndex].fullyExplored = false;
  
  // Initialize decisions array
  for (int i = 0; i < 3; i++) {
    memory[memoryIndex].decisionsTaken[i] = 0;
  }
  
  if (debug) {
    PRINT_BOTH("Added new junction #");
    PRINT_BOTH_DEC(memoryIndex);
    PRINT_BOTH(" at encoder L:");
    PRINT_BOTH_DEC(leftEncoderTotal);
    PRINT_BOTH(" R:");
    PRINT_BOTH_DEC(rightEncoderTotal);
    PRINT_BOTH(" Type:");
    PRINTLN_BOTH(junctionType == 1 ? "T" : "4-way");
  }
  
  memoryIndex++;
}

/**
 * Adds a decision to a junction's history
 */
void addDecisionToMemory(int junctionIdx, int decision) {
  if (junctionIdx < 0 || junctionIdx >= memoryIndex) return;
  
  Junction* junc = &memory[junctionIdx];
  
  if (junc->decisionCount < 3) {
    junc->decisionsTaken[junc->decisionCount] = decision;
    junc->decisionCount++;
    
    if (debug) {
      PRINT_BOTH("Added decision ");
      PRINT_BOTH(decision == -1 ? "LEFT" : (decision == 0 ? "STRAIGHT" : "RIGHT"));
      PRINT_BOTH(" to junction ");
      PRINTLN_BOTH_DEC(junctionIdx);
    }
    
    // Check if all possible decisions have been taken
    if (junc->junctionType == 1) {  // T-junction has 2 possible exits
      junc->fullyExplored = (junc->decisionCount >= 2);
    } else if (junc->junctionType == 2) {  // 4-way has 3 possible exits
      junc->fullyExplored = (junc->decisionCount >= 3);
    }
  }
}

/**
 * Gets the next decision to make at a junction
 */
int getNextDecision(int junctionIdx) {
  if (junctionIdx < 0 || junctionIdx >= memoryIndex) {
    return 0;  // Default to straight if junction not found
  }
  
  Junction* junc = &memory[junctionIdx];
  
  if (navMode == MODE_EXPLORING) {
    // Exploration mode: Right-first strategy
    // Priority: 1. Right, 2. Straight, 3. Left
    
    // Check if right has been tried
    bool rightTried = false;
    bool straightTried = false;
    bool leftTried = false;
    
    for (int i = 0; i < junc->decisionCount; i++) {
      if (junc->decisionsTaken[i] == 1) rightTried = true;
      if (junc->decisionsTaken[i] == 0) straightTried = true;
      if (junc->decisionsTaken[i] == -1) leftTried = true;
    }
    
    // Return first untried direction based on priority
    if (!rightTried) return 1;
    if (!straightTried) return 0;
    if (!leftTried) return -1;
    
    // All directions tried
    junc->fullyExplored = true;
    return 0;  // Default to straight
    
  } else if (navMode == MODE_RETURNING) {
    // Returning mode: Reverse the last decision
    
    if (junc->decisionCount > 0) {
      // Get last decision and reverse it
      int lastDecision = junc->decisionsTaken[junc->decisionCount - 1];
      return -lastDecision;
    } else {
      return 0;  // No previous decision, go straight
    }
  }
  
  return 0;  // Default to straight
}

// ===================== TURN EXECUTION =====================
/**
 * Executes a turn: -1=left, 0=straight, 1=right
 */
void executeTurn(int direction) {
  if (debug) {
    PRINT_BOTH("Executing turn: ");
    PRINTLN_BOTH(direction == -1 ? "LEFT" : (direction == 0 ? "STRAIGHT" : "RIGHT"));
  }
  
  currentState = STATE_EXECUTING_TURN;
  
  // Small pause before turn
  setMotorSpeeds(0, 0);
  delay(100);
  
  if (direction == 0) {
    // Go straight for short distance
    setMotorSpeeds(150, 150);
    delay(300);
    setMotorSpeeds(0, 0);
    
    // Add decision to memory
    if (currentJunctionIndex >= 0) {
      addDecisionToMemory(currentJunctionIndex, 0);
    }
    
    currentState = STATE_LINE_FOLLOWING;
    return;
  }
  
  // Turn in place
  unsigned long turnStartTime = millis();
  bool lineFound = false;
  
  if (direction == -1) {
    // Left turn: right motor forward, left motor backward
    setMotorSpeeds(-turnSpeed, turnSpeed);
  } else {
    // Right turn: left motor forward, right motor backward
    setMotorSpeeds(turnSpeed, -turnSpeed);
  }
  
  // Turn until line is found or timeout
  while (millis() - turnStartTime < turnTimeout) {
    readAllSensors();
    
    if (direction == -1) {
      // For left turn, look for line on right side
      if (rightBlackSensors >= 2 && leftBlackSensors <= 1) {
        lineFound = true;
        break;
      }
    } else {
      // For right turn, look for line on left side
      if (leftBlackSensors >= 2 && rightBlackSensors <= 1) {
        lineFound = true;
        break;
      }
    }
    
    // Small delay to prevent overwhelming the processor
    delay(10);
  }
  
  // Stop motors
  setMotorSpeeds(0, 0);
  
  if (!lineFound && debug) {
    PRINTLN_BOTH("Turn timeout - line not found");
  }
  
  // Fine-tune alignment
  fineTuneAlignment();
  
  // Add decision to memory
  if (currentJunctionIndex >= 0) {
    addDecisionToMemory(currentJunctionIndex, direction);
  }
  
  // Reset PID for fresh start
  lastError = 0;
  integralError = 0;
  
  currentState = STATE_LINE_FOLLOWING;
  
  if (debug) PRINTLN_BOTH("Turn completed");
}

/**
 * Fine-tunes robot alignment after turn
 */
void fineTuneAlignment() {
  if (debug) PRINTLN_BOTH("Fine-tuning alignment...");
  
  // Move forward a bit to center on line
  setMotorSpeeds(100, 100);
  delay(200);
  setMotorSpeeds(0, 0);
  delay(50);
  
  // Small correction if needed
  readAllSensors();
  if (leftBlackSensors > rightBlackSensors + 2) {
    // Too far left, adjust right
    setMotorSpeeds(80, 50);
    delay(100);
  } else if (rightBlackSensors > leftBlackSensors + 2) {
    // Too far right, adjust left
    setMotorSpeeds(50, 80);
    delay(100);
  }
  
  setMotorSpeeds(0, 0);
  delay(50);
  
  if (debug) PRINTLN_BOTH("Alignment complete");
}

/**
 * Rotates robot 180 degrees using encoders
 */
void rotate180Degrees() {
  if (debug) PRINTLN_BOTH("Rotating 180 degrees...");
  
  currentState = STATE_ROTATING_180;
  
  // Reset encoders for precise rotation
  leftEncoder.write(0);
  rightEncoder.write(0);
  
  // Rotate in place (right turn for 180)
  setMotorSpeeds(turnSpeed, -turnSpeed);
  
  // Rotate until encoders reach target
  while (abs(leftEncoder.read()) < COUNTS_PER_180_DEG && 
         abs(rightEncoder.read()) < COUNTS_PER_180_DEG) {
    delay(10);
  }
  
  setMotorSpeeds(0, 0);
  delay(200);
  
  // Fine-tune alignment
  fineTuneAlignment();
  
  // Switch to returning mode
  navMode = MODE_RETURNING;
  
  if (debug) {
    PRINTLN_BOTH("180-degree rotation complete");
    PRINTLN_BOTH("Switching to RETURN mode");
  }
  
  currentState = STATE_LINE_FOLLOWING;
}

// ===================== DEAD END DETECTION =====================
/**
 * Detects if robot has reached a dead end
 */
bool detectDeadEnd() {
  // Check if most sensors see black (end of line)
  if (totalBlackSensors >= 8) {
    if (debug) PRINTLN_BOTH("Possible dead end detected, confirming...");
    
    // Move forward to confirm
    setMotorSpeeds(100, 100);
    unsigned long startTime = millis();
    
    while (millis() - startTime < deadEndConfirmTime) {
      readAllSensors();
      
      // If we lose the line, it's a dead end
      if (totalBlackSensors < 3) {
        setMotorSpeeds(0, 0);
        
        // Move back to original position
        setMotorSpeeds(-100, -100);
        delay(deadEndConfirmTime);
        setMotorSpeeds(0, 0);
        
        return false;  // Not a dead end
      }
      delay(10);
    }
    
    setMotorSpeeds(0, 0);
    
    // Read final state
    readAllSensors();
    
    if (totalBlackSensors >= 5) {
      if (debug) PRINTLN_BOTH("DEAD END CONFIRMED");
      
      // Move back a bit
      setMotorSpeeds(-100, -100);
      delay(300);
      setMotorSpeeds(0, 0);
      
      return true;
    }
    
    // Move back to original position
    setMotorSpeeds(-100, -100);
    delay(deadEndConfirmTime + 100);
    setMotorSpeeds(0, 0);
  }
  
  return false;
}

// ===================== PID LINE FOLLOWING =====================
/**
 * Standard PID line following algorithm
 */
void followLinePID() {
  // Calculate weighted position error
  int sum = 0;
  for (int i = 0; i < numSensors; i++) {
    sum += sensorColors[i] * pos[i];
  }
  
  // Calculate position error
  int positionError;
  if (totalBlackSensors > 0) {
    positionError = sum / totalBlackSensors;
  } else {
    // Lost line, use last error
    positionError = lastError;
  }
  
  // Map position error to speed correction
  float error = map(positionError, -pos0, pos0, 
                    -(maxSpeed - base_speed), 
                    (maxSpeed - base_speed));
  
  // PID calculations
  float derivative = error - lastError;
  integralError += error;
  
  // Limit integral windup
  integralError = constrain(integralError, -500, 500);
  
  float correction = Kp * error + Kd * derivative + Ki * integralError;
  
  // Apply correction to motor speeds
  leftSpeed = base_speed - correction;
  rightSpeed = base_speed + correction;
  
  // Apply minimum effective speed
  if (abs(leftSpeed) < min_effective_speed && leftSpeed != 0) {
    leftSpeed = (leftSpeed > 0) ? min_effective_speed : -min_effective_speed;
  }
  if (abs(rightSpeed) < min_effective_speed && rightSpeed != 0) {
    rightSpeed = (rightSpeed > 0) ? min_effective_speed : -min_effective_speed;
  }
  
  // Constrain speeds to maximum
  leftSpeed = constrain(leftSpeed, -maxSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);
  
  // Update error for next iteration
  lastError = error;
  
  // Apply motor speeds
  setMotorSpeeds(leftSpeed, rightSpeed);
  
  // Debug output
  if (debug) {
    static unsigned long lastDebugTime = 0;
    if (millis() - lastDebugTime > 100) {
      lastDebugTime = millis();
      
      String debugStr = "PID: E=";
      debugStr += String(error, 1);
      debugStr += " I=";
      debugStr += String(integralError, 1);
      debugStr += " D=";
      debugStr += String(derivative, 1);
      debugStr += " L=";
      debugStr += String(leftSpeed, 0);
      debugStr += " R=";
      debugStr += String(rightSpeed, 0);
      
      PRINTLN_BOTH(debugStr);
    }
  }
}

// ===================== STATE HANDLERS =====================
/**
 * Handles line following state
 */
void handleLineFollowing() {
  readAllSensors();
  
  // Check for 90-degree turns first
  if (leftBlackSensors <= 1 && rightBlackSensors >= 4) {
    if (debug) PRINTLN_BOTH("90° RIGHT TURN detected");
    executeTurn(1);
    return;
  }
  
  if (leftBlackSensors >= 4 && rightBlackSensors <= 1) {
    if (debug) PRINTLN_BOTH("90° LEFT TURN detected");
    executeTurn(-1);
    return;
  }
  
  // Check for junctions (wide line)
  if (totalBlackSensors >= 7) {
    currentState = STATE_AT_JUNCTION;
    return;
  }
  
  // Check for dead ends
  if (detectDeadEnd()) {
    if (debug) PRINTLN_BOTH("Dead end reached, preparing to rotate");
    rotate180Degrees();
    return;
  }
  
  // Normal line following
  followLinePID();
}

/**
 * Handles junction state
 */
void handleJunction() {
  if (debug) PRINTLN_BOTH("=== JUNCTION HANDLER ===");
  printSensorArray();
  
  // Stop motors
  setMotorSpeeds(0, 0);
  delay(200);
  
  // Identify junction type
  int junctionType = identifyJunctionType();
  
  if (junctionType == 0) {
    // False alarm, not a real junction
    if (debug) PRINTLN_BOTH("False junction alarm, resuming line following");
    currentState = STATE_LINE_FOLLOWING;
    return;
  }
  
  // Check if this junction is already in memory
  currentJunctionIndex = findJunctionInMemory();
  
  if (currentJunctionIndex == -1) {
    // New junction - add to memory
    addJunctionToMemory(junctionType);
    currentJunctionIndex = memoryIndex - 1;
  }
  
  // Get next decision based on current mode
  currentDecision = getNextDecision(currentJunctionIndex);
  
  if (debug) {
    PRINT_BOTH("At junction #");
    PRINT_BOTH_DEC(currentJunctionIndex);
    PRINT_BOTH(" (");
    PRINT_BOTH(junctionType == 1 ? "T" : "4-way");
    PRINT_BOTH(") - Decision: ");
    PRINTLN_BOTH(currentDecision == -1 ? "LEFT" : 
                 (currentDecision == 0 ? "STRAIGHT" : "RIGHT"));
  }
  
  // Execute the decision
  executeTurn(currentDecision);
}

// ===================== MOTOR CONTROL =====================
/**
 * Sets motor speeds with direction control
 */
void setMotorSpeeds(int left, int right) {
  // Left motor
  if (left > 0) {
    digitalWrite(LeftIN1, HIGH);
    digitalWrite(LeftIN2, LOW);
  } else if (left < 0) {
    digitalWrite(LeftIN1, LOW);
    digitalWrite(LeftIN2, HIGH);
  } else {
    digitalWrite(LeftIN1, LOW);
    digitalWrite(LeftIN2, LOW);
  }
  analogWrite(pwmLeft, abs(left));
  
  // Right motor
  if (right > 0) {
    digitalWrite(RightIN1, HIGH);
    digitalWrite(RightIN2, LOW);
  } else if (right < 0) {
    digitalWrite(RightIN1, LOW);
    digitalWrite(RightIN2, HIGH);
  } else {
    digitalWrite(RightIN1, LOW);
    digitalWrite(RightIN2, LOW);
  }
  analogWrite(pwmRight, abs(right));
}

// ===================== SERIAL COMMUNICATION =====================
/**
 * Reads and processes serial commands from Serial3 (HC12)
 */
void readSerial3() {
  static String input = "";
  
  while (Serial3.available()) {
    char c = Serial3.read();
    
    if (c == '\n' || c == '\r') {
      input.trim();
      
      if (input.length() > 0) {
        processSerialCommand(input);
        input = "";
      }
    } else {
      input += c;
    }
  }
}

/**
 * Reads and processes serial commands from USB Serial
 */
void readSerialUSB() {
  static String input = "";
  
  while (Serial.available()) {
    char c = Serial.read();
    
    if (c == '\n' || c == '\r') {
      input.trim();
      
      if (input.length() > 0) {
        processSerialCommand(input);
        input = "";
      }
    } else {
      input += c;
    }
  }
}

/**
 * Processes serial commands from both interfaces
 */
void processSerialCommand(String command) {
  // PID parameters
  if (command.startsWith("kp:")) {
    Kp = command.substring(3).toFloat();
    PRINT_BOTH("Kp set to: ");
    PRINTLN_BOTH_FLOAT(Kp, 2);
  }
  else if (command.startsWith("kd:")) {
    Kd = command.substring(3).toFloat();
    PRINT_BOTH("Kd set to: ");
    PRINTLN_BOTH_FLOAT(Kd, 2);
  }
  else if (command.startsWith("ki:")) {
    Ki = command.substring(3).toFloat();
    PRINT_BOTH("Ki set to: ");
    PRINTLN_BOTH_FLOAT(Ki, 3);
  }
  
  // Position weights
  else if (command.startsWith("p0:")) {
    pos0 = command.substring(3).toInt();
    PRINT_BOTH("pos0 set to: ");
    PRINTLN_BOTH_DEC(pos0);
  }
  else if (command.startsWith("p1:")) {
    pos1 = command.substring(3).toInt();
    PRINT_BOTH("pos1 set to: ");
    PRINTLN_BOTH_DEC(pos1);
  }
  else if (command.startsWith("p2:")) {
    pos2 = command.substring(3).toInt();
    PRINT_BOTH("pos2 set to: ");
    PRINTLN_BOTH_DEC(pos2);
  }
  else if (command.startsWith("p3:")) {
    pos3 = command.substring(3).toInt();
    PRINT_BOTH("pos3 set to: ");
    PRINTLN_BOTH_DEC(pos3);
  }
  else if (command.startsWith("p4:")) {
    pos4 = command.substring(3).toInt();
    PRINT_BOTH("pos4 set to: ");
    PRINTLN_BOTH_DEC(pos4);
  }
  
  // Update position array
  else if (command.startsWith("updatepos")) {
    pos[0] = pos0; pos[1] = pos1; pos[2] = pos2; 
    pos[3] = pos3; pos[4] = pos4;
    pos[5] = -pos4; pos[6] = -pos3; 
    pos[7] = -pos2; pos[8] = -pos1; pos[9] = -pos0;
    PRINTLN_BOTH("Position weights updated");
  }
  
  // Navigation commands
  else if (command == "explore") {
    navMode = MODE_EXPLORING;
    PRINTLN_BOTH("Mode: EXPLORING (right-first)");
  }
  else if (command == "return") {
    navMode = MODE_RETURNING;
    PRINTLN_BOTH("Mode: RETURNING");
  }
  else if (command == "stop") {
    run = false;
    setMotorSpeeds(0, 0);
    PRINTLN_BOTH("Robot stopped");
  }
  else if (command == "start") {
    run = true;
    PRINTLN_BOTH("Robot started");
  }
  
  // Memory commands
  else if (command == "memory") {
    printMemory();
  }
  else if (command == "resetmem") {
    memoryIndex = 0;
    PRINTLN_BOTH("Memory reset");
  }
  else if (command == "status") {
    printStatus();
  }
  
  // Debug commands
  else if (command == "debug on") {
    debug = 1;
    PRINTLN_BOTH("Debug mode ON");
  }
  else if (command == "debug off") {
    debug = 0;
    PRINTLN_BOTH("Debug mode OFF");
  }
  else if (command == "serial on") {
    serialDebug = 1;
    PRINTLN_BOTH("USB Serial debug ON");
  }
  else if (command == "serial off") {
    serialDebug = 0;
    PRINTLN_BOTH("USB Serial debug OFF");
  }
  else if (command == "serial3 on") {
    serial3Debug = 1;
    PRINTLN_BOTH("HC12 Serial3 debug ON");
  }
  else if (command == "serial3 off") {
    serial3Debug = 0;
    PRINTLN_BOTH("HC12 Serial3 debug OFF");
  }
  
  // Get all parameters
  else if (command == "getall") {
    PRINT_BOTH("Kp:"); PRINT_BOTH_FLOAT(Kp, 2);
    PRINT_BOTH(" Kd:"); PRINT_BOTH_FLOAT(Kd, 2);
    PRINT_BOTH(" Ki:"); PRINT_BOTH_FLOAT(Ki, 3);
    PRINT_BOTH(" p0:"); PRINT_BOTH_DEC(pos0);
    PRINT_BOTH(" p1:"); PRINT_BOTH_DEC(pos1);
    PRINT_BOTH(" p2:"); PRINT_BOTH_DEC(pos2);
    PRINT_BOTH(" p3:"); PRINT_BOTH_DEC(pos3);
    PRINT_BOTH(" p4:"); PRINTLN_BOTH_DEC(pos4);
  }
  
  // Sensor reading
  else if (command == "sensors") {
    readAllSensors();
    PRINT_BOTH("Sensors: ");
    for (int i = numSensors - 1; i >= 0; i--) {
      PRINT_BOTH(sensorColors[i] == 1 ? "B " : "_ ");
    }
    PRINT_BOTH(" Raw: ");
    for (int i = numSensors - 1; i >= 0; i--) {
      PRINT_BOTH_DEC(sensorValues[i]);
      PRINT_BOTH(" ");
    }
    PRINTLN_BOTH("");
  }
  
  // Encoder reading
  else if (command == "encoders") {
    PRINT_BOTH("Encoders - L: ");
    PRINT_BOTH_DEC(leftEncoder.read());
    PRINT_BOTH(" R: ");
    PRINT_BOTH_DEC(rightEncoder.read());
    PRINT_BOTH(" Total L: ");
    PRINT_BOTH_DEC(leftEncoderTotal);
    PRINT_BOTH(" R: ");
    PRINTLN_BOTH_DEC(rightEncoderTotal);
  }
  
  // Unknown command
  else {
    PRINT_BOTH("Unknown command: ");
    PRINTLN_BOTH(command);
    PRINTLN_BOTH("Available commands:");
    PRINTLN_BOTH("  start, stop, explore, return");
    PRINTLN_BOTH("  memory, resetmem, status");
    PRINTLN_BOTH("  kp:value, kd:value, ki:value");
    PRINTLN_BOTH("  p0:value, p1:value, p2:value, p3:value, p4:value");
    PRINTLN_BOTH("  updatepos, sensors, encoders");
    PRINTLN_BOTH("  debug on/off, serial on/off, serial3 on/off");
  }
}

/**
 * Prints memory contents
 */
void printMemory() {
  PRINTLN_BOTH("=== MEMORY DUMP ===");
  PRINT_BOTH("Junctions stored: ");
  PRINTLN_BOTH_DEC(memoryIndex);
  PRINT_BOTH("Navigation mode: ");
  PRINTLN_BOTH(navMode == MODE_EXPLORING ? "EXPLORING" : 
               (navMode == MODE_RETURNING ? "RETURNING" : "COMPLETED"));
  
  for (int i = 0; i < memoryIndex; i++) {
    PRINT_BOTH("Junction ");
    PRINT_BOTH_DEC(i);
    PRINT_BOTH(": Type=");
    PRINT_BOTH(memory[i].junctionType == 1 ? "T" : "4-way");
    PRINT_BOTH(" Encoders L:");
    PRINT_BOTH_DEC(memory[i].encoderLeft);
    PRINT_BOTH(" R:");
    PRINT_BOTH_DEC(memory[i].encoderRight);
    PRINT_BOTH(" Decisions[");
    PRINT_BOTH_DEC(memory[i].decisionCount);
    PRINT_BOTH("]: ");
    
    for (int j = 0; j < memory[i].decisionCount; j++) {
      if (memory[i].decisionsTaken[j] == -1) {
        PRINT_BOTH("L ");
      } else if (memory[i].decisionsTaken[j] == 0) {
        PRINT_BOTH("S ");
      } else {
        PRINT_BOTH("R ");
      }
    }
    
    PRINT_BOTH(" Explored:");
    PRINTLN_BOTH(memory[i].fullyExplored ? "YES" : "NO");
  }
}

/**
 * Prints current status
 */
void printStatus() {
  PRINTLN_BOTH("=== ROBOT STATUS ===");
  PRINT_BOTH("Running: ");
  PRINTLN_BOTH(run ? "YES" : "NO");
  PRINT_BOTH("State: ");
  
  switch (currentState) {
    case STATE_LINE_FOLLOWING: PRINTLN_BOTH("LINE_FOLLOWING"); break;
    case STATE_AT_JUNCTION: PRINTLN_BOTH("AT_JUNCTION"); break;
    case STATE_EXECUTING_TURN: PRINTLN_BOTH("EXECUTING_TURN"); break;
    case STATE_ROTATING_180: PRINTLN_BOTH("ROTATING_180"); break;
    case STATE_ALIGNING: PRINTLN_BOTH("ALIGNING"); break;
  }
  
  PRINT_BOTH("Navigation mode: ");
  PRINTLN_BOTH(navMode == MODE_EXPLORING ? "EXPLORING" : "RETURNING");
  
  PRINT_BOTH("Encoder distance: L=");
  PRINT_BOTH_DEC(leftEncoderTotal);
  PRINT_BOTH(" R=");
  PRINT_BOTH_DEC(rightEncoderTotal);
  PRINT_BOTH(" Avg=");
  PRINTLN_BOTH_DEC(getAverageDistance());
  
  PRINT_BOTH("Black sensors: Total=");
  PRINT_BOTH_DEC(totalBlackSensors);
  PRINT_BOTH(" L=");
  PRINT_BOTH_DEC(leftBlackSensors);
  PRINT_BOTH(" R=");
  PRINTLN_BOTH_DEC(rightBlackSensors);
  
  PRINT_BOTH("Current junction: ");
  PRINTLN_BOTH_DEC(currentJunctionIndex);
  PRINT_BOTH("Last decision: ");
  PRINTLN_BOTH(currentDecision == -1 ? "LEFT" : 
               (currentDecision == 0 ? "STRAIGHT" : "RIGHT"));
  
  PRINT_BOTH("PID: Kp=");
  PRINT_BOTH_FLOAT(Kp, 2);
  PRINT_BOTH(" Kd=");
  PRINT_BOTH_FLOAT(Kd, 2);
  PRINT_BOTH(" Ki=");
  PRINTLN_BOTH_FLOAT(Ki, 3);
}

// ===================== BUTTON HANDLING =====================
/**
 * Handles button press for start/stop
 */
void handleButton() {
  static unsigned long lastDebounceTime = 0;
  static const unsigned long debounceDelay = 50;
  static bool lastButtonState = HIGH;
  
  int reading = digitalRead(buttonPin);
  
  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }
  
  if ((millis() - lastDebounceTime) > debounceDelay) {
    if (reading == LOW && lastButtonState == HIGH) {
      // Button pressed (LOW due to pullup)
      run = !run;
      
      if (run) {
        PRINTLN_BOTH("Robot STARTED - Beginning exploration");
        digitalWrite(green, HIGH);
        digitalWrite(red, LOW);
        navMode = MODE_EXPLORING;
        resetEncoders();
      } else {
        PRINTLN_BOTH("Robot STOPPED");
        setMotorSpeeds(0, 0);
        digitalWrite(green, LOW);
        digitalWrite(red, HIGH);
        lastError = 0;
        integralError = 0;
      }
      
      delay(300);  // Prevent multiple triggers
    }
  }
  
  lastButtonState = reading;
}

// ===================== SETUP =====================
void setup() {
  // Initialize motor pins
  pinMode(pwmLeft, OUTPUT);
  pinMode(LeftIN1, OUTPUT);
  pinMode(LeftIN2, OUTPUT);
  pinMode(pwmRight, OUTPUT);
  pinMode(RightIN1, OUTPUT);
  pinMode(RightIN2, OUTPUT);
  
  // Initialize button and LEDs
  pinMode(buttonPin, INPUT_PULLUP);
  pinMode(red, OUTPUT);
  pinMode(green, OUTPUT);
  pinMode(blue, OUTPUT);
  
  // Initialize serial communications
  Serial.begin(115200);    // USB Serial for debugging
  Serial3.begin(115200);   // HC12 Serial for remote control
  
  // Wait for serial ports to initialize
  delay(1000);
  
  // Initial LED sequence
  digitalWrite(red, HIGH);
  delay(200);
  digitalWrite(green, HIGH);
  delay(200);
  digitalWrite(blue, HIGH);
  delay(200);
  digitalWrite(red, LOW);
  digitalWrite(green, LOW);
  digitalWrite(blue, LOW);
  
  // Initialize encoders
  resetEncoders();
  
  // Initialize memory
  memoryIndex = 0;
  
  PRINTLN_BOTH("=== LINE FOLLOWER WITH NAVIGATION MEMORY ===");
  PRINTLN_BOTH("=== Serial (USB) and Serial3 (HC12) Active ===");
  PRINTLN_BOTH("Commands: start, stop, explore, return, memory, status");
  PRINTLN_BOTH("PID: kp:value, kd:value, ki:value");
  PRINTLN_BOTH("Position: p0:value, p1:value, p2:value, p3:value, p4:value");
  PRINTLN_BOTH("Sensors: sensors, encoders, updatepos");
  PRINTLN_BOTH("Debug: debug on/off, serial on/off, serial3 on/off");
  PRINTLN_BOTH("Press button to start/stop");
  
  // Update position array
  pos[0] = pos0; pos[1] = pos1; pos[2] = pos2; 
  pos[3] = pos3; pos[4] = pos4;
  pos[5] = -pos4; pos[6] = -pos3; 
  pos[7] = -pos2; pos[8] = -pos1; pos[9] = -pos0;
}

// ===================== MAIN LOOP =====================
void loop() {
  // Handle button and serial commands
  handleButton();
  readSerial3();     // Read from HC12
  readSerialUSB();   // Read from USB Serial
  
  // Update encoder distances
  updateEncoderDistances();
  
  // If robot is stopped, do nothing
  if (!run) {
    // Blink blue LED when stopped
    static unsigned long lastBlink = 0;
    if (millis() - lastBlink > 500) {
      lastBlink = millis();
      digitalWrite(blue, !digitalRead(blue));
    }
    delay(10);
    return;
  } else {
    digitalWrite(blue, LOW);
  }
  
  // Main state machine
  switch (currentState) {
    case STATE_LINE_FOLLOWING:
      handleLineFollowing();
      break;
      
    case STATE_AT_JUNCTION:
      handleJunction();
      break;
      
    case STATE_EXECUTING_TURN:
      // Turn execution is handled within executeTurn()
      break;
      
    case STATE_ROTATING_180:
      // 180-degree rotation is handled within rotate180Degrees()
      break;
      
    case STATE_ALIGNING:
      // Alignment handled within fineTuneAlignment()
      currentState = STATE_LINE_FOLLOWING;
      break;
  }
  
  // Small delay to prevent overwhelming the processor
  delay(5);
}                                                                                                                                                                                                                                                                                    
