/*
 * Enhanced Line Follower with Junction Memory and Path Recording
 * 
 * This implementation addresses all common issues in junction-based navigation:
 * - Proper junction detection flow
 * - Correct backtracking logic
 * - Accurate distance tracking
 * - Clean state machine transitions
 * - Proper heading updates
 * 
 * For ESP32 with encoder-based odometry
 */

#include <Arduino.h>

// ==================== PIN DEFINITIONS ====================
// Motor pins
#define MOTOR_LEFT_FWD 18
#define MOTOR_LEFT_BWD 19
#define MOTOR_RIGHT_FWD 16
#define MOTOR_RIGHT_BWD 17
#define MOTOR_LEFT_PWM 5
#define MOTOR_RIGHT_PWM 23

// IR Sensor array (10 sensors)
#define SENSOR_COUNT 10
const int sensorPins[SENSOR_COUNT] = {36, 39, 34, 35, 32, 33, 25, 26, 27, 14};

// Encoder pins - Using interrupt-capable GPIO pins on ESP32
// These pins support hardware interrupts for accurate encoder counting
#define ENCODER_LEFT_A 12   // Interrupt-capable pin
#define ENCODER_LEFT_B 13   // Interrupt-capable pin
#define ENCODER_RIGHT_A 15  // Interrupt-capable pin
#define ENCODER_RIGHT_B 2   // Interrupt-capable pin (note: affects boot mode if pulled low)

// ==================== CONFIGURATION ====================
// Encoder calibration - IMPORTANT: Calibrate this for your robot!
// To calibrate: Drive robot forward exactly 100cm and count encoder ticks
// ENCODER_TICKS_PER_CM = (total_ticks_for_100cm) / 100
// Example: If robot moves 100cm and encoders count 2000 ticks total, then 2000/100 = 20
#define ENCODER_TICKS_PER_CM 20  // Adjust based on wheel diameter and encoder resolution
#define JUNCTION_DISTANCE_TOLERANCE 10  // cm tolerance for junction matching
#define HEADING_TOLERANCE 45  // degrees - tightened from 90 (Issue #9)
#define MAX_JUNCTIONS 50
#define MAX_BACKTRACK_DEPTH 30

// PID Constants
#define KP 70
#define KD 1000
#define BASE_SPEED 200
#define TURN_SPEED 150
#define MAX_SPEED 250

// Turn timing configuration (milliseconds)
// Adjust these delays to achieve accurate 90° and 180° turns for your robot
#define TURN_90_DELAY 500   // Time for 90-degree turn (left/right)
#define TURN_180_DELAY 1000 // Time for 180-degree turn

// ==================== ENUMERATIONS ====================
enum RobotState {
  EXPLORING,
  RETURNING,
  STOPPED
};

enum JunctionType {
  UNKNOWN,
  STRAIGHT,
  LEFT_TURN,
  RIGHT_TURN,
  T_JUNCTION_LEFT,   // Can go left or straight
  T_JUNCTION_RIGHT,  // Can go right or straight
  T_JUNCTION_BACK,   // Can go left or right (dead ahead)
  CROSS_JUNCTION,    // Can go all directions
  DEAD_END           // Must turn around
};

enum TurnDirection {
  FORWARD,
  LEFT,
  RIGHT,
  BACK,
  NONE
};

// ==================== DATA STRUCTURES ====================
struct Junction {
  float x;
  float y;
  int heading;  // degrees (0=North, 90=East, 180=South, 270=West)
  JunctionType type;
  bool exploredDirections[4];  // [FORWARD, LEFT, RIGHT, BACK]
  long encoderCount;  // Total encoder ticks at this junction
};

struct BacktrackEntry {
  int junctionIndex;
  TurnDirection entryDirection;
};

// ==================== GLOBAL VARIABLES ====================
// Robot state
RobotState currentState = EXPLORING;
int currentHeading = 0;  // degrees
float currentX = 0.0;
float currentY = 0.0;

// Junction memory
Junction junctions[MAX_JUNCTIONS];
int junctionCount = 0;
int lastJunctionIndex = -1;

// Backtrack stack
BacktrackEntry backtrackStack[MAX_BACKTRACK_DEPTH];
int backtrackStackTop = -1;

// Distance tracking - Reset AFTER turns complete (Issue #3)
long leftEncoderCount = 0;
long rightEncoderCount = 0;
long encoderCountAtLastJunction = 0;
long lastProcessedEncoderCount = 0;  // Track last processed count to avoid drift

// Sensor readings
int sensorValues[SENSOR_COUNT];
int sensorThreshold = 300;

// PID variables
float previousError = 0;

// ==================== ENCODER INTERRUPT HANDLERS ====================
void IRAM_ATTR leftEncoderISR() {
  leftEncoderCount++;
}

void IRAM_ATTR rightEncoderISR() {
  rightEncoderCount++;
}

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);
  Serial.println("Enhanced Line Follower with Junction Memory");
  
  // Motor pins
  pinMode(MOTOR_LEFT_FWD, OUTPUT);
  pinMode(MOTOR_LEFT_BWD, OUTPUT);
  pinMode(MOTOR_RIGHT_FWD, OUTPUT);
  pinMode(MOTOR_RIGHT_BWD, OUTPUT);
  pinMode(MOTOR_LEFT_PWM, OUTPUT);
  pinMode(MOTOR_RIGHT_PWM, OUTPUT);
  
  // Encoder pins with interrupts
  pinMode(ENCODER_LEFT_A, INPUT_PULLUP);
  pinMode(ENCODER_RIGHT_A, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A), leftEncoderISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RIGHT_A), rightEncoderISR, RISING);
  
  Serial.println("System initialized");
  delay(2000);
}

// ==================== MAIN LOOP ====================
void loop() {
  // Update position based on encoder counts (Issue #10)
  updatePosition();
  
  // Check for junction - SINGLE detection (Issue #6)
  JunctionType detectedType = detectJunctionType();
  
  if (detectedType != UNKNOWN && detectedType != STRAIGHT) {
    handleJunctionDetection(detectedType);
  } else {
    // Normal line following
    followLine();
  }
  
  delay(10);
}

// ==================== JUNCTION DETECTION ====================
// Issue #6 & #7: Single call, no robot movement, uses only current sensor reading
JunctionType detectJunctionType() {
  // Read all sensors
  int activeCount = 0;
  bool leftActive = false;
  bool centerActive = false;
  bool rightActive = false;
  
  for (int i = 0; i < SENSOR_COUNT; i++) {
    sensorValues[i] = analogRead(sensorPins[i]);
    if (sensorValues[i] > sensorThreshold) {
      activeCount++;
      if (i < 3) leftActive = true;
      else if (i > 6) rightActive = true;
      else centerActive = true;
    }
  }
  
  // Classify junction based on sensor pattern
  // No forward/backward movement that corrupts position (Issue #7)
  if (activeCount >= 7) {
    // Many sensors active - likely a cross or T-junction
    if (leftActive && rightActive && centerActive) {
      return CROSS_JUNCTION;
    } else if (leftActive && centerActive) {
      return T_JUNCTION_LEFT;
    } else if (rightActive && centerActive) {
      return T_JUNCTION_RIGHT;
    }
  } else if (activeCount >= 4) {
    if (leftActive && !rightActive) {
      return LEFT_TURN;
    } else if (rightActive && !leftActive) {
      return RIGHT_TURN;
    }
  } else if (activeCount == 0) {
    return DEAD_END;
  }
  
  return STRAIGHT;
}

// ==================== JUNCTION HANDLING ====================
// Issue #1: Call isAtKnownJunction BEFORE recording
void handleJunctionDetection(JunctionType detectedType) {
  Serial.print("Junction detected: ");
  Serial.println(detectedType);
  
  // Issue #1: Check if at known junction BEFORE recording new one
  int knownJunctionIdx = isAtKnownJunction(detectedType);
  
  if (currentState == EXPLORING) {
    handleExploringState(knownJunctionIdx, detectedType);
  } else if (currentState == RETURNING) {
    handleReturningState(knownJunctionIdx, detectedType);
  }
}

// Issue #9: Tightened matching criteria
int isAtKnownJunction(JunctionType detectedType) {
  // Optimization: compare squared distances to avoid sqrt
  float toleranceSq = JUNCTION_DISTANCE_TOLERANCE * JUNCTION_DISTANCE_TOLERANCE;
  
  for (int i = 0; i < junctionCount; i++) {
    // Check position match using squared distance
    float dx = currentX - junctions[i].x;
    float dy = currentY - junctions[i].y;
    float distanceSq = dx*dx + dy*dy;
    
    if (distanceSq < toleranceSq) {
      // Check heading match - tightened to 45 degrees (Issue #9)
      int headingDiff = abs(currentHeading - junctions[i].heading);
      if (headingDiff > 180) headingDiff = 360 - headingDiff;
      
      if (headingDiff < HEADING_TOLERANCE) {
        // Issue #9: Removed incorrect type compatibility
        // Only match if types are compatible
        if (typesAreCompatible(detectedType, junctions[i].type)) {
          return i;
        }
      }
    }
  }
  return -1;  // Not a known junction
}

bool typesAreCompatible(JunctionType detected, JunctionType stored) {
  // Exact match is always compatible
  if (detected == stored) return true;
  
  // Cross junction can appear as T-junctions from different angles
  if (detected == CROSS_JUNCTION || stored == CROSS_JUNCTION) {
    return (detected >= T_JUNCTION_LEFT && detected <= CROSS_JUNCTION) ||
           (stored >= T_JUNCTION_LEFT && stored <= CROSS_JUNCTION);
  }
  
  // Issue #9: LEFT_TURN does NOT match RIGHT_TURN
  // No other type compatibility
  return false;
}

void handleExploringState(int knownJunctionIdx, JunctionType detectedType) {
  if (detectedType == DEAD_END) {
    // Issue #4: Simplified dead end handling
    handleDeadEnd();
    return;
  }
  
  int junctionIdx;
  if (knownJunctionIdx >= 0) {
    // Return to known junction
    junctionIdx = knownJunctionIdx;
    Serial.print("Returned to known junction #");
    Serial.println(junctionIdx);
  } else {
    // New junction - record it
    junctionIdx = recordJunction(detectedType);
  }
  
  // Choose direction using right-hand rule
  TurnDirection chosenDir = chooseExplorationDirection(junctionIdx, detectedType);
  
  if (chosenDir == NONE) {
    // All directions explored - backtrack
    Serial.println("All directions explored, backtracking");
    currentState = RETURNING;
    // Pop from stack and return
    if (backtrackStackTop >= 0) {
      backtrackStackTop--;
    }
  } else {
    // Execute turn and push to stack
    pushBacktrackEntry(junctionIdx, chosenDir);
    executeTurnForDirection(chosenDir);
  }
}

void handleReturningState(int knownJunctionIdx, JunctionType detectedType) {
  // Issue #10: Use stack data for navigation decisions
  if (backtrackStackTop < 0) {
    // Stack empty - exploration complete
    currentState = STOPPED;
    stopMotors();
    Serial.println("Exploration complete!");
    return;
  }
  
  // Check if this is the junction we're returning to
  BacktrackEntry topEntry = backtrackStack[backtrackStackTop];
  
  if (knownJunctionIdx == topEntry.junctionIndex) {
    // Reached target junction - save entry direction before popping
    TurnDirection entryDir = topEntry.entryDirection;
    
    Serial.print("Reached target junction #");
    Serial.println(topEntry.junctionIndex);
    
    // Pop stack
    backtrackStackTop--;
    
    // Try to explore unexplored direction
    TurnDirection newDir = chooseExplorationDirection(knownJunctionIdx, detectedType);
    
    if (newDir != NONE) {
      // Found unexplored direction - switch to exploring
      currentState = EXPLORING;
      pushBacktrackEntry(knownJunctionIdx, newDir);
      executeTurnForDirection(newDir);
    } else {
      // No unexplored directions - continue returning
      // Just go straight or turn around based on entry direction
      continueReturning(entryDir);
    }
  } else {
    // Not the target junction - keep going
    followLine();
  }
}

// Issue #4: Simplified dead end handling
void handleDeadEnd() {
  Serial.println("Dead end detected");
  
  // Mark the direction we came from as explored if we're at a known junction
  if (lastJunctionIndex >= 0 && backtrackStackTop >= 0) {
    TurnDirection cameFrom = backtrackStack[backtrackStackTop].entryDirection;
    junctions[lastJunctionIndex].exploredDirections[cameFrom] = true;
  }
  
  // Simple 180 turn (Issue #4)
  execute180Turn();
  
  // Set state to returning (Issue #4)
  currentState = RETURNING;
  
  // No dead-end memory recording (Issue #4)
}

// ==================== JUNCTION RECORDING ====================
int recordJunction(JunctionType type) {
  // Check if we have space for another junction
  if (junctionCount >= MAX_JUNCTIONS) {
    Serial.println("ERROR: Junction memory full!");
    Serial.print("Maximum junctions (");
    Serial.print(MAX_JUNCTIONS);
    Serial.println(") reached.");
    Serial.println("SOLUTION: Increase MAX_JUNCTIONS constant or simplify maze.");
    currentState = STOPPED;
    stopMotors();
    return -1;
  }
  
  // Safe to use junctionCount as index since we checked bounds above
  int idx = junctionCount;
  junctionCount++;  // Increment now to prevent race conditions
  
  junctions[idx].x = currentX;
  junctions[idx].y = currentY;
  junctions[idx].heading = currentHeading;
  junctions[idx].type = type;
  junctions[idx].encoderCount = (leftEncoderCount + rightEncoderCount) / 2;
  
  // Initialize all directions as unexplored
  for (int i = 0; i < 4; i++) {
    junctions[idx].exploredDirections[i] = false;
  }
  
  lastJunctionIndex = idx;
  
  Serial.print("Recorded junction #");
  Serial.print(idx);
  Serial.print(" at (");
  Serial.print(currentX);
  Serial.print(", ");
  Serial.print(currentY);
  Serial.println(")");
  
  return idx;
}

// ==================== BACKTRACK STACK ====================
// Issue #2: Stack stores junction index and entry direction, not distance
void pushBacktrackEntry(int junctionIdx, TurnDirection dir) {
  if (backtrackStackTop >= MAX_BACKTRACK_DEPTH - 1) {
    Serial.println("ERROR: Backtrack stack overflow!");
    Serial.print("Maximum depth (");
    Serial.print(MAX_BACKTRACK_DEPTH);
    Serial.println(") reached.");
    Serial.println("SOLUTION: Increase MAX_BACKTRACK_DEPTH or reduce maze depth.");
    Serial.println("WARNING: Navigation may be incorrect. Stopping.");
    currentState = STOPPED;
    stopMotors();
    return;
  }
  
  backtrackStackTop++;
  backtrackStack[backtrackStackTop].junctionIndex = junctionIdx;
  backtrackStack[backtrackStackTop].entryDirection = dir;
  
  Serial.print("Pushed to stack: Junction ");
  Serial.print(junctionIdx);
  Serial.print(", Direction ");
  Serial.println(dir);
}

// ==================== DIRECTION SELECTION ====================
TurnDirection chooseExplorationDirection(int junctionIdx, JunctionType type) {
  // Right-hand rule: prefer right, then forward, then left
  
  bool canGoForward = canGoInDirection(type, FORWARD);
  bool canGoLeft = canGoInDirection(type, LEFT);
  bool canGoRight = canGoInDirection(type, RIGHT);
  
  bool exploredForward = junctions[junctionIdx].exploredDirections[FORWARD];
  bool exploredLeft = junctions[junctionIdx].exploredDirections[LEFT];
  bool exploredRight = junctions[junctionIdx].exploredDirections[RIGHT];
  
  // Right-hand rule
  if (canGoRight && !exploredRight) {
    junctions[junctionIdx].exploredDirections[RIGHT] = true;
    return RIGHT;
  } else if (canGoForward && !exploredForward) {
    junctions[junctionIdx].exploredDirections[FORWARD] = true;
    return FORWARD;
  } else if (canGoLeft && !exploredLeft) {
    junctions[junctionIdx].exploredDirections[LEFT] = true;
    return LEFT;
  }
  
  return NONE;  // All directions explored
}

bool canGoInDirection(JunctionType type, TurnDirection dir) {
  switch (type) {
    case LEFT_TURN:
      return (dir == LEFT || dir == FORWARD);
    case RIGHT_TURN:
      return (dir == RIGHT || dir == FORWARD);
    case T_JUNCTION_LEFT:
      return (dir == LEFT || dir == FORWARD);
    case T_JUNCTION_RIGHT:
      return (dir == RIGHT || dir == FORWARD);
    case T_JUNCTION_BACK:
      return (dir == LEFT || dir == RIGHT);
    case CROSS_JUNCTION:
      return (dir == FORWARD || dir == LEFT || dir == RIGHT);
    default:
      return (dir == FORWARD);
  }
}

void continueReturning(TurnDirection entryDir) {
  // Turn around from the direction we entered
  TurnDirection exitDir = oppositeDirection(entryDir);
  executeTurnForDirection(exitDir);
}

TurnDirection oppositeDirection(TurnDirection dir) {
  switch (dir) {
    case FORWARD: return BACK;
    case BACK: return FORWARD;
    case LEFT: return RIGHT;
    case RIGHT: return LEFT;
    default: return NONE;
  }
}

// ==================== TURN EXECUTION ====================
// Issue #5: NO state override, Issue #8: Update heading AFTER turn completes
void executeTurnForDirection(TurnDirection dir) {
  switch (dir) {
    case LEFT:
      performLeftTurn();
      break;
    case RIGHT:
      performRightTurn();
      break;
    case BACK:
      execute180Turn();
      break;
    case FORWARD:
      // Just continue straight
      break;
    default:
      break;
  }
  
  // Issue #3: Reset distance tracking AFTER turn completes
  encoderCountAtLastJunction = (leftEncoderCount + rightEncoderCount) / 2;
}

// Issue #8: Update heading INSIDE turn functions AFTER successful completion
void performLeftTurn() {
  Serial.println("Turning left");
  
  // Execute turn
  setMotors(-TURN_SPEED, TURN_SPEED);  // Left motor back, right motor forward
  delay(TURN_90_DELAY);  // Configurable delay for 90-degree turn
  stopMotors();
  
  // Issue #8: Update heading AFTER turn succeeds
  currentHeading = (currentHeading + 270) % 360;  // -90 degrees
  
  // Issue #10: Turn distance is already included in encoder counts
  // No additional distance tracking needed
  
  Serial.print("New heading: ");
  Serial.println(currentHeading);
}

void performRightTurn() {
  Serial.println("Turning right");
  
  setMotors(TURN_SPEED, -TURN_SPEED);  // Left motor forward, right motor back
  delay(TURN_90_DELAY);  // Configurable delay for 90-degree turn
  stopMotors();
  
  // Issue #8: Update heading AFTER turn succeeds
  currentHeading = (currentHeading + 90) % 360;  // +90 degrees
  
  Serial.print("New heading: ");
  Serial.println(currentHeading);
}

void execute180Turn() {
  Serial.println("Turning 180 degrees");
  
  setMotors(-TURN_SPEED, TURN_SPEED);
  delay(TURN_180_DELAY);  // Configurable delay for 180-degree turn
  stopMotors();
  
  // Issue #8: Update heading AFTER turn succeeds
  currentHeading = (currentHeading + 180) % 360;
  
  Serial.print("New heading: ");
  Serial.println(currentHeading);
}

// ==================== POSITION TRACKING ====================
// Issue #10: Maintain encoder counts and update position
void updatePosition() {
  long avgEncoderCount = (leftEncoderCount + rightEncoderCount) / 2;
  
  // Calculate only the incremental movement since last update
  long deltaTicks = avgEncoderCount - lastProcessedEncoderCount;
  
  if (deltaTicks == 0) {
    return;  // No movement, nothing to update
  }
  
  float distanceCm = deltaTicks / (float)ENCODER_TICKS_PER_CM;
  
  // Update position based on heading
  float radians = currentHeading * PI / 180.0;
  currentX += distanceCm * sin(radians);
  currentY += distanceCm * cos(radians);
  
  // Update last processed count to prevent drift
  lastProcessedEncoderCount = avgEncoderCount;
}

// ==================== LINE FOLLOWING ====================
void followLine() {
  // Calculate line position using weighted average
  long weightedSum = 0;
  long sum = 0;
  
  for (int i = 0; i < SENSOR_COUNT; i++) {
    int value = analogRead(sensorPins[i]);
    sensorValues[i] = value;
    
    if (value > sensorThreshold) {
      weightedSum += (long)value * i;
      sum += value;
    }
  }
  
  float position = 0;
  if (sum > 0) {
    position = (float)weightedSum / sum;
  }
  
  // PID control
  float centerPoint = (SENSOR_COUNT - 1) / 2.0;  // 4.5 for 10 sensors
  float error = position - centerPoint;
  float derivative = error - previousError;
  float correction = KP * error + KD * derivative;
  previousError = error;
  
  // Apply correction to motors
  int leftSpeed = constrain(BASE_SPEED + correction, -MAX_SPEED, MAX_SPEED);
  int rightSpeed = constrain(BASE_SPEED - correction, -MAX_SPEED, MAX_SPEED);
  
  setMotors(leftSpeed, rightSpeed);
}

// ==================== MOTOR CONTROL ====================
void setMotors(int leftSpeed, int rightSpeed) {
  // Left motor
  if (leftSpeed >= 0) {
    digitalWrite(MOTOR_LEFT_FWD, HIGH);
    digitalWrite(MOTOR_LEFT_BWD, LOW);
    analogWrite(MOTOR_LEFT_PWM, abs(leftSpeed));
  } else {
    digitalWrite(MOTOR_LEFT_FWD, LOW);
    digitalWrite(MOTOR_LEFT_BWD, HIGH);
    analogWrite(MOTOR_LEFT_PWM, abs(leftSpeed));
  }
  
  // Right motor
  if (rightSpeed >= 0) {
    digitalWrite(MOTOR_RIGHT_FWD, HIGH);
    digitalWrite(MOTOR_RIGHT_BWD, LOW);
    analogWrite(MOTOR_RIGHT_PWM, abs(rightSpeed));
  } else {
    digitalWrite(MOTOR_RIGHT_FWD, LOW);
    digitalWrite(MOTOR_RIGHT_BWD, HIGH);
    analogWrite(MOTOR_RIGHT_PWM, abs(rightSpeed));
  }
}

void stopMotors() {
  digitalWrite(MOTOR_LEFT_FWD, LOW);
  digitalWrite(MOTOR_LEFT_BWD, LOW);
  digitalWrite(MOTOR_RIGHT_FWD, LOW);
  digitalWrite(MOTOR_RIGHT_BWD, LOW);
  analogWrite(MOTOR_LEFT_PWM, 0);
  analogWrite(MOTOR_RIGHT_PWM, 0);
}
