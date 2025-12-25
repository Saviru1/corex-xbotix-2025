// ===================================================================
//                      LINE FOLLOWER WITH PATH MEMORY
// ===================================================================
// Features:
// 1. Junction detection (T-junction, 4-way, left/right turns)
// 2. Path memory system
// 3. Intelligent exploration with right-hand rule
// 4. Dead end detection and return to last junction
// 5. Avoids re-exploring already taken paths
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
  TURNING = 3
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
int red = 32, green = 30, blue = 28;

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
void setup();

// Main loop functions
void loop();
void handleButton();
void readSerial3();

// Sensor functions
void readAllSensors();
void printArray();
void calibrateThresholds();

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

// ===================================================================
//                          SETUP FUNCTIONS
// ===================================================================

void MotorPinSetup() {
  pinMode(pwmLeft, OUTPUT);
  pinMode(LeftIN1, OUTPUT);
  pinMode(LeftIN2, OUTPUT);
  pinMode(pwmRight, OUTPUT);
  pinMode(RightIN1, OUTPUT);
  pinMode(RightIN2, OUTPUT);
}

void Button_LEDSetup() {
  pinMode(buttonPin, INPUT_PULLUP);
  pinMode(red, OUTPUT);
  pinMode(green, OUTPUT);
  pinMode(blue, OUTPUT);
}

void setup() {
  MotorPinSetup();
  Button_LEDSetup();
  Serial3.begin(115200);
  
  // Initialize memory system
  initializeMemory();
  
  // Startup sequence
  for(int i = 0; i < 3; i++) {
    digitalWrite(blue, HIGH);
    delay(100);
    digitalWrite(blue, LOW);
    delay(100);
  }
  
  Serial3.println("=== LINE FOLLOWER WITH PATH MEMORY ===");
  Serial3.println("System initialized");
  Serial3.println("Press button to start/stop");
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
        rightBlackSensors++;  // A0-A4 are right side
      } else {
        leftBlackSensors++;   // A5-A9 are left side
      }
    }
  }
}

void printArray() {
  if (debug) {
    Serial3.print("Sensors: ");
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

// ===================================================================
//                          MOTOR FUNCTIONS
// ===================================================================

void setMotorSpeeds(int left, int right) {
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
  if (speed != 0 && abs(speed) < min_effective_speed) {
    return (speed > 0) ? min_effective_speed : -min_effective_speed;
  }
  return speed;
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
  if (debug) Serial3.println("Performing LEFT turn");
  
  digitalWrite(green, HIGH);
  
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
      if (debug) Serial3.println("Line found during left turn");
    }
    delay(10);
  }
  
  // Step 3: Fine-tune alignment
  fineTuneAlignment();
  
  // Step 4: Stop and reset
  setMotorSpeeds(0, 0);
  delay(100);
  
  digitalWrite(green, LOW);
  
  // Reset PID
  intgralError = 0;
  lastError = 0;
  
  if (debug) Serial3.println("Left turn completed");
}

void performRightTurn() {
  if (debug) Serial3.println("Performing RIGHT turn");
  
  digitalWrite(green, HIGH);
  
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
      if (debug) Serial3.println("Line found during right turn");
    }
    delay(10);
  }
  
  // Step 3: Fine-tune alignment
  fineTuneAlignment();
  
  // Step 4: Stop and reset
  setMotorSpeeds(0, 0);
  delay(100);
  
  digitalWrite(green, LOW);
  
  // Reset PID
  intgralError = 0;
  lastError = 0;
  
  if (debug) Serial3.println("Right turn completed");
}

void executeTurn(Direction direction) {
  if (debug) {
    Serial3.print("Executing turn: ");
    switch(direction) {
      case LEFT: Serial3.println("LEFT"); break;
      case RIGHT: Serial3.println("RIGHT"); break;
      case STRAIGHT: Serial3.println("STRAIGHT"); break;
      case BACK: Serial3.println("BACK (180)"); break;
      default: Serial3.println("UNKNOWN"); break;
    }
  }
  
  currentState = TURNING;
  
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
      // Move forward to cross junction
      setMotorSpeeds(150, 150);
      delay(300);
      lastMovementDirection = STRAIGHT;
      break;
      
    case BACK:
      execute180Turn();
      lastMovementDirection = BACK;
      break;
      
    default:
      // Default to straight
      setMotorSpeeds(150, 150);
      delay(300);
      lastMovementDirection = STRAIGHT;
      break;
  }
  
  currentState = EXPLORING;
}

void execute180Turn() {
  if (debug) Serial3.println("Executing 180 degree turn");
  
  digitalWrite(red, HIGH);
  
  // Stop first
  setMotorSpeeds(0, 0);
  delay(200);
  
  // Rotate 180 degrees (adjust timing based on your robot)
  setMotorSpeeds(-turnSpeed, turnSpeed);  // Left rotation
  delay(650);  // Adjust this value for 180° turn
  
  // Fine-tune to find line
  unsigned long alignStart = millis();
  while (millis() - alignStart < 1000) {
    readAllSensors();
    if (totalBlackSensors > 0) {
      fineTuneAlignment();
      break;
    }
    delay(10);
  }
  
  setMotorSpeeds(0, 0);
  delay(100);
  
  digitalWrite(red, LOW);
  
  // Update last movement direction
  if (lastMovementDirection == LEFT) lastMovementDirection = RIGHT;
  else if (lastMovementDirection == RIGHT) lastMovementDirection = LEFT;
  else if (lastMovementDirection == STRAIGHT) lastMovementDirection = BACK;
  else if (lastMovementDirection == BACK) lastMovementDirection = STRAIGHT;
  
  if (debug) Serial3.println("180 turn completed");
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
    // Move forward a bit to check pattern
    setMotorSpeeds(150, 150);
    delay(300);
    readAllSensors();
    
    if (totalBlackSensors == 0) {
      // This is a T-junction (line perpendicular after moving)
      return T_JUNCTION;
    } else if (totalBlackSensors >= 6) {
      // This is likely a 4-way junction
      // Move a bit more to confirm
      setMotorSpeeds(150, 150);
      delay(200);
      readAllSensors();
      
      if (totalBlackSensors >= 5) {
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
    // Sharp left turn
    return LEFT_TURN;
  }
  
  if (rightBlackSensors >= 4 && leftBlackSensors <= 1) {
    // Sharp right turn
    return RIGHT_TURN;
  }
  
  return NO_JUNCTION;
}

bool confirmJunctionType(JunctionType suspectedType) {
  // Additional confirmation for junction types
  switch(suspectedType) {
    case T_JUNCTION:
      // For T-junction, we should see line disappear after moving forward
      setMotorSpeeds(150, 150);
      delay(400);
      readAllSensors();
      bool isT = (totalBlackSensors == 0);
      setMotorSpeeds(-150, -150);
      delay(400);
      return isT;
      
    case FOUR_WAY:
      // For 4-way, line continues in multiple directions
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
    // Lost line, check if it's really a dead end
    unsigned long lostTime = millis();
    
    // Try to find line by rotating
    for (int attempt = 0; attempt < 3; attempt++) {
      // Rotate left a bit
      setMotorSpeeds(-100, 100);
      delay(200);
      readAllSensors();
      if (totalBlackSensors > 0) return false;
      
      // Rotate right a bit more
      setMotorSpeeds(100, -100);
      delay(400);
      readAllSensors();
      if (totalBlackSensors > 0) return false;
      
      // Return to original position
      setMotorSpeeds(-100, 100);
      delay(200);
    }
    
    return true;  // No line found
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
  
  if (debug) Serial3.println("Memory initialized");
}

void recordJunction(JunctionType type, Direction taken) {
  if (currentPathIndex >= MAX_PATH_MEMORY) {
    Serial3.println("ERROR: Path memory full!");
    return;
  }
  
  // Check if this is the same junction we just recorded (debouncing)
  if (lastJunctionIndex >= 0 && 
      millis() - pathMemory[lastJunctionIndex].timestamp < junctionDebounceTime) {
    if (debug) Serial3.println("Same junction (debounced)");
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
  
  if (debug) {
    Serial3.print("Recorded Junction #");
    Serial3.print(pathMemory[currentPathIndex].nodeID);
    Serial3.print(": Type=");
    switch(type) {
      case T_JUNCTION: Serial3.print("T-JUNCTION"); break;
      case FOUR_WAY: Serial3.print("4-WAY"); break;
      case LEFT_TURN: Serial3.print("LEFT_TURN"); break;
      case RIGHT_TURN: Serial3.print("RIGHT_TURN"); break;
      default: Serial3.print("UNKNOWN"); break;
    }
    Serial3.print(", Taken=");
    switch(taken) {
      case LEFT: Serial3.print("LEFT"); break;
      case RIGHT: Serial3.print("RIGHT"); break;
      case STRAIGHT: Serial3.print("STRAIGHT"); break;
      case BACK: Serial3.print("BACK"); break;
      default: Serial3.print("UNKNOWN"); break;
    }
    Serial3.println();
  }
  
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
  switch(junction) {
    case T_JUNCTION:
      // At T-junction, prefer RIGHT, then STRAIGHT (if coming from left)
      if (lastMovementDirection == LEFT || isFirstJunction) {
        return RIGHT;
      } else {
        return STRAIGHT;  // Already tried right, go straight
      }
      
    case FOUR_WAY:
      // At 4-way, use right-hand rule: Right -> Straight -> Left -> Back
      return RIGHT;
      
    case LEFT_TURN:
      // At left turn, go left
      return LEFT;
      
    case RIGHT_TURN:
      // At right turn, go right
      return RIGHT;
      
    case DEAD_END:
      // At dead end, turn back
      return BACK;
      
    default:
      // Default: go straight
      return STRAIGHT;
  }
}

bool isDirectionExplored(int junctionIndex, Direction direction) {
  if (junctionIndex < 0 || junctionIndex >= currentPathIndex) {
    return false;
  }
  
  int dirIndex = direction - 1;  // Convert to 0-based index
  if (dirIndex >= 0 && dirIndex < 4) {
    return pathMemory[junctionIndex].explored[dirIndex];
  }
  
  return false;
}

void markDirectionExplored(int junctionIndex, Direction direction) {
  if (junctionIndex < 0 || junctionIndex >= currentPathIndex) {
    return;
  }
  
  int dirIndex = direction - 1;  // Convert to 0-based index
  if (dirIndex >= 0 && dirIndex < 4) {
    pathMemory[junctionIndex].explored[dirIndex] = true;
  }
}

void handleDeadEnd() {
  if (debug) Serial3.println("Handling DEAD END");
  
  digitalWrite(red, HIGH);
  
  // Record the dead end as a junction
  recordJunction(DEAD_END, BACK);
  
  // Execute 180 turn
  execute180Turn();
  
  // Start returning to last junction
  currentState = RETURNING;
  deadEndDetected = true;
  
  digitalWrite(red, LOW);
}

void returnToLastJunction() {
  if (debug) Serial3.println("Returning to last junction");
  
  if (lastJunctionIndex < 0) {
    if (debug) Serial3.println("No junction to return to");
    currentState = EXPLORING;
    return;
  }
  
  digitalWrite(blue, HIGH);
  
  // Follow line back to junction
  unsigned long returnStart = millis();
  bool junctionFound = false;
  
  while (millis() - returnStart < 10000 && !junctionFound) {  // 10 second timeout
    followLine();
    
    JunctionType detected = detectJunctionType();
    if (detected != NO_JUNCTION && detected != DEAD_END) {
      // Check if this is likely the same junction
      if (confirmJunctionType(detected)) {
        junctionFound = true;
        
        // Move onto the junction
        setMotorSpeeds(150, 150);
        delay(400);
        setMotorSpeeds(0, 0);
        delay(100);
        
        if (debug) {
          Serial3.print("Found junction while returning: ");
          switch(detected) {
            case T_JUNCTION: Serial3.println("T-JUNCTION"); break;
            case FOUR_WAY: Serial3.println("4-WAY"); break;
            case LEFT_TURN: Serial3.println("LEFT_TURN"); break;
            case RIGHT_TURN: Serial3.println("RIGHT_TURN"); break;
            default: Serial3.println("UNKNOWN"); break;
          }
        }
      }
    }
    
    // Check for timeout
    if (millis() - returnStart > 10000) {
      if (debug) Serial3.println("Return timeout");
      break;
    }
    
    delay(10);
  }
  
  digitalWrite(blue, LOW);
  
  if (junctionFound) {
    // We're back at a junction, choose next unexplored direction
    currentState = AT_JUNCTION;
    deadEndDetected = false;
  } else {
    // Couldn't find junction, continue exploring
    currentState = EXPLORING;
  }
}

void printPathMemory() {
  Serial3.println("=== PATH MEMORY DUMP ===");
  Serial3.println("ID | Type          | Taken   | Explored(S,L,R,B)");
  Serial3.println("---|---------------|---------|------------------");
  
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
      Serial3.print(pathMemory[i].explored[0] ? "1" : "0");  // Straight
      Serial3.print(pathMemory[i].explored[1] ? "1" : "0");  // Left
      Serial3.print(pathMemory[i].explored[2] ? "1" : "0");  // Right
      Serial3.print(pathMemory[i].explored[3] ? "1" : "0");  // Back
      Serial3.println("]");
    }
  }
  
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
    currentState = EXPLORING;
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
      if (millis() - lastCheck > 100) {  // Check every 100ms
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
      }
      break;
      
    case TURNING:
      // Currently turning, do nothing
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
  
  // Main navigation
  navigate();
  
  // Debug output
  static unsigned long lastDebugTime = 0;
  if (debug && millis() - lastDebugTime > 500) {
    Serial3.print("State: ");
    switch(currentState) {
      case EXPLORING: Serial3.print("EXPLORING"); break;
      case RETURNING: Serial3.print("RETURNING"); break;
      case AT_JUNCTION: Serial3.print("AT_JUNCTION"); break;
      case TURNING: Serial3.print("TURNING"); break;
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
    Serial3.println();
    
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
          Serial3.println("Robot STARTED");
          digitalWrite(green, HIGH);
          delay(200);
          digitalWrite(green, LOW);
        } else {
          Serial3.println("Robot STOPPED");
          digitalWrite(red, HIGH);
          delay(200);
          digitalWrite(red, LOW);
          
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
      if (input.startsWith("kp:")) Kp = input.substring(3).toFloat();
      else if (input.startsWith("kd:")) Kd = input.substring(3).toFloat();
      else if (input.startsWith("ki:")) Ki = input.substring(3).toFloat();
      
      // POSITION PARAMETERS
      else if (input.startsWith("p0:")) pos0 = input.substring(3).toInt();
      else if (input.startsWith("p1:")) pos1 = input.substring(3).toInt();
      else if (input.startsWith("p2:")) pos2 = input.substring(3).toInt();
      else if (input.startsWith("p3:")) pos3 = input.substring(3).toInt();
      else if (input.startsWith("p4:")) pos4 = input.substring(3).toInt();
      
      // SPEED PARAMETERS
      else if (input.startsWith("base:")) base_speed = input.substring(5).toInt();
      else if (input.startsWith("max:")) maxSpeed = input.substring(4).toInt();
      
      // MEMORY COMMANDS
      else if (input == "mem") {
        printPathMemory();
      }
      else if (input == "clear") {
        initializeMemory();
        Serial3.println("Memory cleared");
      }
      else if (input == "state") {
        Serial3.print("Current state: ");
        switch(currentState) {
          case EXPLORING: Serial3.println("EXPLORING"); break;
          case RETURNING: Serial3.println("RETURNING"); break;
          case AT_JUNCTION: Serial3.println("AT_JUNCTION"); break;
          case TURNING: Serial3.println("TURNING"); break;
        }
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
        Serial3.println("mem - Print path memory");
        Serial3.println("clear - Clear memory");
        Serial3.println("state - Show current state");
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
      
      // Print update info (except for special commands)
      if (input != "getall" && input != "mem" && input != "clear" && 
          input != "state" && input != "help" && input != "?") {
        Serial3.print("Updated: ");
        Serial3.println(input);
      }
      
      input = "";
    } else {
      input += c;
    }
  }
}