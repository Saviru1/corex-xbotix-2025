#include <Encoder.h>

bool debug = 1;
const int numSensors = 10;
const int analogPins[numSensors] = { A0, A1, A2, A3, A4, A5, A6, A7, A8, A9 };

// Encoder pins
Encoder leftEncoder(2, 3);   // Left encoder pins (interrupt capable)
Encoder rightEncoder(18, 19); // Right encoder pins

// Thresholds
const int whiteThresholds[10] = { 62, 59, 55, 56, 57, 57, 61, 62, 59, 205 };
const int blackThresholds[10] = { 846, 807, 737, 780, 791, 772, 854, 832, 810, 860 };

// Sensor variables
int sensorValues[numSensors] = { 0 };
int sensorColors[numSensors] = { 0 };
int totalBlackSensors = 0;
int leftBlackSensors = 0;
int rightBlackSensors = 0;

// Position values
int pos0 = 60, pos1 = 50, pos2 = 45, pos3 = 40, pos4 = 35;
int pos[10] = { pos0, pos1, pos2, pos3, pos4, -pos4, -pos3, -pos2, -pos1, -pos0 };

// PID values
float Kp = 5, Kd = 2, Ki = 0;
int red = 32, green = 30, blue = 28;

// Motor pins
const int pwmLeft = 5, LeftIN1 = 22, LeftIN2 = 23;
const int pwmRight = 6, RightIN1 = 24, RightIN2 = 25;

// Speed control
int maxSpeed = 220, base_speed = 130;
int min_effective_speed = 110;
float leftSpeed = 0, rightSpeed = 0;
float lastError = 0, intgralError = 0;

// Turn parameters
const int turnSpeed = 250;
const unsigned long turnTimeout = 3000;

// Button control
const int buttonPin = 26;
bool run = 0;

// ===================== NAVIGATION MEMORY =====================
struct Junction {
  long encoderLeft;      // Left encoder count at junction
  long encoderRight;     // Right encoder count at junction
  int junctionType;      // 1: T-junction, 2: 4-way junction
  int decisionsTaken[3]; // Decisions made: -1: left, 0: straight, 1: right
  int decisionCount;     // How many decisions taken
  bool visited;          // Has this junction been visited?
};

const int MAX_MEMORY = 20;
Junction memory[MAX_MEMORY];
int memoryIndex = 0;
int currentPathDecision = -1; // -1: exploring, 0: returning, 1: completed

// Encoder tracking
long lastLeftEncoder = 0;
long lastRightEncoder = 0;
long leftEncoderTotal = 0;
long rightEncoderTotal = 0;
const long ENCODER_CPR = 600; // Counts per revolution

// State machine
enum RobotState {
  LINE_FOLLOWING,
  AT_JUNCTION,
  TURNING,
  ROTATING_180,
  RETURNING
};
RobotState currentState = LINE_FOLLOWING;

// ===================== ENCODER FUNCTIONS =====================
void resetEncoders() {
  leftEncoder.write(0);
  rightEncoder.write(0);
  lastLeftEncoder = 0;
  lastRightEncoder = 0;
}

void updateEncoderDistances() {
  long currentLeft = leftEncoder.read();
  long currentRight = rightEncoder.read();
  
  leftEncoderTotal += abs(currentLeft - lastLeftEncoder);
  rightEncoderTotal += abs(currentRight - lastRightEncoder);
  
  lastLeftEncoder = currentLeft;
  lastRightEncoder = currentRight;
}

float getAverageDistance() {
  return (leftEncoderTotal + rightEncoderTotal) / 2.0;
}

// ===================== MOTION FUNCTIONS =====================
void rotate180Degrees() {
  if (debug) Serial3.println("Rotating 180 degrees");
  
  resetEncoders();
  long targetCount = ENCODER_CPR * 0.5; // 180 degrees
  
  // Rotate in place
  setMotorSpeeds(turnSpeed, -turnSpeed);
  
  while (abs(leftEncoder.read()) < targetCount && abs(rightEncoder.read()) < targetCount) {
    delay(10);
  }
  
  setMotorSpeeds(0, 0);
  delay(200);
  
  // Update direction in memory
  for (int i = 0; i < memoryIndex; i++) {
    memory[i].decisionsTaken[memory[i].decisionCount - 1] *= -1;
  }
  
  if (debug) Serial3.println("180 rotation completed");
}

void performTurn(int direction) {
  // direction: -1 = left, 0 = straight, 1 = right
  if (debug) {
    if (direction == -1) Serial3.println("Turning LEFT");
    else if (direction == 0) Serial3.println("Going STRAIGHT");
    else Serial3.println("Turning RIGHT");
  }
  
  setMotorSpeeds(0, 0);
  delay(100);
  
  if (direction == 0) {
    // Go straight for short distance
    setMotorSpeeds(150, 150);
    delay(300);
    setMotorSpeeds(0, 0);
    return;
  }
  
  unsigned long turnStartTime = millis();
  bool lineFound = false;
  
  // Start rotating
  if (direction == -1) {
    setMotorSpeeds(-turnSpeed, turnSpeed); // Left turn
  } else {
    setMotorSpeeds(turnSpeed, -turnSpeed); // Right turn
  }
  
  while (millis() - turnStartTime < turnTimeout) {
    readAllSensors();
    
    // Check if line is found
    if (direction == -1) { // Left turn
      if (rightBlackSensors >= 2 && leftBlackSensors <= 1) {
        lineFound = true;
        break;
      }
    } else { // Right turn
      if (leftBlackSensors >= 2 && rightBlackSensors <= 1) {
        lineFound = true;
        break;
      }
    }
    
    delay(10);
  }
  
  if (!lineFound) {
    delay(200); // Continue a bit more
  }
  
  // Fine-tune alignment
  fineTuneAlignment();
  
  setMotorSpeeds(0, 0);
  delay(100);
  
  // Reset PID values
  intgralError = 0;
  lastError = 0;
  
  if (debug) Serial3.println("Turn completed");
}

// ===================== JUNCTION IDENTIFICATION =====================
int identifyJunctionType() {
  // Pattern for T-junction: All sensors black across, then gap after forward move
  // Pattern for 4-way: All sensors black across, still black after forward move
  
  readAllSensors();
  
  if (totalBlackSensors >= 7) {
    // Record initial state
    int initialBlack[10];
    for (int i = 0; i < numSensors; i++) initialBlack[i] = sensorColors[i];
    
    // Move forward a bit
    setMotorSpeeds(150, 150);
    delay(300);
    setMotorSpeeds(0, 0);
    delay(50);
    
    // Read again
    readAllSensors();
    
    // Check pattern
    bool stillAllBlack = true;
    for (int i = 0; i < numSensors; i++) {
      if (sensorColors[i] == 0) {
        stillAllBlack = false;
        break;
      }
    }
    
    // Move back
    setMotorSpeeds(-150, -150);
    delay(300);
    setMotorSpeeds(0, 0);
    
    if (stillAllBlack) {
      if (debug) Serial3.println("IDENTIFIED: 4-WAY JUNCTION");
      return 2; // 4-way junction
    } else {
      if (debug) Serial3.println("IDENTIFIED: T-JUNCTION");
      return 1; // T-junction
    }
  }
  
  return 0; // Not a junction
}

// ===================== MEMORY FUNCTIONS =====================
int findJunctionInMemory(long leftEnc, long rightEnc) {
  for (int i = 0; i < memoryIndex; i++) {
    // Check if we're near a remembered junction (within 100 encoder counts)
    if (abs(memory[i].encoderLeft - leftEnc) < 100 && 
        abs(memory[i].encoderRight - rightEnc) < 100) {
      return i;
    }
  }
  return -1; // Not found
}

void addJunctionToMemory(int junctionType) {
  if (memoryIndex >= MAX_MEMORY) return;
  
  memory[memoryIndex].encoderLeft = leftEncoderTotal;
  memory[memoryIndex].encoderRight = rightEncoderTotal;
  memory[memoryIndex].junctionType = junctionType;
  memory[memoryIndex].decisionCount = 0;
  memory[memoryIndex].visited = true;
  
  if (debug) {
    Serial3.print("Added junction to memory at index ");
    Serial3.print(memoryIndex);
    Serial3.print(", type: ");
    Serial3.println(junctionType == 1 ? "T-junction" : "4-way");
  }
  
  memoryIndex++;
}

void addDecisionToMemory(int junctionIdx, int decision) {
  if (junctionIdx >= 0 && junctionIdx < memoryIndex) {
    if (memory[junctionIdx].decisionCount < 3) {
      memory[junctionIdx].decisionsTaken[memory[junctionIdx].decisionCount] = decision;
      memory[junctionIdx].decisionCount++;
      
      if (debug) {
        Serial3.print("Added decision ");
        Serial3.print(decision);
        Serial3.print(" to junction ");
        Serial3.println(junctionIdx);
      }
    }
  }
}

int getNextDecision(int junctionIdx) {
  if (junctionIdx < 0 || junctionIdx >= memoryIndex) return 0; // Default: straight
  
  Junction& j = memory[junctionIdx];
  
  if (currentPathDecision == -1) { // Exploring
    // Try right first, then straight, then left
    for (int dir = 1; dir >= -1; dir--) {
      bool alreadyTaken = false;
      for (int i = 0; i < j.decisionCount; i++) {
        if (j.decisionsTaken[i] == dir) {
          alreadyTaken = true;
          break;
        }
      }
      if (!alreadyTaken) {
        return dir;
      }
    }
  } else { // Returning
    // Reverse the last decision
    if (j.decisionCount > 0) {
      return -j.decisionsTaken[j.decisionCount - 1];
    }
  }
  
  return 0; // Default to straight
}

// ===================== NAVIGATION DECISION =====================
int makeNavigationDecision(int junctionType) {
  long currentLeftEnc = leftEncoderTotal;
  long currentRightEnc = rightEncoderTotal;
  
  // Check if we're at a known junction
  int junctionIdx = findJunctionInMemory(currentLeftEnc, currentRightEnc);
  
  if (junctionIdx == -1) {
    // New junction
    addJunctionToMemory(junctionType);
    junctionIdx = memoryIndex - 1;
    
    if (currentPathDecision == -1) {
      // Exploring new path - try right first
      return 1; // Turn right
    } else {
      // Returning - go straight
      return 0; // Go straight
    }
  } else {
    // Known junction
    if (currentPathDecision == -1) {
      // Exploring - follow memory
      return getNextDecision(junctionIdx);
    } else {
      // Returning - reverse path
      if (debug) Serial3.println("At known junction while returning");
      return getNextDecision(junctionIdx);
    }
  }
}

// ===================== DEAD END DETECTION =====================
bool detectDeadEnd() {
  // Check for dead end pattern: line ahead but no turn
  readAllSensors();
  
  if (totalBlackSensors >= 5) {
    // Check if it's actually a dead end (not a junction)
    delay(200);
    readAllSensors();
    
    if (totalBlackSensors >= 5) {
      // Move forward a bit to confirm
      setMotorSpeeds(100, 100);
      delay(500);
      setMotorSpeeds(0, 0);
      readAllSensors();
      
      if (totalBlackSensors == 0) {
        // Dead end confirmed
        if (debug) Serial3.println("DEAD END DETECTED");
        return true;
      }
      
      // Move back
      setMotorSpeeds(-100, -100);
      delay(500);
      setMotorSpeeds(0, 0);
    }
  }
  
  return false;
}

// ===================== MAIN SETUP AND LOOP =====================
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
  
  // Initialize serial
  Serial3.begin(115200);
  
  // Blink blue LED to indicate setup
  for (int i = 0; i < 3; i++) {
    digitalWrite(blue, HIGH);
    delay(100);
    digitalWrite(blue, LOW);
    delay(100);
  }
  
  // Initialize memory
  for (int i = 0; i < MAX_MEMORY; i++) {
    memory[i].decisionCount = 0;
    memory[i].visited = false;
  }
  
  // Reset encoders
  resetEncoders();
  
  if (debug) Serial3.println("Robot initialized with navigation memory");
}

void loop() {
  handleButton();
  readSerial3();
  updateEncoderDistances();
  
  if (!run) {
    setMotorSpeeds(0, 0);
    delay(1);
    return;
  }
  
  // Update robot state
  switch (currentState) {
    case LINE_FOLLOWING:
      handleLineFollowing();
      break;
    case AT_JUNCTION:
      handleJunction();
      break;
    case TURNING:
      // Turning handled in performTurn function
      currentState = LINE_FOLLOWING;
      break;
    case ROTATING_180:
      rotate180Degrees();
      currentState = RETURNING;
      break;
    case RETURNING:
      handleReturning();
      break;
  }
}

void handleLineFollowing() {
  readAllSensors();
  
  // Check for junctions
  if (totalBlackSensors >= 7) {
    currentState = AT_JUNCTION;
    return;
  }
  
  // Check for dead end
  if (detectDeadEnd()) {
    currentState = ROTATING_180;
    return;
  }
  
  // Check for 90-degree turns
  if (leftBlackSensors <= 1 && rightBlackSensors >= 4) {
    performTurn(1); // Right turn
    return;
  }
  
  if (leftBlackSensors >= 4 && rightBlackSensors <= 1) {
    performTurn(-1); // Left turn
    return;
  }
  
  // Standard PID line following
  executePID();
}

void handleJunction() {
  setMotorSpeeds(0, 0);
  delay(100);
  
  // Identify junction type
  int junctionType = identifyJunctionType();
  
  if (junctionType > 0) {
    // Make navigation decision
    int decision = makeNavigationDecision(junctionType);
    
    // Record decision
    int junctionIdx = findJunctionInMemory(leftEncoderTotal, rightEncoderTotal);
    if (junctionIdx >= 0) {
      addDecisionToMemory(junctionIdx, decision);
    }
    
    // Execute decision
    performTurn(decision);
    
    // If we turned and we're exploring, mark that we're on a new path
    if (currentPathDecision == -1 && decision != 0) {
      // We've taken a turn while exploring
      if (debug) Serial3.println("Started exploring new path");
    }
  }
  
  currentState = LINE_FOLLOWING;
}

void handleReturning() {
  // While returning, just follow the line
  readAllSensors();
  
  // Check if we're back at a junction
  if (totalBlackSensors >= 7) {
    currentState = AT_JUNCTION;
    return;
  }
  
  // Standard line following
  executePID();
}

void executePID() {
  int sum = 0;
  for (int i = 0; i < numSensors; i++) sum += sensorColors[i] * pos[i];
  
  int linePosError;
  if (totalBlackSensors > 0) linePosError = sum / totalBlackSensors;
  else linePosError = 0;
  
  float error = map(linePosError, -pos0, pos0,
                    -(maxSpeed - base_speed),
                    (maxSpeed - base_speed));
  
  float derivative = error - lastError;
  intgralError += error;
  intgralError = constrain(intgralError, -(maxSpeed - base_speed), (maxSpeed - base_speed));
  
  float correction = Kp * error + Kd * derivative + Ki * intgralError;
  
  leftSpeed = base_speed - 5 + correction;
  rightSpeed = base_speed - correction;
  
  leftSpeed = applyMinSpeed(constrain(leftSpeed, -maxSpeed, maxSpeed), min_effective_speed);
  rightSpeed = applyMinSpeed(constrain(rightSpeed, -maxSpeed, maxSpeed), min_effective_speed);
  
  lastError = error;
  
  setMotorSpeeds(leftSpeed, rightSpeed);
  
  // Debug output
  if (debug) {
    static unsigned long lastPrintTime = 0;
    if (millis() - lastPrintTime > 100) {
      lastPrintTime = millis();
      String data = "State:";
      switch (currentState) {
        case LINE_FOLLOWING: data += "FOLLOW"; break;
        case AT_JUNCTION: data += "JUNCTION"; break;
        case RETURNING: data += "RETURN"; break;
        default: data += "OTHER"; break;
      }
      data += " Path:" + String(currentPathDecision);
      data += " Mem:" + String(memoryIndex);
      data += " Enc:" + String(getAverageDistance());
      Serial3.println(data);
    }
  }
}

// ===================== REMAINING FUNCTIONS =====================
// (These remain mostly the same as your original code)
void readAllSensors() {
  totalBlackSensors = 0;
  leftBlackSensors = 0;
  rightBlackSensors = 0;
  
  for (int i = 0; i < numSensors; i++) {
    sensorValues[i] = analogRead(analogPins[i]);
    int threshold = float(whiteThresholds[i] + blackThresholds[i]) * 4 / 10;
    sensorColors[i] = (sensorValues[i] > threshold) ? 1 : 0;
    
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

void fineTuneAlignment() {
  setMotorSpeeds(80, 80);
  delay(150);
  setMotorSpeeds(0, 0);
  delay(50);
}

void readSerial3() {
  static String input = "";
  
  while (Serial3.available()) {
    char c = Serial3.read();
    
    if (c == '\n') {
      input.trim();
      
      // Reset memory command
      if (input == "reset") {
        memoryIndex = 0;
        currentPathDecision = -1;
        resetEncoders();
        Serial3.println("Memory reset");
      }
      // Start exploring command
      else if (input == "explore") {
        currentPathDecision = -1;
        Serial3.println("Starting exploration");
      }
      // Start returning command
      else if (input == "return") {
        currentPathDecision = 0;
        Serial3.println("Starting return journey");
      }
      // Print memory command
      else if (input == "memory") {
        Serial3.println("=== MEMORY DUMP ===");
        for (int i = 0; i < memoryIndex; i++) {
          Serial3.print("Junction ");
          Serial3.print(i);
          Serial3.print(": Type ");
          Serial3.print(memory[i].junctionType);
          Serial3.print(", Decisions: ");
          for (int j = 0; j < memory[i].decisionCount; j++) {
            Serial3.print(memory[i].decisionsTaken[j]);
            Serial3.print(" ");
          }
          Serial3.println();
        }
      }
      // Original parameter setting commands...
      else if (input.startsWith("kp:")) Kp = input.substring(3).toFloat();
      else if (input.startsWith("kd:")) Kd = input.substring(3).toFloat();
      else if (input.startsWith("ki:")) Ki = input.substring(3).toFloat();
      else if (input.startsWith("p0:")) pos0 = input.substring(3).toInt();
      else if (input.startsWith("p1:")) pos1 = input.substring(3).toInt();
      else if (input.startsWith("p2:")) pos2 = input.substring(3).toInt();
      else if (input.startsWith("p3:")) pos3 = input.substring(3).toInt();
      else if (input.startsWith("p4:")) pos4 = input.substring(3).toInt();
      else if (input == "getall") {
        String out = "";
        out += "Kp:" + String(Kp) + ",";
        out += "Kd:" + String(Kd) + ",";
        out += "Ki:" + String(Ki) + ",";
        out += "pos0:" + String(pos0) + ",";
        out += "pos1:" + String(pos1) + ",";
        out += "pos2:" + String(pos2) + ",";
        out += "pos3:" + String(pos3) + ",";
        out += "pos4:" + String(pos4);
        Serial3.println(out);
      }
      
      // Update position array
      pos[0] = pos0; pos[1] = pos1; pos[2] = pos2; pos[3] = pos3; pos[4] = pos4;
      pos[5] = -pos4; pos[6] = -pos3; pos[7] = -pos2; pos[8] = -pos1; pos[9] = -pos0;
      
      if (input != "getall" && input != "memory") {
        Serial3.print("Updated: ");
        Serial3.println(input);
      }
      
      input = "";
    } else {
      input += c;
    }
  }
}

int applyMinSpeed(int speed, int min_effective_speed) {
  if (speed > 0 && speed < min_effective_speed) return min_effective_speed;
  if (speed < 0 && speed > -min_effective_speed) return -min_effective_speed;
  return speed;
}

void handleButton() {
  static unsigned long lastDebounceTime = 0;
  static bool lastButtonState = HIGH;
  int reading = digitalRead(buttonPin);
  
  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }
  
  if ((millis() - lastDebounceTime) > 50) {
    if (reading == LOW && lastButtonState == HIGH) {
      run = !run;
      
      if (run) {
        Serial3.println("Robot STARTED - Exploring mode");
        currentPathDecision = -1;
        digitalWrite(green, HIGH);
      } else {
        Serial3.println("Robot STOPPED");
        setMotorSpeeds(0, 0);
        digitalWrite(green, LOW);
        lastError = 0;
        intgralError = 0;
      }
    }
  }
  
  lastButtonState = reading;
}

void setMotorSpeeds(int left, int right) {
  // Left motor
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
  
  // Right motor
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