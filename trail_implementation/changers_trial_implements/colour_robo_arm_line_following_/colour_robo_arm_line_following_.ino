// ===================================================================
//           LINE FOLLOWER WITH COLOR DETECTION & TOF SENSORS
// ===================================================================
// Features:
// 1. Line following with PID control
// 2. Junction detection and path memory
// 3. Color detection (Red/Blue)
// 4. Multiple TOF sensors for distance measurement
// 5. Stop and print color when detecting Red/Blue
// ===================================================================

#include <Wire.h>
#include <VL53L0X.h>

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

// Color Sensor Pins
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
//                     TOF SENSOR CONFIGURATION
// ===================================================================

// TOF Sensor XSHUT Pins
const int TOF_XSHUT_FRONT = 31;
const int TOF_XSHUT_LEFT = 27;
const int TOF_XSHUT_RIGHT = 35;
const int TOF_XSHUT_45_LEFT = 29;
const int TOF_XSHUT_45_RIGHT = 33;

// TOF Sensor Objects
VL53L0X tof_front, tof_left, tof_right, tof_FLEFT, tof_FRIGHT;

// TOF Distance Readings
int dis_Reading[5];  // [0]=front, [1]=left, [2]=right, [3]=45_left, [4]=45_right
bool tof_sensors_ready = false;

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

// TOF sensor averaging
static float d_avg[5];
static long d_total[5];
static const int numOfSamples = 1;
static int d_array[5][numOfSamples];
static int readIndex = 0;

// ===================================================================
//                          FUNCTION PROTOTYPES
// ===================================================================

// Setup functions
void MotorPinSetup();
void Button_LEDSetup();
void ColorSensorSetup();
void setup_tof_sensors();
void setup();

// Main loop functions
void loop();
void handleButton();
void readSerial3();
void processHC12Data();
void handleColorDetection();
void read_tof_all();

// Sensor functions
void readAllSensors();
void printArray();

// Color Sensor functions
void readRGB();
void getColor();
void processColorDetection();

// TOF Sensor functions
int read_tof_distance(VL53L0X& sensor);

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
void navigate();

// Monitoring functions
void monitorFunction(const char* funcName, bool success, const char* details = "");
void monitorSensorReadings();
void monitorMotorSpeeds();
void monitorStateTransition(RobotState oldState, RobotState newState);
void monitorJunctionDetection(JunctionType detectedType);

// Serial command functions
void updateVariable(String cmd);
void printVars();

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
  monitorFunction("ColorSensorSetup", true, "Color sensor configured");
}

void setup_tof_sensors() {
  Serial3.println("[setup_tof_sensors] Setting up TOF sensors...");
  
  Wire.begin();
  
  // Set XSHUT pins as outputs
  pinMode(TOF_XSHUT_FRONT, OUTPUT);
  pinMode(TOF_XSHUT_LEFT, OUTPUT);
  pinMode(TOF_XSHUT_RIGHT, OUTPUT);
  pinMode(TOF_XSHUT_45_LEFT, OUTPUT);
  pinMode(TOF_XSHUT_45_RIGHT, OUTPUT);

  // Turn all sensors off
  digitalWrite(TOF_XSHUT_FRONT, LOW);
  digitalWrite(TOF_XSHUT_LEFT, LOW);
  digitalWrite(TOF_XSHUT_RIGHT, LOW);
  digitalWrite(TOF_XSHUT_45_LEFT, LOW);
  digitalWrite(TOF_XSHUT_45_RIGHT, LOW);
  delay(10);

  // Initialize FRONT sensor
  digitalWrite(TOF_XSHUT_FRONT, HIGH);
  delay(10);
  if (tof_front.init()) {
    tof_front.setAddress(0x30);
    tof_front.setTimeout(500);
    tof_front.startContinuous();
    Serial3.println("[TOF] Front sensor initialized");
  } else {
    Serial3.println("[TOF] ERROR: Front sensor failed!");
  }

  // Initialize LEFT sensor
  digitalWrite(TOF_XSHUT_LEFT, HIGH);
  delay(10);
  if (tof_left.init()) {
    tof_left.setAddress(0x31);
    tof_left.setTimeout(500);
    tof_left.startContinuous();
    Serial3.println("[TOF] Left sensor initialized");
  } else {
    Serial3.println("[TOF] ERROR: Left sensor failed!");
  }

  // Initialize RIGHT sensor
  digitalWrite(TOF_XSHUT_RIGHT, HIGH);
  delay(10);
  if (tof_right.init()) {
    tof_right.setAddress(0x32);
    tof_right.setTimeout(500);
    tof_right.startContinuous();
    Serial3.println("[TOF] Right sensor initialized");
  } else {
    Serial3.println("[TOF] ERROR: Right sensor failed!");
  }

  // Initialize 45_LEFT sensor
  digitalWrite(TOF_XSHUT_45_LEFT, HIGH);
  delay(10);
  if (tof_FLEFT.init()) {
    tof_FLEFT.setAddress(0x33);
    tof_FLEFT.setTimeout(500);
    tof_FLEFT.startContinuous();
    Serial3.println("[TOF] 45_Left sensor initialized");
  } else {
    Serial3.println("[TOF] ERROR: 45_Left sensor failed!");
  }

  // Initialize 45_RIGHT sensor
  digitalWrite(TOF_XSHUT_45_RIGHT, HIGH);
  delay(10);
  if (tof_FRIGHT.init()) {
    tof_FRIGHT.setAddress(0x34);
    tof_FRIGHT.setTimeout(500);
    tof_FRIGHT.startContinuous();
    Serial3.println("[TOF] 45_Right sensor initialized");
  } else {
    Serial3.println("[TOF] ERROR: 45_Right sensor failed!");
  }

  tof_sensors_ready = true;
  Serial3.println("====================================");
  Serial3.println("     TOF SENSORS INITIALIZED");
  Serial3.println("====================================");
  monitorFunction("setup_tof_sensors", true, "TOF sensors configured");
}

void setup() {
  Serial3.begin(115200);
  Serial.begin(115200);
  Serial3.println("[setup] Starting setup...");
  
  MotorPinSetup();
  Button_LEDSetup();
  ColorSensorSetup();
  setup_tof_sensors();
  
  // Initialize memory system
  initializeMemory();
  
  // Startup sequence
  for(int i = 0; i < 3; i++) {
    digitalWrite(blueLED, HIGH);
    delay(100);
    digitalWrite(blueLED, LOW);
    delay(100);
  }
  
  Serial3.println("=== LINE FOLLOWER WITH COLOR DETECTION & TOF SENSORS ===");
  Serial3.println("System initialized");
  Serial3.println("Press button to start/stop");
  monitorFunction("setup", true, "Setup completed successfully");
}

// ===================================================================
//                      TOF SENSOR FUNCTIONS
// ===================================================================

int read_tof_distance(VL53L0X& sensor) {
  if (!tof_sensors_ready) return 2;
  uint16_t distance_mm = sensor.readRangeContinuousMillimeters();
  if (sensor.timeoutOccurred()) {
    return 2;
  }
  return distance_mm;
}

void read_tof_all() {
  // Read raw values from all TOF sensors
  int d[5];
  d[0] = read_tof_distance(tof_front) - 20;
  if (d[0] > 60) d[0] = d[0] - 10;
  
  d[3] = read_tof_distance(tof_FLEFT) - 10;
  if (d[3] > 60) d[3] = d[3] - 10;
  
  d[4] = read_tof_distance(tof_FRIGHT);
  d[1] = read_tof_distance(tof_left) - 10;
  d[2] = read_tof_distance(tof_right) - 10;

  // Apply averaging
  for (int i = 0; i < 5; i++) d_total[i] -= d_array[i][readIndex];
  for (int i = 0; i < 5; i++) d_array[i][readIndex] = d[i];
  for (int i = 0; i < 5; i++) d_total[i] += d_array[i][readIndex];
  
  readIndex++;
  if (readIndex >= numOfSamples) readIndex = 0;
  
  for (int i = 0; i < 5; i++) d_avg[i] = (float)d_total[i] / numOfSamples;
  for (int i = 0; i < 5; i++) dis_Reading[i] = d_avg[i];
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
      currentState == EXPLORING) {
    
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
    Serial3.print("Stopping for ");
    Serial3.print(COLOR_STOP_DURATION / 1000);
    Serial3.println(" seconds");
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
      
      // Return to exploring state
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
  
  // Only check color if in appropriate state and interval has passed
  if ((currentState == EXPLORING || currentState == COLOR_STOP) && 
      currentTime - lastColorCheck >= COLOR_CHECK_INTERVAL) {
    processColorDetection();
    lastColorCheck = currentTime;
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
  
  if (debug) {
    Serial3.print("[executeTurn] Direction: ");
    switch(direction) {
      case LEFT: Serial3.println("LEFT"); break;
      case RIGHT: Serial3.println("RIGHT"); break;
      case STRAIGHT: Serial3.println("STRAIGHT"); break;
      case BACK: Serial3.println("BACK (180)"); break;
      default: Serial3.println("UNKNOWN"); break;
    }
  }
  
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
//                      SERIAL COMMAND FUNCTIONS
// ===================================================================

struct TunableVar {
  const char* name;
  float* value;
};

TunableVar varTable[] = {
  { "kp", &Kp },
  { "kd", &Kd },
  { "ki", &Ki },
  { "k", &Ki },
};

const int varCount = sizeof(varTable) / sizeof(varTable[0]);

void updateVariable(String cmd) {
  cmd.trim();

  int sep = cmd.indexOf('=');
  if (sep == -1) return;

  String name = cmd.substring(0, sep);
  float val = cmd.substring(sep + 1).toFloat();

  for (int i = 0; i < varCount; i++) {
    if (name.equalsIgnoreCase(varTable[i].name)) {
      *(varTable[i].value) = val;
      Serial3.print("Updated ");
      Serial3.print(name);
      Serial3.print(" = ");
      Serial3.println(val);
      return;
    }
  }

  Serial3.println("Unknown variable: " + name);
}

void printVars() {
  Serial3.println("=== Robot Tunable Variables ===");
  for (int i = 0; i < varCount; i++) {
    Serial3.print(varTable[i].name);
    Serial3.print(" = ");
    Serial3.println(*(varTable[i].value));
  }
}

String receivedString;
void processHC12Data() {
  while (Serial3.available()) {
    char c = Serial3.read();
    if (c == '\n') {
      if (receivedString[0] != 'r') {
        updateVariable(receivedString);
      } else if (receivedString[0] == 'r') {
        printVars();
      }
      receivedString = "";
    } else {
      receivedString += c;
    }
  }
}

// ===================================================================
//                      MAIN LOOP & HELPERS
// ===================================================================

void loop() {
  handleButton();
  processHC12Data();
  
  if (!run) {
    setMotorSpeeds(0, 0);
    delay(1);
    return;
  }
  
  // Read sensors
  readAllSensors();
  
  // Read TOF sensors
  read_tof_all();
  
  // Handle color detection
  handleColorDetection();
  
  // Main navigation (won't run if in COLOR_STOP state)
  navigate();
  
  // Debug output
  static unsigned long lastDebugTime = 0;
  static unsigned long lastTOFDebug = 0;
  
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
  
  // TOF sensor debug output
  if (debug && millis() - lastTOFDebug > 2000) {
    Serial3.print("[TOF] Front: ");
    Serial3.print(dis_Reading[0]);
    Serial3.print("mm | Left: ");
    Serial3.print(dis_Reading[1]);
    Serial3.print("mm | Right: ");
    Serial3.print(dis_Reading[2]);
    Serial3.print("mm | 45L: ");
    Serial3.print(dis_Reading[3]);
    Serial3.print("mm | 45R: ");
    Serial3.print(dis_Reading[4]);
    Serial3.println("mm");
    lastTOFDebug = millis();
  }
}

void handleButton() {
  static unsigned long lastDebounceTime = 0;
  static const unsigned long debounceDelay = 50;
  static int lastButtonState = HIGH;
  static int buttonState = HIGH;
  int reading = digitalRead(buttonPin);

  // Check if button state changed
  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }

  // If enough time has passed since last change
  if ((millis() - lastDebounceTime) > debounceDelay) {
    // If button state has changed
    if (reading != buttonState) {
      buttonState = reading;

      // Toggle run state on button press (LOW = pressed with pullup)
      if (buttonState == LOW) {
        run = !run;

        if (run) {
          Serial.println("Robot STARTED");
          Serial3.println("Robot STARTED");
        } else {
          Serial.println("Robot STOPPED");
          Serial3.println("Robot STOPPED");
          // Reset PID values when stopped
          lastError = 0;
          intgralError = 0;
        }
      }
    }
  }

  lastButtonState = reading;
}