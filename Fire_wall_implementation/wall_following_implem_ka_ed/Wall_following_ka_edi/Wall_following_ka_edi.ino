#include <Wire.h>
#include <VL53L0X.h>
#include <HardwareSerial.h>
#include <Preferences.h>
#include <vector>
using namespace std;

HardwareSerial MySerial(1);
Preferences prefs;

// Motor control pins
const int LeftIN1 = 27, LeftIN2 = 26, RightIN1 = 33, RightIN2 = 25;

// Encoder pins
const int encLeftA = 34, encLeftB = 39, encRightA = 32, encRightB = 35;

// TOF sensor pins
const int TOF_XSHUT_FRONT = 19, TOF_XSHUT_LEFT = 5, TOF_XSHUT_RIGHT = 4, TOF_XSHUT_45_LEFT = 15, TOF_XSHUT_45_RIGHT = 18;

// TOF sensor addresses
#define FRONT_ADDRESS 0x30
#define LEFT_ADDRESS 0x31
#define RIGHT_ADDRESS 0x32
#define LEFT_45_ADDRESS 0x33
#define RIGHT_45_ADDRESS 0x34

// LED pins
const int green = 12, red = 2, blue = 14;

// Robot and maze constants
const int widthofTile = 18, disBetWheels = 75, midPoint = 90;
const int SlowDelay = 500, SlowDelayTurn = 500;

// Wall following parameters
const int targetWallDistance = 80;  // Target distance from wall (mm)
const int maxWallDistance = 150;    // Maximum wall distance to consider
const int minWallDistance = 30;     // Minimum wall distance to consider

// Button constants
const int buttonPin = 13, btn1Value = 4095, btn2Value = 1400, btn3Value = 600, tolerance = 100, readInterval = 10;

// Encoder steps stored
volatile long encoderCountLeft = 0, encoderCountRight = 0;

// Wall following PID constants
float Kp_wall = 0.8, Kd_wall = 0.1, Ki_wall = 0.02;
float Kp_forward = 3.0, Kd_forward = 0.5;

// Motor speed limits
int baseSpeed = 120;
int maxSpeed = 180;
int minSpeed = 80;

// Robot states
bool run = 0, state1 = 0, state2 = 0, state3 = 0, prevPressed = false;
bool tof_sensors_ready = false;
bool wallFollowingActive = false;
bool followLeftWall = true;  // true = follow left wall, false = follow right wall

unsigned long lastReadTime = 0, lastMicrosPID;
int mode = 0;  // 0 = stop, 1 = wall following

// TOF sensor objects
VL53L0X tof_front, tof_left, tof_right, tof_45_LEFT, tof_45_RIGHT;
int dis_Reading[5];  // [front, left, right, 45_left, 45_right]

String print = "";
SemaphoreHandle_t dataMutex;

// Function declarations
void IRAM_ATTR isrEncLeft();
void IRAM_ATTR isrEncRight();
void setup_tof_sensors();
void wallFollowingLoop();
float calculateWallError();
void read_tof_all();
int read_tof_distance(VL53L0X& sensor);

void setup() {
  Serial.begin(115200);
  MySerial.begin(115200, SERIAL_8N1, 16, 17);
  
  setupPins();
  setup_tof_sensors();
  
  dataMutex = xSemaphoreCreateMutex();
  attachInterrupt(digitalPinToInterrupt(encLeftA), isrEncLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encRightA), isrEncRight, CHANGE);
  
  // Create sensor reading task on core 0
  xTaskCreatePinnedToCore(
    core0,     // Task function
    "core0",   // Task name
    4096,      // Stack size
    NULL,      // Parameters
    1,         // Priority
    NULL,      // Task handle
    0          // Core number
  );
  
  setupCompleted();
  
  Serial.println("Wall Following Robot Ready");
  Serial.println("Press Button 1 to start/stop wall following");
  Serial.println("Press Button 2 to toggle left/right wall following");
  Serial.println("Press Button 3 to adjust speed");
}

void loop() {
  checkButtons();
  
  if (wallFollowingActive) {
    wallFollowingLoop();
  } else {
    setMotorSpeed(0, 0);  // Stop motors
  }
}

void wallFollowingLoop() {
  static float prevError = 0;
  static float integral = 0;
  static unsigned long lastTime = 0;
  
  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0;
  if (dt <= 0) dt = 0.01;
  
  // Read sensor data
  int dis_F, dis_L, dis_R, dis_45L, dis_45R;
  xSemaphoreTake(dataMutex, portMAX_DELAY);
  dis_F = dis_Reading[0];
  dis_L = dis_Reading[1];
  dis_R = dis_Reading[2];
  dis_45L = dis_Reading[3];
  dis_45R = dis_Reading[4];
  xSemaphoreGive(dataMutex);
  
  // Calculate wall following error
  float error = calculateWallError();
  
  // PID calculation for wall following
  float proportional = error;
  float derivative = (error - prevError) / dt;
  integral += error * dt;
  
  // Constrain integral to prevent windup
  integral = constrain(integral, -100, 100);
  
  float correction = Kp_wall * proportional + Kd_wall * derivative + Ki_wall * integral;
  
  // Calculate motor speeds
  int leftSpeed = baseSpeed;
  int rightSpeed = baseSpeed;
  
  if (followLeftWall) {
    // If too close to left wall, turn right (reduce left speed, increase right speed)
    leftSpeed -= correction;
    rightSpeed += correction;
  } else {
    // If too close to right wall, turn left (increase left speed, reduce right speed)
    leftSpeed += correction;
    rightSpeed -= correction;
  }
  
  // Front obstacle detection and avoidance
  if (dis_F < 100 && dis_F > 0) {
    // Obstacle detected in front - turn away
    if (followLeftWall) {
      // Turn right to avoid obstacle
      leftSpeed = baseSpeed - 80;
      rightSpeed = baseSpeed + 80;
    } else {
      // Turn left to avoid obstacle
      leftSpeed = baseSpeed + 80;
      rightSpeed = baseSpeed - 80;
    }
  }
  
  // Constrain speeds
  leftSpeed = constrain(leftSpeed, -maxSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);
  
  // Apply minimum speed when moving forward
  if (leftSpeed > 0 && leftSpeed < minSpeed) leftSpeed = minSpeed;
  if (leftSpeed < 0 && leftSpeed > -minSpeed) leftSpeed = -minSpeed;
  if (rightSpeed > 0 && rightSpeed < minSpeed) rightSpeed = minSpeed;
  if (rightSpeed < 0 && rightSpeed > -minSpeed) rightSpeed = -minSpeed;
  
  setMotorSpeed(leftSpeed, rightSpeed);
  
  // Debug output
  print = "WallFollow: ";
  print += followLeftWall ? "LEFT " : "RIGHT ";
  print += "F:" + String(dis_F);
  print += " L:" + String(dis_L);
  print += " R:" + String(dis_R);
  print += " 45L:" + String(dis_45L);
  print += " 45R:" + String(dis_45R);
  print += " Err:" + String(error);
  print += " LSp:" + String(leftSpeed);
  print += " RSp:" + String(rightSpeed);
  Serial.println(print);
  
  prevError = error;
  lastTime = currentTime;
  
  delay(50);  // Control loop delay
}

float calculateWallError() {
  int dis_L, dis_R, dis_45L, dis_45R;
  
  xSemaphoreTake(dataMutex, portMAX_DELAY);
  dis_L = dis_Reading[1];
  dis_R = dis_Reading[2];
  dis_45L = dis_Reading[3];
  dis_45R = dis_Reading[4];
  xSemaphoreGive(dataMutex);
  
  float error = 0;
  
  if (followLeftWall) {
    // Use left and 45-left sensors for left wall following
    int primarySensor = dis_L;
    int secondarySensor = dis_45L;
    
    if (primarySensor > 0 && primarySensor < maxWallDistance) {
      error = targetWallDistance - primarySensor;
    } else if (secondarySensor > 0 && secondarySensor < maxWallDistance) {
      error = targetWallDistance - secondarySensor;
    } else {
      // No wall detected - slight bias to search for wall
      error = -30;  // Turn slightly left to find wall
    }
  } else {
    // Use right and 45-right sensors for right wall following
    int primarySensor = dis_R;
    int secondarySensor = dis_45R;
    
    if (primarySensor > 0 && primarySensor < maxWallDistance) {
      error = targetWallDistance - primarySensor;
    } else if (secondarySensor > 0 && secondarySensor < maxWallDistance) {
      error = targetWallDistance - secondarySensor;
    } else {
      // No wall detected - slight bias to search for wall
      error = 30;  // Turn slightly right to find wall
    }
  }
  
  return error;
}

void checkButtons() {
  unsigned long currentTime = millis();
  if (currentTime - lastReadTime < readInterval) return;
  lastReadTime = currentTime;

  int reading = analogRead(buttonPin);
  int pressedButton = 0;

  if (abs(reading - btn1Value) <= tolerance) pressedButton = 1;
  else if (abs(reading - btn2Value) <= tolerance) pressedButton = 2;
  else if (abs(reading - btn3Value) <= tolerance) pressedButton = 3;

  if (pressedButton != 0 && !prevPressed) {
    if (pressedButton == 1) {
      // Toggle wall following
      wallFollowingActive = !wallFollowingActive;
      state1 = wallFollowingActive;
      Serial.print("Wall Following: ");
      Serial.println(wallFollowingActive ? "STARTED" : "STOPPED");
      
      if (wallFollowingActive) {
        digitalWrite(green, HIGH);
      } else {
        digitalWrite(green, LOW);
        setMotorSpeed(0, 0);
      }
    } else if (pressedButton == 2) {
      // Toggle left/right wall following
      followLeftWall = !followLeftWall;
      state2 = followLeftWall;
      Serial.print("Now following ");
      Serial.println(followLeftWall ? "LEFT wall" : "RIGHT wall");
      
      // Visual feedback
      digitalWrite(blue, HIGH);
      delay(200);
      digitalWrite(blue, LOW);
    } else if (pressedButton == 3) {
      // Adjust speed or other parameters
      baseSpeed += 20;
      if (baseSpeed > 180) baseSpeed = 80;
      state3 = !state3;
      Serial.print("Base speed set to: ");
      Serial.println(baseSpeed);
      
      // Visual feedback
      digitalWrite(red, HIGH);
      delay(200);
      digitalWrite(red, LOW);
    }
    prevPressed = true;
  }

  if (pressedButton == 0) prevPressed = false;
}

// PROPERLY IMPLEMENTED TOF SENSOR SETUP USING XSHUT PINS
void setup_tof_sensors() {
  Wire.begin();
  
  // Set all XSHUT pins as outputs
  pinMode(TOF_XSHUT_FRONT, OUTPUT);
  pinMode(TOF_XSHUT_LEFT, OUTPUT);
  pinMode(TOF_XSHUT_RIGHT, OUTPUT);
  pinMode(TOF_XSHUT_45_LEFT, OUTPUT);
  pinMode(TOF_XSHUT_45_RIGHT, OUTPUT);

  // Reset all sensors
  Serial.println("Resetting all sensors...");
  digitalWrite(TOF_XSHUT_FRONT, LOW);
  digitalWrite(TOF_XSHUT_LEFT, LOW);
  digitalWrite(TOF_XSHUT_RIGHT, LOW);
  digitalWrite(TOF_XSHUT_45_LEFT, LOW);
  digitalWrite(TOF_XSHUT_45_RIGHT, LOW);
  delay(10);

  // Activate FRONT sensor only
  Serial.println("Activating FRONT sensor...");
  digitalWrite(TOF_XSHUT_FRONT, HIGH);
  delay(10);
  
  if (!tof_front.init()) {
    Serial.println("Failed to detect and initialize FRONT sensor!");
    while (1);
  }
  tof_front.setAddress(FRONT_ADDRESS);
  tof_front.setTimeout(500);
  tof_front.startContinuous();
  Serial.println("FRONT sensor initialized with address 0x30");

  // Activate LEFT sensor
  Serial.println("Activating LEFT sensor...");
  digitalWrite(TOF_XSHUT_LEFT, HIGH);
  delay(10);
  
  if (!tof_left.init()) {
    Serial.println("Failed to detect and initialize LEFT sensor!");
    while (1);
  }
  tof_left.setAddress(LEFT_ADDRESS);
  tof_left.setTimeout(500);
  tof_left.startContinuous();
  Serial.println("LEFT sensor initialized with address 0x31");

  // Activate RIGHT sensor
  Serial.println("Activating RIGHT sensor...");
  digitalWrite(TOF_XSHUT_RIGHT, HIGH);
  delay(10);
  
  if (!tof_right.init()) {
    Serial.println("Failed to detect and initialize RIGHT sensor!");
    while (1);
  }
  tof_right.setAddress(RIGHT_ADDRESS);
  tof_right.setTimeout(500);
  tof_right.startContinuous();
  Serial.println("RIGHT sensor initialized with address 0x32");

  // Activate 45_LEFT sensor
  Serial.println("Activating 45_LEFT sensor...");
  digitalWrite(TOF_XSHUT_45_LEFT, HIGH);
  delay(10);
  
  if (!tof_45_LEFT.init()) {
    Serial.println("Failed to detect and initialize 45_LEFT sensor!");
    while (1);
  }
  tof_45_LEFT.setAddress(LEFT_45_ADDRESS);
  tof_45_LEFT.setTimeout(500);
  tof_45_LEFT.startContinuous();
  Serial.println("45_LEFT sensor initialized with address 0x33");

  // Activate 45_RIGHT sensor
  Serial.println("Activating 45_RIGHT sensor...");
  digitalWrite(TOF_XSHUT_45_RIGHT, HIGH);
  delay(10);
  
  if (!tof_45_RIGHT.init()) {
    Serial.println("Failed to detect and initialize 45_RIGHT sensor!");
    while (1);
  }
  tof_45_RIGHT.setAddress(RIGHT_45_ADDRESS);
  tof_45_RIGHT.setTimeout(500);
  tof_45_RIGHT.startContinuous();
  Serial.println("45_RIGHT sensor initialized with address 0x34");

  tof_sensors_ready = true;
  Serial.println("All TOF sensors initialized successfully!");
}

void setupPins() {
  pinMode(LeftIN1, OUTPUT);
  pinMode(LeftIN2, OUTPUT);
  pinMode(RightIN1, OUTPUT);
  pinMode(RightIN2, OUTPUT);
  digitalWrite(LeftIN1, LOW);
  digitalWrite(LeftIN2, LOW);
  digitalWrite(RightIN1, LOW);
  digitalWrite(RightIN2, LOW);

  pinMode(green, OUTPUT);
  pinMode(red, OUTPUT);
  pinMode(blue, OUTPUT);

  pinMode(encLeftA, INPUT);
  pinMode(encLeftB, INPUT);
  pinMode(encRightA, INPUT);
  pinMode(encRightB, INPUT);
}

void setMotorSpeed(int leftSpeed, int rightSpeed) {
  if (leftSpeed > 0) {
    analogWrite(LeftIN1, leftSpeed);
    analogWrite(LeftIN2, 0);
  } else if (leftSpeed < 0) {
    analogWrite(LeftIN1, 0);
    analogWrite(LeftIN2, -leftSpeed);
  } else {
    analogWrite(LeftIN1, 0);
    analogWrite(LeftIN2, 0);
  }
  
  if (rightSpeed > 0) {
    analogWrite(RightIN1, rightSpeed);
    analogWrite(RightIN2, 0);
  } else if (rightSpeed < 0) {
    analogWrite(RightIN1, 0);
    analogWrite(RightIN2, -rightSpeed);
  } else {
    analogWrite(RightIN1, 0);
    analogWrite(RightIN2, 0);
  }
}

void IRAM_ATTR isrEncLeft() {
  bool A = digitalRead(encLeftA);
  bool B = digitalRead(encLeftB);
  if (A == B) {
    encoderCountLeft++;
  } else {
    encoderCountLeft--;
  }
}

void IRAM_ATTR isrEncRight() {
  bool A = digitalRead(encRightA);
  bool B = digitalRead(encRightB);
  if (A == B) {
    encoderCountRight++;
  } else {
    encoderCountRight--;
  }
}

void read_tof_all() {
  static float d_avg[5];
  static long d_total[5];
  static const int numOfSamples = 1;
  static int d_array[5][numOfSamples];
  static int readIndex = 0;
  
  // Read raw values
  int d[5];
  d[0] = read_tof_distance(tof_front);
  d[1] = read_tof_distance(tof_left);
  d[2] = read_tof_distance(tof_right);
  d[3] = read_tof_distance(tof_45_LEFT);
  d[4] = read_tof_distance(tof_45_RIGHT);

  // Apply calibration offsets (adjust these based on your sensor placement)
  d[0] = d[0] - 20;  // Front sensor offset
  if (d[0] > 60) d[0] = d[0] - 10;
  d[1] = d[1] - 10;  // Left sensor offset
  d[2] = d[2] - 10;  // Right sensor offset
  d[3] = d[3] - 40;  // 45_Left sensor offset
  if (d[3] > 60) d[3] = d[3] - 10;
  // d[4] no offset for 45_Right

  // Averaging
  for (int i = 0; i < 5; i++) d_total[i] -= d_array[i][readIndex];
  for (int i = 0; i < 5; i++) d_array[i][readIndex] = d[i];
  for (int i = 0; i < 5; i++) d_total[i] += d_array[i][readIndex];
  readIndex++;
  if (readIndex >= numOfSamples) readIndex = 0;
  for (int i = 0; i < 5; i++) d_avg[i] = (float)d_total[i] / numOfSamples;
  
  xSemaphoreTake(dataMutex, portMAX_DELAY);
  for (int i = 0; i < 5; i++) dis_Reading[i] = d_avg[i];
  xSemaphoreGive(dataMutex);
}

int read_tof_distance(VL53L0X& sensor) {
  if (!tof_sensors_ready) return -1;
  uint16_t distance_mm = sensor.readRangeContinuousMillimeters();
  if (sensor.timeoutOccurred()) {
    return -1;
  }
  return distance_mm;
}

void setupCompleted() {
  digitalWrite(green, HIGH);
  delay(100);
  digitalWrite(green, LOW);
  delay(100);
  digitalWrite(green, HIGH);
  delay(100);
  digitalWrite(green, LOW);
  delay(100);
}

// Core 0 task for reading sensors
void core0(void* parameter) {
  while (true) {
    read_tof_all();
    delay(10);  // Sensor read interval
  }
}

// Fixed reset function - removed undefined variables
void reset() {
  setMotorSpeed(0, 0);
}

int applyMinSpeed(int speed, int min_effective_speed) {
  if (abs(speed) <= min_effective_speed && speed != 0) {
    speed = (speed / abs(speed)) * min_effective_speed;
  }
  return speed;
}

void LEDBlink(int pin, int times) {
  for (int i = 1; i <= times; i++) {
    digitalWrite(pin, HIGH);
    delay(100);
    digitalWrite(pin, LOW);
    delay(100);
  }
}