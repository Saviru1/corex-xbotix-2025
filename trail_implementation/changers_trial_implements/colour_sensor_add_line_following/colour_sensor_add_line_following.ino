// Color Sensor Pins (Updated for Mega)
#define outPin A11  // Analog pin A11
#define s0 53
#define s1 51
#define s2 49
#define s3 47

// Motor pins
const int pwmLeft = 5, LeftIN1 = 22, LeftIN2 = 23;
const int pwmRight = 6, RightIN1 = 24, RightIN2 = 25;

// LED pins
int redLED = 32, greenLED = 30, blueLED = 28;

// Button pin
const int buttonPin = 26;

// Line sensors
bool debug = 1;
const int numSensors = 10;
const int analogPins[numSensors] = { A0, A1, A2, A3, A4, A5, A6, A7, A8, A9 };

// Marginal values for white and black colors
const int whiteThresholds[10] = { 62, 59, 55, 56, 57, 57, 61, 62, 59, 205 };
const int blackThresholds[10] = { 846, 807, 737, 780, 791, 772, 854, 832, 810, 860 };

// GLOBAL SENSOR VARIABLES
int sensorValues[numSensors] = { 0 };
int sensorColors[numSensors] = { 0 };
int totalBlackSensors = 0;
int leftBlackSensors = 0;
int rightBlackSensors = 0;

// LINE POSITION VALUES
int pos0 = 60;
int pos1 = 50;
int pos2 = 45;
int pos3 = 40;
int pos4 = 35;
int pos[10] = { pos0, pos1, pos2, pos3, pos4, -pos4, -pos3, -pos2, -pos1, -pos0 };

// PID VALUES
float Kp = 5, Kd = 2, Ki = 0;

// Motor speed variables
int maxSpeed = 220, base_speed = 130;
int min_effective_speed = 110;
float leftSpeed = 0, rightSpeed = 0;
float lastError = 0, intgralError = 0;

// TURN PARAMETERS
const int turnSpeed = 250;
const unsigned long turnTimeout = 3000;

// Button and robot state
bool run = 0;
bool robotStoppedForColor = false;
unsigned long colorStopStartTime = 0;
const unsigned long colorStopDuration = 2000; // Stop for 2 seconds when color detected

// Color Sensor Variables
int redColor, grnColor, bluColor;
String detectedColor = "";
String previousColor = "";
bool colorChanged = false;

// Color detection flags
bool checkForColor = false;
const int colorCheckInterval = 500; // Check color every 500ms during normal operation
unsigned long lastColorCheckTime = 0;

void setup() {
  Serial.begin(115200);
  Serial3.begin(115200);
  
  // Initialize color sensor pins
  pinMode(s0, OUTPUT);
  pinMode(s1, OUTPUT);
  pinMode(s2, OUTPUT);
  pinMode(s3, OUTPUT);
  pinMode(outPin, INPUT);
  
  // Setting frequency scaling to 100%
  digitalWrite(s0, HIGH);
  digitalWrite(s1, HIGH);
  
  // Initialize motor pins
  pinMode(pwmLeft, OUTPUT);
  pinMode(LeftIN1, OUTPUT);
  pinMode(LeftIN2, OUTPUT);
  pinMode(pwmRight, OUTPUT);
  pinMode(RightIN1, OUTPUT);
  pinMode(RightIN2, OUTPUT);
  
  // Initialize button and LED pins
  pinMode(buttonPin, INPUT_PULLUP);
  pinMode(redLED, OUTPUT);
  pinMode(greenLED, OUTPUT);
  pinMode(blueLED, OUTPUT);
  
  // Startup blink sequence
  digitalWrite(blueLED, HIGH);
  delay(100);
  digitalWrite(blueLED, LOW);
  delay(100);
  digitalWrite(blueLED, HIGH);
  delay(100);
  digitalWrite(blueLED, LOW);
  delay(100);
  
  Serial.println("====================================");
  Serial.println("     ROBOT WITH COLOR DETECTION");
  Serial.println("====================================");
  Serial.println("Ready...");
  Serial.println("====================================");
}

void loop() {
  handleButton();
  readSerial3();
  
  // Check if robot is running
  if (!run) {
    setMotorSpeeds(0, 0);
    robotStoppedForColor = false; // Reset color stop flag
    delay(1);
    return;
  }
  
  // Check if robot is currently stopped due to color detection
  if (robotStoppedForColor) {
    unsigned long currentTime = millis();
    
    // Keep checking color while stopped
    readColorSensor();
    determineColor();
    
    // Print color information while stopped
    if (colorChanged) {
      Serial.println(">>> Robot stopped! Color detected: " + detectedColor + " <<<");
      Serial3.println(">>> Robot stopped! Color detected: " + detectedColor + " <<<");
      previousColor = detectedColor;
    }
    
    // Check if stop duration has elapsed
    if (currentTime - colorStopStartTime >= colorStopDuration) {
      robotStoppedForColor = false;
      Serial.println(">>> Resuming movement <<<");
      Serial3.println(">>> Resuming movement <<<");
      // Reset PID values when resuming
      lastError = 0;
      intgralError = 0;
    } else {
      // Keep motors stopped
      setMotorSpeeds(0, 0);
      return;
    }
  }
  
  // Normal line following operation
  readAllSensors();
  
  // Check for color at regular intervals during movement
  unsigned long currentMillis = millis();
  if (currentMillis - lastColorCheckTime >= colorCheckInterval) {
    readColorSensor();
    determineColor();
    
    // Check for red or blue robots
    if (detectedColor == "RED" || detectedColor == "BLUE") {
      if (!robotStoppedForColor) {
        robotStoppedForColor = true;
        colorStopStartTime = currentMillis;
        Serial.println("====================================");
        Serial.println("!!! ROBOT DETECTED !!!");
        Serial.println("Color: " + detectedColor);
        Serial.println("Robot stopping for " + String(colorStopDuration/1000) + " seconds");
        Serial.println("====================================");
        
        Serial3.println("====================================");
        Serial3.println("!!! ROBOT DETECTED !!!");
        Serial3.println("Color: " + detectedColor);
        Serial3.println("Robot stopping for " + String(colorStopDuration/1000) + " seconds");
        Serial3.println("====================================");
        
        // Set LED based on detected color
        if (detectedColor == "RED") {
          digitalWrite(redLED, HIGH);
          digitalWrite(greenLED, LOW);
          digitalWrite(blueLED, LOW);
        } else if (detectedColor == "BLUE") {
          digitalWrite(redLED, LOW);
          digitalWrite(greenLED, LOW);
          digitalWrite(blueLED, HIGH);
        }
        
        // Stop motors immediately
        setMotorSpeeds(0, 0);
        return;
      }
    } else {
      // Turn off color LEDs when no robot detected
      digitalWrite(redLED, LOW);
      digitalWrite(blueLED, LOW);
    }
    
    lastColorCheckTime = currentMillis;
  }
  
  // ===================================================================
  // ---------------------- JUNCTION DETECTION ------------------------
  // ===================================================================
  
  if (totalBlackSensors >= 7) {
    if (debug) Serial3.println("JUNCTION DETECTED");
    printArray();
    setMotorSpeeds(150, 150);
    delay(300);
    readAllSensors();
    printArray();
    if (totalBlackSensors == 0) {
      if (debug) Serial3.println("T-JUNCTION DETECTED");
      digitalWrite(greenLED, HIGH);
      performLeftTurn();
      digitalWrite(greenLED, LOW);
    } else {
      if (debug) Serial3.println("4-way-JUNCTION DETECTED");
      digitalWrite(redLED, HIGH);
      delay(100);
      digitalWrite(redLED, LOW);
      return;
    }
  }
  
  // ===================================================================
  // ------------------------- 90 DEGREE TURN ---------------------------
  // ===================================================================
  
  if (leftBlackSensors <= 1 && rightBlackSensors >= 4) {
    if (debug) Serial3.println("90° RIGHT TURN DETECTED");
    performRightTurn();
    return;
  }
  
  if (leftBlackSensors >= 4 && rightBlackSensors <= 1) {
    if (debug) Serial3.println("90° LEFT TURN DETECTED");
    performLeftTurn();
    return;
  }
  
  // ===================================================================
  // ----------------------- STANDARD PID LINE FOLLOWING ----------------
  // ===================================================================
  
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
  
  intgralError = constrain(intgralError,
                           -(maxSpeed - base_speed),
                           (maxSpeed - base_speed));
  
  float correction = Kp * error + Kd * derivative + Ki * intgralError;
  
  leftSpeed = base_speed - 5 + correction;
  rightSpeed = base_speed - correction;
  
  leftSpeed = applyMinSpeed(constrain(leftSpeed, -maxSpeed, maxSpeed), min_effective_speed);
  rightSpeed = applyMinSpeed(constrain(rightSpeed, -maxSpeed, maxSpeed), min_effective_speed);
  
  lastError = error;
  
  setMotorSpeeds(leftSpeed, rightSpeed);
  
  // Debug printing
  if (debug) {
    static unsigned long lastPrintTime = 0;
    if (currentMillis - lastPrintTime >= 10) {
      lastPrintTime = currentMillis;
      String data = "";
      for (int i = numSensors - 1; i > -1; i--) {
        data += (sensorColors[i] == 1) ? "B " : "_ ";
      }
      data += " E=" + String(error);
      data += " C=" + String(correction);
      data += " L=" + String(leftSpeed);
      data += " R=" + String(rightSpeed);
      data += " | Color:" + detectedColor;
      Serial3.println(data);
    }
  }
}

// ===================================================================
// ---------------------- COLOR SENSOR FUNCTIONS ----------------------
// ===================================================================

void readColorSensor() {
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

void determineColor() {
  // RED Detection
  if (redColor >= 3 && redColor <= 6 && grnColor >= 15 && grnColor <= 20 && bluColor >= 12 && bluColor <= 15) {
    if (grnColor > redColor * 3 && grnColor > bluColor && bluColor > redColor) {
      detectedColor = "RED";
    } else {
      detectedColor = "UNKNOWN";
    }
  }
  // BLUE Detection
  else if (redColor >= 8 && redColor <= 12 && grnColor >= 10 && grnColor <= 13 && bluColor >= 4 && bluColor <= 7) {
    if (abs(redColor - grnColor) <= 2 && bluColor < redColor && bluColor < grnColor) {
      detectedColor = "BLUE";
    } else {
      detectedColor = "UNKNOWN";
    }
  }
  // GREEN Detection
  else if (redColor >= 12 && redColor <= 30 && grnColor >= 2 && grnColor <= 6 && bluColor >= 6 && bluColor <= 20) {
    if (redColor > grnColor * 3 && bluColor > grnColor) {
      detectedColor = "GREEN";
    } else {
      detectedColor = "UNKNOWN";
    }
  }
  // BLACK Detection
  else if (redColor >= 25 && redColor <= 65 && grnColor >= 30 && grnColor <= 70 && bluColor >= 25 && bluColor <= 65) {
    if (redColor > 25 && grnColor > 25 && bluColor > 25 && 
        abs(redColor - grnColor) < 15 && abs(redColor - bluColor) < 15 && abs(grnColor - bluColor) < 15) {
      detectedColor = "BLACK";
    } else {
      detectedColor = "UNKNOWN";
    }
  }
  // WHITE Detection
  else if (redColor >= 2 && redColor <= 5 && grnColor >= 2 && grnColor <= 5 && bluColor >= 2 && bluColor <= 5) {
    if (abs(redColor - grnColor) <= 1 && abs(redColor - bluColor) <= 1 && abs(grnColor - bluColor) <= 1) {
      detectedColor = "WHITE";
    } else {
      detectedColor = "UNKNOWN";
    }
  }
  else {
    detectedColor = "UNKNOWN";
  }
  
  // Check if color changed
  colorChanged = (detectedColor != previousColor);
}

// ===================================================================
// ---------------------- LINE FOLLOWING FUNCTIONS --------------------
// ===================================================================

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

void printArray() {
  if (debug) {
    for (int i = numSensors - 1; i > -1; i--) {
      Serial3.print((sensorColors[i] == 1) ? "B " : "_ ");
    }
    Serial3.println();
  }
}

void performLeftTurn() {
  if (debug) Serial3.println("Starting LEFT turn...");
  setMotorSpeeds(0, 0);
  delay(100);
  
  unsigned long turnStartTime = millis();
  bool lineFound = false;
  setMotorSpeeds(-turnSpeed, turnSpeed);
  
  while (millis() - turnStartTime < turnTimeout) {
    readAllSensors();
    if (rightBlackSensors >= 2 && leftBlackSensors <= 1) {
      lineFound = true;
      break;
    }
    delay(10);
  }
  
  if (!lineFound) {
    delay(200);
  }
  
  fineTuneAlignment();
  setMotorSpeeds(0, 0);
  delay(100);
  intgralError = 0;
  lastError = 0;
}

void performRightTurn() {
  if (debug) Serial3.println("Starting RIGHT turn...");
  setMotorSpeeds(0, 0);
  delay(100);
  
  unsigned long turnStartTime = millis();
  bool lineFound = false;
  setMotorSpeeds(turnSpeed, -turnSpeed);
  
  while (millis() - turnStartTime < turnTimeout) {
    readAllSensors();
    if (leftBlackSensors >= 2 && rightBlackSensors <= 1) {
      lineFound = true;
      break;
    }
    delay(10);
  }
  
  if (!lineFound) {
    delay(200);
  }
  
  fineTuneAlignment();
  setMotorSpeeds(0, 0);
  delay(100);
  intgralError = 0;
  lastError = 0;
}

void fineTuneAlignment() {
  setMotorSpeeds(80, 80);
  delay(150);
  setMotorSpeeds(0, 0);
  delay(50);
}

// ===================================================================
// ---------------------- HELPER FUNCTIONS ----------------------------
// ===================================================================

void readSerial3() {
  static String input = "";
  
  while (Serial3.available()) {
    char c = Serial3.read();
    
    if (c == '\n') {
      input.trim();
      
      if (input.startsWith("kp:")) Kp = input.substring(3).toFloat();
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
      
      if (input != "getall") {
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
  if (abs(speed) <= min_effective_speed) {
    speed = (speed / abs(speed)) * min_effective_speed;
  }
  return speed;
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
        robotStoppedForColor = false; // Reset color stop when button is pressed
        
        if (run) {
          Serial3.println("Robot STARTED");
          // Turn on green LED when running
          digitalWrite(greenLED, HIGH);
        } else {
          Serial3.println("Robot STOPPED");
          // Turn off all LEDs when stopped
          digitalWrite(greenLED, LOW);
          digitalWrite(redLED, LOW);
          digitalWrite(blueLED, LOW);
          lastError = 0;
          intgralError = 0;
        }
      }
    }
  }
  
  lastButtonState = reading;
}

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