// ===================================================================
// COLOR SENSOR PINS
// ===================================================================
#define outPin A11  // Color sensor output
#define s0 53
#define s1 51
#define s2 49
#define s3 47

// ===================================================================
// LINE SENSOR PINS AND VARIABLES
// ===================================================================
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

// RGB LED PINS
const int redLED = 32;
const int greenLED = 30;
const int blueLED = 28;

// MOTOR PINS
const int pwmLeft = 5, LeftIN1 = 22, LeftIN2 = 23;
const int pwmRight = 6, RightIN1 = 24, RightIN2 = 25;

// MOTOR SPEED VARIABLES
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
// COLOR SENSOR VARIABLES
// ===================================================================
int redColor = 0, greenColor = 0, blueColor = 0;
String detectedColor = "";
String previousColor = "";
bool colorChanged = false;

// COLOR DETECTION STATE
bool robotStoppedForColor = false;
unsigned long colorStopStartTime = 0;
const unsigned long colorStopDuration = 3000; // Stop for 3 seconds when color detected

// BLINKING VARIABLES
unsigned long lastBlinkTime = 0;
const unsigned long blinkInterval = 500; // 500ms blink interval
bool blinkState = false;

// COLOR CHECK TIMING
unsigned long lastColorCheckTime = 0;
const unsigned long colorCheckInterval = 300; // Check color every 300ms

// ===================================================================
// SETUP FUNCTION
// ===================================================================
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
  
  // Startup sequence
  Serial.println("====================================");
  Serial.println("     ROBOT WITH COLOR DETECTION    ");
  Serial.println("====================================");
  Serial.println("Red LED: Pin 32");
  Serial.println("Green LED: Pin 30");
  Serial.println("Blue LED: Pin 28");
  Serial.println("====================================");
  
  // LED test sequence
  digitalWrite(redLED, HIGH);
  delay(200);
  digitalWrite(redLED, LOW);
  digitalWrite(greenLED, HIGH);
  delay(200);
  digitalWrite(greenLED, LOW);
  digitalWrite(blueLED, HIGH);
  delay(200);
  digitalWrite(blueLED, LOW);
  
  Serial.println("System Ready!");
  Serial.println("====================================");
}

// ===================================================================
// MAIN LOOP
// ===================================================================
void loop() {
  handleButton();
  readSerial3();
  
  if (!run) {
    setMotorSpeeds(0, 0);
    robotStoppedForColor = false;
    turnOffAllLEDs();
    delay(1);
    return;
  }
  
  // Handle blinking for detected colors
  handleLEDBlinking();
  
  // Check if robot is currently stopped due to color detection
  if (robotStoppedForColor) {
    unsigned long currentTime = millis();
    
    // Keep checking color while stopped
    readColorSensor();
    determineColor();
    
    // Print color information
    if (colorChanged) {
      Serial.println(">>> " + detectedColor + " ROBOT DETECTED! <<<");
      Serial3.println(">>> " + detectedColor + " ROBOT DETECTED! <<<");
      previousColor = detectedColor;
    }
    
    // Check if stop duration has elapsed
    if (currentTime - colorStopStartTime >= colorStopDuration) {
      robotStoppedForColor = false;
      turnOffAllLEDs();
      Serial.println(">>> Resuming line following <<<");
      Serial3.println(">>> Resuming line following <<<");
      // Reset PID values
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
    
    // Check for red, blue, or green robots
    if (detectedColor == "RED" || detectedColor == "BLUE" || detectedColor == "GREEN") {
      if (!robotStoppedForColor) {
        robotStoppedForColor = true;
        colorStopStartTime = currentMillis;
        lastBlinkTime = currentMillis; // Reset blink timer
        
        Serial.println("====================================");
        Serial.println("!!! " + detectedColor + " ROBOT DETECTED !!!");
        Serial.println("Robot stopping for " + String(colorStopDuration/1000) + " seconds");
        Serial.println("R=" + String(redColor) + " G=" + String(greenColor) + " B=" + String(blueColor));
        Serial.println("====================================");
        
        Serial3.println("====================================");
        Serial3.println("!!! " + detectedColor + " ROBOT DETECTED !!!");
        Serial3.println("Robot stopping for " + String(colorStopDuration/1000) + " seconds");
        Serial3.println("====================================");
        
        // Stop motors immediately
        setMotorSpeeds(0, 0);
        return;
      }
    }
    
    lastColorCheckTime = currentMillis;
  }
  
  // ===================================================================
  // JUNCTION DETECTION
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
  // 90 DEGREE TURN DETECTION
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
  // STANDARD PID LINE FOLLOWING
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
      data += " L=" + String(leftSpeed);
      data += " R=" + String(rightSpeed);
      data += " | Color:" + detectedColor;
      Serial3.println(data);
    }
  }
}

// ===================================================================
// COLOR SENSOR FUNCTIONS
// ===================================================================
void readColorSensor() {
  redColor = 0, greenColor = 0, blueColor = 0;
  
  int n = 1; // Reduced from 10 for faster reading
  for (int i = 0; i < n; ++i) {
    // read red component
    digitalWrite(s2, LOW);
    digitalWrite(s3, LOW);
    redColor = redColor + pulseIn(outPin, LOW);
    
    // read green component
    digitalWrite(s2, HIGH);
    digitalWrite(s3, HIGH);
    greenColor = greenColor + pulseIn(outPin, LOW);
    
    // read blue component
    digitalWrite(s2, LOW);
    digitalWrite(s3, HIGH);
    blueColor = blueColor + pulseIn(outPin, LOW);
  }
  redColor = redColor / n;
  greenColor = greenColor / n;
  blueColor = blueColor / n;
}

void determineColor() {
  // RED Detection
  if (redColor >= 3 && redColor <= 6 && greenColor >= 15 && greenColor <= 20 && blueColor >= 12 && blueColor <= 15) {
    if (greenColor > redColor * 3 && greenColor > blueColor && blueColor > redColor) {
      detectedColor = "RED";
    } else {
      detectedColor = "UNKNOWN";
    }
  }
  // BLUE Detection
  else if (redColor >= 8 && redColor <= 12 && greenColor >= 10 && greenColor <= 13 && blueColor >= 4 && blueColor <= 7) {
    if (abs(redColor - greenColor) <= 2 && blueColor < redColor && blueColor < greenColor) {
      detectedColor = "BLUE";
    } else {
      detectedColor = "UNKNOWN";
    }
  }
  // GREEN Detection
  else if (redColor >= 12 && redColor <= 30 && greenColor >= 2 && greenColor <= 6 && blueColor >= 6 && blueColor <= 20) {
    if (redColor > greenColor * 3 && blueColor > greenColor) {
      detectedColor = "GREEN";
    } else {
      detectedColor = "UNKNOWN";
    }
  }
  // BLACK Detection
  else if (redColor >= 25 && redColor <= 65 && greenColor >= 30 && greenColor <= 70 && blueColor >= 25 && blueColor <= 65) {
    if (redColor > 25 && greenColor > 25 && blueColor > 25 && 
        abs(redColor - greenColor) < 15 && abs(redColor - blueColor) < 15 && abs(greenColor - blueColor) < 15) {
      detectedColor = "BLACK";
    } else {
      detectedColor = "UNKNOWN";
    }
  }
  // WHITE Detection
  else if (redColor >= 2 && redColor <= 5 && greenColor >= 2 && greenColor <= 5 && blueColor >= 2 && blueColor <= 5) {
    if (abs(redColor - greenColor) <= 1 && abs(redColor - blueColor) <= 1 && abs(greenColor - blueColor) <= 1) {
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
// LED BLINKING FUNCTIONS
// ===================================================================
void handleLEDBlinking() {
  if (!robotStoppedForColor) {
    // Normal running - green LED steady
    if (run) {
      digitalWrite(greenLED, HIGH);
      digitalWrite(redLED, LOW);
      digitalWrite(blueLED, LOW);
    }
    return;
  }
  
  unsigned long currentMillis = millis();
  
  // Handle blinking based on detected color
  if (currentMillis - lastBlinkTime >= blinkInterval) {
    lastBlinkTime = currentMillis;
    blinkState = !blinkState;
    
    if (detectedColor == "RED") {
      // Red blinking
      digitalWrite(redLED, blinkState ? HIGH : LOW);
      digitalWrite(greenLED, LOW);
      digitalWrite(blueLED, LOW);
    } 
    else if (detectedColor == "BLUE") {
      // Blue steady (not blinking)
      digitalWrite(redLED, LOW);
      digitalWrite(greenLED, LOW);
      digitalWrite(blueLED, HIGH);
    }
    else if (detectedColor == "GREEN") {
      // Green blinking
      digitalWrite(redLED, LOW);
      digitalWrite(greenLED, blinkState ? HIGH : LOW);
      digitalWrite(blueLED, LOW);
    }
  }
}

void turnOffAllLEDs() {
  digitalWrite(redLED, LOW);
  digitalWrite(greenLED, LOW);
  digitalWrite(blueLED, LOW);
}

// ===================================================================
// LINE FOLLOWING FUNCTIONS (from your original code)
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
// HELPER FUNCTIONS (from your original code)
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
        robotStoppedForColor = false;
        
        if (run) {
          Serial3.println("Robot STARTED");
          digitalWrite(greenLED, HIGH);
        } else {
          Serial3.println("Robot STOPPED");
          turnOffAllLEDs();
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