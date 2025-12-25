bool debug = 1;
const int numSensors = 10;
const int analogPins[numSensors] = { A0, A1, A2, A3, A4, A5, A6, A7, A8, A9 };

// Marginal values for white and black colors
const int whiteThresholds[10] = { 117, 95, 99, 98, 93, 94, 93, 91, 94, 137 };
const int blackThresholds[10] = { 912, 766, 832, 825, 710, 738, 720, 651, 746, 740 };
// LINE POSITION VALUES (changeable over HC12)
int pos0 = 50;
int pos1 = 40;
int pos2 = 30;
int pos3 = 20;
int pos4 = 10;

int pos[10] = { pos0, pos1, pos2, pos3, pos4, -pos4, -pos3, -pos2, -pos1, -pos0 };

// PID VALUES (changeable via HC12)
float Kp = 2, Kd = 0, Ki = 0;
int red = 33, green = 31, blue = 29;

const int pwmLeft = 5, LeftIN1 = 23, LeftIN2 = 22;
const int pwmRight = 6, RightIN1 = 25, RightIN2 = 24;

int maxSpeed = 220, minSpeed = 60, base_speed = 110;
float leftSpeed = 0, rightSpeed = 0;
float lastError = 0, intgralError = 0;
int stime;

// BUTTON CONTROL
const int buttonPin = 26;
bool run = 0;  // Start with robot stopped
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 50;
int lastButtonState = HIGH;
int buttonState = HIGH;

void MotorPinSetup() {
  pinMode(pwmLeft, OUTPUT);
  pinMode(LeftIN1, OUTPUT);
  pinMode(LeftIN2, OUTPUT);
  pinMode(pwmRight, OUTPUT);
  pinMode(RightIN1, OUTPUT);
  pinMode(RightIN2, OUTPUT);
}
void Button_LEDSetup() {
  pinMode(buttonPin, INPUT_PULLUP);  // Use internal pullup resistor
  pinMode(red, OUTPUT);
  pinMode(green, OUTPUT);
  pinMode(blue, OUTPUT);
}

// ---------------------- SETUP ----------------------

void setup() {
  MotorPinSetup();
  Button_LEDSetup();
  stime = millis();
  Serial.begin(115200);
  Serial3.begin(115200);
  delay(500);
  digitalWrite(blue, HIGH);
  delay(100);
  digitalWrite(blue, LOW);
  delay(100);
  digitalWrite(blue, HIGH);
  delay(100);
  digitalWrite(blue, LOW);
  delay(100);
}

// ---------------------- MAIN LOOP ----------------------

unsigned long lastPrintTime = 0;
const unsigned long printInterval = 100;  // Interval in milliseconds

void loop() {

  handleButton();
  readSerial3();

  if (!run) {
    setMotorSpeeds(0, 0);
    delay(1);
    return;
  }

  String data = "";
  int sensorColors[numSensors];

  // ---------------- READ SENSORS ----------------
  int tempCount = 0;
  for (int i = 0; i < numSensors; i++) {
    int sensorValue = analogRead(analogPins[i]);
    int threshold = (whiteThresholds[i] + blackThresholds[i]) / 2;

    if (sensorValue > threshold) {
      sensorColors[i] = 1;  // black
      tempCount++;
      if (debug) data += "B ";
    } else {
      sensorColors[i] = 0;  // white
      if (debug) data += "_ ";
    }
  }

  // ---------------- COUNT LEFT / RIGHT BLACKS ----------------
  int leftBlack = 0, rightBlack = 0;
  for (int i = 0; i < numSensors / 2; i++)
    if (sensorColors[i] == 1) leftBlack++;
  for (int i = numSensors / 2; i < numSensors; i++)
    if (sensorColors[i] == 1) rightBlack++;

  // ===================================================================
  // ---------------------- T-JUNCTION DETECTION ------------------------
  // PRIORITY = Straight → Left → Right
  // ===================================================================

  if (tempCount >= 7) {  // many sensors see black

    if (debug) Serial.println("T-JUNCTION DETECTED");

    // 1) CHECK STRAIGHT
    int midL = analogRead(analogPins[4]);
    int midR = analogRead(analogPins[5]);
    int midThresholdL = (whiteThresholds[4] + blackThresholds[4]) / 2;
    int midThresholdR = (whiteThresholds[5] + blackThresholds[5]) / 2;

    if (midL > midThresholdL || midR > midThresholdR) {
      if (debug) Serial.println("T-JUNCTION → going STRAIGHT");
      // Do nothing → PID will guide straight
    }

    else if (leftBlack >= rightBlack) {
      // LEFT path is stronger → turn left
      if (debug) Serial.println("T-Junction → LEFT");
      performLeftTurn();
      return;
    }

    else {
      // RIGHT path is stronger → turn right
      if (debug) Serial.println("T-Junction → RIGHT");
      performRightTurn();
      return;
    }
  }

  // ===================================================================
  // ------------------------- 90 DEGREE TURN ---------------------------
  // ===================================================================

  // HARD RIGHT TURN
  if (leftBlack <= 1 && rightBlack >= 4) {
    if (debug) Serial.println("90° RIGHT TURN DETECTED");
    performRightTurn();
    return;
  }

  // HARD LEFT TURN
  if (leftBlack >= 4 && rightBlack <= 1) {
    if (debug) Serial.println("90° LEFT TURN DETECTED");
    performLeftTurn();
    return;
  }

  // ===================================================================
  // ----------------------- STANDARD PID LINE FOLLOWING ----------------
  // ===================================================================

  int sum = 0;
  for (int i = 0; i < numSensors; i++) sum += sensorColors[i] * pos[i];

  int linePosError;
  if (tempCount > 0) linePosError = sum / tempCount;
  else linePosError = 0;  // lost line, use last known

  float error = map(linePosError, -pos0, pos0,
                    -(maxSpeed - base_speed),
                    (maxSpeed - base_speed));

  float derivative = error - lastError;
  intgralError += error;

  intgralError = constrain(intgralError,
                           -(maxSpeed - base_speed),
                           (maxSpeed - base_speed));

  float correction = Kp * error + Kd * derivative + Ki * intgralError;

  leftSpeed = base_speed - correction;
  rightSpeed = base_speed + correction;

  leftSpeed = applyMinSpeed(constrain(leftSpeed, -maxSpeed, maxSpeed), 100);
  rightSpeed = applyMinSpeed(constrain(rightSpeed, -maxSpeed, maxSpeed), 100);

  lastError = error;

  setMotorSpeeds(leftSpeed, rightSpeed);

  // ------------------ DEBUG PRINT ------------------
  if (debug) {
    data += " E=" + String(error);
    data += " I=" + String(intgralError);
    data += " D=" + String(derivative);
    data += " C=" + String(correction);
    data += " L=" + String(leftSpeed);
    data += " R=" + String(rightSpeed);

    Serial.println(data);

    unsigned long currentMillis = millis();
    if (currentMillis - lastPrintTime >= printInterval) {
      lastPrintTime = currentMillis;
      Serial3.println(data);
    }
  }
}
// ===================================================================
// ---------------------- TURN HELPER FUNCTIONS -----------------------
// ===================================================================

void performLeftTurn() {
  setMotorSpeeds(0, 0);
  delay(50);

  setMotorSpeeds(-120, +120);  // rotate left

  while (true) {
    int midL = analogRead(analogPins[4]);
    int midR = analogRead(analogPins[5]);
    if (midL > (whiteThresholds[4] + blackThresholds[4]) / 2 || midR > (whiteThresholds[5] + blackThresholds[5]) / 2)
      break;
  }

  setMotorSpeeds(0, 0);
  delay(60);
  intgralError = 0;
  lastError = 0;
}

void performRightTurn() {
  setMotorSpeeds(0, 0);
  delay(50);

  setMotorSpeeds(+120, -120);  // rotate right

  while (true) {
    int midL = analogRead(analogPins[4]);
    int midR = analogRead(analogPins[5]);
    if (midL > (whiteThresholds[4] + blackThresholds[4]) / 2 || midR > (whiteThresholds[5] + blackThresholds[5]) / 2)
      break;
  }

  setMotorSpeeds(0, 0);
  delay(60);
  intgralError = 0;
  lastError = 0;
}

void readSerial3() {
  static String input = "";

  while (Serial3.available()) {
    char c = Serial3.read();

    if (c == '\n') {
      input.trim();

      // ---------------- PID PARAMETERS ----------------
      if (input.startsWith("kp:")) Kp = input.substring(3).toFloat();
      else if (input.startsWith("kd:")) Kd = input.substring(3).toFloat();
      else if (input.startsWith("ki:")) Ki = input.substring(3).toFloat();

      // ---------------- POSITION PARAMETERS ----------------
      else if (input.startsWith("p0:")) pos0 = input.substring(3).toInt();
      else if (input.startsWith("p1:")) pos1 = input.substring(3).toInt();
      else if (input.startsWith("p2:")) pos2 = input.substring(3).toInt();
      else if (input.startsWith("p3:")) pos3 = input.substring(3).toInt();
      else if (input.startsWith("p4:")) pos4 = input.substring(3).toInt();

      // ---------------- GET ALL VALUES (SINGLE STRING OUTPUT) ----------------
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

      // ---------------- UPDATE pos[] ALWAYS ----------------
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

      // Print update info EXCEPT for getall
      if (input != "getall") {
        Serial3.print("Updated: ");
        Serial3.println(input);
      }

      input = "";  // clear buffer
    } else {
      input += c;
    }
  }
}

int applyMinSpeed(int speed, int min_effective_speed) {
  if (abs(speed) <= min_effective_speed) {
    speed = (speed / abs(speed)) * min_effective_speed;  // preserve direction
  }
  return speed;
}
void handleButton() {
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
void setMotorSpeeds(int left, int right) {
  int tempLeft = constrain(abs(left), minSpeed, maxSpeed);
  int tempRight = constrain(abs(right), minSpeed, maxSpeed);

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
  analogWrite(pwmLeft, tempLeft);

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
  analogWrite(pwmRight, tempRight);
}