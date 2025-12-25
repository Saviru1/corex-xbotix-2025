// ===================================================================
//                    SIMPLE MOTOR TEST CODE
// ===================================================================

// Motor pins
const int pwmLeft = 5, LeftIN1 = 23, LeftIN2 = 22;
const int pwmRight = 6, RightIN1 = 25, RightIN2 = 24;

// LED pins
const int red = 32, green = 30, blue = 28;

// Button pin
const int buttonPin = 26;

// Test speeds
const int testSpeed = 150;
const int slowSpeed = 80;

// ===================================================================
//                          SETUP
// ===================================================================

void setup() {
  // Setup motor pins
  pinMode(pwmLeft, OUTPUT);
  pinMode(LeftIN1, OUTPUT);
  pinMode(LeftIN2, OUTPUT);
  pinMode(pwmRight, OUTPUT);
  pinMode(RightIN1, OUTPUT);
  pinMode(RightIN2, OUTPUT);
  
  // Setup button and LEDs
  pinMode(buttonPin, INPUT_PULLUP);
  pinMode(red, OUTPUT);
  pinMode(green, OUTPUT);
  pinMode(blue, OUTPUT);
  
  // Start serial
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n\n=== MOTOR TEST PROGRAM ===");
  Serial.println("Commands:");
  Serial.println("1 - Test BOTH motors forward");
  Serial.println("2 - Test BOTH motors backward");
  Serial.println("3 - Test LEFT motor only");
  Serial.println("4 - Test RIGHT motor only");
  Serial.println("5 - Test turning LEFT");
  Serial.println("6 - Test turning RIGHT");
  Serial.println("7 - Stop all motors");
  Serial.println("8 - Run automatic test sequence");
  Serial.println("s - Show pin connections");
  Serial.println("==============================");
  
  // Turn all LEDs on to show power
  digitalWrite(red, HIGH);
  digitalWrite(green, HIGH);
  digitalWrite(blue, HIGH);
  delay(1000);
  digitalWrite(red, LOW);
  digitalWrite(green, LOW);
  digitalWrite(blue, LOW);
  
  // Stop all motors initially
  stopMotors();
}

// ===================================================================
//                          MOTOR FUNCTIONS
// ===================================================================

void setMotorSpeeds(int left, int right) {
  // LEFT MOTOR
  if (left > 0) {
    digitalWrite(LeftIN1, HIGH);
    digitalWrite(LeftIN2, LOW);
    Serial.print("LEFT motor FORWARD at speed: ");
    Serial.println(abs(left));
  } else if (left == 0) {
    digitalWrite(LeftIN1, LOW);
    digitalWrite(LeftIN2, LOW);
    Serial.println("LEFT motor STOPPED");
  } else {
    digitalWrite(LeftIN1, LOW);
    digitalWrite(LeftIN2, HIGH);
    Serial.print("LEFT motor BACKWARD at speed: ");
    Serial.println(abs(left));
  }
  analogWrite(pwmLeft, abs(left));

  // RIGHT MOTOR
  if (right > 0) {
    digitalWrite(RightIN1, HIGH);
    digitalWrite(RightIN2, LOW);
    Serial.print("RIGHT motor FORWARD at speed: ");
    Serial.println(abs(right));
  } else if (right == 0) {
    digitalWrite(RightIN1, LOW);
    digitalWrite(RightIN2, LOW);
    Serial.println("RIGHT motor STOPPED");
  } else {
    digitalWrite(RightIN1, LOW);
    digitalWrite(RightIN2, HIGH);
    Serial.print("RIGHT motor BACKWARD at speed: ");
    Serial.println(abs(right));
  }
  analogWrite(pwmRight, abs(right));
  
  Serial.println("--------------------------");
}

void stopMotors() {
  setMotorSpeeds(0, 0);
}

// ===================================================================
//                          TEST FUNCTIONS
// ===================================================================

void testBothForward() {
  Serial.println("\n>>> TEST: BOTH motors FORWARD");
  digitalWrite(green, HIGH);
  setMotorSpeeds(testSpeed, testSpeed);
  delay(2000);
  stopMotors();
  digitalWrite(green, LOW);
  delay(500);
}

void testBothBackward() {
  Serial.println("\n>>> TEST: BOTH motors BACKWARD");
  digitalWrite(red, HIGH);
  setMotorSpeeds(-testSpeed, -testSpeed);
  delay(2000);
  stopMotors();
  digitalWrite(red, LOW);
  delay(500);
}

void testLeftMotor() {
  Serial.println("\n>>> TEST: LEFT motor only");
  digitalWrite(blue, HIGH);
  
  Serial.println("LEFT motor forward...");
  setMotorSpeeds(testSpeed, 0);
  delay(2000);
  
  Serial.println("LEFT motor backward...");
  setMotorSpeeds(-testSpeed, 0);
  delay(2000);
  
  stopMotors();
  digitalWrite(blue, LOW);
  delay(500);
}

void testRightMotor() {
  Serial.println("\n>>> TEST: RIGHT motor only");
  digitalWrite(blue, HIGH);
  
  Serial.println("RIGHT motor forward...");
  setMotorSpeeds(0, testSpeed);
  delay(2000);
  
  Serial.println("RIGHT motor backward...");
  setMotorSpeeds(0, -testSpeed);
  delay(2000);
  
  stopMotors();
  digitalWrite(blue, LOW);
  delay(500);
}

void testTurnLeft() {
  Serial.println("\n>>> TEST: Turning LEFT");
  digitalWrite(green, HIGH);
  // Left wheel backward, right wheel forward = turn left
  setMotorSpeeds(-testSpeed, testSpeed);
  delay(2000);
  stopMotors();
  digitalWrite(green, LOW);
  delay(500);
}

void testTurnRight() {
  Serial.println("\n>>> TEST: Turning RIGHT");
  digitalWrite(red, HIGH);
  // Left wheel forward, right wheel backward = turn right
  setMotorSpeeds(testSpeed, -testSpeed);
  delay(2000);
  stopMotors();
  digitalWrite(red, LOW);
  delay(500);
}

void runAutoTestSequence() {
  Serial.println("\n\n=== STARTING AUTOMATIC TEST SEQUENCE ===");
  
  // 1. Both forward
  Serial.println("1. Both motors FORWARD (2 seconds)");
  digitalWrite(green, HIGH);
  setMotorSpeeds(slowSpeed, slowSpeed);
  delay(2000);
  digitalWrite(green, LOW);
  
  // 2. Both backward
  Serial.println("2. Both motors BACKWARD (2 seconds)");
  digitalWrite(red, HIGH);
  setMotorSpeeds(-slowSpeed, -slowSpeed);
  delay(2000);
  digitalWrite(red, LOW);
  
  // 3. Left only
  Serial.println("3. LEFT motor only (1 second each direction)");
  digitalWrite(blue, HIGH);
  setMotorSpeeds(slowSpeed, 0); delay(1000);
  setMotorSpeeds(-slowSpeed, 0); delay(1000);
  digitalWrite(blue, LOW);
  
  // 4. Right only
  Serial.println("4. RIGHT motor only (1 second each direction)");
  digitalWrite(blue, HIGH);
  setMotorSpeeds(0, slowSpeed); delay(1000);
  setMotorSpeeds(0, -slowSpeed); delay(1000);
  digitalWrite(blue, LOW);
  
  // 5. Turn left
  Serial.println("5. Turning LEFT (1.5 seconds)");
  digitalWrite(green, HIGH);
  setMotorSpeeds(-slowSpeed, slowSpeed);
  delay(1500);
  digitalWrite(green, LOW);
  
  // 6. Turn right
  Serial.println("6. Turning RIGHT (1.5 seconds)");
  digitalWrite(red, HIGH);
  setMotorSpeeds(slowSpeed, -slowSpeed);
  delay(1500);
  digitalWrite(red, LOW);
  
  // 7. Stop
  Serial.println("7. STOPPING all motors");
  stopMotors();
  
  // Final blink
  for(int i = 0; i < 3; i++) {
    digitalWrite(green, HIGH);
    digitalWrite(red, HIGH);
    delay(200);
    digitalWrite(green, LOW);
    digitalWrite(red, LOW);
    delay(200);
  }
  
  Serial.println("=== TEST SEQUENCE COMPLETE ===");
}

void showPinConnections() {
  Serial.println("\n=== PIN CONNECTIONS ===");
  Serial.println("LEFT MOTOR:");
  Serial.print("  PWM: pin ");
  Serial.println(pwmLeft);
  Serial.print("  IN1: pin ");
  Serial.println(LeftIN1);
  Serial.print("  IN2: pin ");
  Serial.println(LeftIN2);
  Serial.println("");
  Serial.println("RIGHT MOTOR:");
  Serial.print("  PWM: pin ");
  Serial.println(pwmRight);
  Serial.print("  IN1: pin ");
  Serial.println(RightIN1);
  Serial.print("  IN2: pin ");
  Serial.println(RightIN2);
  Serial.println("");
  Serial.println("LEDs:");
  Serial.print("  RED: pin ");
  Serial.println(red);
  Serial.print("  GREEN: pin ");
  Serial.println(green);
  Serial.print("  BLUE: pin ");
  Serial.println(blue);
  Serial.println("======================");
}

// ===================================================================
//                          MAIN LOOP
// ===================================================================

void loop() {
  // Check for serial commands
  if (Serial.available()) {
    char command = Serial.read();
    
    switch(command) {
      case '1':
        testBothForward();
        break;
      case '2':
        testBothBackward();
        break;
      case '3':
        testLeftMotor();
        break;
      case '4':
        testRightMotor();
        break;
      case '5':
        testTurnLeft();
        break;
      case '6':
        testTurnRight();
        break;
      case '7':
        Serial.println("\n>>> STOPPING all motors");
        stopMotors();
        break;
      case '8':
        runAutoTestSequence();
        break;
      case 's':
        showPinConnections();
        break;
      case '\n':
      case '\r':
        // Ignore newlines
        break;
      default:
        Serial.println("\nInvalid command!");
        Serial.println("Valid: 1-8, s (for help)");
        break;
    }
  }
  
  // Check button for manual test
  static bool lastButtonState = HIGH;
  static unsigned long lastDebounceTime = 0;
  bool currentState = digitalRead(buttonPin);
  
  if (currentState != lastButtonState) {
    lastDebounceTime = millis();
  }
  
  if ((millis() - lastDebounceTime) > 50) {
    if (currentState == LOW && lastButtonState == HIGH) {
      Serial.println("\nButton pressed! Running quick test...");
      digitalWrite(green, HIGH);
      digitalWrite(red, HIGH);
      setMotorSpeeds(100, 100);
      delay(1000);
      stopMotors();
      digitalWrite(green, LOW);
      digitalWrite(red, LOW);
    }
  }
  
  lastButtonState = currentState;
}