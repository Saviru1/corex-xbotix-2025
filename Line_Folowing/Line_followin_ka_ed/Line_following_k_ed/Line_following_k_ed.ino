// Line sensor configuration
const int numSensors = 10;
const int muxS0 = 14;
const int muxS1 = 27;
const int muxS2 = 26;
const int muxS3 = 25;
const int muxSig = 36;  // Analog input pin

// Sensor positions for PID calculation
int pos09 = 100;
int pos18 = 80;
int pos27 = 60;
int pos36 = 40;
int pos45 = 20;
int pos[10] = { pos09, pos18, pos27, pos36, pos45, -pos45, -pos36, -pos27, -pos18, -pos09 };

// PID constants
float Kp = 8;  // Proportional gain
float Kd = 5;  // Derivative gain
float Ki = 0;  // Integral gain

// Motor pin definitions
const int leftPwmPin = 19;
const int leftForwardPin = 18;
const int leftBackwardPin = 5;
const int rightPwmPin = 13;
const int rightForwardPin = 12;
const int rightBackwardPin = 4;

// Motor speed variables
int maxSpeed = 220;
int minSpeed = 60;
int base_speed = 110;

float leftSpeed = 0;
float rightSpeed = 0;

// PID variables
float lastError = 0;
float integralError = 0;

// Sensor thresholds (you'll need to calibrate these)
const int whiteThresholds[10] = { 50, 50, 50, 50, 50, 50, 50, 50, 50, 50 };
const int blackThresholds[10] = { 2000, 2000, 2000, 2000, 2000, 2000, 2000, 2000, 2000, 2000 };

void setup() {
  // Initialize multiplexer pins
  pinMode(muxS0, OUTPUT);
  pinMode(muxS1, OUTPUT);
  pinMode(muxS2, OUTPUT);
  pinMode(muxS3, OUTPUT);
  
  // Initialize motor pins
  pinMode(leftPwmPin, OUTPUT);
  pinMode(leftForwardPin, OUTPUT);
  pinMode(leftBackwardPin, OUTPUT);
  pinMode(rightPwmPin, OUTPUT);
  pinMode(rightForwardPin, OUTPUT);
  pinMode(rightBackwardPin, OUTPUT);
  
  Serial.begin(115200);
}

void loop() {
  lineFollowing();
}

void lineFollowing() {
  int sensorColors[numSensors];
  
  // Read all 10 sensors
  for (int i = 0; i < numSensors; i++) {
    int sensorValue = readMux(i);
    
    // Determine if sensor sees black or white
    if (sensorValue <= (whiteThresholds[i] + blackThresholds[i]) / 2) {
      sensorColors[i] = 1;  // white
    } else {
      sensorColors[i] = 0;  // black
    }
    
    // Debug output
    if (sensorColors[i] == 1) {
      Serial.print("W ");
    } else {
      Serial.print("_ ");
    }
  }
  Serial.println();

  // Calculate line position error
  int sum = 0;
  int tempCount = 0;
  for (int i = 0; i < numSensors; i++) {
    sum += sensorColors[i] * pos[i];
    if (sensorColors[i] == 1)
      tempCount++;
  }
  
  int linePosition_error;
  if (tempCount != 0)
    linePosition_error = sum / tempCount;
  else
    linePosition_error = 0;  // No line detected

  // PID calculation
  float error = map(linePosition_error, -pos09, pos09, -(maxSpeed - base_speed), (maxSpeed - base_speed));
  integralError = constrain(integralError + error, -1000, 1000);
  float derivative = error - lastError;

  float correction = Kp * error + Kd * derivative + Ki * integralError;

  // Update motor speeds based on correction
  leftSpeed = base_speed + correction;
  rightSpeed = base_speed - correction;

  leftSpeed = constrain(leftSpeed, -maxSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);

  // Debug output
  Serial.print("Error: ");
  Serial.print(error);
  Serial.print(" Correction: ");
  Serial.print(correction);
  Serial.print(" Left: ");
  Serial.print(leftSpeed);
  Serial.print(" Right: ");
  Serial.println(rightSpeed);

  setMotorSpeeds(leftSpeed, rightSpeed);

  // Update last error
  lastError = error;

  delay(10); // Small delay for stability
}

int readMux(int channel) {
  // Set multiplexer channel
  digitalWrite(muxS0, bitRead(channel, 0));
  digitalWrite(muxS1, bitRead(channel, 1));
  digitalWrite(muxS2, bitRead(channel, 2));
  digitalWrite(muxS3, bitRead(channel, 3));
  
  delayMicroseconds(10); // Allow mux to settle
  return analogRead(muxSig);
}

void setMotorSpeeds(int left, int right) {
  // Control left motor
  int tempLeft = constrain(abs(left), minSpeed, maxSpeed);
  int tempRight = constrain(abs(right), minSpeed, maxSpeed);

  if (left > 0) {
    digitalWrite(leftForwardPin, HIGH);
    digitalWrite(leftBackwardPin, LOW);
    analogWrite(leftPwmPin, tempLeft);
  } else if (left == 0) {
    digitalWrite(leftForwardPin, LOW);
    digitalWrite(leftBackwardPin, LOW);
    analogWrite(leftPwmPin, tempLeft);
  } else {
    digitalWrite(leftForwardPin, LOW);
    digitalWrite(leftBackwardPin, HIGH);
    analogWrite(leftPwmPin, tempLeft);
  }

  // Control right motor
  if (right > 0) {
    digitalWrite(rightForwardPin, HIGH);
    digitalWrite(rightBackwardPin, LOW);
    analogWrite(rightPwmPin, tempRight);
  } else if (right == 0) {
    digitalWrite(rightForwardPin, LOW);
    digitalWrite(rightBackwardPin, LOW);
    analogWrite(rightPwmPin, tempRight);
  } else {
    digitalWrite(rightForwardPin, LOW);
    digitalWrite(rightBackwardPin, HIGH);
    analogWrite(rightPwmPin, tempRight);
  }
}