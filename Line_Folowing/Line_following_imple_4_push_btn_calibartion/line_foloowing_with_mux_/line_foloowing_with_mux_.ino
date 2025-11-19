/*
ESP32 Line Follower with 10 IR Sensor Array and Multiplexer
*/

// Motor pins
#define rmf 16  // IN1 (Right Motor Forward)
#define rmb 17  // IN2 (Right Motor backward)
#define lmf 18  // IN3 (left Motor Forward)
#define lmb 19  // IN4 (left Motor backward)
#define rms 23  // EnA (Right Motor Speed)
#define lms 5   // EnB (Left Motor Speed)

// Button pins
#define button1 4
#define button2 2
#define button3 15
#define button4 13

// LED pins
#define led1 12
#define led2 0   // Note: GPIO 0 - be careful with boot mode

// Multiplexer control pins
#define MUX_A 32
#define MUX_B 33
#define MUX_C 25
#define MUX_SIG 36  // Single analog input from multiplexer

// IR Sensor configuration (10 sensors through multiplexer)
#define sensorNumber 10

// Sensor thresholds - CALIBRATE THESE FOR YOUR SURFACE
int threshold[sensorNumber] = { 300, 300, 300, 300, 300, 300, 300, 300, 300, 300 };

int sensor[sensorNumber];

// Delays - adjust as needed
#define turn_delay 10
#define u_turn_delay 50
#define stop_timer 30

// Motor control parameters
int max_speed = 250;
int left_motor_speed = 180;   // Start conservative
int right_motor_speed = 180;  // Start conservative
int turn_speed = 120;

// PID control variables
int kp = 25;    // Start with lower values
int kd = 80;    // Start with lower values
float error, previous_error;
float center_point = 4.5;  // Center for sensors 0-9

// Other variables
int sensor_sum;
float calculated_pos;
int line_position;
int PID;
int turn_value = 0;
bool button1_state, button2_state, button3_state, button4_state;

void setup() {
  // Motor control pins
  pinMode(lmf, OUTPUT);
  pinMode(lmb, OUTPUT);
  pinMode(rmf, OUTPUT);
  pinMode(rmb, OUTPUT);
  pinMode(rms, OUTPUT);
  pinMode(lms, OUTPUT);

  // Button pins with internal pull-up
  pinMode(button1, INPUT_PULLUP);
  pinMode(button2, INPUT_PULLUP);
  pinMode(button3, INPUT_PULLUP);
  pinMode(button4, INPUT_PULLUP);

  // LED pins
  pinMode(led1, OUTPUT);
  pinMode(led2, OUTPUT);

  // Multiplexer control pins
  pinMode(MUX_A, OUTPUT);
  pinMode(MUX_B, OUTPUT);
  pinMode(MUX_C, OUTPUT);
  pinMode(MUX_SIG, INPUT);

  Serial.begin(115200);
  Serial.println("Line Follower Started - Calibrate sensors first!");
  
  // Initial motor stop
  motor(0, 0);
}

void loop() {
  button_status();

  // Button 1 - Start line following
  while (button1_state != 1) {
    // Blink led1 to indicate ready for line following
    for (int i = 0; i < 5; ++i) {
      digitalWrite(led1, HIGH);
      delay(100);
      digitalWrite(led1, LOW);
      delay(100);
    }
    Line_Follow();
  }

  // Button 2 - Motor test
  while (button2_state != 1) {
    for (int i = 0; i < 3; ++i) {
      digitalWrite(led1, HIGH);
      delay(500);
      digitalWrite(led1, LOW);
      delay(500);
    }
    motor(200, 200);
    delay(3000);
    motor(0, 0);
    button_status();
  }

  // Button 4 - Sensor calibration mode
  while (button4_state != 1) {
    display_analog_value();
  }

  // Button 3 - Stop mode
  while (button3_state != 1) {
    motor(0, 0);
    digitalWrite(led1, HIGH);
    button_status();
  }
}

void button_status() {
  button1_state = digitalRead(button1);
  button2_state = digitalRead(button2);
  button3_state = digitalRead(button3);
  button4_state = digitalRead(button4);
}

void read_sensor() {
  line_position = 0;
  sensor_sum = 0;

  for (byte i = 0; i < sensorNumber; i++) {
    // Set multiplexer address
    digitalWrite(MUX_A, (i >> 0) & 1);
    digitalWrite(MUX_B, (i >> 1) & 1);
    digitalWrite(MUX_C, (i >> 2) & 1);
    
    delayMicroseconds(50); // Allow mux to settle
    
    int sensor_value = analogRead(MUX_SIG);
    
    // CORRECTED SENSOR LOGIC: 
    // 1 = on line (black), 0 = off line (white)
    if (sensor_value < threshold[i]) {
      sensor[i] = 1;  // On black line
    } else {
      sensor[i] = 0;  // On white surface
    }
    
    sensor_sum += sensor[i];
    line_position += sensor[i] * i;
  }

  if (sensor_sum > 0) {
    calculated_pos = (float)line_position / sensor_sum;
  } else {
    calculated_pos = center_point; // No line detected
  }
}

void display_analog_value() {
  Serial.println("=== Sensor Calibration Mode ===");
  Serial.println("Place robot on white surface, then black line");
  Serial.println("Read values and adjust thresholds accordingly");
  Serial.println("Format: Sensor9(S1) to Sensor0(S10) | Binary");
  Serial.println("--------------------------------------------");
  
  while (1) {
    for (int i = sensorNumber-1; i >= 0; i--) {
      // Set multiplexer address
      digitalWrite(MUX_A, (i >> 0) & 1);
      digitalWrite(MUX_B, (i >> 1) & 1);
      digitalWrite(MUX_C, (i >> 2) & 1);
      delayMicroseconds(50);
      
      int sensor_value = analogRead(MUX_SIG);
      Serial.print("S");
      Serial.print(sensorNumber - i);
      Serial.print(":");
      Serial.print(sensor_value);
      Serial.print(" ");
    }
    
    Serial.print("| Binary: ");
    read_sensor();
    for (int i = sensorNumber-1; i >= 0; i--) {
      Serial.print(sensor[i]);
      Serial.print(" ");
    }
    Serial.print("| Pos: ");
    Serial.print(calculated_pos);
    Serial.println();

    // LED indicator
    digitalWrite(led1, !digitalRead(led1));
    delay(200);
    
    button_status();
    if (button4_state == 1) break;
  }
}

void motor(int left, int right) {
  // Right motor control
  if (right > 0) {
    digitalWrite(rmf, HIGH);
    digitalWrite(rmb, LOW);
  } else if (right < 0) {
    digitalWrite(rmf, LOW);
    digitalWrite(rmb, HIGH);
    right = -right;
  } else {
    digitalWrite(rmf, LOW);
    digitalWrite(rmb, LOW);
  }

  // Left motor control
  if (left > 0) {
    digitalWrite(lmf, HIGH);
    digitalWrite(lmb, LOW);
  } else if (left < 0) {
    digitalWrite(lmf, LOW);
    digitalWrite(lmb, HIGH);
    left = -left;
  } else {
    digitalWrite(lmf, LOW);
    digitalWrite(lmb, LOW);
  }

  // Limit motor speeds
  if (left > max_speed) left = max_speed;
  if (right > max_speed) right = max_speed;

  analogWrite(lms, left);
  analogWrite(rms, right);
}

void Line_Follow() {
  Serial.println("Starting Line Following...");
  
  while (1) {
    read_sensor();

    // Calculate PID
    error = center_point - calculated_pos;
    PID = error * kp + kd * (error - previous_error);
    previous_error = error;

    // Apply PID to motor speeds
    int right_motor = right_motor_speed - PID;
    int left_motor = left_motor_speed + PID;

    motor(left_motor, right_motor);

    // Turn detection (assuming sensor[0] is rightmost, sensor[9] is leftmost)
    if (sensor[9] == 1 && sensor[0] == 0) { // Left turn detected
      turn_value = 1;
    } else if (sensor[9] == 0 && sensor[0] == 1) { // Right turn detected
      turn_value = 2;
    }

    // Handle no line detected (all sensors white)
    if (sensor_sum == 0) {
      handle_no_line();
    }
    
    // Handle intersection (all sensors black)
    else if (sensor_sum == sensorNumber) {
      handle_intersection();
    }

    // Debug output (optional)
    if (Serial.available()) {
      Serial.print("Error: ");
      Serial.print(error);
      Serial.print(" | PID: ");
      Serial.print(PID);
      Serial.print(" | Motors L:");
      Serial.print(left_motor);
      Serial.print(" R:");
      Serial.print(right_motor);
      Serial.print(" | Pos: ");
      Serial.println(calculated_pos);
    }

    button_status();
    if (button1_state == 1) {
      motor(0, 0);
      Serial.println("Line Following Stopped");
      break;
    }
  }
}

void handle_no_line() {
  delay(turn_delay);
  
  if (turn_value == 1) { // Left turn
    Serial.println("Executing LEFT turn");
    motor(-turn_speed, turn_speed);
    while (sensor[4] == 0 && sensor[5] == 0) {
      read_sensor();
      delay(1);
    }
  } 
  else if (turn_value == 2) { // Right turn
    Serial.println("Executing RIGHT turn");
    motor(turn_speed, -turn_speed);
    while (sensor[4] == 0 && sensor[5] == 0) {
      read_sensor();
      delay(1);
    }
  }
  else { // U-turn or lost line
    Serial.println("Executing U-TURN");
    delay(u_turn_delay);
    motor(turn_speed, -turn_speed);
    while (sensor[4] == 0 && sensor[5] == 0) {
      read_sensor();
      delay(1);
    }
  }
  turn_value = 0;
}

void handle_intersection() {
  Serial.println("Intersection detected");
  delay(stop_timer);
  read_sensor();
  
  if (sensor_sum == sensorNumber) {
    motor(0, 0); // Stop at intersection
    Serial.println("STOPPED at intersection");
    
    // Wait until intersection is passed
    while (sensor_sum == sensorNumber) {
      read_sensor();
      delay(10);
    }
    
    // Continue straight (modify this for different intersection behaviors)
    motor(left_motor_speed, right_motor_speed);
    delay(200);
  }
}

// Motor test function
void motor_check() {
  Serial.println("Motor test: Forward");
  motor(200, 200);
  delay(2000);
  
  Serial.println("Motor test: Stop");
  motor(0, 0);
  delay(1000);
  
  Serial.println("Motor test: Reverse");
  motor(-150, -150);
  delay(2000);
  
  Serial.println("Motor test: Stop");
  motor(0, 0);
}