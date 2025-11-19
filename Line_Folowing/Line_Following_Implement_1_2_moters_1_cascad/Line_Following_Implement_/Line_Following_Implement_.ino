/*
Modified for ESP32 with 10 IR Sensor Array - No D12, D21, D22 pins used
*/

//Motor pins
#define rmf 16  //IN1 (Right Motor Forward)
#define rmb 17  //IN2 (Right Motor backward)
#define lmf 18  //IN3 (left Motor Forward)
#define lmb 19  //IN4 (left Motor backward)
//EnA and EnB (Changed from D21, D22)
#define rms 23  //EnA (Right Motor Speed) - Changed from 21
#define lms 5   //EnB (Left Motor Speed) - Changed from 22

//Defines button pins connected to ESP32
#define button1 4
#define button2 2
#define button3 15
#define button4 13

//Defines LED pins connected to ESP32
#define led1 12  // Now available since motor pins moved
#define led2 0   // Changed to GPIO 0 (be careful with boot mode)

// IR Sensor Pins (10 sensors)
#define sensorNumber 10
int sensorPins[sensorNumber] = {36, 39, 34, 35, 32, 33, 25, 26, 27, 14}; // Right to left

int sensor[sensorNumber];

//threshold need to be adjusted according to analog value in black surface (maximum) and white surface (minimum).
//calculate threshold = (max analog value + min analog value) / 2.
int threshold[sensorNumber] = { 300, 300, 300, 300, 300, 300, 300, 300, 300, 300 };

//Necesssary Delays need to be adjusted
#define turn_delay 10    //increase if the robot turns too early. and reduce if the it goes too far from the line before turn
#define u_turn_delay 50  //increase if the robot turns too early. and reduce if the it goes too far from the line before turn
#define stop_timer 30    //reduce if the robot doesn't stop in stop section. this value always should be more than 20

//Necessary Variables
int max_speed = 250;          //adjustable
int left_motor_speed = 200;   //adjustable. left_motor_speed and right_motor_speed should be same
int right_motor_speed = 200;  //adjustable
int turn_speed = 150;         //adjustable from 80-120
int sensor_sum;
float calculated_pos;
int line_position; // ADDED THIS MISSING VARIABLE DECLARATION

int kp = 70;  //need to be adjusted.
int kd = 1000;  //need to be adjusted

int PID;
int turn_value = 0;
float error, previous_error;
float center_point = 5.5; // Changed center point for 10 sensors (0-9 = center at 4.5)
bool button1_state, button2_state, button3_state, button4_state;

void setup() {
  // Motor control pins
  pinMode(lmf, OUTPUT);
  pinMode(lmb, OUTPUT);
  pinMode(rmf, OUTPUT);
  pinMode(rmb, OUTPUT);

  // Motor speed pins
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
  
  // Note: GPIO 0 may affect boot mode if pulled low during startup
  // Make sure LED2 is not connected during upload
  
  // Sensor pins are analog by default, no need to set mode
  
  Serial.begin(115200); // ESP32 typically uses 115200 baud rate
}

void loop() {
  button_status();  //reading the status of push button

  //when button 1 will be pressed then the robot will start to follow lines.
  while (button1_state != 1) {
    //blink led1
    for (int i = 0; i < 5; ++i) {
      digitalWrite(led1, HIGH);
      delay(100);
      digitalWrite(led1, LOW);
      delay(100);
    }
    Line_Follow();  //line follow using pid
  }

  //when push button 2 is pressed.
  //to check if the both motor are running in the same speed or not.
  while (button2_state != 1) {
    for (int i = 0; i < 3; ++i) {
      digitalWrite(led1, HIGH);
      delay(500);
      digitalWrite(led1, LOW);
      delay(500);
    }
    motor(250, 250);
    delay(3000);
    motor(0, 0);
    button_status();
  }

  while (button4_state != 1) {
    (button3_state = digitalRead(button3) != 1) ? button3_state = 0, button4_state = 1 : button4_state = 0;
    display_analog_value();
  }

  //stop mode if button 3 is pressed
  while (button3_state != 1) {
    motor(0, 0);
    digitalWrite(led1, HIGH);
    button_status();
  }
}

//reading the status of push button and saving the state.
void button_status() {
  button1_state = digitalRead(button1);
  button2_state = digitalRead(button2);
  button3_state = digitalRead(button3);
  button4_state = digitalRead(button4);
}

//*************************pid sensor reading****************************************
void read_sensor() {
  line_position = 0;
  sensor_sum = 0;

  for (byte i = 0; i < sensorNumber; i++) {
    sensor[i] = analogRead(sensorPins[i]);
    if (sensor[i] > threshold[i]) sensor[i] = 1;  //if your sensor gives highest (>900) analog value in white then replace it with 0
    else sensor[i] = 0;                           //if your sensor gives lowest analog value (50-100) in black then replace it with 1
    //Example:
    //if (sensor[i] > threshold[i]) sensor[i] = 0; //uncomment these lines if needed
    //else sensor[i] = 1;                         //and comment the above two lines
  }

  // Calculate sensor sum and weighted position
  for (byte i = 0; i < sensorNumber; i++) {
    sensor_sum += sensor[i];
    line_position += sensor[i] * i; // Weight by position (0 to 9)
  }
  
  if (sensor_sum) calculated_pos = (float)line_position / sensor_sum;
}

//***********************Display Analog Value in Serial Monitor******************
void display_analog_value() {
  while (1) {
    for (int i = sensorNumber-1; i >= 0; i--) {
      sensor[i] = analogRead(sensorPins[i]);
      Serial.print(String(sensor[i]) + " ");
    }
    Serial.println();

    digitalWrite(led1, LOW);
    digitalWrite(led2, HIGH);
    delay(50);
    digitalWrite(led2, LOW);
    delay(50);
    
    // Check if we should exit
    button_status();
    if (button4_state == 1) break;
  }
}

//****************************Digital Value in Serial Monitor*******************************
void digital_reading() {
  while (1) {
    read_sensor();
    for (int i = sensorNumber-1; i >= 0; i--)
      Serial.print(String(sensor[i]) + " ");

    digitalWrite(led1, LOW);
    digitalWrite(led2, HIGH);
    delay(50);
    digitalWrite(led2, LOW);
    delay(50);
  }
}

//*******************************motor control function**************************************
void motor(int left, int right) {
  if (right > 0) {
    digitalWrite(rmf, HIGH);
    digitalWrite(rmb, LOW);
  } else {
    right = -(right);
    digitalWrite(rmf, LOW);
    digitalWrite(rmb, HIGH);
  }
  if (left > 0) {
    digitalWrite(lmf, HIGH);
    digitalWrite(lmb, LOW);
  } else {
    left = -(left);
    digitalWrite(lmf, LOW);
    digitalWrite(lmb, HIGH);
  }

  if (left > max_speed) left = max_speed;
  if (right > max_speed) right = max_speed;

  analogWrite(lms, left);
  analogWrite(rms, right);
}

//***********************************Motor Check Function************************************
void motor_check() {
  motor(250, 250);
  delay(3000);
  motor(0, 0);
}

//****************************PID_LINE_FOLLOW function****************************************
void Line_Follow() {
  while (1) {
    read_sensor();

    error = center_point - calculated_pos;
    PID = error * kp + kd * (error - previous_error);
    previous_error = error;

    int right_motor = right_motor_speed - PID;
    int left_motor = left_motor_speed + PID;

    motor(left_motor, right_motor);  //Straight LINE

    // Left Turn Detection (leftmost sensor activated)
    if (sensor[sensorNumber-1] == 1 && sensor[0] == 0) turn_value = 1;

    // Right Turn Detection (rightmost sensor activated)
    if (sensor[sensorNumber-1] == 0 && sensor[0] == 1) turn_value = 2;

    //Turn Execution when all the sensor in white
    if (sensor_sum == 0) {

      //Left turn execution
      if (turn_value == 1) {  //check turn value
        delay(turn_delay);
        motor(-turn_speed, turn_speed);
        while (sensor[5] == 0 && sensor[4] == 0) read_sensor();
        turn_value = 0;
      }

      //Right Turn execution
      else if (turn_value == 2) {
        delay(turn_delay);
        motor(turn_speed, -turn_speed);
        while (sensor[5] == 0 && sensor[4] == 0) read_sensor();
        turn_value = 0;
      }
      //U-Turn execution
      else if (turn_value == 0) {
        delay(u_turn_delay);
        motor(turn_speed, -turn_speed);
        while (sensor[5] == 0 && sensor[4] == 0) read_sensor();
        turn_value = 0;
      }
    }

    //when all the sensor in black (end, cross, T section)
    else if (sensor_sum == sensorNumber) {
      delay(stop_timer);
      read_sensor();
      if (sensor_sum == sensorNumber) {
        motor(0, 0);  //STOP
        while (sensor_sum == sensorNumber) read_sensor();
      } else if (sensor_sum == 0) turn_value = 2;  //go right in T section
    }
    
    // Check if we should exit line following
    button_status();
    if (button1_state == 1) break;
  }
}