// library 
#include <Adafruit_VL53L0X.h>

#define thresh 100
// define pins 
#define AIN1 5
#define AIN2 4
#define PWMA 3

#define BIN1 6
#define BIN2 7
#define PWMB 9

//address
#define LOX1_ADDRESS 0x30
#define LOX2_ADDRESS 0x31
#define LOX3_ADDRESS 0x32
#define LOX4_ADDRESS 0x33
int sensorFL, sensorFR, sensorR, sensorL, sensorF;

//set pins for shutdown
#define SHT_LOX1 22
#define SHT_LOX2 23
#define SHT_LOX3 24
#define SHT_LOX4 25

//Object for the VL53LOX
Adafruit_VL53L0X lox1 = Adafruit_VL53L0X();
Adafruit_VL53L0X lox2 = Adafruit_VL53L0X();
Adafruit_VL53L0X lox3 = Adafruit_VL53L0X();
Adafruit_VL53L0X lox4 = Adafruit_VL53L0X();

// this holds the measurement
VL53L0X_RangingMeasurementData_t measureFL;
VL53L0X_RangingMeasurementData_t measureFR;
VL53L0X_RangingMeasurementData_t measureR;
VL53L0X_RangingMeasurementData_t measureL;

// -------- Encoder Pins --------
#define ENC_LA 18
#define ENC_LB 19
#define ENC_RA 16
#define ENC_RB 17

// -------- Encoder Counters --------
volatile long leftCount = 0;
volatile long rightCount = 0;

// ---- Interrupt Routines ----
void IRAM_ATTR leftEncoderISR() {
  if (digitalRead(ENC_LA) == digitalRead(ENC_LB))
    leftCount++;
  else
    leftCount--;
}

void IRAM_ATTR rightEncoderISR() {
  if (digitalRead(ENC_RA) == digitalRead(ENC_RB))
    rightCount++;
  else
    rightCount--;
}

void setID() {

  // all reset
  digitalWrite(SHT_LOX1, LOW);    
  digitalWrite(SHT_LOX2, LOW);
  digitalWrite(SHT_LOX3, LOW);    
  digitalWrite(SHT_LOX4, LOW);  
  
  delay(10);
  // all unreset
  digitalWrite(SHT_LOX1, HIGH);
  digitalWrite(SHT_LOX2, HIGH);
  digitalWrite(SHT_LOX3, HIGH);
  digitalWrite(SHT_LOX4, HIGH);  
  delay(10);

// activating LOX1 and reseting LOX2
  digitalWrite(SHT_LOX1, HIGH);
  digitalWrite(SHT_LOX2, LOW);
  digitalWrite(SHT_LOX3, LOW);
  digitalWrite(SHT_LOX4, LOW);

  // initing LOX1
  if(!lox1.begin(LOX1_ADDRESS)) {
    Serial.println(F("Failed to boot first VL53L0X"));
    while(1);
  }
  delay(10);

  ///************************* sensor 2 activation 
  // activating LOX2
  digitalWrite(SHT_LOX2, HIGH);
  delay(10);

  //initing LOX2
  if(!lox2.begin(LOX2_ADDRESS)) {
    Serial.println(F("Failed to boot second VL53L0X"));
    while(1);
  }
  
   ///************************* sensor3 activation  
  // activating LOX3
  digitalWrite(SHT_LOX3, HIGH);
  delay(10);

  //initing LOX3
  if(!lox3.begin(LOX3_ADDRESS)) {
    Serial.println(F("Failed to boot second VL53L0X"));
    while(1);
  }  

    
   ///************************* sensor4 activation  
  // activating LOX4
  digitalWrite(SHT_LOX4, HIGH);
  delay(10);

  //initing LOX4
  if(!lox4.begin(LOX4_ADDRESS)) {
    Serial.println(F("Failed to boot second VL53L0X"));
    while(1);
  }       
}

void read_quad_sensors() {
  
  lox1.rangingTest(&measureFL, false); // pass in 'true' to get debug data printout!
  lox2.rangingTest(&measureFR, false); // pass in 'true' to get debug data printout!
  lox3.rangingTest(&measureR, false); // pass in 'true' to get debug data printout!
  lox4.rangingTest(&measureL, false); // pass in 'true' to get debug data printout!

  
  // print sensor one reading
  Serial.print("1: ");
  if(measureFL.RangeStatus != 4) {     // if not out of range
    sensorFL = measureFL.RangeMilliMeter;    
    Serial.print(sensorFL);
    Serial.print("mm");    
  } else {
    Serial.print("Out of range");
  }
  
  Serial.print(" ");

  // print sensor two reading
  Serial.print("2: ");
  if(measureFR.RangeStatus != 4) {
    sensorFR = measureFR.RangeMilliMeter;
    Serial.print(sensorFR);
    Serial.print("mm");
  } else {
    Serial.print("Out of range");
  }

  //Average Front sensor measurement
  sensorF = (sensorFR + sensorFL )/2;
   

   Serial.print(" ");

  // print sensor three reading
  Serial.print("3: ");
  if(measureR.RangeStatus != 4) {
    sensorR = measureR.RangeMilliMeter;
    Serial.print(sensorR);
    Serial.print("mm");
  } else {
    Serial.print("Out of range");
  }
  
  
  Serial.print(" ");

  // print sensor four reading
  Serial.print("4: ");
  if(measureL.RangeStatus != 4) {
    sensorL = measureL.RangeMilliMeter;
    Serial.print(sensorL);
    Serial.print("mm");
  } else {
    Serial.print("Out of range");
  }  
  Serial.println();
}

// angle: degrees (positive = right turn, negative = left turn)
void turnByAngle(float angle, int speed = 150) {

  // You must calibrate this for your bot:
  float countsPerDegree = 3.0; 
  long target = abs(angle) * countsPerDegree;

  leftCount = 0;
  rightCount = 0;

  if (angle > 0) {
    // Turn RIGHT: left wheel forward, right wheel backward
    rotate_motor(speed, -speed);
  } else {
    // Turn LEFT: left wheel backward, right wheel forward
    rotate_motor(-speed, speed);
  }

  while (abs(leftCount) < target && abs(rightCount) < target) {
    // keep turning until both wheels hit target
  }

  rotate_motor(0, 0);
}


void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);  // Fixed: was BIN1 twice
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);
  
  // Encoder pins setup
  pinMode(ENC_LA, INPUT_PULLUP);
  pinMode(ENC_LB, INPUT_PULLUP);
  pinMode(ENC_RA, INPUT_PULLUP);
  pinMode(ENC_RB, INPUT_PULLUP);
  
  // Attach interrupts for encoders
  attachInterrupt(digitalPinToInterrupt(ENC_LA), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RA), rightEncoderISR, CHANGE);

// wait until serial port opens for native USB devices
  while (! Serial) { delay(1); }
  pinMode(SHT_LOX1, OUTPUT);
  pinMode(SHT_LOX2, OUTPUT);
  pinMode(SHT_LOX3, OUTPUT);
  pinMode(SHT_LOX4, OUTPUT);  

  Serial.println("Shutdown pins inited...");

  digitalWrite(SHT_LOX1, LOW);
  digitalWrite(SHT_LOX2, LOW);
  digitalWrite(SHT_LOX3, LOW);
  digitalWrite(SHT_LOX4, LOW);

  Serial.println("All four in reset mode...(pins are low)");
  
  
  Serial.println("Starting...");
  setID();
}

void loop() {
  // put your main code here, to run repeatedly:
  read_quad_sensors();//robojax.com code
  delay(100);

// checking
  Serial.println("Turning 90 degrees right...");
  turnByAngle(90);

  delay(1000);

  Serial.println("Turning 90 degrees left...");
  turnByAngle(-90);

  delay(2000);

  if ((sensorR >= thresh) && (sensorF >= thresh)  ){
    rotate_motor(255,0);
  }else if ( (sensorL >= thresh) && (sensorF >= thresh)){
    rotate_motor(0,255);
  }else if((sensorL < thresh)&& (sensorR < thresh) && (sensorF >= thresh)){
    rotate_motor(255,255);
  }
 

    rotate_motor(255,255);
  delay(3000);
  rotate_motor(0,0);
  delay(1000);
  rotate_motor(100,100);
  delay(3000);
  rotate_motor(-255, -255);
  delay(3000);
  rotate_motor(0,0);
  delay(1000);
  
}

void rotate_motor(int left, int right){
  if (left > 0){
    digitalWrite(BIN1,1);
    digitalWrite(BIN2,0);
  } else{
    //left motor backward run
    left = -(left);
    digitalWrite(BIN1, 0);
    digitalWrite(BIN2, 1);
  }
  if (right > 0){
    digitalWrite(AIN1,1);
    digitalWrite(AIN2,0);
  } else{
    //right motor backward run
    right = -(right);
    digitalWrite(AIN1, 0);
    digitalWrite(AIN2, 1);
  }

  //LIMIT PWM value to 255
  if(left>255) left = 255;
  if(right > 255 ) right = 255;

  //Speed
  analogWrite(PWMB, left);
  analogWrite(PWMA, right);
};