#include <Wire.h>
#include <VL53L0X.h>
const int pwmLeft = 5, LeftIN1 = 22, LeftIN2 = 23;
const int pwmRight = 6, RightIN1 = 24, RightIN2 = 25;
const int encLeftA = 18, encLeftB = 19, encRightA = 2, encRightB = 3;  //encorder pins
const int TOF_XSHUT_FRONT = 31, TOF_XSHUT_LEFT = 27, TOF_XSHUT_RIGHT = 35, TOF_XSHUT_45_LEFT = 29, TOF_XSHUT_45_RIGHT = 33;
const int green = 30, red = 32, blue = 28;                  //LED pins
const int SlowDelay = 500, SlowDelayTurn = 500;             //delay constant for gradual speeding
const int targetClose_Limit = 180;                          //mm
volatile long encoderCountLeft = 0, encoderCountRight = 0;  //encorder steps stored
float Kp = 1, Kd = 0.05, Ki = 0.3;                          //Encoder difference pid constants
float KpDF = 3, KdDF = 0.7;                                 // Front distance sensor target pid
float KpDEn = 2, KdDEn = 0.05;                              //Target Encorder pid
int SideSensThr = 250;
float SideSensX = 0.5;
float FrontSensX = 0.1, Kifront = 0.1;
bool run = 0;  //initial robot state
bool tof_sensors_ready = false, FwallTriggered = 0;
unsigned long Count = 0;
int disBetWheels = 200;                                         //delay for stopping,...
bool serial = 1;                                                //debug report                                                 //default mode
VL53L0X tof_front, tof_left, tof_right, tof_FLEFT, tof_FRIGHT;  //tof sensor object
int dis_Reading[5], buffsp[6] = { 150, 250, 120, 150, 250, 130 };
String print = "";  //store data for debugging
const int buttonPin = 26;
void setup_tof_sensors();
struct slowStopData {
  bool startofStopBool = false;
  unsigned long startofStop = 0;
  int waitDelay;
  unsigned long run_stime;
};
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

void setup() {
  Serial.begin(115200);
  Serial3.begin(115200);
  MotorPinSetup();
  Button_LEDSetup();
  attachInterrupt(digitalPinToInterrupt(encLeftA), isrEncLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encRightA), isrEncRight, CHANGE);
  setup_tof_sensors();
  digitalWrite(blue, HIGH);
  delay(100);
  digitalWrite(blue, LOW);
}
void loop() {
  handleButton();
  processHC12Data();
  if (!run) {
    setMotorSpeeds(0, 0);
    delay(1);
    return;
  } else {
    // Go_mm(1000, 50, 80, 100, 0);
    // turnAngle(90, 100);
    // Go_mm(500, 50, 80, 100, 0);
    // turnAngle(90, 100);
    // Go_mm(550, 50, 80, 100, 1);  //hramonic-true
    // turnAngle(180, 100);
    // Go_mm(550, 50, 80, 100, 0);
    // turnAngle(90, 100);
    // Go_mm(500, 50, 80, 100, 0);
    // turnAngle(-90, 100);
    Go_mm(50, 240, 300, 100, 1);  //hramonic-true
    run = 0;
  }
}
int RobotWidth = 140;
//fragment bool means that distace path where we want to collect harmonic fragments, fragment=1 means it's containing a harmonic fragment
void Go_mm(float targetDistance, int wallStopThreshold, int wallNearThreshold, int waitDelay, bool fragment) {
  long targetStep = DistanceToStep(targetDistance), targetClose_Step = DistanceToStep(targetClose_Limit);
  long buffAvgEn = 0;
  unsigned long lastMicrosPID = 0;
  float prevTargetEnc_Error = 0, prevFrontWall__Error = 0, prevErrorDiff = 0;
  float baseSpeed, centerAdj = 0, intg = 0, intgFront = 0;
  int FrontWall_Error = 0, TargetEnc_Error = DistanceToStep(360), dis_L, dis_R, dis_F = -1, dis_FL = -1, dis_FR = -1;
  unsigned long run_stime = millis();
  slowStopData S;
  Serial3.print("Target:");
  Serial3.println(targetStep);
  S.waitDelay = waitDelay, S.run_stime = millis();
  long intialencoderCountLeft = encoderCountLeft, intialencoderCountRight = encoderCountRight;
  while (1) {
    handleButton();
    if (!run) break;
    read_tof_all();
    print = "", Count++;
    dis_F = dis_Reading[0], dis_L = dis_Reading[1], dis_R = dis_Reading[2], dis_FL = dis_Reading[3], dis_FR = dis_Reading[4];
    long enL = encoderCountLeft - intialencoderCountLeft, enR = encoderCountRight - intialencoderCountRight;
    float avg_encoder_count = (enL + enR) / 2.00;
    FrontWall_Error = 1000;
    unsigned long now = micros();
    float dt = (now - lastMicrosPID) / 1e6;  // convert microseconds → seconds
    if (dt <= 0) dt = 0.00001;               // avoid divide by zero
    float FrontWallNear = float(dis_FL + dis_FR) / 2;
    if (FrontWallNear < wallNearThreshold && !FwallTriggered && millis() - run_stime > 200) {  //if near front wall
      FrontWall_Error = FrontWallNear - wallStopThreshold;
      targetStep = DistanceToStep(FrontWall_Error);
      buffAvgEn = avg_encoder_count;
      avg_encoder_count = 0, prevTargetEnc_Error = 0, intialencoderCountLeft = encoderCountLeft, intialencoderCountRight = encoderCountRight;
      FwallTriggered = 1;
    }
    TargetEnc_Error = targetStep - avg_encoder_count;
    float TargetEnc_Error_Difference = (TargetEnc_Error - prevTargetEnc_Error) / dt;
    prevTargetEnc_Error = TargetEnc_Error;
    baseSpeed = KpDEn * TargetEnc_Error + TargetEnc_Error_Difference * KdDEn;

    int speedLeft = baseSpeed, speedRight = baseSpeed;
    centerAdj = 0;
    {  // distance senor adjustment

      if (dis_L < SideSensThr && dis_R < SideSensThr) {  //both side wall
        centerAdj = SideSensX * (dis_L - dis_R);         //+left more clear
      } else if (dis_L < SideSensThr) {                  //only left wall
        dis_R = 350 - RobotWidth - dis_L;
        centerAdj = SideSensX * (dis_L - dis_R);
      } else if (dis_R < SideSensThr) {  //only right wall
        dis_L = 350 - RobotWidth - dis_R;
        centerAdj = SideSensX * (dis_L - dis_R);
      }
    }

    float dif_error = enL - enR;  //+ left faster -right faster
    float difError_Diff = (dif_error - prevErrorDiff) / dt;
    prevErrorDiff = dif_error;

    intg += centerAdj;
    intg = constrain(intg, -10000, 10000);

    float FrontSENSORerror = 0;
    if (fragment) {
      FrontSENSORerror = (dis_FL - dis_FR) * FrontSensX;
      intgFront += FrontSENSORerror;
      intgFront = constrain(intgFront, -10000, 10000);
    }
    int diffCount = targetStep - avg_encoder_count;                                       //error based on target distance and current
    float error = Kp * dif_error + Ki * intg + Kifront * intgFront + Kd * difError_Diff;  //+ccw -cw
    SpeedAdj_Constrain(speedLeft, speedRight, error, run_stime, diffCount, targetClose_Step);
    //    ---- Compact Debug Print ----
    {
      //print = String(Count) + " ";
      print = " ";
      //print += " " + String(dt, 6);
      print += " enL:" + String(enL) + " enR:" + String(enR);
      print += " cAdj:" + String(centerAdj);
      print += " intg:" + String(intg);
      print += " intgFront:" + String(intgFront);
      //print += (error > 0) ? " biasing left" : (error < 0) ? " biasing right"
      //: " no error";
      //print += " Cen:" + String(centerAdj);
      // print += " diffEn:" + String(dif_error) + " FwallE:" + String(FrontWall_Error) + " TargetEnEr:" + String(TargetEnc_Error);
      //print += " diffEnD:" + String(difError_Diff);
      //print += " diffCount:" + String(diffCount);
      print += " Err:" + String(error);
      if (FwallTriggered) print += " FWall";
      print += " DF:" + String(dis_F) + " DL:" + String(dis_L) + " DR:" + String(dis_R);
      print += " DFL:" + String(dis_FL) + " DFR:" + String(dis_FR);
      //print += " Go:" + String(goCount);
      if (serial) Serial3.print(print);
      else delay(10);
    }
    // if (hc12print) hc12Send(print);
    if (handleStop(S, TargetEnc_Error, FwallTriggered)) break;
    lastMicrosPID = now;
  }
}
void turnAngle(int angle, int waitDelay) {
  if (abs(angle) >= 90 && abs(angle) < 180) angle = angle - (angle / abs(angle)) * 5;
  long targetStep = DistanceToStep(abs(angle) / float(180) / 2 * PI * disBetWheels);
  float dis_L, dis_R, dis_F, dis_FL, dis_FR;
  unsigned long run_stime = millis();
  double intrErrCen = 0;
  slowStopData S;
  S.waitDelay = waitDelay, S.run_stime = millis();
  long intialencoderCountLeft = encoderCountLeft, intialencoderCountRight = encoderCountRight;
  while (1) {
    handleButton();
    if (!run) break;
    dis_F = dis_Reading[0], dis_L = dis_Reading[1], dis_R = dis_Reading[2], dis_FL = dis_Reading[3], dis_FR = dis_Reading[4];
    long enL = encoderCountLeft - intialencoderCountLeft, enR = encoderCountRight - intialencoderCountRight;
    float avg_encoder_count = abs(enL - enR) / 2.00;
    int a = angle / abs(angle);
    int b = a * (-1);
    int dif_error = a * (enL + enR);
    float TargetEnc_Error = targetStep - avg_encoder_count;
    print = "", Count++;
    print += String(Count) + " ";
    int diffCount = targetStep - avg_encoder_count;
    int LimBaseSpeed = buffsp[3], maxspeed = buffsp[4], min_effective_speed = buffsp[5];  //apply default turn speeds
    if (millis() - run_stime <= SlowDelay) {                                              //starting slow
      maxspeed = LimBaseSpeed + (millis() - run_stime) / float(SlowDelay) * (maxspeed - LimBaseSpeed);
      LimBaseSpeed = min_effective_speed + (millis() - run_stime) / float(SlowDelay) * (LimBaseSpeed - min_effective_speed);
    }
    int speedLeft = a * KpDF * TargetEnc_Error, speedRight = b * KpDF * TargetEnc_Error;
    {  //constrain speed, minimum effective spee
      speedLeft = constrain(speedLeft - a * Kp * dif_error, -maxspeed, maxspeed);
      speedRight = constrain(speedRight + b * Kp * dif_error, -maxspeed, maxspeed);
      speedLeft = applyMinSpeed(speedLeft, min_effective_speed);
      speedRight = applyMinSpeed(speedRight, min_effective_speed);
      setMotorSpeeds(speedLeft, speedRight);
    }
    // ---- Compact Debug Print ----
    {
      print += "enL:" + String(enL) + " enR:" + String(enR);
      //print += " SpL:" + String(speedLeft);
      //print += " SpR:" + String(speedRight) + " TargetDisErr:" + String(KpDF * TargetEnc_Error) + " EnDiffErr:" + String(Kp * dif_error);
      //print += " LimBase:" + String(LimBaseSpeed) + " MaxSp:" + String(maxspeed);
      print += " DF:" + String(dis_F) + " DL:" + String(dis_L) + " DR:" + String(dis_R);
      print += " D45L:" + String(dis_FL) + " D45R:" + String(dis_FR);
      if (serial) Serial3.println(print);
      else delay(10);
    }
    if (handleStop(S, TargetEnc_Error, FwallTriggered)) break;
    //if (hc12print) hc12Send(print);
  }
}
////////////////////////////////////////////////////////////////////////////////
void reset() {
  setMotorSpeeds(0, 0);
  FwallTriggered = 0;
}
void read_tof_all() {
  static float d_avg[5];
  static long d_total[5];
  static const int numOfSamples = 1;
  static int d_array[5][numOfSamples];
  static int readIndex = 0;
  //read raw values
  int d[5];
  d[0] = read_tof_distance(tof_front) - 20;
  if (d[0] > 60) d[0] = d[0] - 10;
  d[3] = read_tof_distance(tof_FLEFT) - 10;
  if (d[3] > 60) d[3] = d[3] - 10;
  d[4] = read_tof_distance(tof_FRIGHT);
  d[1] = read_tof_distance(tof_left) - 10;
  d[2] = read_tof_distance(tof_right) - 10;

  //averaging
  for (int i = 0; i < 5; i++) d_total[i] -= d_array[i][readIndex];
  for (int i = 0; i < 5; i++) d_array[i][readIndex] = d[i];
  for (int i = 0; i < 5; i++) d_total[i] += d_array[i][readIndex];
  readIndex++;
  if (readIndex >= numOfSamples) readIndex = 0;
  for (int i = 0; i < 5; i++) d_avg[i] = (float)d_total[i] / numOfSamples;
  for (int i = 0; i < 5; i++) dis_Reading[i] = d_avg[i];
}
void MotorPinSetup() {
  pinMode(pwmLeft, OUTPUT);
  pinMode(LeftIN1, OUTPUT);
  pinMode(LeftIN2, OUTPUT);
  pinMode(pwmRight, OUTPUT);
  pinMode(RightIN1, OUTPUT);
  pinMode(RightIN2, OUTPUT);

  pinMode(encLeftA, INPUT_PULLUP);
  pinMode(encLeftB, INPUT_PULLUP);
  pinMode(encRightA, INPUT_PULLUP);
  pinMode(encRightB, INPUT_PULLUP);
}
void Button_LEDSetup() {
  pinMode(buttonPin, INPUT_PULLUP);  // Use internal pullup resistor
  pinMode(red, OUTPUT);
  pinMode(green, OUTPUT);
  pinMode(blue, OUTPUT);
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
void setup_tof_sensors() {
  Wire.begin();
  pinMode(TOF_XSHUT_FRONT, OUTPUT);
  pinMode(TOF_XSHUT_LEFT, OUTPUT);
  pinMode(TOF_XSHUT_RIGHT, OUTPUT);
  pinMode(TOF_XSHUT_45_LEFT, OUTPUT);
  pinMode(TOF_XSHUT_45_RIGHT, OUTPUT);

  digitalWrite(TOF_XSHUT_FRONT, LOW);
  digitalWrite(TOF_XSHUT_LEFT, LOW);
  digitalWrite(TOF_XSHUT_RIGHT, LOW);
  digitalWrite(TOF_XSHUT_45_LEFT, LOW);
  digitalWrite(TOF_XSHUT_45_RIGHT, LOW);
  delay(10);

  digitalWrite(TOF_XSHUT_FRONT, HIGH);
  delay(10);
  if (tof_front.init()) {
    tof_front.setAddress(0x30);
    tof_front.setTimeout(500);
    tof_front.startContinuous();
  }

  digitalWrite(TOF_XSHUT_LEFT, HIGH);
  delay(10);
  if (tof_left.init()) {
    tof_left.setAddress(0x31);
    tof_left.setTimeout(500);
    tof_left.startContinuous();
  }

  digitalWrite(TOF_XSHUT_RIGHT, HIGH);
  delay(10);
  if (tof_right.init()) {
    tof_right.setAddress(0x32);
    tof_right.setTimeout(500);
    tof_right.startContinuous();
  }

  digitalWrite(TOF_XSHUT_45_LEFT, HIGH);
  delay(10);
  if (tof_FLEFT.init()) {
    tof_FLEFT.setAddress(0x33);
    tof_FLEFT.setTimeout(500);
    tof_FLEFT.startContinuous();
  }

  digitalWrite(TOF_XSHUT_45_RIGHT, HIGH);
  delay(10);
  if (tof_FRIGHT.init()) {
    tof_FRIGHT.setAddress(0x34);
    tof_FRIGHT.setTimeout(500);
    tof_FRIGHT.startContinuous();
  }

  tof_sensors_ready = true;
}
int read_tof_distance(VL53L0X& sensor) {
  if (!tof_sensors_ready) return 2;
  uint16_t distance_mm = sensor.readRangeContinuousMillimeters();
  if (sensor.timeoutOccurred()) {
    return 2;
  }
  return distance_mm;
}
long DistanceToStep(float Distance) {
  const int wheelDiameter = 43;
  const int gearRatio = 200;
  const int ppr = 7;
  const float circumference = PI * wheelDiameter;
  return Distance / circumference * (gearRatio * ppr);
}
double StepToDistance(long step) {
  const int wheelDiameter = 43;  // mm
  const int gearRatio = 58;
  const int ppr = 7;
  const float circumference = PI * wheelDiameter;  // mm
  return ((double)step / (ppr * gearRatio)) * circumference;
}
int applyMinSpeed(int speed, int min_effective_speed) {
  if (abs(speed) <= min_effective_speed && speed != 0) {
    speed = (speed / abs(speed)) * min_effective_speed;  // preserve direction
  }
  return speed;
}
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
      //Serial.println(receivedString[0]);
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
void hc12Send(String& msg) {
  static unsigned long st = 0;
  static bool pending = false;

  if (!pending) {
    pending = true;
    st = millis();
  } else if (millis() - st >= 10) {
    if (msg != "") {
      // msg += "\nEND";
      Serial3.println(msg);
    }
    pending = false;
  }
}
bool handleStop(slowStopData& state, float TargetEnc_Error, bool FwallTriggered) {
  if ((TargetEnc_Error <= 0) && !state.startofStopBool && millis() - state.run_stime > 200) {
    if (state.waitDelay == 0) {
      state.startofStopBool = false;
      setMotorSpeeds(0, 0);
      reset();
      return 1;
    } else {
      state.startofStop = millis();
      state.startofStopBool = true;
      if (!FwallTriggered) digitalWrite(green, HIGH);
      else digitalWrite(red, HIGH);
      return 0;
    }
  }
  if (state.waitDelay > 0) {
    if (millis() - state.startofStop > state.waitDelay && state.startofStopBool) {
      state.startofStopBool = false;
      setMotorSpeeds(0, 0);
      if (!FwallTriggered) digitalWrite(green, LOW);
      else digitalWrite(red, LOW);
      reset();
      return 1;
    }
  }
  return 0;
}
void SpeedAdj_Constrain(int speedLeft, int speedRight, float error, unsigned long run_stime, long diffCount, long targetClose_Step) {
  int LimBaseSpeed = buffsp[0], maxspeed = buffsp[1], min_effective_speed = buffsp[2];  // apply default go speeds
  if (millis() - run_stime <= SlowDelay) {                                              //starting slow
    maxspeed = LimBaseSpeed + (millis() - run_stime) / float(SlowDelay) * (maxspeed - LimBaseSpeed);
    LimBaseSpeed = min_effective_speed + (millis() - run_stime) / float(SlowDelay) * (LimBaseSpeed - min_effective_speed);
  }
  if (diffCount < targetClose_Step && targetClose_Step > 0) {  //ending slow
    maxspeed = 130;
    LimBaseSpeed = 100;
  }
  speedLeft = constrain(speedLeft, -LimBaseSpeed, LimBaseSpeed);                                                           //constraining base speed
  speedRight = constrain(speedRight, -LimBaseSpeed, LimBaseSpeed);                                                         //constraining base speed
  speedLeft = constrain(speedLeft - error, -maxspeed, maxspeed);                                                           //constraining combined speed
  speedRight = constrain(speedRight + error, -maxspeed, maxspeed);                                                         //constraining combined speed
  speedLeft = applyMinSpeed(speedLeft, min_effective_speed), speedRight = applyMinSpeed(speedRight, min_effective_speed);  //apply min effective speed
  setMotorSpeeds(speedLeft, speedRight);
  print = " ";  //set final motor speed
  //print += " LimBase:" + String(LimBaseSpeed) + " MaxSp:" + String(maxspeed);
  print += " SpL:" + String(speedLeft) + " SpR:" + String(speedRight);
  Serial3.println(print);
}
void isrEncLeft() {
  bool A = digitalRead(encLeftA);
  bool B = digitalRead(encLeftB);
  if (A == B) encoderCountLeft++;
  else encoderCountLeft--;
}
void isrEncRight() {
  bool A = digitalRead(encRightA);
  bool B = digitalRead(encRightB);
  if (A == B) encoderCountRight++;
  else encoderCountRight--;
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
        }
      }
    }
  }

  lastButtonState = reading;
}