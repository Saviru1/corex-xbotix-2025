// IR sensor pins
int irPins[10] = { A0, A1, A2, A3, A4, A5, A6, A7, A8, A9 };

int blackValues[10];
int whiteValues[10];
int thresholdValues[10];

void waitForChar(char expectedChar, const char* message) {
  Serial.println(message);

  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      if (c == expectedChar) return;  // correct key pressed
    }
  }
}

void setup() {
  Serial.begin(115200);

  for (int i = 0; i < 10; i++) {
    pinMode(irPins[i], INPUT);
  }

  // Flush input noise on startup
  while (Serial.available()) Serial.read();

  Serial.println("\n--- IR Sensor Calibration ---");
}

void loop() {

  // ----------- BLACK CALIBRATION -----------
  waitForChar('b', "Place sensors on BLACK line and type 'b' in Serial Monitor.");

  Serial.println("Calibrating BLACK...");
  delay(500);

  for (int i = 0; i < 10; i++) {
    long sum = 0;
    for (int j = 0; j < 40; j++) {
      sum += analogRead(irPins[i]);
      delay(2);
    }
    blackValues[i] = sum / 40;
  }
  Serial.println("BLACK done.");


  // ----------- WHITE CALIBRATION -----------
  waitForChar('w', "Place sensors on WHITE area and type 'w' to start WHITE calibration.");

  Serial.println("Calibrating WHITE...");
  delay(500);

  for (int i = 0; i < 10; i++) {
    long sum = 0;
    for (int j = 0; j < 40; j++) {
      sum += analogRead(irPins[i]);
      delay(2);
    }
    whiteValues[i] = sum / 40;
  }
  Serial.println("WHITE done.");


  // ----------- THRESHOLD CALCULATION -----------
  Serial.println("\n--- THRESHOLD VALUES ---");
  Serial.print("const int whiteThresholds[10] ={");
  for (int i = 0; i < 10; i++) {
    Serial.print(whiteValues[i]);
    if (i != 9) Serial.print(",");
  }
  Serial.println("};");
  Serial.print("const int blackThresholds[10] ={");
  for (int i = 0; i < 10; i++) {
    Serial.print(blackValues[i]);
    if (i != 9) Serial.print(",");
  }
  Serial.println("};");
  Serial.println("\nCalibration complete.");

  while (true)
    ;  // Stop further execution
}
//arena
// Sensor 0:  Black=2598  White=84  Threshold=1341
// Sensor 1:  Black=2817  White=74  Threshold=1445
// Sensor 2:  Black=2428  White=52  Threshold=1240
// Sensor 3:  Black=2790  White=64  Threshold=1427
// Sensor 4:  Black=2768  White=67  Threshold=1417
// Sensor 5:  Black=2592  White=66  Threshold=1329
// Sensor 6:  Black=2783  White=46  Threshold=1414
// Sensor 7:  Black=2468  White=42  Threshold=1255
// Sensor 8:  Black=2237  White=33  Threshold=1135
// Sensor 9:  Black=3194  White=177  Threshold=1685
//
//boarding