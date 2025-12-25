// HC-12 Sender (Transmitter)
// Type commands in Serial Monitor → sent to HC-12 via Serial1

void setup() {
  Serial.begin(115200);   // USB Serial to PC
  Serial1.begin(115200);  // UART for HC-12 (TX=1, RX=0 on Leonardo)

  delay(1000);
  Serial.println("HC-12 Sender Ready");
  Serial.println("Type commands like:");
  Serial.println("kp:2.5  or  kd:0.1  or  p3:45");
  Serial.println("--------------------------------");
}

void loop() {

  // PC → HC-12
  while (Serial.available()) {
    char c = Serial.read();
    Serial1.write(c);
  }

  // HC-12 → PC (for debugging)
  while (Serial1.available()) {
    char c = Serial1.read();
    Serial.write(c);
  }
}
