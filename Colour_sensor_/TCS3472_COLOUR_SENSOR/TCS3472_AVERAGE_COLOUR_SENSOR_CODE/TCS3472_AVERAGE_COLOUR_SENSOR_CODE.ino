#include <Wire.h>

// TCS3472 I2C Address
#define TCS3472_ADDRESS 0x29

// TCS3472 Registers
#define TCS3472_COMMAND_BIT 0x80
#define TCS3472_ENABLE 0x00
#define TCS3472_ATIME 0x01
#define TCS3472_WTIME 0x03
#define TCS3472_AILTL 0x04
#define TCS3472_AILTH 0x05
#define TCS3472_AIHTL 0x06
#define TCS3472_AIHTH 0x07
#define TCS3472_PERS 0x0C
#define TCS3472_CONFIG 0x0D
#define TCS3472_CONTROL 0x0F
#define TCS3472_ID 0x12
#define TCS3472_STATUS 0x13
#define TCS3472_CDATAL 0x14
#define TCS3472_CDATAH 0x15
#define TCS3472_RDATAL 0x16
#define TCS3472_RDATAH 0x17
#define TCS3472_GDATAL 0x18
#define TCS3472_GDATAH 0x19
#define TCS3472_BDATAL 0x1A
#define TCS3472_BDATAH 0x1B

// Pin Definitions
const int interruptPin = 45;
const int ledPin =43;

// Sensor data structure
struct RGBData {
  uint16_t clear;
  uint16_t red;
  uint16_t green;
  uint16_t blue;
  uint16_t colorTemp;
  uint16_t lux;

  float avg;
  float Rdiff;
  float Gdiff;
  float Bdiff;
};

// Variables
volatile bool dataReady = false;
RGBData currentColor;

// Function prototypes
void dataReadyISR();
bool initTCS3472();
void readColorData(RGBData *color);
void calculateColorMetrics(RGBData *color);
void writeRegister(uint8_t reg, uint8_t value);
uint8_t readRegister(uint8_t reg);
void printSensorInfo();
void printColorData(RGBData *color);
String detectColor(RGBData *color);

void setup() {
  Serial.begin(115200);
  while (!Serial);
  Serial.println("Improved TCS3472 RGB Noise-Reduced System");
  
  Wire.begin();
  Wire.setClock(100000);

  pinMode(interruptPin, INPUT_PULLUP);
  pinMode(ledPin, OUTPUT);
  digitalWrite(ledPin, LOW);

  attachInterrupt(digitalPinToInterrupt(interruptPin), dataReadyISR, FALLING);

  if (!initTCS3472()) {
    Serial.println("Failed to initialize TCS3472!");
    while(1);
  }

  Serial.println("TCS3472 initialized successfully!");
  printSensorInfo();
}

void loop() {
  static unsigned long lastManualRead = 0;
  if (millis() - lastManualRead > 1000) {
    lastManualRead = millis();

    readColorData(&currentColor);
    printColorData(&currentColor);

    digitalWrite(ledPin, HIGH);
    delay(50);
    digitalWrite(ledPin, LOW);
  }
}

// Interrupt Service Routine
void dataReadyISR() {
  dataReady = true;
}

// Initialize TCS3472
bool initTCS3472() {
  Wire.beginTransmission(TCS3472_ADDRESS);
  if (Wire.endTransmission() != 0) {
    return false;
  }

  uint8_t id = readRegister(TCS3472_ID);

  if (id != 0x44 && id != 0x4D && id != 0x40) {
    return false;
  }

  writeRegister(TCS3472_ENABLE, 0x00);
  delay(10);

  writeRegister(TCS3472_ATIME, 0xC0);
  writeRegister(TCS3472_CONTROL, 0x02);

  writeRegister(TCS3472_ENABLE, 0x03);
  delay(200);

  return true;
}

// ------- 5-Sample Noise Reduction ------
void readColorData(RGBData *color) {
  uint32_t sumR = 0, sumG = 0, sumB = 0, sumC = 0;

  for (int i = 0; i < 5; i++) {
    Wire.beginTransmission(TCS3472_ADDRESS);
    Wire.write(TCS3472_COMMAND_BIT | TCS3472_CDATAL);
    Wire.endTransmission();
    Wire.requestFrom(TCS3472_ADDRESS, 8);

    uint16_t C = Wire.read() | (Wire.read() << 8);
    uint16_t R = Wire.read() | (Wire.read() << 8);
    uint16_t G = Wire.read() | (Wire.read() << 8);
    uint16_t B = Wire.read() | (Wire.read() << 8);

    sumR += R;
    sumG += G;
    sumB += B;
    sumC += C;

    delay(5);
  }

  color->red   = sumR / 5;
  color->green = sumG / 5;
  color->blue  = sumB / 5;
  color->clear = sumC / 5;

  calculateColorMetrics(color);

  color->avg = (color->red + color->green + color->blue) / 3.0;

  color->Rdiff = color->avg - color->red;
  color->Gdiff = color->avg - color->green;
  color->Bdiff = color->avg - color->blue;
}

// ------ Color Temp & Lux ------
void calculateColorMetrics(RGBData *color) {
  if (color->clear == 0) {
    color->colorTemp = 0;
    color->lux = 0;
    return;
  }

  float ir = (color->red + color->green + color->blue - color->clear) / 2.0;
  if (ir < 0) ir = 0;

  float r_comp = max(0.0f, color->red - ir);
  float g_comp = max(0.0f, color->green - ir);
  float b_comp = max(0.0f, color->blue - ir);

  float X = (-0.14282f * r_comp) + (1.54924f * g_comp) + (-0.95641f * b_comp);
  float Y = (-0.32466f * r_comp) + (1.57837f * g_comp) + (-0.73191f * b_comp);
  float Z = (-0.68202f * r_comp) + (0.77073f * g_comp) + (0.56332f * b_comp);

  color->lux = (uint16_t)Y;
}

// ------- NEW DIFFERENCE-BASED COLOR DETECTOR ------
String detectColor(RGBData *c) {

  float R = c->red;
  float G = c->green;
  float B = c->blue;
  float C = c->clear;

  float total = R + G + B;
  if (total < 1) return "Unknown";

  float Rp = (R * 100.0) / total;
  float Gp = (G * 100.0) / total;
  float Bp = (B * 100.0) / total;

  float Rc = R / C;
  float Gc = G / C;
  float Bc = B / C;

  // ---------------- BLACK ----------------
  if (C < 3500 && R < 2000 && G < 2000 && B < 2000) {
    return "Black";
  }

  // ---------------- BLUE ----------------
  // 1) Blue/clear ratio is dominant
  // 2) Blue% is not lowest
  if (Bc > 0.18 && (Bp >= Rp - 5) && (Bp >= Gp - 5)) {
    return "Blue";
  }

  // ---------------- GREEN ----------------
  // green highest OR very close to red but blue low
  if (Gp > 30 && (Gp - Bp) > 12 && (Gp - Rp) > -3) {
    return "Green";
  }

  // ---------------- RED ----------------
  if (Rp > 35 && (Rp - Gp) > 6 && (Rp - Bp) > 10) {
    return "Red";
  }

  // // ---------------- YELLOW ----------------
  // if (Rp > 30 && Gp > 30 && Bp < 25) {
  //   return "Yellow";
  // }

  // ---------------- WHITE ----------------
  if (C > 6000 && abs(Rp - Gp) < 10 && abs(Gp - Bp) < 12) {
    return "White";
  }

  return "Unknown";
}

// ----------------------------------------------------

void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(TCS3472_ADDRESS);
  Wire.write(TCS3472_COMMAND_BIT | reg);
  Wire.write(value);
  Wire.endTransmission();
}

uint8_t readRegister(uint8_t reg) {
  Wire.beginTransmission(TCS3472_ADDRESS);
  Wire.write(TCS3472_COMMAND_BIT | reg);
  Wire.endTransmission();
  Wire.requestFrom(TCS3472_ADDRESS, 1);
  return Wire.available() ? Wire.read() : 0xFF;
}

void printSensorInfo() {
  Serial.println("Sensor Ready…");
}

void printColorData(RGBData *c) {
  Serial.println("\n--- Raw Data ---");
  Serial.print("R: "); Serial.println(c->red);
  Serial.print("G: "); Serial.println(c->green);
  Serial.print("B: "); Serial.println(c->blue);
  Serial.print("Clear: "); Serial.println(c->clear);

  Serial.println("\n--- Noise Reduction ---");
  Serial.print("Avg: "); Serial.println(c->avg);
  Serial.print("Rdiff: "); Serial.println(c->Rdiff);
  Serial.print("Gdiff: "); Serial.println(c->Gdiff);
  Serial.print("Bdiff: "); Serial.println(c->Bdiff);

  Serial.print("\nDetected Color: ");
  Serial.println(detectColor(c));
}
