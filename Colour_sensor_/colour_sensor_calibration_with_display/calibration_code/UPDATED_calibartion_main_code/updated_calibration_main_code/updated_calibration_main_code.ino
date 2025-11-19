#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// Initialize LCD with I2C address 0x27, 16 columns and 2 rows
LiquidCrystal_I2C lcd(0x27, 16, 2);

// Color Sensor Pins
#define outPin 13
#define s0 25
#define s1 14
#define s2 27
#define s3 26

boolean DEBUG = true;

// Variables
int red, grn, blu;
String color = "";
long startTiming = 0;
long elapsedTime = 0;

void setup() {
  Serial.begin(115200);
  
  // Initialize color sensor pins
  pinMode(s0, OUTPUT);
  pinMode(s1, OUTPUT);
  pinMode(s2, OUTPUT);
  pinMode(s3, OUTPUT);
  pinMode(outPin, INPUT);
  
  // Setting frequency scaling to 100%
  digitalWrite(s0, HIGH);
  digitalWrite(s1, HIGH);
  
  // Initialize I2C LCD
  Wire.begin(21, 22);
  lcd.init();
  lcd.backlight();
  lcd.clear();
  
  lcd.setCursor(3, 0);
  lcd.print("Welcome To");
  lcd.setCursor(1, 1);
  lcd.print("Color Detector");
  delay(2000);
  
  lcd.clear();
  startTiming = millis();
}

void loop() {
  getColor();
  
  if (DEBUG) printData();
  
  elapsedTime = millis() - startTiming;
  if (elapsedTime > 1000) {
    showDataLCD();
    startTiming = millis();
  }
  
  delay(100);
}

void readRGB() {
  red = 0, grn = 0, blu = 0;
  
  int n = 10;
  for (int i = 0; i < n; ++i) {
    // read red component
    digitalWrite(s2, LOW);
    digitalWrite(s3, LOW);
    red = red + pulseIn(outPin, LOW);
  
    // read green component
    digitalWrite(s2, HIGH);
    digitalWrite(s3, HIGH);
    grn = grn + pulseIn(outPin, LOW);
    
    // read blue component
    digitalWrite(s2, LOW);
    digitalWrite(s3, HIGH);
    blu = blu + pulseIn(outPin, LOW);
  }
  red = red / n;
  grn = grn / n;
  blu = blu / n;
}

void printData(void) {
  Serial.print("R= ");
  Serial.print(red);
  Serial.print(" G= ");
  Serial.print(grn);
  Serial.print(" B= ");
  Serial.print(blu);
  Serial.print(" - ");
  Serial.print(color);
  Serial.println();
}

void showDataLCD(void) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("R");
  lcd.print(red);
  lcd.setCursor(6, 0);
  lcd.print("G");
  lcd.print(grn);
  lcd.setCursor(12, 0);
  lcd.print("B");
  lcd.print(blu);
  
  lcd.setCursor(0, 1);
  lcd.print("Color: ");
  lcd.print(color);
}

void getColor() {
  readRGB();
  
  // CALIBRATED COLOR RANGES BASED ON YOUR DATA
  
  // BLUE Detection - Based on your data: R:104-115, G:76-86, B:53-60
  if (red >= 100 && red <= 120 && grn >= 70 && grn <= 90 && blu >= 50 && blu <= 65) {
    color = "BLUE";
  }
  // RED Detection - Based on your data: R:70-75, G:141-148, B:129-135
  else if (red >= 65 && red <= 80 && grn >= 135 && grn <= 155 && blu >= 125 && blu <= 140) {
    color = "RED";
  }
  // GREEN Detection - Based on your data: R:76-90, G:70-79, B:88-99
  else if (red >= 70 && red <= 95 && grn >= 65 && grn <= 85 && blu >= 85 && blu <= 105) {
    color = "GREEN";
  }
  // Add more colors as you calibrate them
  else if (red < 50 && grn < 50 && blu < 50) {
    color = "WHITE";
  }
  else if (red > 150 && grn > 150 && blu > 150) {
    color = "BLACK";
  }
  else {
    color = "UNKNOWN";
  }
}