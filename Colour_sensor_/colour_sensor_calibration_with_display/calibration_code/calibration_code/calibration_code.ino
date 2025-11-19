// Color Sensor Calibration Sketch
// Use this to find the perfect values for your setup

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);

#define outPin 13
#define s0 25
#define s1 14
#define s2 27
#define s3 26

int red, grn, blu;

void setup() {
  Serial.begin(115200);
  
  pinMode(s0, OUTPUT);
  pinMode(s1, OUTPUT);
  pinMode(s2, OUTPUT);
  pinMode(s3, OUTPUT);
  pinMode(outPin, INPUT);
  
  digitalWrite(s0, HIGH);
  digitalWrite(s1, HIGH);
  
  Wire.begin(21, 22);
  lcd.init();
  lcd.backlight();
  lcd.clear();
  
  lcd.setCursor(0, 0);
  lcd.print("Calibration Mode");
  lcd.setCursor(0, 1);
  lcd.print("Check Serial");
  
  Serial.println("=== COLOR SENSOR CALIBRATION ===");
  Serial.println("Place each color in front of sensor");
  Serial.println("Record the R, G, B values for each color");
  Serial.println("=================================");
}

void loop() {
  readRGB();
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("R:");
  lcd.print(red);
  lcd.print(" G:");
  lcd.print(grn);
  lcd.setCursor(0, 1);
  lcd.print("B:");
  lcd.print(blu);
  
  Serial.print("R: ");
  Serial.print(red);
  Serial.print(" G: ");
  Serial.print(grn);
  Serial.print(" B: ");
  Serial.print(blu);
  Serial.println();
  
  delay(1000);
}

void readRGB() {
  red = 0, grn = 0, blu = 0;
  int n = 10;
  
  for (int i = 0; i < n; ++i) {
    digitalWrite(s2, LOW);
    digitalWrite(s3, LOW);
    red = red + pulseIn(outPin, LOW);
  
    digitalWrite(s2, HIGH);
    digitalWrite(s3, HIGH);
    grn = grn + pulseIn(outPin, LOW);
    
    digitalWrite(s2, LOW);
    digitalWrite(s3, HIGH);
    blu = blu + pulseIn(outPin, LOW);
  }
  red = red / n;
  grn = grn / n;
  blu = blu / n;
}