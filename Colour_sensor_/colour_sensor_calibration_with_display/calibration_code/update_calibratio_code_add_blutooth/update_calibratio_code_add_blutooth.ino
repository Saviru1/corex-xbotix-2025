#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <BluetoothSerial.h>

// Initialize LCD with I2C address 0x27, 16 columns and 2 rows
LiquidCrystal_I2C lcd(0x27, 16, 2);

// Initialize Bluetooth
BluetoothSerial SerialBT;

// Color Sensor Pins
#define outPin 13
#define s0 25
#define s1 14
#define s2 27
#define s3 26

boolean DEBUG = true;
boolean BLUETOOTH_ENABLED = true;

// Variables
int red, grn, blu;
String color = "";
String previousColor = "";
long startTiming = 0;
long elapsedTime = 0;
bool colorChanged = false;

void setup() {
  Serial.begin(115200);
  
  // Initialize Bluetooth
  if (BLUETOOTH_ENABLED) {
    SerialBT.begin("ESP32_Color_Detector"); // Bluetooth device name
    Serial.println("Bluetooth Started! Pair with 'ESP32_Color_Detector'");
  }
  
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
  
  // Welcome message on all outputs
  showWelcomeMessage();
  
  startTiming = millis();
}

void loop() {
  getColor();
  
  // Check if color changed
  colorChanged = (color != previousColor);
  
  // Always print to Serial and Bluetooth when color changes or every second
  if (colorChanged || elapsedTime > 1000) {
    printAllOutputs();
    previousColor = color;
  }
  
  // Update LCD every second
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

void printAllOutputs() {
  // Format the data string
  String dataString = "R=" + String(red) + " G=" + String(grn) + " B=" + String(blu) + " - " + color;
  
  // Print to Serial Monitor
  Serial.println(dataString);
  
  // Print to Bluetooth
  if (BLUETOOTH_ENABLED && SerialBT.hasClient()) {
    SerialBT.println(dataString);
  }
  
  // Additional detailed output when color changes
  if (colorChanged) {
    String changeString = ">>> Color Changed to: " + color + " <<<";
    Serial.println(changeString);
    if (BLUETOOTH_ENABLED && SerialBT.hasClient()) {
      SerialBT.println(changeString);
    }
  }
}

void showDataLCD(void) {
  lcd.clear();
  
  // First line: RGB values
  lcd.setCursor(0, 0);
  lcd.print("R");
  lcd.print(red);
  lcd.setCursor(6, 0);
  lcd.print("G");
  lcd.print(grn);
  lcd.setCursor(12, 0);
  lcd.print("B");
  lcd.print(blu);
  
  // Second line: Color name
  lcd.setCursor(0, 1);
  lcd.print("Color: ");
  
  // Handle long color names
  if (color.length() > 9) {
    lcd.print(color.substring(0, 9));
  } else {
    lcd.print(color);
  }
  
  // Show Bluetooth status on LCD
  if (BLUETOOTH_ENABLED) {
    lcd.setCursor(15, 1);
    if (SerialBT.hasClient()) {
      lcd.print("B"); // B for Bluetooth connected
    } else {
      lcd.print("."); // Dot for Bluetooth available but not connected
    }
  }
}

void showWelcomeMessage() {
  // LCD Welcome
  lcd.setCursor(3, 0);
  lcd.print("Welcome To");
  lcd.setCursor(1, 1);
  lcd.print("Color Detector");
  
  // Serial Welcome
  Serial.println("==================================");
  Serial.println("     ESP32 COLOR DETECTOR");
  Serial.println("==================================");
  Serial.println("Output: Serial + LCD + Bluetooth");
  Serial.println("Waiting for color detection...");
  Serial.println("==================================");
  
  // Bluetooth Welcome
  if (BLUETOOTH_ENABLED) {
    SerialBT.println("==================================");
    SerialBT.println("     ESP32 COLOR DETECTOR");
    SerialBT.println("==================================");
    SerialBT.println("Bluetooth Connected!");
    SerialBT.println("Ready for color detection...");
    SerialBT.println("==================================");
  }
  
  delay(2000);
  lcd.clear();
}

void getColor() {
  readRGB();
  
  // IMPROVED COLOR DETECTION WITH BETTER RANGES
  
  // WHITE Detection - All values very low
  if (red < 50 && grn < 50 && blu < 50) {
    color = "WHITE";
  }
  // BLACK Detection - All values very high
  else if (red > 180 && grn > 180 && blu > 180) {
    color = "BLACK";
  }
  // BLUE Detection - Based on your data: R:104-115, G:76-86, B:53-60
  else if (red >= 100 && red <= 130 && grn >= 70 && grn <= 100 && blu >= 50 && blu <= 75) {
    color = "BLUE";
  }
  // RED Detection - Based on your data: R:70-75, G:141-148, B:129-135
  else if (red >= 65 && red <= 85 && grn >= 135 && grn <= 160 && blu >= 125 && blu <= 145) {
    color = "RED";
  }
  // GREEN Detection - Based on your data: R:76-90, G:70-79, B:88-99
  else if (red >= 70 && red <= 100 && grn >= 65 && grn <= 90 && blu >= 85 && blu <= 110) {
    color = "GREEN";
  }
  // YELLOW Detection - Red and Green high, Blue low
  else if (red >= 60 && red <= 90 && grn >= 60 && grn <= 90 && blu >= 100 && blu <= 130) {
    color = "YELLOW";
  }
  // ORANGE Detection - Red high, Green medium, Blue low
  else if (red >= 80 && red <= 110 && grn >= 90 && grn <= 120 && blu >= 110 && blu <= 140) {
    color = "ORANGE";
  }
  // PURPLE Detection - Red and Blue high, Green low
  else if (red >= 90 && red <= 120 && grn >= 110 && grn <= 140 && blu >= 70 && blu <= 100) {
    color = "PURPLE";
  }
  else {
    color = "UNKNOWN";
  }
}

// Optional: Manual Bluetooth control via Serial
void checkSerialCommands() {
  if (Serial.available()) {
    String command = Serial.readString();
    command.trim();
    
    if (command == "status") {
      Serial.println("=== SYSTEM STATUS ===");
      Serial.println("Color: " + color);
      Serial.println("RGB: " + String(red) + "," + String(grn) + "," + String(blu));
      Serial.println("Bluetooth: " + String(SerialBT.hasClient() ? "Connected" : "Available"));
    }
    else if (command == "bt_off") {
      BLUETOOTH_ENABLED = false;
      Serial.println("Bluetooth disabled");
    }
    else if (command == "bt_on") {
      BLUETOOTH_ENABLED = true;
      Serial.println("Bluetooth enabled");
    }
  }
}