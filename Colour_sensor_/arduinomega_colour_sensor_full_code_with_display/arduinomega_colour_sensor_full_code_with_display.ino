#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <SoftwareSerial.h>

// Initialize LCD with I2C address 0x27, 16 columns and 2 rows
LiquidCrystal_I2C lcd(0x27, 16, 2);

// For Bluetooth - using SoftwareSerial on Mega
SoftwareSerial SerialBT(10, 11); // RX, TX pins for Bluetooth

// Color Sensor Pins (Updated for Mega)
#define outPin A11  // Analog pin A11
#define s0 53
#define s1 51
#define s2 49
#define s3 47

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
  
  // Initialize Bluetooth SoftwareSerial
  if (BLUETOOTH_ENABLED) {
    SerialBT.begin(9600);
    Serial.println("Bluetooth Started! Using pins 10(RX), 11(TX)");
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
  
  // Initialize I2C LCD (Mega uses pins 20=SDA, 21=SCL)
  // Wire.begin() is called automatically in Arduino Mega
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
  
  // Check for serial commands
  checkSerialCommands();
  
  // Check for Bluetooth data
  if (BLUETOOTH_ENABLED) {
    checkBluetoothCommands();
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
  if (BLUETOOTH_ENABLED) {
    SerialBT.println(dataString);
  }
  
  // Additional detailed output when color changes
  if (colorChanged) {
    String changeString = ">>> Color Changed to: " + color + " <<<";
    Serial.println(changeString);
    if (BLUETOOTH_ENABLED) {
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
    if (SerialBT.available()) {
      lcd.print("B"); // B for Bluetooth connected
    } else {
      lcd.print("."); // Dot for Bluetooth available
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
  Serial.println("====================================");
  Serial.println("     ARDUINO MEGA COLOR DETECTOR");
  Serial.println("====================================");
  Serial.println("Output: Serial + LCD + Bluetooth");
  Serial.println("Color Sensor Pins:");
  Serial.println("S0=53, S1=51, S2=49, S3=47");
  Serial.println("OUT=A11, SDA=20, SCL=21");
  Serial.println("====================================");
  
  // Bluetooth Welcome
  if (BLUETOOTH_ENABLED) {
    SerialBT.println("====================================");
    SerialBT.println("     ARDUINO MEGA COLOR DETECTOR");
    SerialBT.println("====================================");
    SerialBT.println("Bluetooth Connected!");
    SerialBT.println("Ready for color detection...");
    SerialBT.println("====================================");
  }
  
  delay(2000);
  lcd.clear();
}

void getColor() {
  readRGB();
  
  // COMPLETELY REVISED COLOR DETECTION BASED ON YOUR NEW CALIBRATION DATA
  
  // // RED Detection - Based on your data: R=5-6, G=38-48, B=29-36
  // if (red >= 3 && red <= 8 && grn >= 35 && grn <= 55 && blu >= 25 && blu <= 40) {
  //   // For red, green is dominant in your sensor readings
  //   if (grn > red && grn > blu) {
  //     color = "RED";
  //   } else {
  //     color = "UNKNOWN";
  //   }
  // }
// // RED Detection - For TCS3200, red objects typically show LOW red values
//   // and HIGH green/blue values
//   if (red <= 15 && grn >= 15 && blu >= 15) {
//     // Additional check: Green should be highest or near highest
//     if (grn > red && grn >= blu) {
//       color = "RED";
//     } else {
//       color = "UNKNOWN";
//     }
//   }

// UPDATED RED Detection - Based on your NEW calibration data: R=4-5, G=17-18, B=13-14
  if (red >= 3 && red <= 6 && grn >= 15 && grn <= 20 && blu >= 12 && blu <= 15) {
    // For your red readings: red is very low, green is highest, blue is medium
    if (grn > red * 3 && grn > blu && blu > red) {
      color = "RED";
    } else {
      color = "UNKNOWN";
    }
  }


// UPDATED BLACK Detection - Based on your NEW calibration data: R=28-47, G=32-60, B=29-56
  else if (red >= 25 && red <= 65 && grn >= 30 && grn <= 70 && blu >= 25 && blu <= 65) {
    // For black detection, all values are in a medium-high range and relatively balanced
    // Check if all values are above a certain threshold and balanced
    if (red > 25 && grn > 25 && blu > 25 && 
        abs(red - grn) < 15 && abs(red - blu) < 15 && abs(grn - blu) < 15) {
      color = "BLACK";
    } else {
      color = "UNKNOWN";
    }
  }
  // GREEN Detection - Based on your data: R=14-23, G=3-5, B=8-16
  else if (red >= 12 && red <= 30 && grn >= 2 && grn <= 6 && blu >= 6 && blu <= 20) {
    // For green, red is relatively high compared to green in your readings
    if (red > grn * 3 && blu > grn) {
      color = "GREEN";
    } else {
      color = "UNKNOWN";
    }
  }
  // BLUE Detection - Based on your data: R=37-51, G=4-17, B=1-8
  // else if (red >= 35 && red <= 55 && grn >= 3 && grn <= 20 && blu >= 1 && blu <= 10) {
  //   // For blue, red is very high and blue is very low in your readings
  //   if (red > grn * 2 && blu < 10) {
  //     color = "BLUE";
  //   } else {
  //     color = "UNKNOWN";
  //   }
  // }
  // // blue Detection - All values should be relatively balanced and low
  // else if (red >= 20 && red <= 40 && grn >= 15 && grn <= 35 && blu >= 15 && blu <= 35) {
  //   // Check if values are balanced (similar to each other)
  //   if (abs(red - grn) < 15 && abs(red - blu) < 15 && abs(grn - blu) < 15) {
  //     color = "Blue";
  //   } else {
  //     color = "UNKNOWN";
  //   }
  // }

  // UPDATED BLUE Detection - Based on your NEW calibration data: R=9-11, G=11-12, B=5-6
  else if (red >= 8 && red <= 12 && grn >= 10 && grn <= 13 && blu >= 4 && blu <= 7) {
    // For your new blue readings, red and green are similar, blue is lower
    if (abs(red - grn) <= 2 && blu < red && blu < grn) {
      color = "BLUE";
    } else {
      color = "UNKNOWN";
    }
  }

 // UPDATED WHITE Detection - Based on your NEW calibration data: R=3-4, G=3-4, B=3-3
  else if (red >= 2 && red <= 5 && grn >= 2 && grn <= 5 && blu >= 2 && blu <= 5) {
    // For white detection, all values are very low and very close to each other
    // Check if all values are within a very tight range
    if (abs(red - grn) <= 1 && abs(red - blu) <= 1 && abs(grn - blu) <= 1) {
      color = "WHITE";
    } else {
      color = "UNKNOWN";
    }
  }



  // BLACK Detection - All values should be very high (inverse relationship in some sensors)
  else if (red > 80 && grn > 80 && blu > 80) {
    color = "BLACK";
  }
  else {
    color = "UNKNOWN";
  }
}

// Check for Serial commands
void checkSerialCommands() {
  if (Serial.available()) {
    String command = Serial.readString();
    command.trim();
    
    if (command == "status") {
      Serial.println("=== SYSTEM STATUS ===");
      Serial.println("Color: " + color);
      Serial.println("RGB: " + String(red) + "," + String(grn) + "," + String(blu));
      Serial.println("Bluetooth: " + String(BLUETOOTH_ENABLED ? "Enabled" : "Disabled"));
    }
    else if (command == "bt_off") {
      BLUETOOTH_ENABLED = false;
      Serial.println("Bluetooth disabled");
    }
    else if (command == "bt_on") {
      BLUETOOTH_ENABLED = true;
      Serial.println("Bluetooth enabled");
    }
    else if (command == "calibrate") {
      Serial.println("=== CURRENT CALIBRATION ===");
      Serial.println("RED: R=3-8, G=35-55, B=25-40");
      Serial.println("GREEN: R=12-30, G=2-6, B=6-20");
      Serial.println("BLUE: R=35-55, G=3-20, B=1-10");
      Serial.println("WHITE: Balanced values R=20-40, G=15-35, B=15-35");
    }
  }
}

// Check for Bluetooth commands
void checkBluetoothCommands() {
  if (SerialBT.available()) {
    String command = SerialBT.readString();
    command.trim();
    
    if (command == "status") {
      SerialBT.println("=== SYSTEM STATUS ===");
      SerialBT.println("Color: " + color);
      SerialBT.println("RGB: " + String(red) + "," + String(grn) + "," + String(blu));
    }
    else if (command == "calibrate") {
      SerialBT.println("=== CURRENT CALIBRATION ===");
      SerialBT.println("RED: R=3-8, G=35-55, B=25-40");
      SerialBT.println("GREEN: R=12-30, G=2-6, B=6-20");
      SerialBT.println("BLUE: R=35-55, G=3-20, B=1-10");
      SerialBT.println("WHITE: Balanced values R=20-40, G=15-35, B=15-35");
    }
  }
}