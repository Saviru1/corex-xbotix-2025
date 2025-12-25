// Color Sensor Pins (Updated for Mega)
#define outPin A11  // Analog pin A11
#define s0 53
#define s1 51
#define s2 49
#define s3 47

// Variables
int red, grn, blu;
String color = "";
String previousColor = "";
bool colorChanged = false;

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
  
  Serial.println("====================================");
  Serial.println("     ARDUINO MEGA COLOR DETECTOR");
  Serial.println("====================================");
  Serial.println("Color Sensor Pins:");
  Serial.println("S0=53, S1=51, S2=49, S3=47");
  Serial.println("OUT=A11");
  Serial.println("====================================");
  Serial.println("Ready for color detection...");
  Serial.println("====================================");
}

void loop() {
  getColor();
  
  // Check if color changed
  colorChanged = (color != previousColor);
  
  // Print to Serial Monitor
  String dataString = "R=" + String(red) + " G=" + String(grn) + " B=" + String(blu) + " - " + color;
  Serial.println(dataString);
  
  if (colorChanged) {
    String changeString = ">>> Color Changed to: " + color + " <<<";
    Serial.println(changeString);
    previousColor = color;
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

void getColor() {
  readRGB();
  
  // RED Detection - Based on calibration data: R=4-5, G=17-18, B=13-14
  if (red >= 3 && red <= 6 && grn >= 15 && grn <= 20 && blu >= 12 && blu <= 15) {
    // For red readings: red is very low, green is highest, blue is medium
    if (grn > red * 3 && grn > blu && blu > red) {
      color = "RED";
    } else {
      color = "UNKNOWN";
    }
  }
  
  // BLACK Detection - Based on calibration data: R=28-47, G=32-60, B=29-56
  else if (red >= 25 && red <= 65 && grn >= 30 && grn <= 70 && blu >= 25 && blu <= 65) {
    // For black detection, all values are in a medium-high range and relatively balanced
    if (red > 25 && grn > 25 && blu > 25 && 
        abs(red - grn) < 15 && abs(red - blu) < 15 && abs(grn - blu) < 15) {
      color = "BLACK";
    } else {
      color = "UNKNOWN";
    }
  }
  
  // GREEN Detection - Based on calibration data: R=14-23, G=3-5, B=8-16
  else if (red >= 12 && red <= 30 && grn >= 2 && grn <= 6 && blu >= 6 && blu <= 20) {
    // For green, red is relatively high compared to green
    if (red > grn * 3 && blu > grn) {
      color = "GREEN";
    } else {
      color = "UNKNOWN";
    }
  }
  
  // BLUE Detection - Based on calibration data: R=9-11, G=11-12, B=5-6
  else if (red >= 8 && red <= 12 && grn >= 10 && grn <= 13 && blu >= 4 && blu <= 7) {
    // For blue readings, red and green are similar, blue is lower
    if (abs(red - grn) <= 2 && blu < red && blu < grn) {
      color = "BLUE";
    } else {
      color = "UNKNOWN";
    }
  }
  
  // WHITE Detection - Based on calibration data: R=3-4, G=3-4, B=3-3
  else if (red >= 2 && red <= 5 && grn >= 2 && grn <= 5 && blu >= 2 && blu <= 5) {
    // For white detection, all values are very low and very close to each other
    if (abs(red - grn) <= 1 && abs(red - blu) <= 1 && abs(grn - blu) <= 1) {
      color = "WHITE";
    } else {
      color = "UNKNOWN";
    }
  }
  else {
    color = "UNKNOWN";
  }
}