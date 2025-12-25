// Color Sensor Pins (Updated for Mega)
#define outPin A11  // Analog pin A11
#define s0 53
#define s1 51
#define s2 49
#define s3 47

// Variables
int red, grn, blu;
int avgValue;
int diffR, diffG, diffB;
int maxDiff;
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
  Serial.println("Noise Reduction Method:");
  Serial.println("avg = (R+G+B)/3");
  Serial.println("diff = avg - color_value");
  Serial.println("MAXIMUM positive diff = REFLECTED color");
  Serial.println("====================================");
  Serial.println("Ready for color detection...");
  Serial.println("====================================");
  Serial.println();
}

void loop() {
  getColor();
  
  // Check if color changed
  colorChanged = (color != previousColor);
  
  // Print all values to Serial Monitor
  Serial.print("R="); Serial.print(red);
  Serial.print(", G="); Serial.print(grn);
  Serial.print(", B="); Serial.println(blu);
  
  Serial.print("avg = ("); Serial.print(red);
  Serial.print("+"); Serial.print(grn);
  Serial.print("+"); Serial.print(blu);
  Serial.print(")/3 = "); Serial.println(avgValue);
  
  Serial.print("avg-R = "); Serial.print(avgValue);
  Serial.print(" - "); Serial.print(red);
  Serial.print(" = "); Serial.println(diffR);
  
  Serial.print("avg-G = "); Serial.print(avgValue);
  Serial.print(" - "); Serial.print(grn);
  Serial.print(" = "); Serial.println(diffG);
  
  Serial.print("avg-B = "); Serial.print(avgValue);
  Serial.print(" - "); Serial.print(blu);
  Serial.print(" = "); Serial.println(diffB);
  
  Serial.print("MAX(avg-R, avg-G, avg-B) = ");
  Serial.println(maxDiff);
  
  Serial.print("Detected Color: ");
  Serial.println(color);
  
  if (colorChanged) {
    Serial.println(">>> Color Changed! <<<");
    previousColor = color;
  }
  
  Serial.println("------------------------------------");
  
  delay(500);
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
  
  // Calculate average
  avgValue = (red + grn + blu) / 3;
  
  // Calculate differences
  diffR = avgValue - red;
  diffG = avgValue - grn;
  diffB = avgValue - blu;
  
  // Find MAXIMUM difference (most positive)
  maxDiff = max(max(diffR, diffG), diffB);
  
  // FIRST: Check for WHITE (all values are equal or very close)
  // According to your calibration: R=3-4, G=3-4, B=3-3 for WHITE
  if (red >= 2 && red <= 6 && grn >= 2 && grn <= 6 && blu >= 2 && blu <= 6) {
    // Check if all values are very close to each other (within 1 unit)
    if (abs(red - grn) <= 1 && abs(red - blu) <= 1 && abs(grn - blu) <= 1) {
      color = "WHITE";
      return; // Exit early - don't check other colors
    }
  }
  
  // SECOND: Check for BLACK
  // According to your calibration: R=28-47, G=32-60, B=29-56 for BLACK
  if (red >= 25 && red <= 65 && grn >= 30 && grn <= 70 && blu >= 25 && blu <= 65) {
    // For black detection, all values are relatively balanced
    if (red > 25 && grn > 25 && blu > 25 && 
        abs(red - grn) < 15 && abs(red - blu) < 15 && abs(grn - blu) < 15) {
      color = "BLACK";
      return; // Exit early
    }
  }
  
  // THIRD: Use the maximum difference logic for primary colors
  // But we need to make sure differences are significant enough
  
  // Check if all differences are very close (within 1-2 units)
  // This happens when colors are balanced (like WHITE, but we already checked that)
  if (abs(diffR - diffG) <= 1 && abs(diffR - diffB) <= 1 && abs(diffG - diffB) <= 1) {
    // All differences are almost equal
    // Check if this is actually a secondary color or UNKNOWN
    if (red < 10 && grn < 10 && blu < 10) {
      color = "WHITE"; // Already checked, but just in case
    } else {
      // Could be a balanced color like GRAY or a secondary color
      // Let's check for secondary colors based on raw values
      
      // Check for YELLOW (Red + Green)
      if (red > 10 && grn > 10 && blu < red/2 && blu < grn/2) {
        color = "YELLOW";
      }
      // Check for MAGENTA (Red + Blue)
      else if (red > 10 && blu > 10 && grn < red/2 && grn < blu/2) {
        color = "MAGENTA";
      }
      // Check for CYAN (Green + Blue)
      else if (grn > 10 && blu > 10 && red < grn/2 && red < blu/2) {
        color = "CYAN";
      }
      else {
        color = "UNKNOWN (BALANCED)";
      }
    }
  } 
  else {
    // Differences are not equal, so we can use maximum difference logic
    
    // Check which channel has the maximum positive difference
    // But only if the maximum is significantly larger than others
    if (maxDiff == diffR && diffR > diffG + 2 && diffR > diffB + 2) {
      // Red has significantly maximum positive difference
      color = "RED";
    } 
    else if (maxDiff == diffG && diffG > diffR + 2 && diffG > diffB + 2) {
      // Green has significantly maximum positive difference
      color = "GREEN";
    } 
    else if (maxDiff == diffB && diffB > diffR + 2 && diffB > diffG + 2) {
      // Blue has significantly maximum positive difference
      color = "BLUE";
    }
    else {
      // No clear maximum - check your original calibration ranges
      
      // RED Detection - Based on your calibration: R=4-5, G=17-18, B=13-14
      if (red >= 3 && red <= 6 && grn >= 15 && grn <= 20 && blu >= 12 && blu <= 15) {
        if (grn > red * 3 && grn > blu && blu > red) {
          color = "RED";
        } else {
          color = "UNKNOWN";
        }
      }
      // GREEN Detection - Based on your calibration: R=14-23, G=3-5, B=8-16
      else if (red >= 12 && red <= 30 && grn >= 2 && grn <= 6 && blu >= 6 && blu <= 20) {
        if (red > grn * 3 && blu > grn) {
          color = "GREEN";
        } else {
          color = "UNKNOWN";
        }
      }
      // BLUE Detection - Based on your calibration: R=9-11, G=11-12, B=5-6
      else if (red >= 8 && red <= 12 && grn >= 10 && grn <= 13 && blu >= 4 && blu <= 7) {
        if (abs(red - grn) <= 2 && blu < red && blu < grn) {
          color = "BLUE";
        } else {
          color = "UNKNOWN";
        }
      }
      else {
        // Check for other colors
        if (red < 10 && grn < 10 && blu < 10) {
          color = "WHITE";
        }
        else if (red > 25 && grn > 25 && blu > 25) {
          color = "BLACK";
        }
        else {
          color = "UNKNOWN";
        }
      }
    }
  }
}