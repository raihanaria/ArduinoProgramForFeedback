#include <SoftwareSerial.h>
#include <DFRobotDFPlayerMini.h>
#include <Wire.h>
#include <MPU6050.h>
#include <SPI.h>
#include <SD.h>

// -------------------- DFPlayer --------------------
SoftwareSerial mySoftwareSerial(10, 11); // RX, TX
DFRobotDFPlayerMini myDFPlayer;

// -------------------- Haptic --------------------
const int hapticPin1 = 9;
const int hapticPin2 = 8;
const int pwmValue = 150;

const unsigned long totalDuration = 3000;
const unsigned long pulseOn = 200;
const unsigned long pulseOff = 300;

unsigned long lastPulseTime1 = 0, hapticEndTime1 = 0;
bool hapticActive1 = false, hapticState1 = false;

unsigned long lastPulseTime2 = 0, hapticEndTime2 = 0;
bool hapticActive2 = false, hapticState2 = false;

// -------------------- Ultrasonic & Buzzer --------------------
const int trigPins[5]  = {25, 29, 33, 37, 41};
const int echoPins[5]  = {23, 27, 31, 35, 39};
const int buzzers[5]   = {2, 3, 4, 5, 6};
const int tonesHz[5]   = {1600, 2500, 2800, 2800, 2100};
const float thresholdDistance = 100.0;

unsigned long lastSensorTime = 0;
const unsigned long sensorInterval = 200; // Diperlambat untuk stability
int sensorIndex = 0;

// -------------------- Buzzer Pattern Variables --------------------
struct BuzzerPattern {
  bool active;
  int buzzerPin;
  int frequency;
  int currentStep;
  int totalSteps;
  unsigned long stepDuration[10];
  bool stepTone[10];
  unsigned long lastStepTime;
  unsigned long patternStartTime;
  bool patternComplete;
};

BuzzerPattern buzzerPatterns[5];

// -------------------- Storage untuk data logging --------------------
float storedDistances[5] = {-1, -1, -1, -1, -1};

// -------------------- MPU6050 & Kalman Filter --------------------
MPU6050 mpu;
float Q = 0.001;
float R = 0.1;
float P_accel = 1, K_accel;
float X_accel = 0;
float P_gyro = 1, K_gyro;
float X_gyro = 0;
const float GRAVITY = 9.81;

unsigned long lastMPUTime = 0;
const unsigned long mpuInterval = 150; // Diperlambat

// Store filtered accelerometer data for logging
float accelX_filtered = 0.0;
bool mpuDataValid = false;

// -------------------- SD Card - SIMPLIFIED & ROBUST --------------------
const int chipSelect = 53;
bool sdCardReady = false;
bool sdCardEnabled = true; // Flag to disable SD operations if failing

// Simplified data logging - no buffer, direct write less frequently
unsigned long lastLogTime = 0;
const unsigned long logInterval = 3000; // Write every 3 seconds only

// SD Card status tracking
int sdWriteFailures = 0;
const int maxSDFailures = 5; // Disable SD after 5 consecutive failures

// -------------------- Setup --------------------
void setup() {
  Serial.begin(9600);
  mySoftwareSerial.begin(9600);
  
  // Initialize DFPlayer
  if (!myDFPlayer.begin(mySoftwareSerial)) {
    Serial.println("DFPlayer FAIL");
    while (true);
  }
  myDFPlayer.volume(25);

  // Initialize ultrasonic sensors and buzzers
  for (int i = 0; i < 5; i++) {
    pinMode(trigPins[i], OUTPUT);
    pinMode(echoPins[i], INPUT);
    pinMode(buzzers[i], OUTPUT);
    noTone(buzzers[i]);
  }

  // Initialize haptic motors
  pinMode(hapticPin1, OUTPUT);
  pinMode(hapticPin2, OUTPUT);
  analogWrite(hapticPin1, 0);
  analogWrite(hapticPin2, 0);

  // Initialize MPU6050
  Wire.begin();
  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("MPU FAIL");
  }

  // Initialize SD Card - ROBUST
  initSDCardRobust();
  initializeBuzzerPatterns();

  Serial.println("READY");
}

// -------------------- Loop - STREAMLINED --------------------
void loop() {
  // PRIORITY 1: Handle serial input immediately
  handleSerialInput();
  
  // PRIORITY 2: Essential feedback systems
  handleHaptic();
  handleBuzzerPatterns();
  
  // PRIORITY 3: Sensors (less frequent)
  handleUltrasonic();
  handleMPU();
  
  // PRIORITY 4: Data logging (least frequent)
  if (sdCardEnabled) {
    handleDataLogging();
  }
}

// -------------------- Serial Input - ULTRA FAST --------------------
void handleSerialInput() {
  if (Serial.available()) {
    char input = Serial.read();
    
    // INSTANT RESPONSE - no debugging prints
    switch (input) {
      case '1':
        myDFPlayer.playMp3Folder(1);
        Serial.println("1");
        break;
      case '2':
        myDFPlayer.playMp3Folder(2);
        Serial.println("2");
        break;
      case '3':
        myDFPlayer.playMp3Folder(3);
        Serial.println("3");
        break;
      case '4':
        myDFPlayer.playMp3Folder(4);
        Serial.println("4");
        break;
      case '5':
        startHaptic1();
        Serial.println("5");
        break;
      case '6':
        startHaptic2();
        Serial.println("6");
        break;
      case 's':
        // Manual save with immediate response
        Serial.println("SAVE");
        if (sdCardEnabled) {
          forceLogData();
        }
        break;
      case 'd':
        // SD card diagnostics
        diagnosSDCard();
        break;
      case 'r':
        // Reset SD card
        resetSDCard();
        break;
    }
  }
}

// -------------------- Haptic Functions --------------------
void startHaptic1() {
  hapticActive1 = true;
  hapticEndTime1 = millis() + totalDuration;
  lastPulseTime1 = millis();
  hapticState1 = true;
  analogWrite(hapticPin1, pwmValue);
}

void startHaptic2() {
  hapticActive2 = true;
  hapticEndTime2 = millis() + totalDuration;
  lastPulseTime2 = millis();
  hapticState2 = true;
  analogWrite(hapticPin2, pwmValue);
}

void handleHaptic() {
  unsigned long now = millis();

  if (hapticActive1) {
    if (now >= hapticEndTime1) {
      analogWrite(hapticPin1, 0);
      hapticActive1 = false;
    } else if ((hapticState1 && now - lastPulseTime1 >= pulseOn) ||
               (!hapticState1 && now - lastPulseTime1 >= pulseOff)) {
      hapticState1 = !hapticState1;
      analogWrite(hapticPin1, hapticState1 ? pwmValue : 0);
      lastPulseTime1 = now;
    }
  }

  if (hapticActive2) {
    if (now >= hapticEndTime2) {
      analogWrite(hapticPin2, 0);
      hapticActive2 = false;
    } else if ((hapticState2 && now - lastPulseTime2 >= pulseOn) ||
               (!hapticState2 && now - lastPulseTime2 >= pulseOff)) {
      hapticState2 = !hapticState2;
      analogWrite(hapticPin2, hapticState2 ? pwmValue : 0);
      lastPulseTime2 = now;
    }
  }
}

// -------------------- Ultrasonic - SILENT --------------------
void handleUltrasonic() {
  unsigned long now = millis();
  if (now - lastSensorTime >= sensorInterval) {
    float distance = readUltrasonicFast(trigPins[sensorIndex], echoPins[sensorIndex]);
    storedDistances[sensorIndex] = distance;

    // Auto-trigger buzzer for obstacles
    if (distance > 0 && distance < thresholdDistance) {
      startBuzzerPattern(sensorIndex);
    } else {
      stopBuzzerPattern(sensorIndex);
    }

    sensorIndex = (sensorIndex + 1) % 5;
    lastSensorTime = now;
  }
}

// -------------------- MPU6050 - SILENT --------------------
void handleMPU() {
  unsigned long now = millis();
  if (now - lastMPUTime >= mpuInterval) {
    if (mpu.testConnection()) {
      int16_t ax, ay, az;
      mpu.getAcceleration(&ax, &ay, &az);
      
      float accelX_raw = ax / 16384.0; // Convert to 'g' units
      accelX_filtered = kalmanFilter(accelX_raw, &X_accel, &P_accel, &K_accel);
      mpuDataValid = true;
    } else {
      mpuDataValid = false;
    }
    lastMPUTime = now;
  }
}

// -------------------- SD Card - ROBUST & SIMPLE --------------------
void initSDCardRobust() {
  Serial.print("SD INIT...");
  
  if (!SD.begin(chipSelect)) {
    Serial.println("SD FAIL");
    sdCardReady = false;
    sdCardEnabled = false;
    return;
  }
  
  // Test write capability immediately
  File testFile = SD.open("test.txt", FILE_WRITE);
  if (!testFile) {
    Serial.println("SD WRITE FAIL");
    sdCardReady = false;
    sdCardEnabled = false;
    return;
  }
  
  testFile.println("TEST");
  testFile.close();
  
  // Clean up test file
  SD.remove("test.txt");
  
  // Remove old data file to start fresh
  if (SD.exists("data.txt")) {
    SD.remove("data.txt");
  }
  
  sdCardReady = true;
  sdWriteFailures = 0;
  Serial.println("SD OK");
}

void handleDataLogging() {
  unsigned long now = millis();
  if (!sdCardReady || (now - lastLogTime < logInterval)) {
    return;
  }
  
  // Try to write data
  File dataFile = SD.open("data.txt", FILE_WRITE);
  if (!dataFile) {
    sdWriteFailures++;
    Serial.print("SD FAIL ");
    Serial.println(sdWriteFailures);
    
    if (sdWriteFailures >= maxSDFailures) {
      Serial.println("SD DISABLED");
      sdCardEnabled = false;
    }
    return;
  }
  
  // Write timestamp
  dataFile.print("[");
  dataFile.print(now);
  dataFile.print("ms] ");
  
  // Write ultrasonic data
  for (int i = 0; i < 5; i++) {
    dataFile.print("US");
    dataFile.print(i + 1);
    dataFile.print(": ");
    dataFile.print(storedDistances[i]);
    dataFile.print("cm");
    if (i < 4) dataFile.print(", ");
  }
  
  // Write MPU AccelX filtered data
  if (mpuDataValid) {
    dataFile.print(", AccelX_Filtered: ");
    dataFile.print(accelX_filtered, 4);
    dataFile.print("g");
    
    // Convert to m/s² for wheelchair acceleration analysis
    float accelX_ms2 = accelX_filtered * GRAVITY;
    dataFile.print(" (");
    dataFile.print(accelX_ms2, 4);
    dataFile.print("m/s²)");
  } else {
    dataFile.print(", AccelX_Filtered: ERROR");
  }
  
  dataFile.println(); // New line
  dataFile.close();
  
  // Reset failure counter on success
  sdWriteFailures = 0;
  lastLogTime = now;
}

void forceLogData() {
  if (!sdCardReady) return;
  
  File dataFile = SD.open("data.txt", FILE_WRITE);
  if (dataFile) {
    dataFile.print("[MANUAL ");
    dataFile.print(millis());
    dataFile.print("ms] ");
    
    // Write ultrasonic data
    for (int i = 0; i < 5; i++) {
      dataFile.print("US");
      dataFile.print(i + 1);
      dataFile.print(": ");
      dataFile.print(storedDistances[i]);
      dataFile.print("cm");
      if (i < 4) dataFile.print(", ");
    }
    
    // Write current AccelX data
    if (mpuDataValid) {
      dataFile.print(", AccelX_Filtered: ");
      dataFile.print(accelX_filtered, 4);
      dataFile.print("g");
      
      float accelX_ms2 = accelX_filtered * GRAVITY;
      dataFile.print(" (");
      dataFile.print(accelX_ms2, 4);
      dataFile.print("m/s²)");
    } else {
      dataFile.print(", AccelX_Filtered: ERROR");
    }
    
    dataFile.println();
    dataFile.close();
    Serial.println("SAVED");
  } else {
    Serial.println("SAVE FAIL");
  }
}

void diagnosSDCard() {
  Serial.print("SD Ready: ");
  Serial.println(sdCardReady ? "YES" : "NO");
  Serial.print("SD Enabled: ");
  Serial.println(sdCardEnabled ? "YES" : "NO");
  Serial.print("Failures: ");
  Serial.println(sdWriteFailures);
  
  // Show current sensor data
  Serial.print("Current AccelX: ");
  if (mpuDataValid) {
    Serial.print(accelX_filtered, 4);
    Serial.print("g (");
    Serial.print(accelX_filtered * GRAVITY, 4);
    Serial.println("m/s²)");
  } else {
    Serial.println("ERROR");
  }
  
  if (SD.exists("data.txt")) {
    File dataFile = SD.open("data.txt");
    if (dataFile) {
      Serial.print("File size: ");
      Serial.println(dataFile.size());
      
      // Show last few lines
      Serial.println("Last entries:");
      int lineCount = 0;
      String line = "";
      while (dataFile.available() && lineCount < 3) {
        char c = dataFile.read();
        if (c == '\n') {
          if (line.length() > 0) {
            Serial.println(line);
            lineCount++;
          }
          line = "";
        } else {
          line += c;
        }
      }
      dataFile.close();
    }
  } else {
    Serial.println("No data file");
  }
}

void resetSDCard() {
  Serial.println("SD RESET");
  sdCardEnabled = true;
  sdWriteFailures = 0;
  initSDCardRobust();
}

// -------------------- Ultrasonic Function --------------------
float readUltrasonicFast(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 12000); // Reduced timeout
  if (duration == 0) return -1.0;
  return duration * 0.034 / 2.0;
}

// -------------------- Kalman Filter --------------------
float kalmanFilter(float measurement, float* X, float* P, float* K) {
  float X_pred = *X;
  float P_pred = *P + Q;
  
  *K = P_pred / (P_pred + R);
  *X = X_pred + (*K) * (measurement - X_pred);
  *P = (1 - (*K)) * P_pred;
  
  return *X;
}

// -------------------- Buzzer Pattern Functions --------------------
void initializeBuzzerPatterns() {
  buzzerPatterns[0] = {false, buzzers[0], tonesHz[0], 0, 6, 
                       {150, 100, 150, 100, 150, 300}, 
                       {true, false, true, false, true, false}, 
                       0, 0, false};
  
  buzzerPatterns[1] = {false, buzzers[1], tonesHz[1], 0, 4, 
                       {400, 200, 400, 400}, 
                       {true, false, true, false}, 
                       0, 0, false};
  
  buzzerPatterns[2] = {false, buzzers[2], tonesHz[2], 0, 4, 
                       {150, 100, 400, 350}, 
                       {true, false, true, false}, 
                       0, 0, false};
  
  buzzerPatterns[3] = {false, buzzers[3], tonesHz[3], 0, 4, 
                       {400, 100, 150, 350}, 
                       {true, false, true, false}, 
                       0, 0, false};
  
  buzzerPatterns[4] = {false, buzzers[4], tonesHz[4], 0, 6, 
                       {150, 100, 150, 100, 300, 300}, 
                       {true, false, true, false, true, false}, 
                       0, 0, false};
}

void startBuzzerPattern(int buzzerIndex) {
  if (!buzzerPatterns[buzzerIndex].active) {
    buzzerPatterns[buzzerIndex].active = true;
    buzzerPatterns[buzzerIndex].currentStep = 0;
    buzzerPatterns[buzzerIndex].lastStepTime = millis();
    buzzerPatterns[buzzerIndex].patternStartTime = millis();
    buzzerPatterns[buzzerIndex].patternComplete = false;
    
    if (buzzerPatterns[buzzerIndex].stepTone[0]) {
      tone(buzzerPatterns[buzzerIndex].buzzerPin, buzzerPatterns[buzzerIndex].frequency);
    }
  }
}

void stopBuzzerPattern(int buzzerIndex) {
  if (buzzerPatterns[buzzerIndex].active) {
    buzzerPatterns[buzzerIndex].active = false;
    noTone(buzzerPatterns[buzzerIndex].buzzerPin);
  }
}

void handleBuzzerPatterns() {
  unsigned long now = millis();
  
  for (int i = 0; i < 5; i++) {
    if (buzzerPatterns[i].active) {
      BuzzerPattern* pattern = &buzzerPatterns[i];
      
      if (now - pattern->lastStepTime >= pattern->stepDuration[pattern->currentStep]) {
        pattern->currentStep++;
        pattern->lastStepTime = now;
        
        if (pattern->currentStep >= pattern->totalSteps) {
          pattern->currentStep = 0;
          pattern->patternStartTime = now;
        }
        
        if (pattern->stepTone[pattern->currentStep]) {
          tone(pattern->buzzerPin, pattern->frequency);
        } else {
          noTone(pattern->buzzerPin);
        }
      }
    }
  }
}
