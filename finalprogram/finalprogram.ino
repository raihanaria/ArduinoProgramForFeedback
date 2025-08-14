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
const int tonesHz[5]   = {2800, 2500, 2800, 2800, 2800};  // Nada berbeda
const float thresholdDistance = 50.0;

unsigned long lastSensorTime = 0;
const unsigned long sensorInterval = 200; // Waktu antar pembacaan sensor
int sensorIndex = 0;

// -------------------- Buzzer Pattern Variables --------------------
struct BuzzerPattern {
  bool active;
  int buzzerPin;
  int frequency;
  int currentStep;
  int totalSteps;
  unsigned long stepDuration[10]; // Maksimal 10 step
  bool stepTone[10]; // true = bunyi, false = diam
  unsigned long lastStepTime;
  unsigned long patternStartTime;
  bool patternComplete;
};

BuzzerPattern buzzerPatterns[5];

// -------------------- Storage untuk data logging --------------------
float storedDistances[5] = {-1, -1, -1, -1, -1}; // Buffer untuk menyimpan data ultrasonik

// -------------------- MPU6050 & Kalman Filter --------------------
MPU6050 mpu;
float Q = 0.001; // Process noise covariance
float R = 0.1;   // Measurement noise covariance
float P_accel = 1, K_accel;
float X_accel = 0; // Estimated acceleration value
float P_gyro = 1, K_gyro;
float X_gyro = 0; // Estimated gyro value
const float GRAVITY = 9.81; // Gravitational constant in m/s^2

unsigned long lastMPUTime = 0;
const unsigned long mpuInterval = 150; // 20 Hz sampling rate

// -------------------- SD Card --------------------
const int chipSelect = 53; // SD card CS pin (for Arduino Mega)
File dataFile;
bool sdCardReady = false;

unsigned long lastLogTime = 0;
const unsigned long logInterval = 3000; // Log every 200ms

// -------------------- Setup --------------------
void setup() {
  Serial.begin(9600);
  mySoftwareSerial.begin(9600);
  
  // Initialize DFPlayer
  if (!myDFPlayer.begin(mySoftwareSerial)) {
    Serial.println("Gagal koneksi DFPlayer Mini.");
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
  if (mpu.testConnection()) {
    Serial.println("MPU6050 connection successful");
  } else {
    Serial.println("MPU6050 connection failed");
  }

  // Initialize SD Card
  pinMode(chipSelect, OUTPUT);
  if (SD.begin(chipSelect)) {
    Serial.println("SD card initialized successfully");
    sdCardReady = true;
    
    // Test SD card write capability
    Serial.println("Testing SD card write...");
    File testFile = SD.open("test.txt", FILE_WRITE);
    if (testFile) {
      testFile.println("SD card test successful");
      testFile.close();
      Serial.println("SD card write test: SUCCESS");
      
      // Remove test file
      SD.remove("test.txt");
      
      // Try to remove existing sensor_data.txt if it exists
      if (SD.exists("sensor_data.txt")) {
        Serial.println("Removing existing sensor_data.txt...");
        SD.remove("sensor_data.txt");
        delay(100); // Small delay after file removal
      }
      
      // Create/open single data file with simpler approach
      Serial.println("Creating new sensor_data.txt...");
      dataFile = SD.open("sensor_data.txt", FILE_WRITE);
      if (dataFile) {
        dataFile.println("=== SENSOR DATA LOG ===");
        dataFile.flush(); // Force write
        dataFile.close();
        Serial.println("Sensor data log file created successfully");
        
        // Verify file was created
        if (SD.exists("sensor_data.txt")) {
          Serial.println("File verification: SUCCESS");
        } else {
          Serial.println("File verification: FAILED");
          sdCardReady = false;
        }
      } else {
        Serial.println("ERROR: Cannot create sensor_data.txt");
        Serial.println("Trying alternative filename...");
        
        // Try alternative filename
        dataFile = SD.open("data.txt", FILE_WRITE);
        if (dataFile) {
          dataFile.println("=== SENSOR DATA LOG ===");
          dataFile.close();
          Serial.println("Alternative file 'data.txt' created successfully");
        } else {
          Serial.println("Alternative file creation also failed");
          sdCardReady = false;
        }
      }
    } else {
      Serial.println("SD card write test: FAILED");
      Serial.println("Possible causes: SD card full, corrupted, or wrong format");
      sdCardReady = false;
    }
  } else {
    Serial.println("SD card initialization failed");
    Serial.println("Check: SD card inserted, wiring, and card format (FAT32)");
    sdCardReady = false;
  }

  // Initialize buzzer patterns
  initializeBuzzerPatterns();

  Serial.println("System ready.");
}

// -------------------- Loop --------------------
void loop() {
  handleSerialInput();
  handleHaptic();
  handleUltrasonic();
  handleMPU();
  handleDataLogging();
  handleBuzzerPatterns(); // Handle buzzer patterns
}

// -------------------- Fungsi: Serial Input --------------------
void handleSerialInput() {
  if (Serial.available()) {
    char input = Serial.read();
    switch (input) {
      case '1':
        myDFPlayer.playMp3Folder(1);
        Serial.println("Mainkan suara 1");
        break;
      case '2':
        myDFPlayer.playMp3Folder(2);
        Serial.println("Mainkan suara 2");
        break;
      case '3':
        myDFPlayer.playMp3Folder(3);
        Serial.println("Mainkan suara 3");
        break;
      case '4':
        myDFPlayer.playMp3Folder(4);
        Serial.println("Mainkan suara 4");
        break;
      case '5':
        hapticActive1 = true;
        hapticEndTime1 = millis() + totalDuration;
        lastPulseTime1 = millis();
        hapticState1 = true;
        analogWrite(hapticPin1, pwmValue);
        Serial.println("Haptic kanan mulai");
        break;
      case '6':
        hapticActive2 = true;
        hapticEndTime2 = millis() + totalDuration;
        lastPulseTime2 = millis();
        hapticState2 = true;
        analogWrite(hapticPin2, pwmValue);
        Serial.println("Haptic kiri mulai");
        break;
      case 's':
        // Manual save data to SD card
        Serial.println("Manual save triggered");
        break;
    }
  }
}

// -------------------- Fungsi: Haptic Feedback --------------------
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

// -------------------- Fungsi: Pembacaan Sensor --------------------
void handleUltrasonic() {
  unsigned long now = millis();
  if (now - lastSensorTime >= sensorInterval) {
    float distance = readUltrasonic(trigPins[sensorIndex], echoPins[sensorIndex]);

    // Simpan data ke buffer untuk logging
    storedDistances[sensorIndex] = distance;

    Serial.print("Sensor ");
    Serial.print(sensorIndex);
    Serial.print(" : ");
    Serial.print(distance);
    Serial.println(" cm");

    // Trigger buzzer pattern jika deteksi obstacle
    if (distance > 0 && distance < thresholdDistance) {
      startBuzzerPattern(sensorIndex);
    } else {
      stopBuzzerPattern(sensorIndex);
    }

    sensorIndex = (sensorIndex + 1) % 5;
    lastSensorTime = now;
  }
}

// -------------------- Fungsi: MPU6050 --------------------
void handleMPU() {
  unsigned long now = millis();
  if (now - lastMPUTime >= mpuInterval) {
    // Read raw data from MPU6050
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    // Convert to meaningful units
    float accelX_raw = ax / 16384.0; // Convert to 'g' units
    float accelY_raw = ay / 16384.0;
    float accelZ_raw = az / 16384.0;
    float gyroX_raw = gx / 131.0;    // Convert to degrees/sec
    float gyroY_raw = gy / 131.0;
    float gyroZ_raw = gz / 131.0;

    // Apply Kalman filter to acceleration (example for X-axis)
    float accelX_filtered = kalmanFilter(accelX_raw, &X_accel, &P_accel, &K_accel);
    float accelY_filtered = kalmanFilter(accelY_raw, &X_accel, &P_accel, &K_accel);
    float accelZ_filtered = kalmanFilter(accelZ_raw, &X_accel, &P_accel, &K_accel);

    // Apply Kalman filter to gyroscope (example for X-axis)
    float gyroX_filtered = kalmanFilter(gyroX_raw, &X_gyro, &P_gyro, &K_gyro);
    float gyroY_filtered = kalmanFilter(gyroY_raw, &X_gyro, &P_gyro, &K_gyro);
    float gyroZ_filtered = kalmanFilter(gyroZ_raw, &X_gyro, &P_gyro, &K_gyro);

    // Display results (optional, comment out if too much output)
    /*
    Serial.print("Accel(g): X="); Serial.print(accelX_filtered, 3);
    Serial.print(" Y="); Serial.print(accelY_filtered, 3);
    Serial.print(" Z="); Serial.print(accelZ_filtered, 3);
    Serial.print(" | Gyro(°/s): X="); Serial.print(gyroX_filtered, 3);
    Serial.print(" Y="); Serial.print(gyroY_filtered, 3);
    Serial.print(" Z="); Serial.println(gyroZ_filtered, 3);
    */

    lastMPUTime = now;
  }
}

// -------------------- Fungsi: Kalman Filter --------------------
float kalmanFilter(float measurement, float* X, float* P, float* K) {
  // Predict
  float X_pred = *X;
  float P_pred = *P + Q;
  
  // Update
  *K = P_pred / (P_pred + R);
  *X = X_pred + (*K) * (measurement - X_pred);
  *P = (1 - (*K)) * P_pred;
  
  return *X;
}

// -------------------- Fungsi: Data Logging --------------------
void handleDataLogging() {
  unsigned long now = millis();
  if (sdCardReady && (now - lastLogTime >= logInterval)) {
    
    // Try sensor_data.txt first, then data.txt as fallback
    String filename = SD.exists("sensor_data.txt") ? "sensor_data.txt" : "data.txt";
    
    // Try to open file with error checking
    dataFile = SD.open(filename, FILE_WRITE);
    if (dataFile) {
      
      // Log timestamp
      dataFile.print("[");
      dataFile.print(now);
      dataFile.print("ms] ");
      
      // Log ultrasonic data dengan keterangan
      for (int i = 0; i < 5; i++) {
        dataFile.print("US");
        dataFile.print(i + 1);
        dataFile.print(": ");
        dataFile.print(storedDistances[i]);
        dataFile.print("cm");
        if (i < 4) dataFile.print(", ");
      }
      
      // Only read MPU if connection is good
      if (mpu.testConnection()) {
        // Log MPU AccelX filtered data
        int16_t ax, ay, az;
        mpu.getAcceleration(&ax, &ay, &az);
        
        float accelX_raw = ax / 16384.0; // Convert to 'g' units
        float accelX_filtered = kalmanFilter(accelX_raw, &X_accel, &P_accel, &K_accel);
        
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
      dataFile.flush(); // Force write to SD card
      dataFile.close();
      
      Serial.print("✓ Data logged to ");
      Serial.print(filename);
      Serial.print(" - US: ");
      for (int i = 0; i < 5; i++) {
        Serial.print(storedDistances[i]);
        if (i < 4) Serial.print(",");
      }
      Serial.println();
      
    } else {
      Serial.print("✗ Failed to open ");
      Serial.println(filename);
      
      // Try to create a new file with timestamp
      String newFilename = "log_" + String(now) + ".txt";
      dataFile = SD.open(newFilename, FILE_WRITE);
      if (dataFile) {
        dataFile.println("Emergency log file created");
        dataFile.close();
        Serial.print("Created emergency file: ");
        Serial.println(newFilename);
      }
    }

    lastLogTime = now;
  }
}

// -------------------- Fungsi: Ultrasonik --------------------
float readUltrasonic(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) return -1.0;
  return duration * 0.034 / 2.0;
}

// -------------------- Fungsi: Initialize Buzzer Patterns --------------------
void initializeBuzzerPatterns() {
  // Buzzer 1: tut tut tut (3 bunyi pendek)
  buzzerPatterns[0] = {false, buzzers[0], tonesHz[0], 0, 6, 
                       {150, 100, 150, 100, 150, 300}, 
                       {true, false, true, false, true, false}, 
                       0, 0, false};
  
  // Buzzer 2: tuuut tuuut (2 bunyi panjang)
  buzzerPatterns[1] = {false, buzzers[1], tonesHz[1], 0, 4, 
                       {400, 200, 400, 400}, 
                       {true, false, true, false}, 
                       0, 0, false};
  
  // Buzzer 3: tut tuuut (pendek-panjang)
  buzzerPatterns[2] = {false, buzzers[2], tonesHz[2], 0, 4, 
                       {150, 100, 400, 350}, 
                       {true, false, true, false}, 
                       0, 0, false};
  
  // Buzzer 4: tuuut tut (panjang-pendek)
  buzzerPatterns[3] = {false, buzzers[3], tonesHz[3], 0, 4, 
                       {400, 100, 150, 350}, 
                       {true, false, true, false}, 
                       0, 0, false};
  
  // Buzzer 5: tut tut tuut (pendek-pendek-panjang)
  buzzerPatterns[4] = {false, buzzers[4], tonesHz[4], 0, 6, 
                       {150, 100, 150, 100, 300, 300}, 
                       {true, false, true, false, true, false}, 
                       0, 0, false};
}

// -------------------- Fungsi: Start Buzzer Pattern --------------------
void startBuzzerPattern(int buzzerIndex) {
  if (!buzzerPatterns[buzzerIndex].active) {
    buzzerPatterns[buzzerIndex].active = true;
    buzzerPatterns[buzzerIndex].currentStep = 0;
    buzzerPatterns[buzzerIndex].lastStepTime = millis();
    buzzerPatterns[buzzerIndex].patternStartTime = millis();
    buzzerPatterns[buzzerIndex].patternComplete = false;
    
    // Start first step
    if (buzzerPatterns[buzzerIndex].stepTone[0]) {
      tone(buzzerPatterns[buzzerIndex].buzzerPin, buzzerPatterns[buzzerIndex].frequency);
    }
  }
}

// -------------------- Fungsi: Stop Buzzer Pattern --------------------
void stopBuzzerPattern(int buzzerIndex) {
  if (buzzerPatterns[buzzerIndex].active) {
    buzzerPatterns[buzzerIndex].active = false;
    noTone(buzzerPatterns[buzzerIndex].buzzerPin);
  }
}

// -------------------- Fungsi: Handle Buzzer Patterns --------------------
void handleBuzzerPatterns() {
  unsigned long now = millis();
  
  for (int i = 0; i < 5; i++) {
    if (buzzerPatterns[i].active) {
      BuzzerPattern* pattern = &buzzerPatterns[i];
      
      // Check if current step duration has elapsed
      if (now - pattern->lastStepTime >= pattern->stepDuration[pattern->currentStep]) {
        // Move to next step
        pattern->currentStep++;
        pattern->lastStepTime = now;
        
        // Check if pattern is complete
        if (pattern->currentStep >= pattern->totalSteps) {
          // Pattern complete, restart for continuous loop
          pattern->currentStep = 0;
          pattern->patternStartTime = now;
        }
        
        // Execute current step
        if (pattern->stepTone[pattern->currentStep]) {
          tone(pattern->buzzerPin, pattern->frequency);
        } else {
          noTone(pattern->buzzerPin);
        }
      }
    }
  }
}
