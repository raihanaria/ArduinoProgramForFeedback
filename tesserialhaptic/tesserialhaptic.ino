const int hapticPin = 3;    // Haptic kanan
const int hapticPin2 = 4;   // Haptic kiri
const int pwmValue = 150;   // Kekuatan getaran

const unsigned long totalDuration = 3000;   // Durasi total (ms)
const unsigned long pulseOn = 200;          // Durasi nyala (ms)
const unsigned long pulseOff = 300;         // Durasi mati (ms)

unsigned long lastPulseTime1 = 0;
unsigned long hapticEndTime1 = 0;
bool hapticActive1 = false;
bool hapticState1 = false;

unsigned long lastPulseTime2 = 0;
unsigned long hapticEndTime2 = 0;
bool hapticActive2 = false;
bool hapticState2 = false;

void setup() {
  pinMode(hapticPin, OUTPUT);
  pinMode(hapticPin2, OUTPUT);
  analogWrite(hapticPin, 0);
  analogWrite(hapticPin2, 0);
  Serial.begin(9600);
}

void loop() {
  // Cek input serial
  if (Serial.available()) {
    char input = Serial.read();
    if (input == '1') {
      hapticActive1 = true;
      hapticEndTime1 = millis() + totalDuration;
      lastPulseTime1 = millis();
      hapticState1 = true;
      analogWrite(hapticPin, pwmValue);
      Serial.println("Haptic kanan mulai pulse");
    }
    else if (input == '2') {
      hapticActive2 = true;
      hapticEndTime2 = millis() + totalDuration;
      lastPulseTime2 = millis();
      hapticState2 = true;
      analogWrite(hapticPin2, pwmValue);
      Serial.println("Haptic kiri mulai pulse");
    }
  }

  unsigned long now = millis();

  // Pulse untuk haptic kanan
  if (hapticActive1) {
    if (now >= hapticEndTime1) {
      analogWrite(hapticPin, 0);
      hapticActive1 = false;
    } else {
      if (hapticState1 && now - lastPulseTime1 >= pulseOn) {
        analogWrite(hapticPin, 0);
        hapticState1 = false;
        lastPulseTime1 = now;
      } else if (!hapticState1 && now - lastPulseTime1 >= pulseOff) {
        analogWrite(hapticPin, pwmValue);
        hapticState1 = true;
        lastPulseTime1 = now;
      }
    }
  }

  // Pulse untuk haptic kiri
  if (hapticActive2) {
    if (now >= hapticEndTime2) {
      analogWrite(hapticPin2, 0);
      hapticActive2 = false;
    } else {
      if (hapticState2 && now - lastPulseTime2 >= pulseOn) {
        analogWrite(hapticPin2, 0);
        hapticState2 = false;
        lastPulseTime2 = now;
      } else if (!hapticState2 && now - lastPulseTime2 >= pulseOff) {
        analogWrite(hapticPin2, pwmValue);
        hapticState2 = true;
        lastPulseTime2 = now;
      }
    }
  }
}
