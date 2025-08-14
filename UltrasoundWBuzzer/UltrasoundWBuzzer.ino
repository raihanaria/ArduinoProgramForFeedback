// Definisi pin sensor ultrasonik dan buzzer
const int trigPins[5] = {22, 24, 26, 28, 33};  // Trig: FK, FKi, RK, RKi, B
const int echoPins[5] = {23, 25, 27, 29, 35};  // Echo: FK, FKi, RK, RKi, B
const int buzzers[5] = {2, 3, 4, 5, 6};        // Buzzer: FK, FKi, RK, RKi, B

// Threshold jarak dalam cm
const float thresholdDistance = 10.0;

void setup() {
  Serial.begin(9600);  // Untuk debugging (opsional)

  for (int i = 0; i < 5; i++) {
    pinMode(trigPins[i], OUTPUT);
    pinMode(echoPins[i], INPUT);
    pinMode(buzzers[i], OUTPUT);
    digitalWrite(buzzers[i], LOW);
  }
}

void loop() {
  for (int i = 0; i < 5; i++) {
    float distance = readUltrasonic(trigPins[i], echoPins[i]);

    // Debug jarak
    Serial.print("Sensor ");
    Serial.print(i);
    Serial.print(" : ");
    Serial.print(distance);
    Serial.println(" cm");

    // Nyalakan buzzer jika objek terdeteksi dalam jarak threshold
    if (distance > 0 && distance < thresholdDistance) {
      tone(buzzers[i], 2000);
    } else {
      noTone(buzzers[i]);
    }

    delay(100); // Delay antar sensor agar tidak saling mengganggu
  }
}

// Fungsi pembacaan sensor ultrasonik
float readUltrasonic(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000); // timeout 30ms
  if (duration == 0) return -1;  // Gagal baca

  float distance = duration * 0.034 / 2.0;
  return distance;
}
