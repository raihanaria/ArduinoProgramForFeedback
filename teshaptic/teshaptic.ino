const int hapticPin = 3;  // Pin PWM, misal 9
const int hapticPin2 = 4;  // Pin PWM, misal 9

void setup() {
  pinMode(hapticPin, OUTPUT);
}

void loop() {
  // Naikkan kekuatan getar dari 0 ke 255
  for (int pwmVal = 0; pwmVal <= 255; pwmVal += 5) {
    analogWrite(hapticPin, pwmVal);
    analogWrite(hapticPin2, pwmVal);
    Serial.println(pwmVal);
    delay(300);  // Tunggu sejenak untuk rasakan getaran
  }
  for (int pwmVal = 255; pwmVal >= 0; pwmVal -= 5) {
    analogWrite(hapticPin, pwmVal);
    analogWrite(hapticPin2, pwmVal);
    Serial.println(pwmVal);
    delay(300);
  }
  // Matikan getar
  analogWrite(hapticPin, 0);
  analogWrite(hapticPin2, 0);
  delay(1000);  // Jeda sebelum ulang
}
