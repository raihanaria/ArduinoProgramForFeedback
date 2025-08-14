// Pin untuk buzzer
int buzzerPin = 9;

void setup() {
  // Set pin buzzer sebagai output
  pinMode(buzzerPin, OUTPUT);
  // Inisialisasi serial komunikasi
  Serial.begin(9600);
}

void loop() {
  // Memainkan frekuensi mulai dari 1000 Hz hingga 2500 Hz dengan step 100 Hz
  for (int freq = 1000; freq <= 2500; freq += 100) {
    tone(buzzerPin, freq);  // Menghasilkan suara dengan frekuensi tertentu
    Serial.print("Mengirim frekuensi: ");
    Serial.print(freq);
    Serial.println(" Hz");
    delay(500);              // Tunggu selama 500ms
  }
  
  // Tunggu beberapa detik sebelum memulai pengulangan lagi
  delay(2000);  // Tunggu 2 detik
}
