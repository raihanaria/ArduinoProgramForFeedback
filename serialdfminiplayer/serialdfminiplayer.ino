#include "SoftwareSerial.h"
#include "DFRobotDFPlayerMini.h"

// Use pins 2 and 3 to communicate with DFPlayer Mini
static const uint8_t PIN_MP3_TX = 2; // Connects to module's RX
static const uint8_t PIN_MP3_RX = 3; // Connects to module's TX
SoftwareSerial softwareSerial(PIN_MP3_RX, PIN_MP3_TX);

// Create the Player object
DFRobotDFPlayerMini player;

void setup() {
  Serial.begin(9600);            // USB Serial for user input
  softwareSerial.begin(9600);    // Serial for DFPlayer Mini

  if (player.begin(softwareSerial)) {
    Serial.println("DFPlayer Mini connected.");
    player.volume(30);           // Set volume to max (0-30)
  } else {
    Serial.println("Connecting to DFPlayer Mini failed!");
  }
}

void loop() {
  if (Serial.available()) {
    char input = Serial.read();

    if (input >= '1' && input <= '4') {
      int trackNumber = input - '0'; // Convert char '1'-'4' to int 1-4
      Serial.print("Playing track ");
      Serial.println(trackNumber);
      player.playMp3Folder(trackNumber);
    } else {
      Serial.println("Invalid input. Send number 1-4.");
    }
  }
}
