#include <SoftwareSerial.h>

SoftwareSerial targetSerial(3, 4); // RX, TX

void setup() {
  Serial.begin(9600);
  targetSerial.begin(9600);
}

void loop() {
  while (targetSerial.available()) {
    Serial.write(targetSerial.read());
  }

  while (Serial.available()) {
    targetSerial.write(Serial.read());
  }
}