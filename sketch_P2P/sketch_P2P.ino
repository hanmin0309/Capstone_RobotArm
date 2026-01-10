#include <SoftwareSerial.h>

SoftwareSerial Bluetooth(3, 4); // RX, TX

void setup() {
  Serial.begin(9600);
  Bluetooth.begin(9600);

  Serial.println("READY");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    Serial.print("SERIAL RX: ");
    Serial.println(c);

    if (c == '1') {
      Serial.println("hi");
    } 
    else if (c == '0') {
      Serial.println("bye");
    }
  }

  if (Bluetooth.available()) {
    char c = Bluetooth.read();
    Serial.print("BT RX: ");
    Serial.println(c);

    if (c == '1') {
      Bluetooth.println("hi");
      Serial.println("hi");
    } 
    else if (c == '0') {
      Bluetooth.println("bye");
      Serial.println("bye");
    }
  }
}
