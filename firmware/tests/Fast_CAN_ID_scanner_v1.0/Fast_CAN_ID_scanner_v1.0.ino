/*
  Fast_CAN_ID_scanner_v1.0

  Goal: show how fast we can actually read CAN messages
  Prints every CAN ID received + size
  Throttles printing to avoid serial slowdown
  Shows real messages-per-second rate
*/

#include <CAN.h>
#include <SPI.h>

const int CS_PIN  = 7;
const int INT_PIN = 5;

void setup() {
  Serial.begin(115200);
  delay(2000);
  while (!Serial);

  Serial.println("\n=== Fast_CAN_ID_scanner_v1.0 ===");
  Serial.println("Printing every CAN ID received (throttled to every 100th)");
  Serial.println("Shows real messages per second");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  if (!CAN.begin(500E3)) {
    Serial.println("CAN init FAILED");
    while (1);
  }

  Serial.println("CAN ready. Scanning as fast as possible...");
}

void loop() {
  static unsigned long lastReport = 0;
  static unsigned long msgCount = 0;
  static unsigned long startTime = millis();

  int packetSize = CAN.parsePacket();

  if (packetSize > 0) {
    msgCount++;

    unsigned long canId = CAN.packetId();

    // Print every 100th message to avoid flooding serial
    if (msgCount % 100 == 0) {
      unsigned long now = millis();
      float seconds = (now - startTime) / 1000.0f;
      float rate = msgCount / seconds;

      Serial.print("Msg #");
      Serial.print(msgCount);
      Serial.print("  ID: 0x");
      Serial.print(canId, HEX);
      Serial.print("  size: ");
      Serial.print(packetSize);
      Serial.print("  rate: ");
      Serial.print(rate, 1);
      Serial.println(" msg/s");

      // Optional: reset counter periodically to avoid overflow
      if (seconds > 60) {
        startTime = now;
        msgCount = 0;
      }
    }

    // Read & discard data so buffer is cleared
    while (CAN.available()) CAN.read();
  }
}