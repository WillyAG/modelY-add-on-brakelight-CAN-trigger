/*
Basic_CAN_scanner_v1.0

This is a simple, non-RTOS, back-to-basics CAN bus scanner for the ItsyBitsy M4 + Seeed CAN-BUS Shield.
- Polls the CAN bus as fast as possible in loop()
- Decodes only messages with ID 0x3AB using your exact speed formula
- Prints Speed (MPH) + DT (time since last print) EVERY TIME a 0x3AB message is received,
  even if the decoded MPH value is the same as before
- No delays anywhere — measures true arrival rate of 0x3AB messages
- Useful for checking raw message frequency and value stability when parked
*/

#include <CAN.h>
#include <SPI.h>

// Pin & config (your working setup)
const int CS_PIN  = 7;
const int INT_PIN = 5;

// Globals
float CAN_MPH = 0.0f;  // Latest decoded value

void setup() {
  Serial.begin(115200);
  delay(2000);  // Give time to open monitor
  while (!Serial);

  Serial.println("\n=== Basic_CAN_scanner_v1.0 ===");
  Serial.println("Polling CAN as fast as possible");
  Serial.println("Printing EVERY 0x3AB message (even repeats)");
  Serial.println("DT = time since last 0x3AB received");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  Serial.print("Initializing CAN at 500 kbps... ");
  if (!CAN.begin(500E3)) {
    Serial.println("FAILED!");
    while (1) {
      delay(1000);
      Serial.println("Init failed");
    }
  }

  Serial.println("SUCCESS! Scanning...");
}

void loop() {
  static unsigned long lastUpdateTime = 0;   // For DT calculation

  int packetSize = CAN.parsePacket();

  if (packetSize) {
    unsigned long canId = CAN.packetId();

    //if (canId == 0x3AB) {
    if (true) {
      uint8_t buf[8];
      int i = 0;
      while (CAN.available() && i < 8) {
        buf[i++] = CAN.read();
      }

      // Your exact decode
      uint16_t raw = ((buf[2] & 0xFF) << 4) | ((buf[1] >> 4) & 0x0F);
      float kph = raw * 0.08f - 40.0f;
      float newMPH = max(0.0f, kph * 0.621371f);

      // Calculate DT since last 0x3AB (even if value same)
      unsigned long now = millis();
      float dt = (now - lastUpdateTime) / 1000.0f;

      // Print EVERY time we get 0x3AB
      Serial.print("Speed: ");
      Serial.print(newMPH, 2);
      Serial.print(" MPH   DT since last scan: ");
      Serial.print(dt, 5);
      Serial.println(" sec");

      CAN_MPH = newMPH;           // always update
      lastUpdateTime = now;       // reset DT timer
    }
  }
}