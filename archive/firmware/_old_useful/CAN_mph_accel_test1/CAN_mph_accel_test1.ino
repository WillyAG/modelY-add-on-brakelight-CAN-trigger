/* ======================================================================
   TeslaY_Speed_Accel_Test_v1.4
   - Uses ID 0x257 (the one that decoded correctly in Python)
   - Prints MPH (3 dec) + EMA-filtered derived accel (m/s², 3 dec)
   - "No CAN" every 5s if no 0x257 frames
   ====================================================================== */

#include <SPI.h>
#include <mcp2515_can.h>

const int CS_PIN = 7;
mcp2515_can CAN(CS_PIN);

// State
static float prevSpeed = 0.0f;
static unsigned long prevTs = 0;
static float filteredAccel = 0.0f;
const float EMA_ALPHA = 0.4f;  // adjust 0.1–0.8

unsigned long lastNoCanMsg = 0;

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Tesla Y Speed/Accel Test v1.4 ===");
  Serial.println("Using ID 0x257 (Python working ID)");
  Serial.println("CS pin: 7   Baud: 500 kbps");

  SPI.begin();

  Serial.print("Trying 16 MHz crystal... ");
  if (CAN_OK == CAN.begin(CAN_500KBPS, MCP_16MHz)) {
    Serial.println("OK - 16 MHz");
  } else {
    Serial.println("FAILED");
    Serial.print("Trying 8 MHz crystal... ");
    if (CAN_OK == CAN.begin(CAN_500KBPS, MCP_8MHz)) {
      Serial.println("OK - 8 MHz");
    } else {
      Serial.println("INIT FAILED - check wiring/power/CS");
      while (1) delay(1000);
    }
  }

  Serial.println("Waiting for 0x257 frames...");
}

void loop() {
  unsigned long now = millis();

  unsigned char len = 0;
  unsigned char buf[8];
  unsigned long canId = 0;

  if (CAN_MSGAVAIL == CAN.checkReceive()) {
    CAN.readMsgBuf(&len, buf);
    canId = CAN.getCanId();

    if (canId == 0x257 && len >= 3) {
      // Decode speed (exact Python logic)
      uint16_t raw = ((buf[2] & 0xFF) << 4) | ((buf[1] >> 4) & 0x0F);
      float kph = raw * 0.08f - 40.0f;
      float speedMPH = max(0.0f, kph * 0.621371f);

      // Derived accel
      float accel = 0.0f;
      if (prevTs > 0) {
        float dt = (now - prevTs) / 1000.0f;
        if (dt > 0.0f) {
          float deltaMPH = speedMPH - prevSpeed;
          float deltaMPS = deltaMPH * 0.44704f;
          accel = deltaMPS / dt;
        }
      }

      // EMA smoothing
      filteredAccel = EMA_ALPHA * accel + (1.0f - EMA_ALPHA) * filteredAccel;

      Serial.print("Speed: "); Serial.print(speedMPH, 3);
      Serial.print(" MPH   Accel: "); Serial.print(filteredAccel, 3);
      Serial.println(" m/s²");

      prevSpeed = speedMPH;
      prevTs = now;
      lastNoCanMsg = now;
    }
  }

  // No 0x257 timeout
  if (now - lastNoCanMsg >= 5000) {
    Serial.println("No CAN (no 0x257 detected)");
    lastNoCanMsg = now;
  }
}