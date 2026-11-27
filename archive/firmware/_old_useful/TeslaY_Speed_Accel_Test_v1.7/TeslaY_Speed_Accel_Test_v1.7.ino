/* ======================================================================
   TeslaY_Speed_Accel_Test_v1.7
   Grok - Isolated CAN Transceiver for Tesla
   - While used in updateCan - identical to Brakelight version
   - Loop only calls updateCAN() and prints latest values every 100 ms
   - updateCAN() polls CAN non-blocking, holds latest MPH + Accel in globals
   - updateCAN() loops until it finds x0257 - will delay loop()
   - "No CAN" every 5s if no new data
   ====================================================================== */

#include <SPI.h>
#include <mcp2515_can.h>

// -------------------------------------------------------------------
// Pin & config
// -------------------------------------------------------------------
const int CS_PIN = 7;
mcp2515_can CAN(CS_PIN);

// -------------------------------------------------------------------
// Shared globals for latest values (updated by updateCAN())
// Globals (add these at top of file if not already there)
float CAN_MPH = 0.0f;
float CAN_Accel = 0.0f;
float CAN_DT = 0.0f;
unsigned long lastUpdateTs = 0;  // For "No CAN" check

// Private state for decoding + EMA
static float prevSpeed = 0.0f;
static unsigned long prevTs = 0;
static float filteredAccel = 0.0f;
const float EMA_ALPHA = 0.4f;


// -------------------------------------------------------------------
// Function to poll CAN and update globals
// -------------------------------------------------------------------

// -------------------------------------------------------------------
// updateCAN(): drain buffer until 0x257 found or empty
// Updates globals with latest values; non-blocking
// -------------------------------------------------------------------
void updateCAN() {
  unsigned long startTime = millis();
  const unsigned long MAX_WAIT_MS = 500;  // max wait 0.5 s for next frame

  // 1. Clear both buffers first
  unsigned char dummyLen;
  unsigned char dummyBuf[8];
  CAN.readMsgBuf(&dummyLen, dummyBuf);  // discard RXB0 if full
  CAN.readMsgBuf(&dummyLen, dummyBuf);  // discard RXB1 if full

  // 2. Wait for next message (with timeout)
  while (CAN_MSGAVAIL != CAN.checkReceive()) {
    if (millis() - startTime >= MAX_WAIT_MS) {
      // timeout — no new message arrived in time
      return;
    }
  }

  // Now there is at least one message — read until we find 0x257 or empty again
  while (CAN_MSGAVAIL == CAN.checkReceive()) {
    unsigned char len = 0;
    unsigned char buf[8];
    unsigned long canId = 0;

    CAN.readMsgBuf(&len, buf);
    canId = CAN.getCanId();

    if (canId == 0x257 && len >= 3) {
      // decode speed, accel, EMA, update globals
      uint16_t raw = ((buf[2] & 0xFF) << 4) | ((buf[1] >> 4) & 0x0F);
      float kph = raw * 0.08f - 40.0f;
      CAN_MPH = max(0.0f, kph * 0.621371f);

      float accel = 0.0f;
      CAN_DT = 0.0f;
      if (prevTs > 0) {
        CAN_DT = (millis() - prevTs) / 1000.0f;
        if (CAN_DT > 0.0f) {
          float deltaMPH = CAN_MPH - prevSpeed;
          float deltaMPS = deltaMPH * 0.44704f;
          accel = deltaMPS / CAN_DT;
        }
      }

      filteredAccel = EMA_ALPHA * accel + (1.0f - EMA_ALPHA) * filteredAccel;
      CAN_Accel = filteredAccel;

      prevSpeed = CAN_MPH;
      prevTs = millis();
      lastUpdateTs = millis();

      return;  // success — exit
    }
    // else: discard and continue reading
  }
}
// -------------------------------------------------------------------
// Setup
// -------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Tesla Y Speed + Accel Test v1.5 ===");
  Serial.println("Loop calls updateCAN() + prints latest every 100 ms");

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

  Serial.println("Ready");
}

// -------------------------------------------------------------------
// Loop
// -------------------------------------------------------------------
unsigned long lastPrint = 0;

void loop() {
  // 1) Call function for speed and acceleration
  updateCAN();

  // 2) Print results every 100 ms (loop's own timing)
  unsigned long now = millis();
  if (now - lastPrint >= 100) {

    //Serial.print("\033[2J");  // clears screen Putti only
    //Serial.print("\033[H");  // homes cursor Putti only

    Serial.print("Speed: "); Serial.print(CAN_MPH, 3);
    Serial.print(" MPH   Accel: "); Serial.print(CAN_Accel, 3);
    Serial.print(" m/s²  dt: "); Serial.print(CAN_DT, 3);
    Serial.println(" sec ");
    lastPrint = now;

    // Simulate delay in Brakelight loop()
    delay(100);
  }

  // No update timeout
  if (now - lastUpdateTs >= 5000) {
    Serial.println("No CAN update");
    lastUpdateTs = now;
  }
}