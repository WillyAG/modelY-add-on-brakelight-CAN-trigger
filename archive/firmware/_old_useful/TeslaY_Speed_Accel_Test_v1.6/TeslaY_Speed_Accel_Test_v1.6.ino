/* ======================================================================
   TeslaY_Speed_Accel_Test_v1.6
   Grok - Isolated CAN Transceiver for Tesla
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
float latestMPH = 0.0f;
float latestAccel = 0.0f;
float latestDT = 0.0f;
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
  const unsigned long MAX_DRAIN_MS = 200;  // safety

  unsigned char len = 0;
  unsigned char buf[8];
  unsigned long canId = 0;
  float dt = 0.0;

  bool found = false;

  while (CAN_MSGAVAIL == CAN.checkReceive()) {
    if (millis() - startTime > MAX_DRAIN_MS) {
      break;  // safety timeout
    }

    CAN.readMsgBuf(&len, buf);
    canId = CAN.getCanId();

    if (canId == 0x257 && len >= 3) {
      uint16_t raw = ((buf[2] & 0xFF) << 4) | ((buf[1] >> 4) & 0x0F);
      float kph = raw * 0.08f - 40.0f;
      latestMPH = max(0.0f, kph * 0.621371f);

      float accel = 0.0f;
      if (prevTs > 0) {
        dt = (millis() - prevTs) / 1000.0f;
        if (dt > 0.0f) {
          float deltaMPH = latestMPH - prevSpeed;
          float deltaMPS = deltaMPH * 0.44704f;
          accel = deltaMPS / dt;
        }
      }

      filteredAccel = EMA_ALPHA * accel + (1.0f - EMA_ALPHA) * filteredAccel;
      latestAccel = filteredAccel;
      latestDT = dt;

      prevSpeed = latestMPH;
      prevTs = millis();
      lastUpdateTs = millis();

      found = true;
      break;  // stop after finding 0x257
    }
    // else: discard and keep draining
  }

  // Optional: reset if no recent update (prevent stale data)
  if (millis() - lastUpdateTs > 5000) {
    latestMPH = 0.0f;
    latestAccel = 0.0f;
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

    Serial.print("Speed: "); Serial.print(latestMPH, 3);
    Serial.print(" MPH   Accel: "); Serial.print(latestAccel, 3);
    Serial.print(" m/s²  dt: "); Serial.print(latestDT, 3);
    Serial.println(" sec ");
    lastPrint = now;
  }

  // No update timeout
  if (now - lastUpdateTs >= 5000) {
    Serial.println("No CAN update");
    lastUpdateTs = now;
  }
}