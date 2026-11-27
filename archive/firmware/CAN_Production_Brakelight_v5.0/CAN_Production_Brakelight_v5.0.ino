/*
  CAN_Production_Brakelight_v5.0
  - KEEPER.  Works well - archive
  - Reliable 1 ms timer using SAMD51_InterruptTimer library
  - ISR drains all available CAN frames (burst handling)
  - Decodes only TARGET_ID → stores raw bytes + sets flag
  - loop() computes MPH from raw data
  - TARGET_ID constant – change to 0x3AB or other always-present ID for stationary testing
  - Stats every second (frames/sec, ISR/sec)
*/

#include <CAN.h>
#include <SPI.h>
#include <SAMD51_InterruptTimer.h>

// ──────────────────────────────────────────────
// Configuration
// ──────────────────────────────────────────────
const int CS_PIN      = 7;
const int INT_PIN     = 5;
const unsigned long TARGET_ID = 0x257;    // Change to 0x3AB for stationary testing
//const unsigned long TARGET_ID = 0x132;    // Change to 0x3AB for stationary testing
//const unsigned long TARGET_ID = 0x3AB;    // Change to 0x3AB for stationary testing


// ──────────────────────────────────────────────
// Globals
// ──────────────────────────────────────────────
TC_Timer TC3_Timer;                       // Timer instance

volatile bool     newTargetData   = false;
volatile uint8_t  targetBuffer[8] = {0};
volatile uint32_t rxCount         = 0;
volatile unsigned long lastRxMillis = 0;
volatile uint32_t isrCount        = 0;

volatile float    CAN_MPH         = 0.0f;   // final processed value for Brakelight

// ──────────────────────────────────────────────
// ISR – drain all frames, copy only if target ID
// ──────────────────────────────────────────────
void canISR() {
  isrCount++;

  int packetSize;
  while ((packetSize = CAN.parsePacket()) > 0) {
    unsigned long id = CAN.packetId();

    if (id == TARGET_ID) {
      int i = 0;
      while (i < packetSize && CAN.available()) {
        targetBuffer[i++] = CAN.read();
      }
      while (i < 8) targetBuffer[i++] = 0;

      newTargetData   = true;
      rxCount++;
      lastRxMillis    = millis();
    } else {
      // discard non-target
      while (CAN.available()) CAN.read();
    }
  }
}

// ──────────────────────────────────────────────
// Setup
// ──────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(2000);
  while (!Serial);

  Serial.println("\n=== CAN_Production_Brakelight_v5.0 ===");
  Serial.print("Target ID: 0x"); Serial.println(TARGET_ID, HEX);
  Serial.println("1 ms timer – burst drain in ISR, decode in loop()");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  if (!CAN.begin(500E3)) {
    Serial.println("CAN init FAILED");
    while (1);
  }

  // Start 1 ms timer (1000 µs interval)
  TC3_Timer.startTimer(1000, canISR);

  Serial.println("Timer started – ready for Brakelight integration");
}

void dummyDelay(unsigned long target_ms) {
  unsigned long start = millis();
  unsigned long end = start + target_ms;
  while (millis() < end) {
    // empty — just spin
  }
}

// ──────────────────────────────────────────────
// Loop – compute MPH + your Brakelight logic
// ──────────────────────────────────────────────
void loop() {
  static unsigned long lastReport = 0;
  static uint32_t lastRx   = 0;
  static uint32_t lastIsr  = 0;

  unsigned long now = millis();

  dummyDelay(700);


  // ── Process new target frame (fast – every ~0.7 ms loop)
  if (newTargetData) {
    newTargetData = false;

    // // Debug raw print – uncomment for a few seconds during test
    // Serial.print("0x3AB RAW: ");
    // for (int i = 0; i < 8; i++) {
    //   if (targetBuffer[i] < 16) Serial.print("0");
    //   Serial.print(targetBuffer[i], HEX);
    //   Serial.print(" ");
    // }
    // Serial.println();

    // ── Decode – adjust this block based on real data / drive tests
    // Option 1: your original 12-bit extraction (common pattern)
    uint16_t raw = ((targetBuffer[2] & 0xFF) << 4) | ((targetBuffer[1] >> 4) & 0x0F);
    float kph    = raw * 0.08f - 40.0f;
    float mph    = max(0.0f, kph * 0.621371f);

    // Option 2: simpler byte (often used for UI speed on Model 3/Y)
    // uint8_t rawByte = targetBuffer[3];
    // float kph = (float)rawByte;
    // float mph = max(0.0f, kph * 0.621371f);

    CAN_MPH = mph;

    // Optional: simple EMA smoothing if value jumps
    // static float smoothed = 0.0f;
    // smoothed = 0.85f * smoothed + 0.15f * mph;
    // CAN_MPH = smoothed;
  }

  // ── Your Brakelight logic here
  // Example:
  // if (CAN_MPH > 5.0f && brakeSwitchActive) {
  //   digitalWrite(BRAKE_LIGHT_PIN, HIGH);
  // } else {
  //   digitalWrite(BRAKE_LIGHT_PIN, LOW);
  // }

  // ── Stats every second (for monitoring)
  //if (now - lastReport >= 1000) {
  if (true) {
    uint32_t rxThisSec  = rxCount - lastRx;
    uint32_t isrThisSec = isrCount - lastIsr;

    Serial.print("CAN_MPH: "); Serial.print(CAN_MPH, 1);
    Serial.print("  |  Frames/sec: "); Serial.print(rxThisSec);
    Serial.print("  |  ISR/sec: "); Serial.print(isrThisSec);

    if (now - lastRxMillis > 500 && TARGET_ID != 0x3AB) {
      Serial.print("  [STALE – no 0x"); Serial.print(TARGET_ID, HEX); Serial.print("]");
    }
    Serial.println();

    lastRx  = rxCount;
    lastIsr = isrCount;
    lastReport = now;
  }
}