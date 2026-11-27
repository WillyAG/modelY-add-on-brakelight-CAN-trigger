/*
  CAN_Minimal_ISR_Debug_v4.4

  - 1 ms timer → ISR does almost nothing: captures ONE frame per tick
  - loop() prints every captured frame in hex format
  - Commented sections show how to switch to production mode (filter + speed calc)
*/

#include <CAN.h>
#include <SPI.h>

// ──────────────────────────────────────────────
// Pins & Config
// ──────────────────────────────────────────────
const int CS_PIN  = 7;
const int INT_PIN = 5;

// Timer: 1 ms
const uint32_t PERIOD_US = 1000;

// ──────────────────────────────────────────────
// Volatile storage – shared with loop()
// ──────────────────────────────────────────────
volatile unsigned long lastCanId     = 0;
volatile int           lastDlc       = 0;
volatile uint8_t       targetBuffer[8] = {0};
volatile bool          newFrame      = false;
volatile uint32_t      rxCount       = 0;
volatile unsigned long lastRxMillis  = 0;

// ──────────────────────────────────────────────
// TC3 ISR – absolute minimum possible
// ──────────────────────────────────────────────
/*
void TC3_Handler() {
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;

  int packetSize = CAN.parsePacket();
  if (packetSize > 0) {
    lastCanId = CAN.packetId();
    lastDlc   = packetSize;

    int i = 0;
    while (i < packetSize && CAN.available()) {
      targetBuffer[i++] = CAN.read();
    }
    // Pad remaining bytes with 0 (for clean printing)
    while (i < 8) targetBuffer[i++] = 0;

    newFrame     = true;
    rxCount++;
    lastRxMillis = millis();
  }
  // ── NO while() loop, NO filtering, NO extra SPI reads ──
}*/

void TC3_Handler() {
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;

  int packetSize;
  while ((packetSize = CAN.parsePacket()) > 0) {   // ← this is the key line
    lastCanId = CAN.packetId();
    lastDlc   = packetSize;

    int i = 0;
    while (i < packetSize && CAN.available()) {
      targetBuffer[i++] = CAN.read();
    }
    while (i < 8) targetBuffer[i++] = 0;

    newFrame = true;           // flag (but loop will see many quickly)
    rxCount++;
    lastRxMillis = millis();
  }
}

// Timer setup (unchanged – 1 ms)
void setupTimer() {
  GCLK->PCHCTRL[TC3_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK0 | GCLK_PCHCTRL_CHEN;
  while (GCLK->PCHCTRL[TC3_GCLK_ID].bit.CHEN == 0);

  TC3->COUNT16.CTRLA.reg = TC_CTRLA_SWRST;
  while (TC3->COUNT16.SYNCBUSY.bit.SWRST);

  TC3->COUNT16.CTRLA.reg =
    TC_CTRLA_MODE_COUNT16 |
    TC_CTRLA_PRESCALER_DIV1024 |
    TC_CTRLA_PRESCSYNC_PRESC;

  //TC3->COUNT16.CC[0].reg = 117 - 1;   // ~1 ms at 120 MHz / 1024
  TC3->COUNT16.CC[0].reg = 58 - 1;   // ~1 ms at 120 MHz / 1024

  TC3->COUNT16.INTENSET.reg = TC_INTENSET_MC0;
  TC3->COUNT16.CTRLA.reg |= TC_CTRLA_ENABLE;
  while (TC3->COUNT16.SYNCBUSY.bit.ENABLE);

  NVIC_SetPriority(TC3_IRQn, 0);
  NVIC_EnableIRQ(TC3_IRQn);
}

// ──────────────────────────────────────────────
// Setup
// ──────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(2000);
  while (!Serial);

  Serial.println("\n=== CAN_Minimal_ISR_Debug_v4.4 ===");
  Serial.println("1 ms timer – captures ONE frame per tick");
  Serial.println("loop prints every captured frame (throttled)");
  Serial.println("Ready...\n");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  if (!CAN.begin(500E3)) {
    Serial.println("CAN FAILED");
    while (1);
  }

  setupTimer();
  Serial.println("Timer started");
}

// ──────────────────────────────────────────────
// Loop – prints all captured frames + commented production logic
// ──────────────────────────────────────────────
void loop() {
  static unsigned long lastPrint   = 0;
  static unsigned long lastReport  = 0;
  static uint32_t      lastRx      = 0;

  unsigned long now = millis();

  // ── Print every new captured frame (throttled ~ every 150–200 ms)
  //if (newFrame && now - lastPrint >= 150) {
  //if (newFrame) {
  if (true) {
    newFrame = false;

    Serial.print("0x");
    Serial.print(lastCanId, HEX);
    Serial.print("   ");

    for (int i = 0; i < 8; i++) {
      if (targetBuffer[i] < 0x10) Serial.print("0");
      Serial.print(targetBuffer[i], HEX);
      Serial.print(" ");
    }

    Serial.print("  DLC:");
    Serial.print(lastDlc);
    Serial.println();

    lastPrint = now;
  }

  // ──────────────────────────────────────────────
  // PRODUCTION VERSION – uncomment / adapt when ready
  // ──────────────────────────────────────────────
  /*
  const unsigned long TARGET_ID = 0x257;

  if (newFrame) {
    newFrame = false;

    if (lastCanId == TARGET_ID) {
      // Example decoding – adjust bytes & formula after real testing
      uint8_t speedByte = targetBuffer[3];              // common location for UI speed
      float kph = (float)speedByte;                     // often 1:1 km/h
      // or more complex: uint16_t raw = (targetBuffer[2] << 8) | targetBuffer[3];
      // float kph = raw * scaling - offset;

      float mph = max(0.0f, kph * 0.621371f);
      CAN_MPH = mph;   // volatile float CAN_MPH = 0.0f; at global level

      // Optional smoothing
      // static float smoothed = 0.0f;
      // smoothed = 0.85f * smoothed + 0.15f * mph;
      // CAN_MPH = smoothed;
    }
  }

  // Your Brakelight logic would use CAN_MPH here
  // if (CAN_MPH > 5.0f && brake_pressed) { ... }
  */

  // ── Basic stats every second (helps see if we're capturing anything)
  // if (now - lastReport >= 1000) {
  //   uint32_t rxThisSec = rxCount - lastRx;

  //   Serial.print("[Stats] Frames this sec: ");
  //   Serial.print(rxThisSec);
  //   if (now - lastRxMillis > 800) {
  //     Serial.print("  [low activity]");
  //   }
  //   Serial.println();

  //   lastRx = rxCount;
  //   lastReport = now;
  // }
}