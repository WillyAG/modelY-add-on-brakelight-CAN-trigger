/*
  CAN_Preemptive_MinimalISR_v4.3

  - 1 ms timer interrupt (1000 Hz)
  - ISR: drains RX buffers + copies raw bytes on match (very short)
  - Decoding / scaling moved to loop() → minimal ISR time
  - Optional overflow checking (uncomment when debugging)
  - Reports latest value + stats once per second
  - Designed for integration into Brakelight (fast loop ~0.7 ms)
*/

#include <CAN.h>
#include <SPI.h>

// ──────────────────────────────────────────────
// Configuration
// ──────────────────────────────────────────────
const unsigned long TARGET_ID     = 0x257;      // UI/dashboard speed – change to 0x3AB for stationary testing
const int CS_PIN                  = 7;
const int INT_PIN                 = 5;

// Timer: 1 ms = 1000 Hz
const uint32_t PERIOD_US = 1000;

// ──────────────────────────────────────────────
// Volatile globals – shared safely between ISR and loop
// ──────────────────────────────────────────────
volatile bool     newTargetData   = false;
volatile uint8_t  targetBuffer[8] = {0};        // raw last matching frame
volatile uint32_t rxCount         = 0;
volatile uint32_t overflowCount   = 0;
volatile unsigned long lastRxMillis = 0;

// Final processed value (used by Brakelight logic)
volatile float    CAN_SPEED       = 0.0f;       // or rename to CAN_MPH, VEHICLE_SPEED, etc.

// ──────────────────────────────────────────────
// TC3 ISR – minimal: drain + copy on match
// ──────────────────────────────────────────────
void TC3_Handler() {
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;    // clear match flag

  int packetSize;
  while ((packetSize = CAN.parsePacket()) > 0) {
    unsigned long canId = CAN.packetId();

    //if (canId == TARGET_ID) {
    if (true) {
      // Copy raw bytes – fast & safe
      int i = 0;
      while (CAN.available() && i < 8) {
        targetBuffer[i++] = CAN.read();
      }
      // Pad if shorter (very rare)
      while (i < 8) targetBuffer[i++] = 0;

      newTargetData   = true;
      rxCount++;
      lastRxMillis    = millis();               // millis() is ISR-safe on SAMD
    } else {
      // Fast discard – no buffering
      while (CAN.available()) CAN.read();
    }
  }

  // ── Optional: overflow check (uncomment during debug / drive testing)
  /*
  uint8_t err = CAN.checkError();
  if (err & 0x60) {   // RX0OVR | RX1OVR – check if your library actually sets these bits
    overflowCount++;
    // Some libraries have CAN.clearRXnOVR() or similar – add if available
  }
  */
}

// ──────────────────────────────────────────────
// Setup 1 ms timer (TC3)
// ──────────────────────────────────────────────
void setupTimer() {
  GCLK->PCHCTRL[TC3_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK0 | GCLK_PCHCTRL_CHEN;
  while (GCLK->PCHCTRL[TC3_GCLK_ID].bit.CHEN == 0);

  TC3->COUNT16.CTRLA.reg = TC_CTRLA_SWRST;
  while (TC3->COUNT16.SYNCBUSY.bit.SWRST);

  TC3->COUNT16.CTRLA.reg =
    TC_CTRLA_MODE_COUNT16 |
    TC_CTRLA_PRESCALER_DIV1024 |
    TC_CTRLA_PRESCSYNC_PRESC;

  // 120 MHz / 1024 ≈ 117.1875 kHz → 117 counts ≈ 1 ms
  TC3->COUNT16.CC[0].reg = 117 - 1;

  TC3->COUNT16.INTENSET.reg = TC_INTENSET_MC0;
  TC3->COUNT16.CTRLA.reg |= TC_CTRLA_ENABLE;
  while (TC3->COUNT16.SYNCBUSY.bit.ENABLE);

  NVIC_SetPriority(TC3_IRQn, 0);   // Highest priority (short ISR)
  NVIC_EnableIRQ(TC3_IRQn);
}

// ──────────────────────────────────────────────
// Setup
// ──────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(2000);
  while (!Serial);

  Serial.println("\n=== CAN_Preemptive_MinimalISR_v4.3 ===");
  Serial.print("Target ID: 0x"); Serial.println(TARGET_ID, HEX);
  Serial.println("1 ms polling – minimal ISR, decode in loop()");
  Serial.println("Ready for Brakelight integration\n");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  if (!CAN.begin(500E3)) {
    Serial.println("CAN init FAILED – check wiring/shield");
    while (1);
  }

  setupTimer();
  Serial.println("Timer started (1 ms)");
}

// ──────────────────────────────────────────────
// Main loop – fast (~0.7 ms assumed), integrates with Brakelight
// ──────────────────────────────────────────────
void loop() {
  static unsigned long lastReport   = 0;
  static uint32_t      lastRx       = 0;
  static uint32_t      lastOverflow = 0;

  // ── Process new CAN data (runs every loop iteration ~0.7 ms)
  if (newTargetData) {
    newTargetData = false;

    // ── Example decoding – ADJUST THIS BLOCK for your real signal!
    // Common patterns for 0x257 / vehicle speed on Tesla – try different bytes
    // Option A: 12-bit value (like your original)
    uint16_t raw = ((targetBuffer[2] & 0xFF) << 4) | ((targetBuffer[1] >> 4) & 0x0F);
    float kph    = raw * 0.08f - 40.0f;
    float speed  = max(0.0f, kph * 0.621371f);

    // Option B: simpler byte (try this if above is wrong)
    // uint8_t rawByte = targetBuffer[3];
    // float speed = (float)rawByte;          // often ~1:1 km/h or mph

    CAN_SPEED = speed;

    // Optional: basic low-pass filter (uncomment if value is jumpy)
    // static float smoothed = 0.0f;
    // smoothed = 0.9f * smoothed + 0.1f * speed;
    // CAN_SPEED = smoothed;
  }

  // ── Your Brakelight logic goes here
  // Use CAN_SPEED (or add more signals the same way)
  // Example:
  // if (CAN_SPEED > 5.0f && brakeConditionMet) { digitalWrite(BRAKE_LIGHT_PIN, HIGH); } ...

  // ── Reporting (once per second)
  unsigned long now = millis();
  //if (now - lastReport >= 1000) {
  if (true) {
    uint32_t rxThisSec   = rxCount - lastRx;
    uint32_t ovfThisSec  = overflowCount - lastOverflow;

    Serial.print("Speed: ");       Serial.print(CAN_SPEED, 1);
    Serial.print(" km/h?  |  Frames/s: "); Serial.print(rxThisSec);
    Serial.print("  |  Overflows this sec: "); Serial.print(ovfThisSec);

    if (now - lastRxMillis > 500) {
      Serial.print("  [STALE – no "); Serial.print(TARGET_ID, HEX); Serial.print(" for >500 ms]");
    }
    Serial.println();

    // ── Debug print: show raw hex bytes from the last 0x257 frame
    Serial.print(" RAW [ ");
    for (int i = 0; i < 8; i++) {
      if (targetBuffer[i] < 0x10) Serial.print("0");  // leading zero for readability
      Serial.print(targetBuffer[i], HEX);
      Serial.print(" ");
    }
    Serial.println("]");


    lastRx       = rxCount;
    lastOverflow = overflowCount;
    lastReport   = now;
  }
}