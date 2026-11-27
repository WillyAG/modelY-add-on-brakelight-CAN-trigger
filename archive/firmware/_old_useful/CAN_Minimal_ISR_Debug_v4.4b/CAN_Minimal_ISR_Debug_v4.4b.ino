/*
  CAN_Minimal_ISR_Debug_v4.4b - FIXED TIMER SYNC

  - 1 ms timer with proper SYNCBUSY waits (critical on SAMD51)
  - Minimal ISR: captures ONE frame per timer tick
  - loop prints every new frame (no throttle – as fast as ISR allows)
  - ISR counter to verify timer frequency
*/

#include <CAN.h>
#include <SPI.h>

// ──────────────────────────────────────────────
// Pins & Config
// ──────────────────────────────────────────────
const int CS_PIN  = 7;
const int INT_PIN = 5;

// Timer: target 1 ms
const uint32_t PERIOD_US = 1000;

// ──────────────────────────────────────────────
// Volatile globals
// ──────────────────────────────────────────────
volatile unsigned long lastCanId     = 0;
volatile int           lastDlc       = 0;
volatile uint8_t       targetBuffer[8] = {0};
volatile bool          newFrame      = false;
volatile uint32_t      rxCount       = 0;
volatile unsigned long lastRxMillis  = 0;
volatile uint32_t      isrCount      = 0;       // DEBUG: count timer interrupts

// ──────────────────────────────────────────────
// TC3 ISR – absolute minimum
// ──────────────────────────────────────────────
void TC3_Handler() {
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;
  isrCount++;                                 // increment every interrupt

  int packetSize = CAN.parsePacket();
  if (packetSize > 0) {
    lastCanId = CAN.packetId();
    lastDlc   = packetSize;

    int i = 0;
    while (i < packetSize && CAN.available()) {
      targetBuffer[i++] = CAN.read();
    }
    while (i < 8) targetBuffer[i++] = 0;

    newFrame     = true;
    rxCount++;
    lastRxMillis = millis();
  }
}

// ──────────────────────────────────────────────
// FIXED Timer setup – all SYNCBUSY waits included
// ──────────────────────────────────────────────
void setupTimer() {
  // 1. Enable the peripheral clock for TC3
  MCLK->APBBMASK.reg |= MCLK_APBBMASK_TC3;
  while (MCLK->APBBMASK.reg & MCLK_APBBMASK_TC3 == 0);  // wait if needed (rarely blocks)

  // 2. Enable GCLK for TC3 (GCLK0 = 120 MHz default on ItsyBitsy M4)
  GCLK->PCHCTRL[TC3_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK0 | GCLK_PCHCTRL_CHEN;
  while (GCLK->PCHCTRL[TC3_GCLK_ID].bit.CHEN == 0);     // wait for enable

  // 3. Full software reset of TC3
  TC3->COUNT16.CTRLA.reg = TC_CTRLA_SWRST;
  while (TC3->COUNT16.SYNCBUSY.bit.SWRST);              // critical wait

  // 4. Set mode, prescaler, presync
  TC3->COUNT16.CTRLA.reg = TC_CTRLA_MODE_COUNT16 |
                           TC_CTRLA_PRESCALER_DIV1024 |
                           TC_CTRLA_PRESCSYNC_PRESC;
  while (TC3->COUNT16.SYNCBUSY.reg);                    // full sync (safest)

  // 5. Set compare value for ~1 ms
  // 120 MHz / 1024 = 117.1875 kHz → period = 117 ticks for ~999.4 µs
  TC3->COUNT16.CC[0].reg = 117;
  while (TC3->COUNT16.SYNCBUSY.bit.CC0);

  // 6. Enable match interrupt on channel 0
  TC3->COUNT16.INTENSET.reg = TC_INTENSET_MC0;
  while (TC3->COUNT16.SYNCBUSY.reg);                    // extra safety

  // 7. Enable the timer
  TC3->COUNT16.CTRLA.reg |= TC_CTRLA_ENABLE;
  while (TC3->COUNT16.SYNCBUSY.bit.ENABLE);

  // 8. NVIC setup
  NVIC_SetPriority(TC3_IRQn, 0);                        // highest priority
  NVIC_EnableIRQ(TC3_IRQn);
}

// ──────────────────────────────────────────────
// Setup
// ──────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(2000);
  while (!Serial);

  Serial.println("\n=== CAN_Minimal_ISR_Debug_v4.4b - FIXED TIMER ===");
  Serial.println("1 ms polling – minimal ISR, prints every captured frame");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  if (!CAN.begin(500E3)) {
    Serial.println("CAN FAILED");
    while (1);
  }

  setupTimer();
  Serial.println("Timer started – should be ~1000 Hz");
}

// ──────────────────────────────────────────────
// Loop – prints as fast as new frames arrive
// ──────────────────────────────────────────────
void loop() {
  static unsigned long lastReport  = 0;
  static uint32_t      lastRx      = 0;
  static uint32_t      lastIsr     = 0;

  unsigned long now = millis();

  // Print every new frame – no throttle
  if (newFrame) {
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
  }

  // Stats every second
  if (now - lastReport >= 1000) {
    uint32_t rxThisSec   = rxCount - lastRx;
    uint32_t isrThisSec  = isrCount - lastIsr;

    Serial.print("[STATS] ");
    Serial.print(rxThisSec);
    Serial.print(" frames captured  |  ");
    Serial.print(isrThisSec);
    Serial.println(" ISR calls this second");

    lastRx      = rxCount;
    lastIsr     = isrCount;
    lastReport  = now;
  }
}