/*
  CAN_Minimal_ISR_Debug_v4.5 – MAX SYNC + MCLK ENABLE

  - Explicit MCLK peripheral clock for TC3
  - GCLK0 (120 MHz) source
  - Full SYNCBUSY waits everywhere
  - ISR counter to confirm ~1000 Hz
*/

#include <CAN.h>
#include <SPI.h>

// Pins
const int CS_PIN  = 7;
const int INT_PIN = 5;

// Volatiles
volatile unsigned long lastCanId     = 0;
volatile int           lastDlc       = 0;
volatile uint8_t       targetBuffer[8] = {0};
volatile bool          newFrame      = false;
volatile uint32_t      rxCount       = 0;
volatile unsigned long lastRxMillis  = 0;
volatile uint32_t      isrCount      = 0;       // MUST reach ~1000/sec

void TC3_Handler() {
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;
  isrCount++;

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

/*void setupTimer() {
  // 1. Explicitly enable TC3 peripheral clock in MCLK
  MCLK->APBBMASK.reg |= MCLK_APBBMASK_TC3;
  while ((MCLK->APBBMASK.reg & MCLK_APBBMASK_TC3) == 0);  // wait confirm

  // 2. Connect GCLK0 (120 MHz) to TC3
  GCLK->PCHCTRL[TC3_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK0 | GCLK_PCHCTRL_CHEN;
  while (GCLK->PCHCTRL[TC3_GCLK_ID].bit.CHEN == 0);

  // 3. Reset TC3
  TC3->COUNT16.CTRLA.reg = TC_CTRLA_SWRST;
  while (TC3->COUNT16.SYNCBUSY.bit.SWRST);

  // 4. Configure (16-bit count, DIV1024 prescaler, presync)
  TC3->COUNT16.CTRLA.reg = TC_CTRLA_MODE_COUNT16 |
                           TC_CTRLA_PRESCALER_DIV1024 |
                           TC_CTRLA_PRESCSYNC_PRESC;
  while (TC3->COUNT16.SYNCBUSY.reg);

  // 5. Set CC[0] for ~1 ms interval
  // 120e6 / 1024 = 117187.5 Hz → 117 counts = 999.4 µs ≈ 1 ms
  TC3->COUNT16.CC[0].reg = 117;
  while (TC3->COUNT16.SYNCBUSY.bit.CC0);

  // 6. Enable MC0 match interrupt
  TC3->COUNT16.INTENSET.reg = TC_INTENSET_MC0;
  while (TC3->COUNT16.SYNCBUSY.reg);

  // 7. Enable the timer
  TC3->COUNT16.CTRLA.reg |= TC_CTRLA_ENABLE;
  while (TC3->COUNT16.SYNCBUSY.bit.ENABLE);

  // 8. NVIC
  NVIC_SetPriority(TC3_IRQn, 0);
  NVIC_EnableIRQ(TC3_IRQn);
}*/

void setupTimer() {
  // Enable TC3 peripheral clock
  MCLK->APBBMASK.reg |= MCLK_APBBMASK_TC3;
  while ((MCLK->APBBMASK.reg & MCLK_APBBMASK_TC3) == 0);

  // Set GCLK0 + CHEN for TC3
  GCLK->PCHCTRL[TC3_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK0 | GCLK_PCHCTRL_CHEN;
  while (GCLK->PCHCTRL[TC3_GCLK_ID].bit.CHEN == 0);  // wait until CHEN actually sets

  // Reset TC3
  TC3->COUNT16.CTRLA.reg = TC_CTRLA_SWRST;
  while (TC3->COUNT16.SYNCBUSY.bit.SWRST);

  // Configure
  TC3->COUNT16.CTRLA.reg = TC_CTRLA_MODE_COUNT16 |
                           TC_CTRLA_PRESCALER_DIV1024 |
                           TC_CTRLA_PRESCSYNC_PRESC;
  while (TC3->COUNT16.SYNCBUSY.reg);

  TC3->COUNT16.CC[0].reg = 117;
  while (TC3->COUNT16.SYNCBUSY.bit.CC0);

  TC3->COUNT16.INTENSET.reg = TC_INTENSET_MC0;
  while (TC3->COUNT16.SYNCBUSY.reg);

  // Enable timer
  TC3->COUNT16.CTRLA.reg |= TC_CTRLA_ENABLE;
  while (TC3->COUNT16.SYNCBUSY.bit.ENABLE);

  // Force re-enable CHEN (in case something cleared it)
  GCLK->PCHCTRL[TC3_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK0 | GCLK_PCHCTRL_CHEN;
  while (GCLK->PCHCTRL[TC3_GCLK_ID].bit.CHEN == 0);

  // Final sync
  while (TC3->COUNT16.SYNCBUSY.reg);

  NVIC_SetPriority(TC3_IRQn, 0);
  NVIC_EnableIRQ(TC3_IRQn);
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  while (!Serial);

  Serial.println("\n=== CAN_Minimal_ISR_Debug_v4.5 ===");
  Serial.println("TC3 timer fixed with MCLK + max SYNCBUSY");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  if (!CAN.begin(500E3)) {
    Serial.println("CAN FAILED");
    while (1);
  }

  setupTimer();
  Serial.println("Timer config done");

  // Quick check: read back the CTRLA register to see if ENABLE bit stuck
  Serial.print("TC3 CTRLA after enable: 0x");
  Serial.println(TC3->COUNT16.CTRLA.reg, HEX);

  // Read GCLK PCHCTRL for TC3 to confirm GCLK0 is enabled
  Serial.print("GCLK PCHCTRL[TC3_GCLK_ID]: 0x");
  Serial.println(GCLK->PCHCTRL[TC3_GCLK_ID].reg, HEX);

  delay(2000);  // give time to read
}

void loop() {
  static unsigned long lastReport = 0;
  static uint32_t lastRx = 0;
  static uint32_t lastIsr = 0;

  unsigned long now = millis();

  // Print new frames (no throttle – let it show rate)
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

  // Stats
  if (now - lastReport >= 1000) {
    uint32_t rxThisSec  = rxCount - lastRx;
    uint32_t isrThisSec = isrCount - lastIsr;

    Serial.print("[STATS] ");
    Serial.print(rxThisSec);
    Serial.print(" frames | ");
    Serial.print(isrThisSec);
    Serial.println(" ISR calls this second");

    lastRx   = rxCount;
    lastIsr  = isrCount;
    lastReport = now;
  }
}