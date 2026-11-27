/*
  CAN_Preemptive_MaxSpeed_v1.0

  - Timer interrupt every 1 ms (1000 Hz) → maximum practical speed
  - ISR does ALL the work: poll CAN + decode 0x3AB + print every message
  - loop() is completely empty
  - Prints every single received CAN frame (no throttling)
*/

#include <CAN.h>
#include <SPI.h>

// ──────────────────────────────────────────────
// Pins
const int CS_PIN  = 7;
const int INT_PIN = 5;

// Globals
volatile float CAN_MPH = 0.0f;

// ──────────────────────────────────────────────
// Timer ISR — does everything
// ──────────────────────────────────────────────
void TC3_Handler() {
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;   // clear flag

  int packetSize = CAN.parsePacket();

  if (packetSize > 0) {
    unsigned long canId = CAN.packetId();

    // Print EVERY message (no filtering)
    Serial.print("ID: 0x");
    Serial.print(canId, HEX);
    Serial.print("  size: ");
    Serial.print(packetSize);

    uint8_t buf[8];
    int i = 0;
    while (CAN.available() && i < 8) {
      buf[i++] = CAN.read();
    }

    // Decode only if it's your test ID
    if (canId == 0x3AB) {
      uint16_t raw = ((buf[2] & 0xFF) << 4) | ((buf[1] >> 4) & 0x0F);
      float kph = raw * 0.08f - 40.0f;
      float newMPH = max(0.0f, kph * 0.621371f);
      CAN_MPH = newMPH;

      Serial.print("  MPH: ");
      Serial.println(CAN_MPH, 2);
    } 
    else {
      Serial.println();   // just finish the line for other IDs
    }
  }
}

// ──────────────────────────────────────────────
// Setup 1 ms timer (1000 Hz)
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

  // 120 MHz / 1024 * 0.001 s = 117.1875 → 117
  TC3->COUNT16.CC[0].reg = 117 - 1;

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

  Serial.println("\n=== CAN_Preemptive_MaxSpeed_v1.0 ===");
  Serial.println("1 ms interrupt (1000 Hz) → prints EVERY message");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  if (!CAN.begin(500E3)) {
    Serial.println("CAN FAILED");
    while (1);
  }

  setupTimer();
  Serial.println("Timer started at 1 ms (1000 Hz)");
}

// ──────────────────────────────────────────────
// Empty loop — everything is done in the ISR
// ──────────────────────────────────────────────
void loop() {
  // Nothing here — ISR does all the work
}