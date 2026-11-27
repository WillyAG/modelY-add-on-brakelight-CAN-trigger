/*
  Basic_CAN_interrupt_poll_v2.0  –  show ALL received CAN messages

  Features:
  - Timer interrupt every 20 ms sets a flag
  - loop() polls CAN as soon as flag is true
  - Prints EVERY received message (ID, size, 8 bytes in hex)
  - Shows real messages-per-second rate (updated every second)
  - No FreeRTOS, no delays, no throttling of print

  If printing is too fast → Serial Monitor may lag or drop data.
  In that case increase throttle (msgCount % 10 instead of 1).
*/

#include <CAN.h>
#include <SPI.h>

// ──────────────────────────────────────────────
// Pins
const int CS_PIN  = 7;
const int INT_PIN = 5;

// Globals
volatile bool timerTick = false;

// Desired interrupt period
const uint32_t PERIOD_US = 20000;  // 20 ms

// ──────────────────────────────────────────────
// TC3 ISR – keep extremely short
// ──────────────────────────────────────────────
void TC3_Handler() {
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;  // clear flag
  timerTick = true;
}

// ──────────────────────────────────────────────
// Setup timer for 20 ms periodic interrupt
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

  // 120 MHz / 1024 ≈ 117.1875 kHz
  // 20 ms = 117187.5 × 0.02 = 2343.75 → 2344 counts
  TC3->COUNT16.CC[0].reg = 2344 - 1;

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

  Serial.println("\n=== Basic_CAN_interrupt_poll_v2.0 ===");
  Serial.println("20 ms timer → poll CAN → print EVERY message");
  Serial.println("ID (hex) | size | data bytes | msg/s");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  if (!CAN.begin(500E3)) {
    Serial.println("CAN init FAILED");
    while (1);
  }

  Serial.println("CAN ready. Starting timer...");

  setupTimer();
}

// ──────────────────────────────────────────────
// Loop – reacts to timer flag
// ──────────────────────────────────────────────
void loop() {
  static unsigned long msgCount = 0;
  static unsigned long lastReport = 0;
  static unsigned long startTime = millis();

  if (timerTick) {
    timerTick = false;

    int packetSize = CAN.parsePacket();

    if (packetSize > 0) {
      msgCount++;

      unsigned long canId = CAN.packetId();

      // Print EVERY message
      Serial.print("ID: 0x");
      if (canId < 0x10) Serial.print("0");
      if (canId < 0x100) Serial.print("0");
      Serial.print(canId, HEX);
      Serial.print("  size: ");
      Serial.print(packetSize);
      Serial.print("  data: ");

      uint8_t buf[8];
      int bytesRead = 0;
      while (CAN.available() && bytesRead < 8) {
        buf[bytesRead] = CAN.read();
        bytesRead++;
      }

      for (int i = 0; i < bytesRead; i++) {
        if (buf[i] < 0x10) Serial.print("0");
        Serial.print(buf[i], HEX);
        Serial.print(" ");
      }
      Serial.println();

      // Rate calculation every second
      unsigned long now = millis();
      if (now - lastReport >= 1000) {
        float seconds = (now - startTime) / 1000.0f;
        float rate = msgCount / seconds;

        Serial.print("───── ");
        Serial.print(msgCount);
        Serial.print(" messages total  |  ");
        Serial.print(rate, 1);
        Serial.println(" msg/s ─────");

        lastReport = now;
      }
    }
  }
}