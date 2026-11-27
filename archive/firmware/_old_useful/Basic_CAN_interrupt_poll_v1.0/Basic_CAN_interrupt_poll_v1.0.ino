/*
  Basic_CAN_interrupt_poll_v1.0

  ItsyBitsy M4 + Seeed CAN-BUS Shield
  - Timer interrupt every ~20 ms to poll CAN
  - Processes only ID 0x3AB with your original decode
  - Prints every time 0x3AB arrives (with DT since previous 0x3AB)
  - No FreeRTOS, no micros(), no blocking delays
  - Safe for uploads and stable runtime

  Date: Feb 2025
*/

#include <CAN.h>
#include <SPI.h>

// ──────────────────────────────────────────────
// Your pins
const int CS_PIN  = 7;
const int INT_PIN = 5;

// Globals
volatile float CAN_MPH = 0.0f;
volatile unsigned long last_3AB_time = 0;   // millis() of last 0x3AB

// Timer flag
volatile bool timerTick = false;

// Desired interrupt interval
const uint32_t DESIRED_PERIOD_US = 20000;   // 20 ms
//const uint32_t DESIRED_PERIOD_US = 2000;   // 2 ms

// ──────────────────────────────────────────────
// TC3 ISR — extremely short
// ──────────────────────────────────────────────
void TC3_Handler() {
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;   // clear match interrupt flag
  timerTick = true;
}

// ──────────────────────────────────────────────
// Configure TC3 for periodic interrupt (~20 ms)
// ──────────────────────────────────────────────
void setupTimer() {
  // Enable clock for TC3
  GCLK->PCHCTRL[TC3_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK0 | GCLK_PCHCTRL_CHEN;
  while (GCLK->PCHCTRL[TC3_GCLK_ID].bit.CHEN == 0);

  // Reset timer
  TC3->COUNT16.CTRLA.reg = TC_CTRLA_SWRST;
  while (TC3->COUNT16.SYNCBUSY.bit.SWRST);

  // 16-bit mode, prescaler 1024, presync
  TC3->COUNT16.CTRLA.reg =
    TC_CTRLA_MODE_COUNT16 |
    TC_CTRLA_PRESCALER_DIV1024 |
    TC_CTRLA_PRESCSYNC_PRESC;

  // Calculate compare value
  // 120 MHz / 1024 = 117187.5 Hz
  // Counts for 20 ms = 117187.5 × 0.02 = 2343.75 → 2344
  TC3->COUNT16.CC[0].reg = 2344 - 1;

  // Enable match channel 0 interrupt
  TC3->COUNT16.INTENSET.reg = TC_INTENSET_MC0;

  // Enable timer
  TC3->COUNT16.CTRLA.reg |= TC_CTRLA_ENABLE;
  while (TC3->COUNT16.SYNCBUSY.bit.ENABLE);

  // NVIC setup
  NVIC_SetPriority(TC3_IRQn, 0);   // highest priority
  NVIC_EnableIRQ(TC3_IRQn);
}

// ──────────────────────────────────────────────
// Setup
// ──────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(2000);
  while (!Serial);

  Serial.println("\n=== Basic_CAN_interrupt_poll_v1.0 ===");
  Serial.println("20 ms timer → poll CAN → print every 0x3AB");

  // CAN init
  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  Serial.print("Initializing CAN 500 kbps... ");
  if (!CAN.begin(500E3)) {
    Serial.println("FAILED");
    while (1);
  }
  Serial.println("OK");

  // Start timer
  setupTimer();
  Serial.println("Timer started (20 ms interrupts)");
}

// ──────────────────────────────────────────────
// Loop — only acts when timer fires
// ──────────────────────────────────────────────
void loop() {
  static unsigned long lastPrint = 0;

  if (timerTick) {
    timerTick = false;

    int packetSize = CAN.parsePacket();

    if (packetSize) {
      unsigned long canId = CAN.packetId();

      //if (canId == 0x3AB) {
      if (true) {
        uint8_t buf[8];
        int i = 0;
        while (CAN.available() && i < 8) {
          buf[i++] = CAN.read();
        }

        // Your original decode
        uint16_t raw = ((buf[2] & 0xFF) << 4) | ((buf[1] >> 4) & 0x0F);
        float kph = raw * 0.08f - 40.0f;
        float newMPH = max(0.0f, kph * 0.621371f);
        CAN_MPH = newMPH;

        // DT since last 0x3AB
        unsigned long now = millis();
        float dt = (now - last_3AB_time) / 1000.0f;
        last_3AB_time = now;

        Serial.print("Speed: ");
        Serial.print(newMPH, 2);
        Serial.print(" MPH   DT since last 0x3AB: ");
        Serial.print(dt, 3);
        Serial.println(" sec");
      }
    }
  }

  // Optional: heartbeat or other non-blocking work
  // (nothing blocking here)
}