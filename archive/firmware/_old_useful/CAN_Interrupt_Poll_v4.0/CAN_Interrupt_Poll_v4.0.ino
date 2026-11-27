/*
  CAN_Interrupt_Poll_v4.0

  Structure:
  - Timer interrupt every 20 ms sets a flag (very short ISR)
  - loop() runs continuously and does all your normal work
  - When flag is set, loop() quickly checks CAN (non-blocking)
  - Prints every 10th received message (adjustable)
  - No FreeRTOS, no delays, no micros() inside loop
*/

#include <CAN.h>
#include <SPI.h>

// ──────────────────────────────────────────────
// Your pins
const int CS_PIN  = 7;
const int INT_PIN = 5;

// Globals
volatile bool canCheckFlag = false;

// Timer interval
//const uint32_t PERIOD_US = 20000;  // 20 ms
const uint32_t PERIOD_US = 40000;  

// ──────────────────────────────────────────────
// TC3 ISR — minimal
// ──────────────────────────────────────────────
void TC3_Handler() {
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;
  canCheckFlag = true;
}

// ──────────────────────────────────────────────
// Setup 20 ms timer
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

  // 120 MHz / 1024 * 0.02 = 2343.75 → 2344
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

  Serial.println("\n=== CAN_Interrupt_Poll_v4.0 ===");
  Serial.println("20 ms timer flag → loop() polls CAN");
  Serial.println("loop() runs continuously for your other work");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  if (!CAN.begin(500E3)) {
    Serial.println("CAN FAILED");
    while (1);
  }

  setupTimer();
  Serial.println("Timer started (20 ms flag)");
}

// ──────────────────────────────────────────────
// Loop — your normal work + quick CAN check when flagged
// ──────────────────────────────────────────────
void loop() {
  // ──────────────────────────────────────────────
  // YOUR NORMAL PROCESSING GOES HERE
  // (BNO read, accel calc, brake logic, SD, buttons, etc.)
  // This runs every pass — as fast as possible
  // ──────────────────────────────────────────────

  // Example placeholders (replace with your real code)
  // read_BNO();
  // ComputeAccel();
  // brake_ops();
  // write_SD_data();
  // button_control();
  // beep(...);

  Serial.println(" OTHER WORK");
  delay(100);

  // ──────────────────────────────────────────────
  // Quick CAN poll when timer flag is set
  // ──────────────────────────────────────────────
  if (canCheckFlag) {
    canCheckFlag = false;

    int packetSize = CAN.parsePacket();

    if (packetSize > 0) {
      unsigned long canId = CAN.packetId();

      // Optional: print every 10th message to avoid serial flood
      static uint32_t msgCounter = 0;
      //if (++msgCounter % 10 == 0) {
      if (true) {
        Serial.print("ID: 0x");
        Serial.print(canId, HEX);
        Serial.print("  size: ");
        Serial.print(packetSize);

        // Optional: show first few bytes
        Serial.print("  data: ");
        for (int i = 0; i < min(packetSize, 4); i++) {
          uint8_t b = CAN.read();
          if (b < 0x10) Serial.print("0");
          Serial.print(b, HEX);
          Serial.print(" ");
        }
        Serial.println();
      } else {
        // Still need to read & discard data to clear buffer
        while (CAN.available()) CAN.read();
      }
    }
  }

  // ──────────────────────────────────────────────
  // End of loop — no blocking code here
  // ──────────────────────────────────────────────
}