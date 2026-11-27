/*
  CAN_Preemptive_Poll_v1.0

  - Timer interrupt every 20 ms directly polls CAN + decodes 0x3AB (preemptive)
  - loop() runs continuously for all your other work (BNO, brake, SD, etc.)
  - No flag needed — ISR updates CAN_MPH directly
  - Printing throttled to avoid slowing loop()
*/

#include <CAN.h>
#include <SPI.h>

// ──────────────────────────────────────────────
// Pins
const int CS_PIN  = 7;
const int INT_PIN = 5;

// Globals (volatile because accessed from ISR)
volatile float CAN_MPH = 0.0f;

// Timer interval (adjust here)
//const uint32_t PERIOD_US = 20000;  // 20 ms → 50 Hz polling
  const uint32_t PERIOD_US = 1000;  // 20 ms → 50 Hz polling  

// ──────────────────────────────────────────────
// TC3 ISR — does the CAN poll + decode directly
// ──────────────────────────────────────────────
void TC3_Handler() {
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;  // clear flag

  int packetSize = CAN.parsePacket();

  if (packetSize > 0) {
    unsigned long canId = CAN.packetId();

    //if (canId == 0x3AB) {  // Change to 0x257 when ready
    if (true) {  // 0x132
      uint8_t buf[8];
      int i = 0;
      while (CAN.available() && i < 8) buf[i++] = CAN.read();

      uint16_t raw = ((buf[2] & 0xFF) << 4) | ((buf[1] >> 4) & 0x0F);
      float kph = raw * 0.08f - 40.0f;
      float newMPH = max(0.0f, kph * 0.621371f);

      CAN_MPH = newMPH;
      Serial.print("  ID: 0x");
      Serial.print(canId, HEX);
      Serial.print("  size: ");
      Serial.print(packetSize);
      Serial.print("  MPH: ");
      Serial.println(CAN_MPH);



    } else {
      // Discard other messages to keep buffer clear
      while (CAN.available()) CAN.read();
    }
  }
}

// ──────────────────────────────────────────────
// Setup timer for 20 ms interrupt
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
  // 20 ms → 2343.75 counts → 2344
  //TC3->COUNT16.CC[0].reg = 2344 - 1;
  TC3->COUNT16.CC[0].reg = 117 - 1;

  TC3->COUNT16.INTENSET.reg = TC_INTENSET_MC0;
  TC3->COUNT16.CTRLA.reg |= TC_CTRLA_ENABLE;
  while (TC3->COUNT16.SYNCBUSY.bit.ENABLE);

  NVIC_SetPriority(TC3_IRQn, 0);  // High priority
  NVIC_EnableIRQ(TC3_IRQn);
}

// ──────────────────────────────────────────────
// Setup
// ──────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(2000);
  while (!Serial);

  Serial.println("\n=== CAN_Preemptive_Poll_v1.0 ===");
  Serial.println("20 ms timer interrupt directly polls CAN");
  Serial.println("loop() runs freely for all other work");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  if (!CAN.begin(500E3)) {
    Serial.println("CAN init FAILED");
    while (1);
  }

  Serial.println("CAN ready. Starting 20 ms preemptive timer...");

  setupTimer();
}

void dummyDelay(unsigned long target_ms) {
  unsigned long start = millis();
  unsigned long end = start + target_ms;
  while (millis() < end) {
    // empty — just spin
  }
}

// ──────────────────────────────────────────────
// Loop — your full normal work, CAN_MPH is updated by ISR
// ──────────────────────────────────────────────
void loop() {return;
  // ------------------------------------------------------
  // YOUR NORMAL PROCESSING GOES HERE (runs continuously)
  // ------------------------------------------------------

  // Example placeholders — replace with your real code
  // read_BNO();
  // ComputeAccel(get_DT());
  // brake_ops();
  // write_SD_data();
  // button_control();
  // beep(0,0,0,0);
  Serial.println("OTHER WORK");
  dummyDelay(200);

  // ------------------------------------------------------
  // Optional: show latest CAN value (throttled)
  // ------------------------------------------------------
  static uint32_t slowCounter = 0;
  static float lastPrinted = -999.0f;

  //if (++slowCounter % 20 == 0) {  // every 20th loop (~once every 1–2 sec)
  if (true) {  // every 20th loop (~once every 1–2 sec)
    if (fabs(CAN_MPH - lastPrinted) > 0.1f) {  // only print on change
      Serial.print("Speed (from ISR): ");
      Serial.print(CAN_MPH, 2);
      Serial.println(" MPH");
      lastPrinted = CAN_MPH;
    }
  }

  // ------------------------------------------------------
  // Rest of your loop code...
  // ------------------------------------------------------
}