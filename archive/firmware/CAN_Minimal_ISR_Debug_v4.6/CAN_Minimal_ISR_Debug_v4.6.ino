/*
  CAN_Minimal_ISR_Debug_v4.6 – using SAMD51_InterruptTimer lib

  - Uses TC_Timer class and startTimer(µs, callback)
  - No manual registers – library handles MCLK, GCLK, SYNCBUSY, CHEN
  - Should give ~1000 ISR/sec if library installs correctly
*/

#include <CAN.h>
#include <SPI.h>
#include <SAMD51_InterruptTimer.h>  // confirm this include works

const int CS_PIN  = 7;
const int INT_PIN = 5;

TC_Timer TC3_Timer;  // correct class name from the library

volatile unsigned long lastCanId     = 0;
volatile int           lastDlc       = 0;
volatile uint8_t       targetBuffer[8] = {0};
volatile bool          newFrame      = false;
volatile uint32_t      rxCount       = 0;
volatile unsigned long lastRxMillis  = 0;
volatile uint32_t      isrCount      = 0;

// ISR called every 1 ms (1000 µs)
void myISR() {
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

void setup() {
  Serial.begin(115200);
  delay(2000);
  while (!Serial);

  Serial.println("\n=== CAN_Minimal_ISR_Debug_v4.6 ===");
  Serial.println("Using SAMD51_InterruptTimer lib – TC3 at 1 ms");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  if (!CAN.begin(500E3)) {
    Serial.println("CAN FAILED");
    while (1);
  }

  // Start timer: 1000 µs = 1 ms interval
  TC3_Timer.startTimer(1000, myISR);

  Serial.println("TC3 timer started – watching for ~1000 ISR/sec");
}

void loop() {
  static unsigned long lastReport = 0;
  static uint32_t lastRx = 0;
  static uint32_t lastIsr = 0;

  unsigned long now = millis();

  // Print every new captured frame (no throttle)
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
    uint32_t rxThisSec  = rxCount - lastRx;
    uint32_t isrThisSec = isrCount - lastIsr;

    Serial.print("[STATS] ");
    Serial.print(rxThisSec);
    Serial.print(" frames | ");
    Serial.print(isrThisSec);
    Serial.println(" ISR calls this second");

    lastRx     = rxCount;
    lastIsr    = isrCount;
    lastReport = now;
  }
}