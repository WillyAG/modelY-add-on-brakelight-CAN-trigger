/* ======================================================================
   TeslaY_Speed_Accel_Interrupt_v1.2
   - Interrupt updates only CAN_MPH
   - loop() computes accel using DT = time since last loop iteration
   - DT printed directly (no CAN_DT variable)
   - Accel = 0 if speed unchanged (natural behavior)
   ====================================================================== */

#include <CAN.h>
#include <SPI.h>

// -------------------------------------------------------------------
// Pin & config (your working setup)
// -------------------------------------------------------------------
const int CS_PIN  = 7;
const int INT_PIN = 5;

// -------------------------------------------------------------------
// Globals (only CAN_MPH updated by ISR)
// -------------------------------------------------------------------
volatile float CAN_MPH = 0.0f;                // Latest speed from 0x257

float CAN_Accel = 0.0f;                       // Computed in loop()

// State for accel + EMA (main loop only)
float prevSpeed     = 0.0f;
float filteredAccel = 0.0f;
const float EMA_ALPHA = 0.4f;

// -------------------------------------------------------------------
// Interrupt callback - only updates latest speed
// -------------------------------------------------------------------
void onReceive(int packetSize) {
  if (packetSize < 3) return;

  unsigned long canId = CAN.packetId();

  if (canId == 0x257) {
    uint8_t buf[8];
    int i = 0;
    while (CAN.available() && i < 8) {
      buf[i++] = CAN.read();
    }

    // Decode speed (your exact formula)
    uint16_t raw = ((buf[2] & 0xFF) << 4) | ((buf[1] >> 4) & 0x0F);
    float kph = raw * 0.08f - 40.0f;
    float newMPH = max(0.0f, kph * 0.621371f);

    CAN_MPH = newMPH;
  }
  // Ignore other messages
}

// -------------------------------------------------------------------
// Setup
// -------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);  // Your reliable high-speed init
  Serial.println("\n=== Tesla Model Y Speed + Accel - INTERRUPT v1.2 ===");
  Serial.println("Accel computed in loop() using DT between iterations");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);  // Stable; can try 8000000

  Serial.print("Initializing CAN at 500 kbps... ");
  if (!CAN.begin(500E3)) {
    Serial.println("FAILED!");
    while (1) {
      delay(1000);
      Serial.println("Init failed");
    }
  }

  Serial.println("SUCCESS! Callback registered.");
  CAN.onReceive(onReceive);

  Serial.println("Ready - monitoring 0x257 via interrupt");
}

// -------------------------------------------------------------------
// Loop - DT = time since last iteration, accel computed here
// -------------------------------------------------------------------
unsigned long lastPrint = 0;
unsigned long lastUpdateCheck = 0;

void loop() {
  unsigned long now = millis();

  // Run calculation + print every ~100 ms
  if (now - lastPrint >= 100) {
    // DT = actual time elapsed since last print/calc
    float DT = (now - lastPrint) / 1000.0f;

    // Compute accel only if DT > 0 (always true after first cycle)
    if (DT > 0.0f) {
      float deltaMPH = CAN_MPH - prevSpeed;
      float deltaMPS = deltaMPH * 0.44704f;  // mph → m/s
      float rawAccel = deltaMPS / DT;

      // EMA smoothing
      filteredAccel = EMA_ALPHA * rawAccel + (1.0f - EMA_ALPHA) * filteredAccel;
      CAN_Accel = filteredAccel;

      // Update previous speed for next cycle
      prevSpeed = CAN_MPH;
    }

    // Print
    Serial.print("Speed: ");    Serial.print(CAN_MPH,   3);
    Serial.print(" MPH   Accel: "); Serial.print(CAN_Accel, 3);
    Serial.print(" m/s²  DT: ");    Serial.print(DT,     3);
    Serial.println(" sec");

    lastPrint = now;

    delay(100);  // Maintains your desired loop rhythm
  }

  // No recent speed update warning (if no 0x257 for 5s)
  if (now - lastUpdateCheck >= 5000) {
    if (CAN_MPH == 0.0f && prevSpeed == 0.0f) {  // Rough check if we've never seen speed
      Serial.println("No CAN update (no 0x257 seen yet)");
    } else if (now - lastPrint >= 5000) {  // More conservative: no print activity
      Serial.println("No recent CAN activity");
    }
    lastUpdateCheck = now;
  }
}