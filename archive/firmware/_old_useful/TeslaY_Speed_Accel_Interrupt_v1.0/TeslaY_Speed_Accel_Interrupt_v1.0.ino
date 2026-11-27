/* ======================================================================
   TeslaY_Speed_Accel_Interrupt_v1.3
   - Interrupt updates only CAN_MPH
   - loop() computes accel using DT between iterations
   - Serial commands: "quit"/"disable"/"stop" to detach interrupt
                      "enable"/"start" to re-attach
   - Makes uploads reliable during development without double-reset
   ====================================================================== */

#include <CAN.h>
#include <SPI.h>

// -------------------------------------------------------------------
// Pin & config (your working setup)
// -------------------------------------------------------------------
const int CS_PIN  = 7;
const int INT_PIN = 5;

// -------------------------------------------------------------------
// Globals
// -------------------------------------------------------------------
volatile float CAN_MPH = 0.0f;                // Latest speed from 0x257
float CAN_Accel = 0.0f;                       // Computed in loop()

// State for accel + EMA (main loop only)
float prevSpeed     = 0.0f;
float filteredAccel = 0.0f;
const float EMA_ALPHA = 0.4f;

// Interrupt control
bool interruptsEnabled = false;                // Tracks current state

// -------------------------------------------------------------------
// Interrupt callback - only updates latest speed
// -------------------------------------------------------------------
void onReceive(int packetSize) { return;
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
// Check for serial commands to toggle interrupts
// -------------------------------------------------------------------
void checkSerialCommands() {
  if (Serial.available() > 0) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    command.toLowerCase();

    if (command == "quit" || command == "disable" || command == "stop") {
      if (interruptsEnabled) {
        CAN.onReceive(NULL);                    // Detach callback → disable interrupt
        interruptsEnabled = false;
        Serial.println("Interrupts DISABLED - safe to upload now");
      } else {
        Serial.println("Interrupts already disabled");
      }
    }
    else if (command == "enable" || command == "start") {
      if (!interruptsEnabled) {
        interruptsEnabled = true;
        Serial.println("Interrupts RE-ENABLED");
        CAN.onReceive(onReceive);

      } else {
        Serial.println("Interrupts already enabled");
      }
    }
    else {
      Serial.print("Unknown command: '");
      Serial.print(command);
      Serial.println("'");
      Serial.println("Available: quit / disable / stop / enable / start");
    }

    // Echo what was received (helpful feedback)
    Serial.print("Received command: '");
    Serial.print(command);
    Serial.println("'");
  }
}

// -------------------------------------------------------------------
// Setup
// -------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);  // Your reliable high-speed init
  Serial.println("\n=== Tesla Model Y Speed + Accel - INTERRUPT v1.3 ===");
  Serial.println("Accel computed in loop() using DT between iterations");
  Serial.println("Serial commands: quit/disable/stop to disable interrupts");
  Serial.println("                  enable/start to re-enable");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);  // Stable; can try 8000000 later

  Serial.print("Initializing CAN at 500 kbps... ");
  if (!CAN.begin(500E3)) {
    Serial.println("FAILED!");
    while (1) {
      delay(1000);
      Serial.println("Init failed");
    }
  }

  Serial.println("SUCCESS!");

  // delay triggering for 2 seconds to allow upload to finish
  //delay(2000);
  //CAN.onReceive(onReceive);  // Start with interrupts enabled
  //Serial.println("Interrupts ENABLED by default");

  Serial.println("Ready - monitoring 0x257 via interrupt");
}

// -------------------------------------------------------------------
// Loop
// -------------------------------------------------------------------
unsigned long lastPrint = 0;
unsigned long lastUpdateCheck = 0;

void loop() {
  // Check for commands first (so you can disable interrupts anytime)
  checkSerialCommands();

  unsigned long now = millis();

  // Run calculation + print every ~100 ms
  if (now - lastPrint >= 100) {
    // DT = actual time elapsed since last print/calc
    float DT = (now - lastPrint) / 1000.0f;

    // Compute accel only if DT > 0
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

    if (!interruptsEnabled) {
      //CAN.onReceive(onReceive);
    }

  }


  // No recent speed update warning
  if (now - lastUpdateCheck >= 5000) {
    if (CAN_MPH == 0.0f && prevSpeed == 0.0f) {
      Serial.println("No CAN update (no 0x257 seen yet)");
    } else if (now - lastPrint >= 5000) {
      Serial.println("No recent CAN activity");
    }
    lastUpdateCheck = now;
  }
}