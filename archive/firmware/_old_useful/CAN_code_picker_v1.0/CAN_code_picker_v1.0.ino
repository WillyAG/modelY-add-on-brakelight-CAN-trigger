//  CAN_code_picker_V2.0  
// Used for getting the best code for simulation
// Car CAN connected to PC, used remote viewer
// Car not moving so no MPH 

// USE CODE 0x3AB  data buf[1]

//  Next version puts dummy simulated functions into loop()
//  Grok ThreadHandling_test


#include <FreeRTOS_SAMD51.h>
#include <CAN.h>
#include <SPI.h>

// -------------------------------------------------------------------
// VERY IMPORTANT: Define SERIAL here, before any use!
// For ItsyBitsy M4 → use Serial
// -------------------------------------------------------------------
#define SERIAL Serial     // Change to SerialUSB only if your board requires it

// -------------------------------------------------------------------
// Pin & config (your working setup)
// -------------------------------------------------------------------
const int CS_PIN  = 7;
const int INT_PIN = 5;  // Still set, even if not using interrupts

// -------------------------------------------------------------------
// Globals (CAN_MPH updated by polling task)
// -------------------------------------------------------------------
volatile float CAN_MPH = 0.0f;                // Latest speed from 0x257

float CAN_Accel = 0.0f;                       // Computed in loop()

// State for accel + EMA (main loop only)
float prevSpeed     = 0.0f;
float filteredAccel = 0.0f;
const float EMA_ALPHA = 0.4f;

// -------------------------------------------------------------------
// CAN polling task - constantly checks for messages
// -------------------------------------------------------------------

static void canPollingTask(void *pvParameters) {
  (void) pvParameters;  // Unused

  uint32_t packetCount = 0;
  uint32_t msgCount = 0;

  for (;;) {
    int packetSize = CAN.parsePacket();

    if (packetSize) {  // Any packet received
      packetCount++;

      // // Throttle general packet debug to every 100th
      // if (packetCount % 100 == 0) {
      //   SERIAL.print("CAN packet seen #");
      //   SERIAL.print(packetCount);
      //   SERIAL.print("  size=");
      //   SERIAL.println(packetSize);
      // }

      unsigned long canId = CAN.packetId();
      if (canId == 0x3AB ) {
      //if (true) {
        msgCount++;

        uint8_t buf[8];
        int i = 0;
        while (CAN.available() && i < 8) {
          buf[i++] = CAN.read();
        }

        // Print full raw bytes in hex for every 0x118 message
        if (false) {
          SERIAL.print("canID: ");  
          
          SERIAL.print("0x");
          SERIAL.print(canId, HEX);
          
          //SERIAL.print(msgCount);
          SERIAL.print(" raw: ");
          for (int j = 0; j < 8; j++) {
            if (buf[j] < 0x10) SERIAL.print("0");   // leading zero for readability
            SERIAL.print(buf[j], HEX);
            SERIAL.print(" ");
          }
          SERIAL.println();
        }  

        // Use byte 0 as fake MPH (change index if needed after seeing the output)
        uint8_t rawValue = buf[1];
        CAN_MPH = rawValue * 0.1f;  // scale to 0–25.5 range; adjust or remove

        // Optional: print fake value every 10 messages
        // if (msgCount % 10 == 0) {
        //   SERIAL.print("0x118 #");
        //   SERIAL.print(msgCount);
        //   SERIAL.print(" → Fake MPH = ");
        //   SERIAL.println(CAN_MPH, 2);
        // }
      }
      // Ignore other messages
    }

    // Yield CPU briefly so idle task (loop()) can run
    vTaskDelay(1);  // ~1 ms — can change to 2–5 if needed
  }
}


// -------------------------------------------------------------------
// RTOS-friendly delay helpers (from BriscoeTech example)
// -------------------------------------------------------------------
void myDelayUs(int us) {
  vTaskDelay(us / portTICK_PERIOD_US);
}

void myDelayMs(int ms) {
  vTaskDelay((ms * 1000) / portTICK_PERIOD_US);
}

void myDelayMsUntil(TickType_t *previousWakeTime, int ms) {
  vTaskDelayUntil(previousWakeTime, (ms * 1000) / portTICK_PERIOD_US);
}

// -------------------------------------------------------------------
// Setup
// -------------------------------------------------------------------
void setup() {
  SERIAL.begin(115200);
  delay(3000);  // Give time to open Serial Monitor after upload
  while (!SERIAL);

  SERIAL.println("\n=== Tesla Model Y Speed + Accel - THREADED DEBUG v1.0 ===");
  SERIAL.println("Accel computed in loop() using DT between iterations");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);  // Stable; can try 8000000 later

  SERIAL.print("Initializing CAN at 500 kbps... ");
  if (!CAN.begin(500E3)) {
    SERIAL.println("FAILED!");
    while (1) {
      delay(1000);
      SERIAL.println("Init failed - halting");
    }
  }

  SERIAL.println("SUCCESS! Starting CAN polling task.");

  // Optional: set error LED for RTOS crashes
  vSetErrorLed(13, LOW);

  // Create the CAN polling task (high priority, generous stack)
  xTaskCreate(canPollingTask, "CAN Poll", 768, NULL, tskIDLE_PRIORITY + 3, NULL);

  SERIAL.println("Tasks created → starting FreeRTOS scheduler");

  vTaskStartScheduler();

  // Should never reach here
  SERIAL.println("Scheduler failed to start!");
  while (1) {
    delay(1000);
  }
}

// -------------------------------------------------------------------
// Loop - runs in idle task context
// -------------------------------------------------------------------
unsigned long lastPrint = 0;
unsigned long lastUpdateCheck = 0;
unsigned long lastIdlePrint = 0;

void loop() {
  unsigned long now = millis();

  // Periodic idle debug (every 3 seconds)
  // if (now - lastIdlePrint >= 3000) {
  //   SERIAL.print("Idle task alive @ ");
  //   SERIAL.print(now / 1000);
  //   SERIAL.println(" sec");
  //   lastIdlePrint = now;
  // }

  // Run accel calculation + print every ~100 ms
  if (now - lastPrint >= 100) {
    float DT = (now - lastPrint) / 1000.0f;

    if (DT > 0.0f) {
      float deltaMPH = CAN_MPH - prevSpeed;
      float deltaMPS = deltaMPH * 0.44704f;  // mph → m/s
      float rawAccel = deltaMPS / DT;

      // EMA smoothing
      filteredAccel = EMA_ALPHA * rawAccel + (1.0f - EMA_ALPHA) * filteredAccel;
      CAN_Accel = filteredAccel;

      prevSpeed = CAN_MPH;
    }

    // Main output
    SERIAL.print("Speed: ");    SERIAL.println(CAN_MPH, 2);
    // SERIAL.print(" MPH   Accel: "); SERIAL.print(CAN_Accel, 3);
    // SERIAL.print(" m/s²  DT: ");    SERIAL.print(DT, 3);
    // SERIAL.println(" sec");

    lastPrint = now;
  }

  // No recent speed update warning
  if (now - lastUpdateCheck >= 5000) {
    if (CAN_MPH == 0.0f && prevSpeed == 0.0f) {
      SERIAL.println("No CAN update (no 0x257 seen yet)");
    } else if (now - lastPrint >= 5000) {
      SERIAL.println("No recent CAN activity");
    }
    lastUpdateCheck = now;
  }
}