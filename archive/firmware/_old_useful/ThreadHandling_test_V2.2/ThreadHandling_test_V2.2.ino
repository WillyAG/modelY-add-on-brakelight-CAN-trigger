//  ThreadHandling_test_V2.2  continue troubleshooting Works, archive  
//  Puts dummy simulated functions into loop()
//  Grok ThreadHandling_test

#include <FreeRTOS_SAMD51.h>
#include <CAN.h>
#include <SPI.h>

// -------------------------------------------------------------------
// Define SERIAL here
// -------------------------------------------------------------------
#define SERIAL Serial

// -------------------------------------------------------------------
// Pin & config
// -------------------------------------------------------------------
const int CS_PIN  = 7;
const int INT_PIN = 5;

// -------------------------------------------------------------------
// Globals
// -------------------------------------------------------------------
volatile float CAN_MPH = 0.0f;

float CAN_Accel = 0.0f;
float prevSpeed = 0.0f;
float filteredAccel = 0.0f;
const float EMA_ALPHA = 0.4f;

// Dummy globals for simulation (e.g., "BNO accel", brakelight state)
float simulatedBNOAccel = 0.0f;  // Pretend IMU reading
bool brakeLightOn = false;

// Dummy pin for brakelight
const int BRAKE_LIGHT_PIN = 10;

// -------------------------------------------------------------------
// CAN polling task
// -------------------------------------------------------------------

static void canPollingTask(void *pvParameters) {
  (void) pvParameters;

  uint32_t packetCount = 0;
  uint32_t msgCount = 0;

  for (;;) {
    int packetSize = CAN.parsePacket();

    if (packetSize) {
      packetCount++;

      if (false & packetCount % 100 == 0) {
        SERIAL.print("CAN packet seen #");
        SERIAL.print(packetCount);
        SERIAL.print("  size=");
        SERIAL.println(packetSize);
      }

      unsigned long canId = CAN.packetId();

      if (canId == 0x3AB) {
        msgCount++;

        uint8_t buf[8];
        int i = 0;
        while (CAN.available() && i < 8) {
          buf[i++] = CAN.read();
        }

        uint16_t raw = ((buf[2] & 0xFF) << 4) | ((buf[1] >> 4) & 0x0F);
        float kph = raw * 0.08f - 40.0f;
        float newMPH = max(0.0f, kph * 0.621371f);
        CAN_MPH = newMPH;

        if (msgCount % 100 == 0) {
          SERIAL.print("0x3AB #");
          SERIAL.print(msgCount);
          SERIAL.print(" → ");
          SERIAL.println(newMPH, 2);
        }
      }
    }

    // Add ONE of these lines — start with taskYIELD()

    // taskYIELD();           // Option 1 — minimal, usually enough

    // vTaskDelay(1);      // Option 2 — forces ~1 ms idle time per loop

     vTaskDelay(1);      // Option 3 — 2 ms, more generous for loop()

  }
}
// -------------------------------------------------------------------
// RTOS delays
// -------------------------------------------------------------------
void myDelayUs(int us) { vTaskDelay(us / portTICK_PERIOD_US); }
void myDelayMs(int ms) { vTaskDelay((ms * 1000) / portTICK_PERIOD_US); }
void myDelayMsUntil(TickType_t *previousWakeTime, int ms) { vTaskDelayUntil(previousWakeTime, (ms * 1000) / portTICK_PERIOD_US); }

// -------------------------------------------------------------------
// Setup
// -------------------------------------------------------------------
void setup() {
  SERIAL.begin(115200);
  delay(3000);
  while (!SERIAL);

  SERIAL.println("\n=== Tesla Model Y Speed + Accel - THREADED DEBUG w/ DUMMIES v1.1 ===");

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  SERIAL.print("Initializing CAN at 500 kbps... ");
  if (!CAN.begin(500E3)) {
    SERIAL.println("FAILED!");
    while (1) { delay(1000); SERIAL.println("Init failed"); }
  }

  SERIAL.println("SUCCESS! Starting CAN polling task.");

  pinMode(BRAKE_LIGHT_PIN, OUTPUT);  // For dummy brakelight

  vSetErrorLed(13, LOW);

  xTaskCreate(canPollingTask, "CAN Poll", 768, NULL, tskIDLE_PRIORITY + 1, NULL);  // Lowered priority for better balance

  SERIAL.println("Tasks created → starting FreeRTOS scheduler");

  vTaskStartScheduler();

  SERIAL.println("Scheduler failed!");
  while (1) { delay(1000); }
}

// -------------------------------------------------------------------
// Dummy functions to simulate your steps (~70 ms total)
// -------------------------------------------------------------------
void dummyDelay(unsigned long target_ms) {
  unsigned long start = millis();
  unsigned long end = start + target_ms;
  while (millis() < end) {
    // empty — just spin
  }
}
void simulateBNORead() {
  // Simulate ~5 ms IMU read (e.g., I2C transaction)
  dummyDelay(5);
  simulatedBNOAccel = -0.5f;  // Dummy value (change to test threshold)
}

void simulateGetCANAndComputeAccel(float DT) {
  // Simulate ~1 ms (global read + float math)
  dummyDelay(1);
  if (DT > 0.0f) {
    float deltaMPH = CAN_MPH - prevSpeed;
    float deltaMPS = deltaMPH * 0.44704f;
    float rawAccel = deltaMPS / DT;
    filteredAccel = EMA_ALPHA * rawAccel + (1.0f - EMA_ALPHA) * filteredAccel;
    CAN_Accel = filteredAccel;
    prevSpeed = CAN_MPH;
  }
}

void simulateThresholdAndTrigger() {
  // Simulate ~1 ms (if + digitalWrite)
  dummyDelay(1);
  if (CAN_Accel <= -0.7f) {
    digitalWrite(BRAKE_LIGHT_PIN, HIGH);
    brakeLightOn = true;
  } else {
    digitalWrite(BRAKE_LIGHT_PIN, LOW);
    brakeLightOn = false;
  }
}

void simulateSDLog() {
  // Simulate ~50 ms SD write (worst-case append/close)
  dummyDelay(50);
  // In real: open/write/close file
}

void simulateMiscOverhead() {
  // Simulate ~13 ms other stuff (prints, checks)
  dummyDelay(13);
}


unsigned long lastCycleStart = 0;
unsigned long lastPrint = 0;
unsigned long lastIdlePrint = 0;
unsigned long lastUpdateCheck = 0;

void loop() {
  unsigned long now = millis();

  // Only run full cycle (calc + print) every ~100 ms
  if (now - lastPrint >= 100) {
    float DT = (now - lastPrint) / 1000.0f;
    lastCycleStart = now;  // Optional: track for other uses

    // Your simulated or real steps here (commented dummies or actual code)
    simulateBNORead();
    simulateGetCANAndComputeAccel(DT);
    simulateThresholdAndTrigger();
    simulateSDLog();
    simulateMiscOverhead();

    // Print output
    SERIAL.print("Speed: "); SERIAL.print(CAN_MPH, 2);
    SERIAL.print(" CAN_Accel: "); SERIAL.print(CAN_Accel, 3);
    SERIAL.print(" BNO_Accel: "); SERIAL.print(simulatedBNOAccel, 3);
    SERIAL.print(" Brake On: "); SERIAL.print(brakeLightOn ? "YES" : "NO");
    SERIAL.print(" DT: "); SERIAL.print(DT, 3);
    SERIAL.println(" sec");

    lastPrint = now;
  }

  // Idle heartbeat every 3 sec (keep as-is)
  if (now - lastIdlePrint >= 3000) {
    SERIAL.print("Idle alive @ ");
    SERIAL.print(now / 1000);
    SERIAL.println(" sec");
    lastIdlePrint = now;
  }

  // No CAN update warning (keep as-is)
  if (now - lastUpdateCheck >= 5000) {
    if (CAN_MPH == 0.0f && prevSpeed == 0.0f) {
      SERIAL.println("No CAN update (no 0x257 seen yet)");
    } else if (now - lastPrint >= 5000) {
      SERIAL.println("No recent CAN activity");
    }
    lastUpdateCheck = now;
  }
}



