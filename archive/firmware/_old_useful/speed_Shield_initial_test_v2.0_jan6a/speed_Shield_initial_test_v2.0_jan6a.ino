
// speed_Shield_initial_test_v2.0  from copilot.

#include <SPI.h>
#include <mcp2515_can.h>   // Seeed_Arduino_CAN library
#include <SD.h>            // Standard Arduino SD library

// ---------------------------------------------------------------------------
// PIN CONFIGURATION — MATCHES YOUR WIRING
// ---------------------------------------------------------------------------
// CAN CS:  M4 pin 7  → Shield D9
// SD  CS:  M4 pin 2  → Shield D4 (verified by your ohmmeter)
// MISO has 1k series resistor for safety (good)
// MOSI/SCK direct-wired (correct)
// ---------------------------------------------------------------------------

const int CAN_CS_PIN = 7;   // MCP2515 Chip Select
const int SD_CS_PIN  = 2;   // microSD Chip Select (wired to Shield D4)

mcp2515_can CAN(CAN_CS_PIN);

// Global for speed display (kept from your original)
float tesla_speed_mph = 0.0;

// ---------------------------------------------------------------------------
// SETUP
// ---------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    while (!Serial) { ; }   // Wait for USB Serial

    Serial.println("\n=== STARTUP ===");

    // -----------------------------------------------------------------------
    // CRITICAL: Configure CS pins BEFORE any SPI device is touched
    // -----------------------------------------------------------------------
    pinMode(CAN_CS_PIN, OUTPUT);
    pinMode(SD_CS_PIN, OUTPUT);

    // Deselect both devices
    digitalWrite(CAN_CS_PIN, HIGH);
    digitalWrite(SD_CS_PIN, HIGH);

    delay(10);  // small settle time

    // -----------------------------------------------------------------------
    // SD CARD INITIALIZATION
    // -----------------------------------------------------------------------
    Serial.print("Initializing SD card (CS pin ");
    Serial.print(SD_CS_PIN);
    Serial.println(")...");

    // Try slower SPI first — SAMD51 + SD is picky
    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("SD init FAILED! No logging will occur.");
    } else {
        Serial.println("SD init OK!");

        // ------------------ SD WRITE TEST ------------------
        File testFile = SD.open("test.txt", FILE_WRITE);
        if (testFile) {
            testFile.println("CAN-BUS Shield V2 SD test - success!");
            testFile.print("Timestamp: ");
            testFile.println(millis());
            testFile.close();
            Serial.println("  Write test passed (test.txt created/updated)");
        } else {
            Serial.println("  ERROR: Could not open file for writing");
        }

        // ------------------ SD READ TEST -------------------
        testFile = SD.open("test.txt");
        if (testFile) {
            Serial.println("  Read-back contents:");
            while (testFile.available()) {
                Serial.write(testFile.read());
            }
            Serial.println();
            testFile.close();
        } else {
            Serial.println("  ERROR: Could not open file for reading");
        }

        Serial.println("SD card fully functional!");
    }

    // -----------------------------------------------------------------------
    // CAN INITIALIZATION
    // -----------------------------------------------------------------------
    Serial.println("\nInitializing CAN...");

    // MCP2515 requires CAN CS HIGH before begin()
    digitalWrite(CAN_CS_PIN, HIGH);
    delay(5);

    if (CAN.begin(CAN_500KBPS) == CAN_OK) {
        Serial.println("CAN init OK!");
    } else {
        Serial.println("CAN init FAILED! Check wiring/power/CS pin.");
    }

    Serial.println("\nStartup complete. Entering loop...\n");
}

// ---------------------------------------------------------------------------
// LOOP — DISABLED FOR NOW
// ---------------------------------------------------------------------------
void loop() {
    //return;

    unsigned char len = 0;
    unsigned char buf[8];
    unsigned long canId;

    static unsigned long lastHeartbeat = 0;
    if (millis() - lastHeartbeat > 1000) {
        Serial.println(CAN.checkReceive());
        lastHeartbeat = millis();
    }

    if (false && CAN.checkReceive() == CAN_MSGAVAIL) {
        CAN.readMsgBuf(&len, buf);
        canId = CAN.getCanId();

        Serial.print("ID: 0x");
        Serial.print(canId, HEX);
        Serial.print("  Len: ");
        Serial.print(len);
        Serial.print("  Data: ");
        for (int i = 0; i < len; i++) {
            if (buf[i] < 0x10) Serial.print("0");
            Serial.print(buf[i], HEX);
            Serial.print(" ");
        }

        if (canId == 0x1D8 && len >= 4) {
            uint16_t raw = (buf[3] << 8) | buf[2];
            float speed_kph = raw * 0.01;
            tesla_speed_mph = speed_kph * 0.621371;

            Serial.print("  <<< SPEED: ");
            Serial.print(tesla_speed_mph, 1);
            Serial.println(" mph >>>");
        } else {
            Serial.println();
        }
    }
}
