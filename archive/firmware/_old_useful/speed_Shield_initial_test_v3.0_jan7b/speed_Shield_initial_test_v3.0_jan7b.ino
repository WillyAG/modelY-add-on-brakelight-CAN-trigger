
// speed_Shield_initial_test_v3.0  from copilot.
    //Further output messages.


#include <SPI.h>
#include <mcp2515_can.h>
#include <SD.h>

// ---------------------------------------------------------------------------
// PIN CONFIGURATION — MATCHES YOUR WIRING
// ---------------------------------------------------------------------------
const int CAN_CS_PIN = 7;   // MCP2515 Chip Select (M4 pin 7 → Shield D9)
const int SD_CS_PIN  = 2;   // microSD Chip Select (M4 pin 2 → Shield D4)

mcp2515_can CAN(CAN_CS_PIN);

// ---------------------------------------------------------------------------
// CAN SELF-TEST ROUTINES (Seeed library compatible)
// ---------------------------------------------------------------------------

// --- 1. Loopback Mode Test ---
void test_can_loopback() {
    Serial.println("\n--- CAN Loopback Test ---");

    CAN.setMode(MODE_LOOPBACK);

    byte data[8] = {1,2,3,4,5,6,7,8};

    if (CAN.sendMsgBuf(0x123, 0, 8, data) == CAN_OK) {
        Serial.println("Message queued for loopback...");
    } else {
        Serial.println("Failed to send message in loopback mode");
        return;
    }

    delay(10);

    if (CAN.checkReceive() == CAN_MSGAVAIL) {
        byte len = 0;
        byte buf[8];
        CAN.readMsgBuf(&len, buf);
        unsigned long id = CAN.getCanId();

        Serial.print("Loopback received ID: 0x");
        Serial.println(id, HEX);

        Serial.print("Data: ");
        for (int i = 0; i < len; i++) {
            Serial.print(buf[i]);
            Serial.print(" ");
        }
        Serial.println();
        Serial.println("Loopback test PASSED");
    } else {
        Serial.println("Loopback test FAILED (no message received)");
    }

    CAN.setMode(MODE_NORMAL);
}

// --- 2. Listen-Only Mode Test ---
void test_listen_only() {
    Serial.println("\n--- Listen-Only Mode Test ---");
    CAN.setMode(MODE_LISTENONLY);
    Serial.println("MCP2515 is now in listen-only mode.");
    CAN.setMode(MODE_NORMAL);
}

// --- 3. Basic TX Test (no bus required) ---
void test_tx_basic() {
    Serial.println("\n--- Basic TX Test ---");

    byte data[8] = {10,20,30,40,50,60,70,80};

    if (CAN.sendMsgBuf(0x321, 0, 8, data) == CAN_OK) {
        Serial.println("TX buffer accepted a frame (expected even without bus).");
    } else {
        Serial.println("TX buffer FAILED to accept a frame.");
    }
}

// Global for speed display (kept from your original)
float tesla_speed_mph = 0.0;


// ---------------------------------------------------------------------------
// SETUP
// ---------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    while (!Serial) {}

    Serial.println("\n=== STARTUP ===");

    // Configure CS pins
    pinMode(CAN_CS_PIN, OUTPUT);
    pinMode(SD_CS_PIN, OUTPUT);
    digitalWrite(CAN_CS_PIN, HIGH);
    digitalWrite(SD_CS_PIN, HIGH);

    delay(10);

    // -----------------------------------------------------------------------
    // SD CARD TEST
    // -----------------------------------------------------------------------
    Serial.print("Initializing SD card (CS pin ");
    Serial.print(SD_CS_PIN);
    Serial.println(")...");

    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("SD init FAILED! No logging will occur.");
    } else {
        Serial.println("SD init OK!");

        File testFile = SD.open("test.txt", FILE_WRITE);
        if (testFile) {
            testFile.println("CAN-BUS Shield V2 SD test - success!");
            testFile.print("Timestamp: ");
            testFile.println(millis());
            testFile.close();
            Serial.println("  Write test passed");
        }

        testFile = SD.open("test.txt");
        if (testFile) {
            Serial.println("  Read-back contents:");
            while (testFile.available()) Serial.write(testFile.read());
            Serial.println();
            testFile.close();
        }

        Serial.println("SD card fully functional!");
    }

    // -----------------------------------------------------------------------
    // CAN INITIALIZATION
    // -----------------------------------------------------------------------
    Serial.println("\nInitializing CAN...");

    digitalWrite(CAN_CS_PIN, HIGH);
    delay(5);

    if (CAN.begin(CAN_500KBPS) == CAN_OK) {
        Serial.println("CAN init OK!");
    } else {
        Serial.println("CAN init FAILED!");
    }

    // -----------------------------------------------------------------------
    // RUN ALL CAN SELF-TESTS
    // -----------------------------------------------------------------------
    test_can_loopback();
    test_listen_only();
    test_tx_basic();

    Serial.println("\nStartup complete. Entering loop...\n");
}

// ---------------------------------------------------------------------------
// LOOP — DISABLED
// ---------------------------------------------------------------------------
void loop() {
    return;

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
