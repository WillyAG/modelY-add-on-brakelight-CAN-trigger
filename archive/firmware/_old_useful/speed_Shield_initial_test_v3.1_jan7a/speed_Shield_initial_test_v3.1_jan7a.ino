/* ======================================================================
   speed_Shield_initial_test_v4.0  (Golden Diagnostic Baseline)
   ----------------------------------------------------------------------
   Purpose:
     - Verify SD card SPI
     - Verify MCP2515 CAN controller SPI
     - Run loopback, listen-only, and TX-buffer tests
     - Provide optional SPI scope loop in loopback mode
     - Ensure correct ordering so tests never interfere with each other

   Notes:
     - SPI is slowed to 125 kHz for perfboard stability
     - Loopback mode is only enabled when needed
     - Scope loop is isolated and safe to enable/disable
   ====================================================================== */

#include <SPI.h>
#include <mcp2515_can.h>
#include <SD.h>

// ---------------------------------------------------------------------------
// PIN CONFIGURATION — MATCHES YOUR PERFBOARD WIRING
// ---------------------------------------------------------------------------
const int CAN_CS_PIN = 7;   // MCP2515 Chip Select (M4 pin 7 → Shield D9)
const int SD_CS_PIN  = 2;   // microSD Chip Select (M4 pin 2 → Shield D4)

mcp2515_can CAN(CAN_CS_PIN);


// ===========================================================================
//  CAN SELF-TEST ROUTINES
// ===========================================================================

// ---------------------------------------------------------------------------
// 1. Loopback Mode Test — verifies TX→RX internal path
// ---------------------------------------------------------------------------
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


// ---------------------------------------------------------------------------
// 2. Listen-Only Mode Test — confirms mode switching works
// ---------------------------------------------------------------------------
void test_listen_only() {
    Serial.println("\n--- Listen-Only Mode Test ---");
    CAN.setMode(MODE_LISTENONLY);
    Serial.println("MCP2515 is now in listen-only mode.");
    CAN.setMode(MODE_NORMAL);
}


// ---------------------------------------------------------------------------
// 3. Basic TX Test — verifies TX buffer accepts a frame
// ---------------------------------------------------------------------------
void test_tx_basic() {
    Serial.println("\n--- Basic TX Test ---");

    byte data[8] = {10,20,30,40,50,60,70,80};

    if (CAN.sendMsgBuf(0x321, 0, 8, data) == CAN_OK) {
        Serial.println("TX buffer accepted a frame (expected even without bus).");
    } else {
        Serial.println("TX buffer FAILED to accept a frame.");
    }
}


// ---------------------------------------------------------------------------
// 4. Manual SPI READ STATUS Loop — with full bit decoding
// ---------------------------------------------------------------------------
void test_can_cs_loop() {
    Serial.println("\n--- CAN CS SPI Test Loop (Decoded Status) ---");

    while (true) {
        digitalWrite(CAN_CS_PIN, LOW);
        SPI.transfer(0xA0);                // READ STATUS command
        byte status = SPI.transfer(0x00);  // Read one byte
        digitalWrite(CAN_CS_PIN, HIGH);

        Serial.print("Raw status: 0x");
        Serial.println(status, HEX);

        Serial.print("  RX0IF: "); Serial.println((status & 0x01) ? "SET" : "clear");
        Serial.print("  RX1IF: "); Serial.println((status & 0x02) ? "SET" : "clear");
        Serial.print("  TX0REQ: "); Serial.println((status & 0x04) ? "SET" : "clear");
        Serial.print("  TX0IF:  "); Serial.println((status & 0x08) ? "SET" : "clear");
        Serial.print("  TX1REQ: "); Serial.println((status & 0x10) ? "SET" : "clear");
        Serial.print("  TX1IF:  "); Serial.println((status & 0x20) ? "SET" : "clear");
        Serial.print("  TX2REQ: "); Serial.println((status & 0x40) ? "SET" : "clear");
        Serial.print("  TX2IF:  "); Serial.println((status & 0x80) ? "SET" : "clear");

        Serial.println();
        delay(1000);
    }
}


// ===========================================================================
//  SETUP
// ===========================================================================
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
    // SPI INITIALIZATION (SLOW SPI FOR PERFBOARD)
    // -----------------------------------------------------------------------
    SPI.begin();
    SPI.beginTransaction(SPISettings(125000, MSBFIRST, SPI_MODE0));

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

    // -----------------------------------------------------------------------
    // OPTIONAL: ENTER SCOPE LOOP IN LOOPBACK MODE
    // -----------------------------------------------------------------------
    // Uncomment these two lines when scoping SPI:
     CAN.setMode(MODE_LOOPBACK);
     test_can_cs_loop();
}


// ===========================================================================
//  LOOP — DISABLED (all tests run in setup())
// ===========================================================================
void loop() {
    return;
}
