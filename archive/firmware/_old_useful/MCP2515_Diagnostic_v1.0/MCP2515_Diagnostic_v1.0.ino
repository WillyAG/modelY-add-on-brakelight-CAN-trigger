/* ======================================================================
   MCP2515_loopback_diagnostic_v2
   ----------------------------------------------------------------------
   Purpose:
     - Use the Seeed mcp2515_can library as intended (CAN.begin)
     - Verify CANCTRL mode bits before/after MODE_LOOPBACK
     - Dump CNF1/2/3 after CAN.begin()
     - Run a loopback test only if LOOPBACK mode is confirmed
   ====================================================================== */

#include <SPI.h>
#include <mcp2515_can.h>
#include <SD.h>

const int CAN_CS_PIN = 7;   // MCP2515 CS
const int SD_CS_PIN  = 2;   // SD CS

mcp2515_can CAN(CAN_CS_PIN);

// ---------------------------------------------------------------------------
// Low-level MCP2515 register read via SPI (for diagnostics only)
// ---------------------------------------------------------------------------
byte mcp_read(byte addr) {
    digitalWrite(CAN_CS_PIN, LOW);
    SPI.transfer(0x03);        // READ
    SPI.transfer(addr);
    byte v = SPI.transfer(0x00);
    digitalWrite(CAN_CS_PIN, HIGH);
    return v;
}

// ---------------------------------------------------------------------------
// Simple loopback test that assumes MODE_LOOPBACK is already set
// ---------------------------------------------------------------------------
void loopback_test_core() {
    Serial.println("\n--- Loopback core test ---");

    byte data[8] = {1,2,3,4,5,6,7,8};

    if (CAN.sendMsgBuf(0x123, 0, 8, data) != CAN_OK) {
        Serial.println("ERROR: sendMsgBuf() failed (TX buffer rejected frame).");
        return;
    }

    delay(10);

    if (CAN.checkReceive() != CAN_MSGAVAIL) {
        Serial.println("ERROR: No frame received in loopback.");
        return;
    }

    byte len = 0;
    byte buf[8];
    CAN.readMsgBuf(&len, buf);
    unsigned long id = CAN.getCanId();

    Serial.print("Received ID: 0x");
    Serial.println(id, HEX);

    Serial.print("Data: ");
    for (int i = 0; i < len; i++) {
        Serial.print(buf[i]);
        Serial.print(" ");
    }
    Serial.println();

    Serial.println("Loopback core test PASSED.");
}

// ---------------------------------------------------------------------------
// SETUP
// ---------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    while (!Serial) {}

    Serial.println("\n=== STARTUP ===");

    pinMode(CAN_CS_PIN, OUTPUT);
    pinMode(SD_CS_PIN, OUTPUT);
    digitalWrite(CAN_CS_PIN, HIGH);
    digitalWrite(SD_CS_PIN, HIGH);

    // SPI init: slow, stable
    SPI.begin();
    SPI.beginTransaction(SPISettings(125000, MSBFIRST, SPI_MODE0));

    // --- SD quick check (just to confirm bus sharing is OK) ---
    Serial.print("Initializing SD (CS ");
    Serial.print(SD_CS_PIN);
    Serial.println(")...");
    if (SD.begin(SD_CS_PIN)) {
        Serial.println("SD OK.");
    } else {
        Serial.println("SD FAILED (but continuing with CAN tests).");
    }

    // --- CAN initialization via library ---
    Serial.println("\nInitializing CAN via CAN.begin(CAN_500KBPS)...");
    if (CAN.begin(CAN_500KBPS) == CAN_OK) {
        Serial.println("CAN.begin() returned CAN_OK.");
    } else {
        Serial.println("CAN.begin() FAILED.");
        return;
    }

    // Small delay to let oscillator/logic settle
    delay(10);

    // --- Dump CNF1/2/3 after CAN.begin() ---
    byte cnf1 = mcp_read(0x2A);
    byte cnf2 = mcp_read(0x29);
    byte cnf3 = mcp_read(0x28);

    Serial.println("\n--- CNF Registers after CAN.begin() ---");
    Serial.print("CNF1 (0x2A): 0x"); Serial.println(cnf1, HEX);
    Serial.print("CNF2 (0x29): 0x"); Serial.println(cnf2, HEX);
    Serial.print("CNF3 (0x28): 0x"); Serial.println(cnf3, HEX);

    // --- Check CANCTRL before loopback ---
    byte canctrl_before = mcp_read(0x0F);
    Serial.println("\n--- CANCTRL Mode Check ---");
    Serial.print("CANCTRL before MODE_LOOPBACK: 0x");
    Serial.println(canctrl_before, HEX);

    // Request loopback via library
    CAN.setMode(MODE_LOOPBACK);
    delay(10);

    byte canctrl_after = mcp_read(0x0F);
    Serial.print("CANCTRL after MODE_LOOPBACK:  0x");
    Serial.println(canctrl_after, HEX);

    byte reqop_before = (canctrl_before & 0xE0) >> 5;
    byte reqop_after  = (canctrl_after  & 0xE0) >> 5;

    Serial.print("REQOP before: 0b"); Serial.println(reqop_before, BIN);
    Serial.print("REQOP after:  0b"); Serial.println(reqop_after, BIN);

    if (reqop_after != 0b010) {
        Serial.println("\nERROR: MCP2515 did NOT enter loopback mode (REQOP != 0b010).");
        Serial.println("Loopback core test will NOT run.");
        return;
    }

    Serial.println("\nMCP2515 is confirmed in LOOPBACK mode.");
    loopback_test_core();
}

void loop() {}
