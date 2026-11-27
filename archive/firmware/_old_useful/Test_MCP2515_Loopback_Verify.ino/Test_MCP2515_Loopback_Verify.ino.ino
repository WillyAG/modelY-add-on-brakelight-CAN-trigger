/* ======================================================================
   MCP2515 Loopback Mode Verification Test  (with slow SPI)
   ---------------------------------------------------------------
   Adds:
     - SPI.begin()
     - SPI.beginTransaction(SPISettings(125000, MSBFIRST, SPI_MODE0))

   Purpose:
     - Verify MCP2515 SPI read/write reliability
     - Confirm loopback mode entry
     - Compare breadboard vs perfboard behavior
   ====================================================================== */

#include <SPI.h>
#include <mcp2515_can.h>
#include <SD.h>

const int CAN_CS_PIN = 7;   // Shield D9
const int SD_CS_PIN  = 2;   // Shield D4

mcp2515_can CAN(CAN_CS_PIN);

// ---------------------------------------------------------------------------
// RAW MCP2515 REGISTER READ
// ---------------------------------------------------------------------------
byte mcp2515_read_reg(byte addr) {
    digitalWrite(CAN_CS_PIN, LOW);
    SPI.transfer(0x03);        // READ command
    SPI.transfer(addr);        // register address
    byte val = SPI.transfer(0x00);
    digitalWrite(CAN_CS_PIN, HIGH);
    return val;
}

// ---------------------------------------------------------------------------
// SETUP
// ---------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    while (!Serial) {}

    Serial.println("\n=== MCP2515 Loopback Mode Verification Test (Slow SPI) ===");

    // Configure CS pins
    pinMode(CAN_CS_PIN, OUTPUT);
    pinMode(SD_CS_PIN, OUTPUT);
    digitalWrite(CAN_CS_PIN, HIGH);
    digitalWrite(SD_CS_PIN, HIGH);

    // -----------------------------------------------------------------------
    // SPI INITIALIZATION (ADDED)
    // -----------------------------------------------------------------------
    SPI.begin();   // start SPI hardware

    // Slow SPI for stability on perfboard
    //SPI.beginTransaction(SPISettings(125000, MSBFIRST, SPI_MODE0));
    SPI.beginTransaction(SPISettings(62500, MSBFIRST, SPI_MODE0));

    delay(10);

    // -----------------------------------------------------------------------
    // SD CARD TEST
    // -----------------------------------------------------------------------
    Serial.print("Initializing SD card (CS pin ");
    Serial.print(SD_CS_PIN);
    Serial.println(")...");

    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("SD init FAILED!");
    } else {
        Serial.println("SD init OK!");

        File testFile = SD.open("test.txt", FILE_WRITE);
        if (testFile) {
            testFile.println("SD test OK");
            testFile.close();
        }
        Serial.println("SD card functional.");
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
    // RAW REGISTER READS BEFORE LOOPBACK
    // -----------------------------------------------------------------------
    Serial.println("\n--- MCP2515 Register Dump (Before Loopback) ---");

    byte canctrl_before = mcp2515_read_reg(0x0F);
    byte cnf1_before    = mcp2515_read_reg(0x2A);
    byte cnf2_before    = mcp2515_read_reg(0x29);
    byte cnf3_before    = mcp2515_read_reg(0x28);

    Serial.print("CANCTRL (0x0F): 0x"); Serial.println(canctrl_before, HEX);
    Serial.print("CNF1    (0x2A): 0x"); Serial.println(cnf1_before, HEX);
    Serial.print("CNF2    (0x29): 0x"); Serial.println(cnf2_before, HEX);
    Serial.print("CNF3    (0x28): 0x"); Serial.println(cnf3_before, HEX);

    // -----------------------------------------------------------------------
    // LOOPBACK MODE VERIFICATION
    // -----------------------------------------------------------------------
    Serial.println("\n--- Loopback Mode Verification ---");

    CAN.setMode(MODE_LOOPBACK);
    delay(10);

    byte canctrl_after = mcp2515_read_reg(0x0F);

    Serial.print("CANCTRL after MODE_LOOPBACK: 0x");
    Serial.println(canctrl_after, HEX);

    Serial.println("\nInterpretation:");
    Serial.println("  Bits 5:3 = 0b010 → Loopback mode entered.");
    Serial.println("  0x00 or 0x80 → Mode change failed (SPI issue).");

    // -----------------------------------------------------------------------
    // MISO SCOPE LOOP
    // -----------------------------------------------------------------------
    Serial.println("\n--- MISO Scope Test Loop ---");
}

void loop() {
    byte val = mcp2515_read_reg(0x0F);
    Serial.print("MISO read: 0x");
    Serial.println(val, HEX);
    delay(100);
}
