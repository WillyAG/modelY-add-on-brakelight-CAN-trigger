/* ======================================================================
   MCP2515_Oscillator_Test_v1.0
   ----------------------------------------------------------------------
   Purpose:
     - Verify MCP2515 oscillator is running
     - Verify CANSTAT mode bits respond to mode writes
     - Verify TEC/REC counters increment (requires oscillator)
     - Does NOT use CAN.begin()
     - Talks directly to MCP2515 via SPI
   ====================================================================== */

#include <SPI.h>

const int CAN_CS_PIN = 7;

// Low-level register read
byte mcp_read(byte addr) {
    digitalWrite(CAN_CS_PIN, LOW);
    SPI.transfer(0x03);        // READ
    SPI.transfer(addr);
    byte v = SPI.transfer(0x00);
    digitalWrite(CAN_CS_PIN, HIGH);
    return v;
}

// Low-level register write
void mcp_write(byte addr, byte val) {
    digitalWrite(CAN_CS_PIN, LOW);
    SPI.transfer(0x02);        // WRITE
    SPI.transfer(addr);
    SPI.transfer(val);
    digitalWrite(CAN_CS_PIN, HIGH);
}

// Reset MCP2515
void mcp_reset() {
    digitalWrite(CAN_CS_PIN, LOW);
    SPI.transfer(0xC0);        // RESET
    digitalWrite(CAN_CS_PIN, HIGH);
    delay(10);
}

void setup() {
    Serial.begin(115200);
    while (!Serial) {}

    pinMode(CAN_CS_PIN, OUTPUT);
    digitalWrite(CAN_CS_PIN, HIGH);

    SPI.begin();
    SPI.beginTransaction(SPISettings(125000, MSBFIRST, SPI_MODE0));

    Serial.println("\n=== MCP2515 Oscillator Test ===");

    // 1. Reset chip
    mcp_reset();
    Serial.println("MCP2515 reset.");

    // 2. Read CANSTAT immediately after reset
    byte canstat1 = mcp_read(0x0E);
    Serial.print("CANSTAT after reset: 0x");
    Serial.println(canstat1, HEX);

    // 3. Try to enter CONFIG mode
    Serial.println("Requesting CONFIG mode...");
    mcp_write(0x0F, 0x80);   // REQOP = 100 (CONFIG)
    delay(5);

    byte canstat2 = mcp_read(0x0E);
    Serial.print("CANSTAT after CONFIG request: 0x");
    Serial.println(canstat2, HEX);

    byte reqop = (canstat2 & 0xE0) >> 5;
    Serial.print("REQOP bits: 0b");
    Serial.println(reqop, BIN);

    if (reqop != 0b100) {
        Serial.println("ERROR: MCP2515 did NOT enter CONFIG mode.");
        Serial.println("Oscillator may NOT be running.");
    } else {
        Serial.println("CONFIG mode OK → oscillator likely running.");
    }

    // 4. Read TEC/REC counters
    byte tec1 = mcp_read(0x1C);
    byte rec1 = mcp_read(0x1D);

    delay(50);

    byte tec2 = mcp_read(0x1C);
    byte rec2 = mcp_read(0x1D);

    Serial.print("TEC before/after: ");
    Serial.print(tec1);
    Serial.print(" / ");
    Serial.println(tec2);

    Serial.print("REC before/after: ");
    Serial.print(rec1);
    Serial.print(" / ");
    Serial.println(rec2);

    if (tec1 != tec2 || rec1 != rec2) {
        Serial.println("TEC/REC changed → oscillator IS running.");
    } else {
        Serial.println("TEC/REC unchanged → oscillator may NOT be running.");
    }

    Serial.println("\nOscillator test complete.");
}

void loop() {}
