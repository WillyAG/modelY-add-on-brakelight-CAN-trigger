/* ======================================================================
   MCP2515_SPI_Scope_Test_v1
   ----------------------------------------------------------------------
   Purpose:
     - Minimal MCP2515 + SPI test for perfboard debugging
     - No SD, no CAN library
     - Repeated CNF writes + readback
     - Good for probing CS, SCK, MOSI, MISO with oscilloscope
   ====================================================================== */

#include <SPI.h>

const int CAN_CS_PIN = 7;

// MCP2515 SPI commands
const byte CMD_RESET = 0xC0;
const byte CMD_READ  = 0x03;
const byte CMD_WRITE = 0x02;

// --- Low-level helpers ---
byte mcp_read(byte addr) {
    digitalWrite(CAN_CS_PIN, LOW);
    SPI.transfer(CMD_READ);
    SPI.transfer(addr);
    byte v = SPI.transfer(0x00);
    digitalWrite(CAN_CS_PIN, HIGH);
    return v;
}

void mcp_write(byte addr, byte val) {
    digitalWrite(CAN_CS_PIN, LOW);
    SPI.transfer(CMD_WRITE);
    SPI.transfer(addr);
    SPI.transfer(val);
    digitalWrite(CAN_CS_PIN, HIGH);
}

void mcp_reset() {
    digitalWrite(CAN_CS_PIN, LOW);
    SPI.transfer(CMD_RESET);
    digitalWrite(CAN_CS_PIN, HIGH);
    delay(5);
}

// One test cycle: reset, write CNF, read back
void mcp_test_cycle() {
    Serial.println("\n--- MCP2515 Test Cycle ---");

    // Reset MCP2515 (visible CS + MOSI + SCK on scope)
    mcp_reset();

    // Write CNF1/2/3 (visible SPI traffic)
    mcp_write(0x2A, 0x00);  // CNF1
    mcp_write(0x29, 0x90);  // CNF2
    mcp_write(0x28, 0x02);  // CNF3

    // Read back CNF1/2/3 (more SPI activity)
    byte cnf1 = mcp_read(0x2A);
    byte cnf2 = mcp_read(0x29);
    byte cnf3 = mcp_read(0x28);

    Serial.print("CNF1: 0x"); Serial.println(cnf1, HEX);
    Serial.print("CNF2: 0x"); Serial.println(cnf2, HEX);
    Serial.print("CNF3: 0x"); Serial.println(cnf3, HEX);

    if (cnf1 == 0x00 && cnf2 == 0x00 && cnf3 == 0x00) {
        Serial.println("RESULT: CNF writes FAILED (all zero).");
    } else {
        Serial.println("RESULT: CNF writes OK (non-zero).");
    }
}

void setup() {
    Serial.begin(115200);
    while (!Serial) {}

    pinMode(CAN_CS_PIN, OUTPUT);
    digitalWrite(CAN_CS_PIN, HIGH);

    SPI.begin();
    //SPI.beginTransaction(SPISettings(125000, MSBFIRST, SPI_MODE0));
    SPI.beginTransaction(SPISettings(20000, MSBFIRST, SPI_MODE0));

    Serial.println("MCP2515 SPI Scope Test starting...");
}

void loop() {
    mcp_test_cycle();   // generates a SPI burst you can see on the scope
    delay(5);         // 2 Hz repetition (easy to trigger on)
}
