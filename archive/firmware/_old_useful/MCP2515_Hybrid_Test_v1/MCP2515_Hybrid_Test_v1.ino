/* ======================================================================
   MCP2515_Hybrid_Test_v1
   ----------------------------------------------------------------------
   Purpose:
     - Provide a clean, simple test harness
     - Keep setup() and loop() short
     - Put all logic into reusable functions
     - Use hybrid approach: library + raw SPI verification
   ====================================================================== */

#include <SPI.h>
#include <mcp2515_can.h>

const int CAN_CS_PIN = 7;
mcp2515_can CAN(CAN_CS_PIN);

// ---------------------------------------------------------------------------
// RAW SPI HELPERS
// ---------------------------------------------------------------------------
byte mcp_read(byte addr) {
    digitalWrite(CAN_CS_PIN, LOW);
    SPI.transfer(0x03);
    SPI.transfer(addr);
    byte v = SPI.transfer(0x00);
    digitalWrite(CAN_CS_PIN, HIGH);
    return v;
}

void mcp_write(byte addr, byte val) {
    digitalWrite(CAN_CS_PIN, LOW);
    SPI.transfer(0x02);
    SPI.transfer(addr);
    SPI.transfer(val);
    digitalWrite(CAN_CS_PIN, HIGH);
}

// ---------------------------------------------------------------------------
// VERIFIED MODE SWITCHING
// ---------------------------------------------------------------------------
bool can_set_mode_verified(byte mode) {
    CAN.setMode(mode);
    delay(5);

    byte canctrl = mcp_read(0x0F);
    byte reqop = (canctrl & 0xE0) >> 5;

    byte want = 0;
    if (mode == MODE_NORMAL)     want = 0b000;
    if (mode == MODE_LOOPBACK)   want = 0b010;
    if (mode == MODE_LISTENONLY) want = 0b011;
    if (mode == MODE_CONFIG)     want = 0b100;

    return (reqop == want);
}

// ---------------------------------------------------------------------------
// HYBRID INITIALIZATION (500 kbps)
// ---------------------------------------------------------------------------
bool can_init_500k() {
    Serial.println("Initializing CAN...");

    if (CAN.begin(CAN_500KBPS) != CAN_OK) {
        Serial.println("CAN.begin FAILED");
        return false;
    }

    delay(10);

    // Verify CNF registers actually changed
    byte cnf1 = mcp_read(0x2A);
    byte cnf2 = mcp_read(0x29);
    byte cnf3 = mcp_read(0x28);

    Serial.print("CNF1: 0x"); Serial.println(cnf1, HEX);
    Serial.print("CNF2: 0x"); Serial.println(cnf2, HEX);
    Serial.print("CNF3: 0x"); Serial.println(cnf3, HEX);

    if (cnf1 == 0x00 && cnf2 == 0x00 && cnf3 == 0x00) {
        Serial.println("ERROR: CNF registers not written");
        return false;
    }

    // Verify NORMAL mode
    if (!can_set_mode_verified(MODE_NORMAL)) {
        Serial.println("ERROR: Could not enter NORMAL mode");
        return false;
    }

    Serial.println("CAN init OK");
    return true;
}

// ---------------------------------------------------------------------------
// SEND FRAME (library is fine here)
// ---------------------------------------------------------------------------
bool can_send_std(unsigned long id, byte *data, byte len) {
    return (CAN.sendMsgBuf(id, 0, len, data) == CAN_OK);
}

// ---------------------------------------------------------------------------
// RECEIVE FRAME (library is fine here)
// ---------------------------------------------------------------------------
bool can_try_receive_std(unsigned long &id, byte *buf, byte &len) {
    if (CAN.checkReceive() != CAN_MSGAVAIL)
        return false;

    CAN.readMsgBuf(&len, buf);
    id = CAN.getCanId();
    return true;
}

// ---------------------------------------------------------------------------
// OPTIONAL: LOOPBACK TEST USING HYBRID INIT
// ---------------------------------------------------------------------------
void can_loopback_test() {
    Serial.println("\n--- Hybrid Loopback Test ---");

    if (!can_set_mode_verified(MODE_LOOPBACK)) {
        Serial.println("ERROR: Could not enter LOOPBACK mode");
        return;
    }

    byte data[8] = {1,2,3,4,5,6,7,8};

    if (!can_send_std(0x123, data, 8)) {
        Serial.println("ERROR: sendMsgBuf failed");
        return;
    }

    delay(10);

    unsigned long id;
    byte buf[8];
    byte len;

    if (!can_try_receive_std(id, buf, len)) {
        Serial.println("ERROR: No frame received in loopback");
        return;
    }

    Serial.print("Received ID: 0x");
    Serial.println(id, HEX);

    Serial.print("Data: ");
    for (int i = 0; i < len; i++) {
        Serial.print(buf[i]);
        Serial.print(" ");
    }
    Serial.println();

    Serial.println("Hybrid loopback PASSED");

    // Return to normal mode
    can_set_mode_verified(MODE_NORMAL);
}

// ---------------------------------------------------------------------------
// SETUP — SHORT AND CLEAN
// ---------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    while (!Serial) {}

    SPI.begin();
    SPI.beginTransaction(SPISettings(125000, MSBFIRST, SPI_MODE0));

    if (!can_init_500k()) {
        Serial.println("CAN init failed — halting");
        while (1);
    }

    can_loopback_test();
}

// ---------------------------------------------------------------------------
// LOOP — SHORT AND CLEAN
// ---------------------------------------------------------------------------
void loop() {
    unsigned long id;
    byte buf[8];
    byte len;

    if (can_try_receive_std(id, buf, len)) {
        Serial.print("RX ID: 0x");
        Serial.println(id, HEX);
    }

    delay(100);
}
