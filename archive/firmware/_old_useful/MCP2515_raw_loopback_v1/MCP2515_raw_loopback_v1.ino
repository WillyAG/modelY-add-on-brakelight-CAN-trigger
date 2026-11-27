/* ======================================================================
   MCP2515_raw_loopback_v1
   ----------------------------------------------------------------------
   Purpose:
     - Bring up MCP2515 using only SPI, no library
     - Configure 500 kbps bit timing
     - Enter loopback mode
     - Transmit a frame and receive it back
   ====================================================================== */

#include <SPI.h>

const int CAN_CS_PIN = 7;

// MCP2515 SPI commands
const byte CMD_RESET    = 0xC0;
const byte CMD_READ     = 0x03;
const byte CMD_WRITE    = 0x02;
const byte CMD_RTS_TXB0 = 0x81;

// Low-level helpers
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
    delay(10);
}

void setup() {
    Serial.begin(115200);
    while (!Serial) {}

    pinMode(CAN_CS_PIN, OUTPUT);
    digitalWrite(CAN_CS_PIN, HIGH);

    SPI.begin();
    //    SPI.beginTransaction(SPISettings(125000, MSBFIRST, SPI_MODE0));

    SPI.beginTransaction(SPISettings(20000, MSBFIRST, SPI_MODE0));
    // or even 20000 if you want to be brutal


    Serial.println("\n=== MCP2515 Raw Loopback Test ===");

    // 1. Reset MCP2515
    mcp_reset();
    Serial.println("MCP2515 reset.");

    // 2. Confirm CONFIG mode after reset (REQOP = 100)
    byte canstat = mcp_read(0x0E);
    Serial.print("CANSTAT after reset: 0x");
    Serial.println(canstat, HEX);
    byte reqop = (canstat & 0xE0) >> 5;
    Serial.print("REQOP after reset: 0b");
    Serial.println(reqop, BIN);

    if (reqop != 0b100) {
        Serial.println("ERROR: Not in CONFIG mode after reset.");
        return;
    }

    // 3. Write bit timing for 500 kbps @ 16MHz (one common config)
    // These values may vary by datasheet/guide; this is a standard set:
    // CNF1: SJW=1, BRP=1  => 0x00
    // CNF2: BTLMODE=1, PHSEG1=3, PRSEG=2  => 0x90
    // CNF3: PHSEG2=3  => 0x02 (or 0x05/0x86 variants)
    mcp_write(0x2A, 0x00);  // CNF1
    mcp_write(0x29, 0x90);  // CNF2
    mcp_write(0x28, 0x02);  // CNF3

    byte cnf1 = mcp_read(0x2A);
    byte cnf2 = mcp_read(0x29);
    byte cnf3 = mcp_read(0x28);

    Serial.println("\nCNF after manual write:");
    Serial.print("CNF1: 0x"); Serial.println(cnf1, HEX);
    Serial.print("CNF2: 0x"); Serial.println(cnf2, HEX);
    Serial.print("CNF3: 0x"); Serial.println(cnf3, HEX);

    if (cnf1 != 0x00 || cnf2 != 0x90 || cnf3 != 0x02) {
        Serial.println("ERROR: CNF registers did not take expected values.");
        return;
    }

    // 4. Configure RXB0 to accept all valid messages
    mcp_write(0x60, 0x60);  // RXB0CTRL: RXM1:RXM0 = 11 (receive any), BUKT=1

    // 5. Enter loopback mode (REQOP=010) via CANCTRL (0x0F)
    // CANCTRL: REQOP[7:5] = 010, CLKPRE=00, CLKDIS=0 => 0x40
    mcp_write(0x0F, 0x40);
    delay(5);

    byte canctrl = mcp_read(0x0F);
    Serial.print("\nCANCTRL after loopback request: 0x");
    Serial.println(canctrl, HEX);
    reqop = (canctrl & 0xE0) >> 5;
    Serial.print("REQOP now: 0b");
    Serial.println(reqop, BIN);

    if (reqop != 0b010) {
        Serial.println("ERROR: Did not enter LOOPBACK mode.");
        return;
    }

    Serial.println("LOOPBACK mode confirmed.");

    // 6. Load TXB0 with a standard ID = 0x123 and 8 data bytes
    // Standard ID 0x123 → SIDH/SIDL: [10:3] / [2:0]
    uint16_t sid = 0x123;
    byte sidh = (sid >> 3) & 0xFF;
    byte sidl = (sid & 0x07) << 5;

    // TXB0SIDH (0x31), TXB0SIDL (0x32)
    mcp_write(0x31, sidh);
    mcp_write(0x32, sidl);

    // TXB0DLC (0x35): 8 data bytes, standard frame
    mcp_write(0x35, 8);

    // TXB0D0..D7 (0x36..0x3D)
    byte data[8] = {1,2,3,4,5,6,7,8};
    for (int i = 0; i < 8; i++) {
        mcp_write(0x36 + i, data[i]);
    }

    // 7. Request to send TXB0
    digitalWrite(CAN_CS_PIN, LOW);
    SPI.transfer(CMD_RTS_TXB0);
    digitalWrite(CAN_CS_PIN, HIGH);

    delay(10);

    // 8. Read RXB0 to see if frame arrived (loopback)
    byte rxb0ctrl = mcp_read(0x60);
    Serial.print("RXB0CTRL: 0x"); Serial.println(rxb0ctrl, HEX);

    // Check RX0IF in CANINTF (0x2C), bit 0
    byte canintf = mcp_read(0x2C);
    Serial.print("CANINTF: 0x"); Serial.println(canintf, HEX);

    if (!(canintf & 0x01)) {
        Serial.println("ERROR: RX0IF not set, no frame received in RXB0.");
        return;
    }

    // Read ID back from RXB0SIDH/SIDL (0x61, 0x62)
    byte rx_sidh = mcp_read(0x61);
    byte rx_sidl = mcp_read(0x62);
    uint16_t rx_sid = ((uint16_t)rx_sidh << 3) | (rx_sidl >> 5);

    byte rx_dlc = mcp_read(0x65);
    byte rx_buf[8];
    for (int i = 0; i < rx_dlc; i++) {
        rx_buf[i] = mcp_read(0x66 + i);
    }

    Serial.print("\nReceived ID: 0x");
    Serial.println(rx_sid, HEX);
    Serial.print("DLC: ");
    Serial.println(rx_dlc);
    Serial.print("Data: ");
    for (int i = 0; i < rx_dlc; i++) {
        Serial.print(rx_buf[i]);
        Serial.print(" ");
    }
    Serial.println();
    Serial.println("\nRAW LOOPBACK TEST PASSED.");
}

void loop() {}
