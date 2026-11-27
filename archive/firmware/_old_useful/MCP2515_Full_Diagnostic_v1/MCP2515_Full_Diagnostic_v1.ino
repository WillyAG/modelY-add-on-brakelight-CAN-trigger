/* ======================================================================
   MCP2515_Full_Diagnostic_v1
   ----------------------------------------------------------------------
   Purpose:
     - Full diagnostic suite using the hybrid MCP2515 layer
     - All tests wrapped in functions
     - setup() and loop() remain short and clean
   ====================================================================== */

#include <SPI.h>
#include <SD.h>
#include <mcp2515_can.h>

const int CAN_CS_PIN = 7;
const int SD_CS_PIN  = 2;

mcp2515_can CAN(CAN_CS_PIN);

/* ============================================================
   RAW SPI HELPERS
   ============================================================ */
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

/* ============================================================
   VERIFIED MODE SWITCHING
   ============================================================ */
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

/* ============================================================
   HYBRID CAN INITIALIZATION
   ============================================================ */
bool can_init_500k() {
    Serial.println("Initializing CAN...");

    if (CAN.begin(CAN_500KBPS) != CAN_OK) {
        Serial.println("CAN.begin FAILED");
        return false;
    }

    delay(10);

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

    if (!can_set_mode_verified(MODE_NORMAL)) {
        Serial.println("ERROR: Could not enter NORMAL mode");
        return false;
    }

    Serial.println("CAN init OK");
    return true;
}

/* ============================================================
   SEND / RECEIVE HELPERS
   ============================================================ */
bool can_send_std(unsigned long id, byte *data, byte len) {
    return (CAN.sendMsgBuf(id, 0, len, data) == CAN_OK);
}

bool can_try_receive_std(unsigned long &id, byte *buf, byte &len) {
    if (CAN.checkReceive() != CAN_MSGAVAIL)
        return false;

    CAN.readMsgBuf(&len, buf);
    id = CAN.getCanId();
    return true;
}

/* ============================================================
   TEST 1: SD CARD TEST
   ============================================================ */
void test_sd() {
    Serial.println("\n--- SD Card Test ---");

    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("SD init FAILED");
        return;
    }

    Serial.println("SD init OK");

    File f = SD.open("diag.txt", FILE_WRITE);
    if (f) {
        f.println("SD test OK");
        f.close();
        Serial.println("SD write OK");
    }

    f = SD.open("diag.txt");
    if (f) {
        Serial.println("SD readback:");
        while (f.available()) Serial.write(f.read());
        f.close();
    }
}

/* ============================================================
   TEST 2: HYBRID LOOPBACK TEST
   ============================================================ */
void test_loopback() {
    Serial.println("\n--- Loopback Test ---");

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

    Serial.println("Loopback PASSED");

    can_set_mode_verified(MODE_NORMAL);
}

/* ============================================================
   TEST 3: LISTEN-ONLY MODE
   ============================================================ */
void test_listen_only() {
    Serial.println("\n--- Listen-Only Mode Test ---");

    if (!can_set_mode_verified(MODE_LISTENONLY)) {
        Serial.println("ERROR: Could not enter LISTEN-ONLY mode");
        return;
    }

    Serial.println("Listen-only mode OK");

    can_set_mode_verified(MODE_NORMAL);
}

/* ============================================================
   TEST 4: BASIC TX TEST
   ============================================================ */
void test_tx_basic() {
    Serial.println("\n--- Basic TX Test ---");

    byte data[8] = {10,20,30,40,50,60,70,80};

    if (can_send_std(0x321, data, 8))
        Serial.println("TX buffer accepted frame");
    else
        Serial.println("TX buffer FAILED to accept frame");
}

/* ============================================================
   TEST 5: SPI STATUS LOOP (SHORT VERSION)
   ============================================================ */
void test_spi_status_loop() {
    Serial.println("\n--- SPI Status Loop (5 reads) ---");

    for (int i = 0; i < 5; i++) {
        digitalWrite(CAN_CS_PIN, LOW);
        SPI.transfer(0xA0);
        byte status = SPI.transfer(0x00);
        digitalWrite(CAN_CS_PIN, HIGH);

        Serial.print("Status: 0x");
        Serial.println(status, HEX);

        delay(200);
    }
}

/* ============================================================
   TEST 6: SPI COMPARE TEST (CAN vs SD)
   ============================================================ */
void test_spi_compare() {
    Serial.println("\n=== SPI Compare Test: CAN vs SD ===");

    for (int i = 0; i < 10; i++) {
        // CAN MISO
        digitalWrite(CAN_CS_PIN, LOW);
        SPI.transfer(0x03);
        SPI.transfer(0x0F);
        byte can_miso = SPI.transfer(0x00);
        digitalWrite(CAN_CS_PIN, HIGH);

        // SD MISO
        digitalWrite(SD_CS_PIN, LOW);
        byte sd_miso = SPI.transfer(0xFF);
        digitalWrite(SD_CS_PIN, HIGH);

        Serial.print("CAN MISO: 0x");
        Serial.println(can_miso, HEX);
        Serial.print("SD MISO: ");
        Serial.println(sd_miso);

        delay(150);
    }
}

// Tie down unused pins to ground to eliminate floating inputs
void tie_down_unused_pins() {
    // Analog pins
    pinMode(A0, OUTPUT); digitalWrite(A0, LOW);
    pinMode(A1, OUTPUT); digitalWrite(A1, LOW);
    pinMode(A2, OUTPUT); digitalWrite(A2, LOW);
    pinMode(A3, OUTPUT); digitalWrite(A3, LOW);
    pinMode(A4, OUTPUT); digitalWrite(A4, LOW);
    pinMode(A5, OUTPUT); digitalWrite(A5, LOW);

    // Digital pins (except D2 and D7 which are used for CS)
    pinMode(0, OUTPUT); digitalWrite(0, LOW);
    pinMode(1, OUTPUT); digitalWrite(1, LOW);
    pinMode(3, OUTPUT); digitalWrite(3, LOW);
    pinMode(4, OUTPUT); digitalWrite(4, LOW);
    pinMode(5, OUTPUT); digitalWrite(5, LOW);
    pinMode(9, OUTPUT); digitalWrite(9, LOW);
    pinMode(10, OUTPUT); digitalWrite(10, LOW);
    pinMode(11, OUTPUT); digitalWrite(11, LOW);
    pinMode(12, OUTPUT); digitalWrite(12, LOW);
    pinMode(13, OUTPUT); digitalWrite(13, LOW);

    // DO NOT TOUCH:
    // RESET, AREF, SWCLK, SWDIO, EN
}


/* ============================================================
   SETUP — SHORT AND CLEAN
   ============================================================ */
void setup() {
    Serial.begin(115200);
    while (!Serial) {}
    tie_down_unused_pins();

    SPI.begin();
    SPI.beginTransaction(SPISettings(125000, MSBFIRST, SPI_MODE0));

    test_sd();

    if (!can_init_500k()) {
        Serial.println("CAN init failed — halting");
        while (1);
    }

    test_loopback();
    test_listen_only();
    test_tx_basic();
    test_spi_status_loop();
    test_spi_compare();
}

/* ============================================================
   LOOP — EMPTY (all tests run in setup)
   ============================================================ */
void loop() {}
