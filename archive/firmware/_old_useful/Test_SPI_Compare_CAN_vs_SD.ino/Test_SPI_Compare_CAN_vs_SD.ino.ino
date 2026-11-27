/* ======================================================================
   SPI Compare Test: MCP2515 vs SD Card
   ---------------------------------------------------------------
   Purpose:
     - Alternate SPI bursts to CAN and SD.
     - Compare MISO behavior on both devices.
     - Identify wiring faults on the MCP2515 side.

   ====================================================================== */

#include <SPI.h>
#include <SD.h>
#include <mcp2515_can.h>

const int CAN_CS_PIN = 7;   // Shield D9
const int SD_CS_PIN  = 2;   // Shield D4

mcp2515_can CAN(CAN_CS_PIN);

byte mcp2515_read_reg(byte addr) {
    digitalWrite(CAN_CS_PIN, LOW);
    SPI.transfer(0x03);
    SPI.transfer(addr);
    byte val = SPI.transfer(0x00);
    digitalWrite(CAN_CS_PIN, HIGH);
    return val;
}

void setup() {
    Serial.begin(115200);
    while (!Serial) {}

    Serial.println("\n=== SPI Compare Test: CAN vs SD ===");

    pinMode(CAN_CS_PIN, OUTPUT);
    pinMode(SD_CS_PIN, OUTPUT);
    digitalWrite(CAN_CS_PIN, HIGH);
    digitalWrite(SD_CS_PIN, HIGH);

    SD.begin(SD_CS_PIN);
}

void loop() {
    // ---- CAN SPI burst ----
    byte can_val = mcp2515_read_reg(0x0F);
    Serial.print("CAN MISO: 0x");
    Serial.println(can_val, HEX);

    delay(50);

    // ---- SD SPI burst ----
    File f = SD.open("scope.txt");
    if (f) {
        int c = f.read();
        Serial.print("SD MISO: ");
        Serial.println(c);
        f.close();
    } else {
        Serial.println("SD read failed");
    }

    delay(200);
}
