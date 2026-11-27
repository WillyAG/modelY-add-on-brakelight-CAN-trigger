/*******************************************************
 * CAN_Test_v3.3_LOOPBACK
 * 
 * Key Features:
 *  - Uses Seeed Studio CAN_BUS_Shield v2.3.3
 *  - MCP2515 forced into LOOPBACK mode
 *  - Interrupt-driven receive (INT on M4 D5)
 *  - Sends a test CAN frame every 500 ms
 *  - ISR wakes main loop to drain RX buffers
 *  - Confirms SPI, INT, and MCP2515 behavior
 *******************************************************/

#include <SPI.h>
#include <mcp2515_can.h>

const int CS_PIN  = 7;   // MCP2515 CS
const int INT_PIN = 5;   // MCP2515 INT (active LOW)

mcp2515_can CAN(CS_PIN);

volatile bool gotFrame = false;

void canISR() {
    gotFrame = true;
}

void setup() {
    Serial.begin(115200);
    delay(1500);
    Serial.println("BOOT OK (v3.3 LOOPBACK)");

    // Initialize CAN at 500 kbps, 16 MHz crystal
    if (CAN_OK == CAN.begin(CAN_500KBPS, MCP_16MHz)) {
        Serial.println("CAN init OK");
    } else {
        Serial.println("CAN init FAIL");
    }

    // Force MCP2515 into LOOPBACK mode
    CAN.setMode(MODE_LOOPBACK);
    Serial.println("MCP2515 set to LOOPBACK mode");

    // Enable RX interrupts (RX0IE + RX1IE)
    CAN.enableInterrupt();
    Serial.println("RX interrupts enabled");

    // Accept all frames
    CAN.init_Mask(0, 0, 0);
    CAN.init_Mask(1, 0, 0);
    CAN.init_Filt(0, 0, 0);
    CAN.init_Filt(1, 0, 0);
    CAN.init_Filt(2, 0, 0);
    CAN.init_Filt(3, 0, 0);
    CAN.init_Filt(4, 0, 0);
    CAN.init_Filt(5, 0, 0);

    // Attach interrupt on M4 D5
    pinMode(INT_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(INT_PIN), canISR, FALLING);

    Serial.println("INT enabled, waiting for loopback frames...");
}

unsigned long lastSend = 0;

void loop() {

    // Send a test frame every 500 ms
    if (millis() - lastSend > 500) {
        lastSend = millis();

        byte data[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
        CAN.sendMsgBuf(0x123, 0, 8, data);

        Serial.println("Sent test frame (0x123)");
    }

    // Handle interrupt-driven receive
    if (gotFrame) {
        gotFrame = false;

        long unsigned int rxId;
        unsigned char len = 0;
        unsigned char buf[8];

        // Drain all available frames
        while (CAN_MSGAVAIL == CAN.checkReceive()) {

            CAN.readMsgBufID(&rxId, &len, buf);

            Serial.print("RX ID: ");
            Serial.print(rxId, HEX);
            Serial.print("  Data: ");

            for (byte i = 0; i < len; i++) {
                Serial.print(buf[i], HEX);
                Serial.print(" ");
            }
            Serial.println();
        }
    }
}
