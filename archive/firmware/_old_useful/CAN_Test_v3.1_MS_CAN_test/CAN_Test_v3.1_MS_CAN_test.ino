/* ======================================================================
   CAN_Test_v3.1
   conversation: MS_CAN_test  
   TeslaY_Speed_Accel_Test_v2.0 (Loop-based Accel)
   - updateCAN() only updates CAN_MPH
   - loop() computes DT + acceleration
   - Micro-burst ensures fresh CAN data even with delay(100)
   ====================================================================== */

/* ======================================================================
   TeslaY_Speed_Accel_Test_MCP_CAN_INT_Final
   - For "mcp_can" library by Cory J. Fowler
   - True hardware interrupt on MCP2515 INT → ItsyBitsy M4 D5
   - ISR drains CAN frames immediately (no starvation)
   - ISR updates CAN_MPH only
   - loop() computes DT + acceleration
   ====================================================================== */

#include <SPI.h>
#include <mcp_can.h>

#define CS_PIN  7
#define INT_PIN 5

MCP_CAN CAN(CS_PIN);
volatile bool gotFrame = false;

void canISR() { gotFrame = true; }

void setup() {
    Serial.begin(115200);
    delay(1500);

    SPI.begin();
    SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));  // 8 MHz

    delay(10);

    if (CAN.begin(MCP_ANY, CAN_500KBPS, MCP_16MHZ) != CAN_OK)
        Serial.println("CAN init FAIL");
    else
        Serial.println("CAN init OK");

    CAN.setMode(MCP_LOOPBACK);
    CAN.enableInterrupt();

    pinMode(INT_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(INT_PIN), canISR, FALLING);
}

unsigned long lastSend = 0;

void loop() {
    if (millis() - lastSend > 500) {
        lastSend = millis();
        byte d[8] = {1,2,3,4,5,6,7,8};
        CAN.sendMsgBuf(0x123, 0, 8, d);
        Serial.println("Sent");
    }

    if (gotFrame) {
        gotFrame = false;

        long unsigned int id;
        byte len;
        byte buf[8];

        while (CAN.checkReceive() == CAN_MSGAVAIL) {
            CAN.readMsgBuf(&id, &len, buf);
            Serial.print("RX ");
            Serial.print(id, HEX);
            Serial.print("  ");
            for (byte i=0; i<len; i++) {
                Serial.print(buf[i], HEX);
                Serial.print(" ");
            }
            Serial.println();
        }
    }
}
