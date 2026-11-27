
// not working, use v2.0

#include <SPI.h>
#include <mcp2515_can.h>  // Seeed_Arduino_CAN library
#include <SD.h>           // Standard Arduino SD library

// ----- Pin configuration -----
const int SPI_CS_PIN = 7;   //Use 7 for final  CAN MCP2515 Chip Select (wire to shield D10 via shifter)
const int SD_CS_PIN  = 2; // Use 2 for final   // microSD Chip Select — set to 4 or 5 to match your jumper on shield back

// Optional INT pin (not required for this test)
// const int CAN_INT_PIN = 3;

mcp2515_can CAN(SPI_CS_PIN);

// Global for speed
float tesla_speed_mph = 0.0;

void setup() {
    Serial.begin(115200);
    while (!Serial) { ; }

    // // ---------- CAN Initialization ----------
    // if (CAN.begin(CAN_500KBPS) == CAN_OK) {
    //     Serial.println("CAN init OK!");
    // } else {
    //     Serial.println("CAN init FAILED! Check wiring/power/level shifters/CS pin.");
    //     // Do NOT halt — continue to try SD and run loop anyway
    // }

    // ---------- SD Card Initialization & Test ----------
    // --- SD CS pin MUST be configured before SD.begin() ---
    pinMode(SD_CS_PIN, OUTPUT);
    digitalWrite(SD_CS_PIN, HIGH);   // deselect SD
    Serial.print("Initializing SD card (CS pin ");
    Serial.print(SD_CS_PIN);
    Serial.println(")...");

    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("SD init FAILED! Continuing without SD logging.");
    } else {
        Serial.println("SD init OK! Running read/write test...");

        // Write test
        File testFile = SD.open("test.txt", FILE_WRITE);
        if (testFile) {
            testFile.println("CAN-BUS Shield V2 SD test - success!");
            testFile.print("Timestamp: ");
            testFile.println(millis());
            testFile.close();
            Serial.println("  Write test passed (test.txt created/updated)");
        } else {
            Serial.println("  ERROR: Could not open file for writing");
        }

        // Read-back test
        testFile = SD.open("test.txt");
        if (testFile) {
            Serial.println("  Read-back contents:");
            while (testFile.available()) {
                Serial.write(testFile.read());
            }
            Serial.println();  // newline after file contents
            testFile.close();
        } else {
            Serial.println("  ERROR: Could not open file for reading");
        }

        Serial.println("SD card fully functional!");
    }

    Serial.println("\nStarting CAN monitoring...\n");
}

void loop() { return;
    unsigned char len = 0;
    unsigned char buf[8];
    unsigned long canId;

    static unsigned long lastHeartbeat = 0;
    if (millis() - lastHeartbeat > 1000) {  // Every second
        Serial.println(CAN.checkReceive());
        lastHeartbeat = millis();
    }


    if (false && CAN.checkReceive() == CAN_MSGAVAIL) {
        CAN.readMsgBuf(&len, buf);
        canId = CAN.getCanId();

        // Raw message dump
        Serial.print("ID: 0x");
        Serial.print(canId, HEX);
        Serial.print("  Len: ");
        Serial.print(len);
        Serial.print("  Data: ");
        for (int i = 0; i < len; i++) {
            if (buf[i] < 0x10) Serial.print("0");
            Serial.print(buf[i], HEX);
            Serial.print(" ");
        }

        // Wheel speed extraction (common 2023+ Model Y pattern)
        if (canId == 0x1D8 && len >= 4) {
            uint16_t raw = (buf[3] << 8) | buf[2];       // adjust bytes if needed after real data
            float speed_kph = raw * 0.01;
            tesla_speed_mph = speed_kph * 0.621371;     // km/h → MPH

            Serial.print("  <<< SPEED: ");
            Serial.print(tesla_speed_mph, 1);
            Serial.println(" mph >>>");
        } else {
            Serial.println();
        }
    }
}