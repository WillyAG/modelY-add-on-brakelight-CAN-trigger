/* ======================================================================
   SD Card SPI Scope Test Loop
   ---------------------------------------------------------------
   Purpose:
     - Generate continuous SPI activity on the SD card.
     - Verify MOSI, MISO, SCK, and SD_CS waveforms on the scope.
     - Compare against MCP2515 SPI behavior.

   ====================================================================== */

#include <SPI.h>
#include <SD.h>

const int SD_CS_PIN = 2;   // Shield D4 → M4 D2

void setup() {
    Serial.begin(115200);
    while (!Serial) {}

    Serial.println("\n=== SD Card SPI Scope Test ===");

    pinMode(SD_CS_PIN, OUTPUT);
    digitalWrite(SD_CS_PIN, HIGH);

    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("SD init FAILED!");
        while (1);
    }

    Serial.println("SD init OK!");

    // Create a file with known content
    File f = SD.open("scope.txt", FILE_WRITE);
    if (f) {
        f.println("ABCDEFGHIJKLMNOPQRSTUVWXYZ");
        f.close();
    }
}

void loop() {
    File f = SD.open("scope.txt");
    if (f) {
        // Read ONE byte repeatedly to generate SPI traffic
        int c = f.read();
        Serial.print("Read byte: ");
        Serial.println(c);
        f.close();
    } else {
        Serial.println("Failed to open file");
    }

    delay(5);  // slow enough to see on scope
}
