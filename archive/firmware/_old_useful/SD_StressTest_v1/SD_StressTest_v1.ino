/* ======================================================================
   SD_StressTest_v1
   ----------------------------------------------------------------------
   Purpose:
     - Stress-test SD card reliability
     - Write 16 KB of a known pattern
     - Close file, reopen, read back, verify every byte
     - Report PASS/FAIL with details
   ====================================================================== */

#include <SPI.h>
#include <SD.h>

const int SD_CS_PIN = 2;   // Adjust if your board uses a different CS

const char* filename = "stress.bin";
const size_t TEST_SIZE = 16 * 1024;   // 16 KB
byte writeBuffer[256];
byte readBuffer[256];

void setup() {
    Serial.begin(115200);
    while (!Serial) {}

    Serial.println("\n=== SD Stress Test v1 ===");

    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("SD init FAILED");
        return;
    }
    Serial.println("SD init OK");

    // Fill write buffer with a known pattern
    for (int i = 0; i < 256; i++) {
        writeBuffer[i] = (byte)(i ^ 0xA5);  // simple XOR pattern
    }

    // --- WRITE PHASE ---
    Serial.println("Writing 16 KB test file...");

    SD.remove(filename);
    File f = SD.open(filename, FILE_WRITE);
    if (!f) {
        Serial.println("ERROR: Could not create file");
        return;
    }

    size_t written = 0;
    while (written < TEST_SIZE) {
        f.write(writeBuffer, 256);
        written += 256;
    }
    f.flush();
    f.close();

    Serial.println("Write complete.");

    // --- READ/VERIFY PHASE ---
    Serial.println("Verifying file...");

    f = SD.open(filename, FILE_READ);
    if (!f) {
        Serial.println("ERROR: Could not reopen file for reading");
        return;
    }

    size_t pos = 0;
    while (pos < TEST_SIZE) {
        int n = f.read(readBuffer, 256);
        if (n != 256) {
            Serial.print("ERROR: Short read at pos ");
            Serial.println(pos);
            f.close();
            return;
        }

        for (int i = 0; i < 256; i++) {
            if (readBuffer[i] != writeBuffer[i]) {
                Serial.print("VERIFY FAIL at byte ");
                Serial.print(pos + i);
                Serial.print(": expected 0x");
                Serial.print(writeBuffer[i], HEX);
                Serial.print(", got 0x");
                Serial.println(readBuffer[i], HEX);
                f.close();
                return;
            }
        }

        pos += 256;
    }

    f.close();
    Serial.println("SD STRESS TEST PASSED — all bytes verified.");
}

void loop() {
    // Nothing here — test runs once
}
