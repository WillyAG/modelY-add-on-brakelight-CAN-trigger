#include <SPI.h>

void setup() {
    Serial.begin(115200);
    while (!Serial) {}

    Serial.println("\n=== Slow SPI Clock Test ===");

    SPI.begin();
    SPI.beginTransaction(SPISettings(125000, MSBFIRST, SPI_MODE0)); // 125 kHz

    pinMode(10, OUTPUT);   // fake CS for visibility
    digitalWrite(10, HIGH);
}

void loop() {
    digitalWrite(10, LOW);

    // Long burst: 64 bytes → 512 clock pulses
    for (int i = 0; i < 64; i++) {
        SPI.transfer(0xAA);
    }

    digitalWrite(10, HIGH);

    delay(500);  // 0.5 s between bursts
}
