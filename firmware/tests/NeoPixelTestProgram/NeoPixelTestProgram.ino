#include <Adafruit_NeoPixel.h>

#define NEOPIXEL_PIN 7 // Onboard NeoPixel on FLORA

// Initialize NeoPixel (1 pixel, pin D7)
Adafruit_NeoPixel pixel = Adafruit_NeoPixel(1, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

void setup() {
  // Initialize Serial for debugging
  Serial.begin(115200);
  while (!Serial && millis() < 5000) {
    delay(10); // Wait up to 5s for Serial
  }
  Serial.println("Test started");

  // Initialize NeoPixel
  pixel.begin();
  pixel.setBrightness(50); // Moderate brightness (0-255)
  Serial.println("Setting NeoPixel to green");
  pixel.setPixelColor(0, pixel.Color(0, 255, 0)); // Green
  pixel.show();
  delay(2000); // Keep green for 2 seconds
  Serial.println("Turning NeoPixel off");
  pixel.setPixelColor(0, pixel.Color(0, 0, 0)); // Off
  pixel.show();
  Serial.println("Test complete");
}

void loop() {
  // Empty loop
}