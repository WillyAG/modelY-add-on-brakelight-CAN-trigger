/*
 * BrakeLight_X v1.9.5 - Diagnostic Version with NeoPixel
 * Tests Serial printing and NeoPixel on Adafruit FLORA
 */

#include <Wire.h>
#include <Adafruit_NeoPixel.h>

// MPU-6050 I2C address
#define MPU6050_ADDR 0x68

// Pin definitions
#define RELAY_PIN 9
#define BEEPER_PIN 12
#define REAL_BRAKE_PIN 10
#define NEOPIXEL_PIN 7 // Onboard NeoPixel on FLORA

// NeoPixel setup (1 pixel, on pin D7)
Adafruit_NeoPixel pixel = Adafruit_NeoPixel(1, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

// Mode flags
bool debugMode = true; // Enable printing

void setup() {
  // Initialize built-in LED for basic execution check
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH); // Blink LED to confirm execution
  delay(500);
  digitalWrite(LED_BUILTIN, LOW);
  delay(500);

  // Initialize NeoPixel
  pixel.begin();
  pixel.setBrightness(50); // Moderate brightness (0-255) to avoid overloading
  pixel.setPixelColor(0, pixel.Color(0, 255, 0)); // Set to green
  pixel.show(); // Turn NeoPixel green
  delay(2000);

  // Initialize Serial
  Serial.begin(115200);
  while (!Serial && millis() < 5000) {
    delay(10); // Wait up to 5s for Serial to connect
  }
  Serial.println("Setup started"); // Confirm Serial is working

  // Initialize I2C
  Wire.begin();
  // Check MPU-6050 connection
  Wire.beginTransmission(MPU6050_ADDR);
  if (Wire.endTransmission(true) != 0) {
    if (debugMode) Serial.println("MPU-6050 init failed!");
    while (1); // Halt if I2C fails
  }
  Serial.println("MPU-6050 init success"); // Confirm I2C passed

  // Initialize MPU-6050
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // Wake up
  Wire.endTransmission(true);
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1C); // ACCEL_CONFIG
  Wire.write(0x00); // ±2g
  Wire.endTransmission(true);
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B); // GYRO_CONFIG
  Wire.write(0x00); // ±250°/s
  Wire.endTransmission(true);

  // Initialize pins
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(BEEPER_PIN, OUTPUT);
  pinMode(REAL_BRAKE_PIN, INPUT);
  digitalWrite(RELAY_PIN, HIGH); // Relay OFF
  digitalWrite(BEEPER_PIN, LOW); // Beeper OFF

  // Print the expected lines
  if (debugMode) {
    Serial.println("BrakeLight_X v1.9.5: Optimized for FLORA, 2 Hz logging for plotting");
    Serial.println("Time_ms,True_ax_ms2,Corr_ax_ms2,Corr_ay_ms2,Corr_az_ms2,Pitch_deg,Roll_deg,Brake_Active");
  }

  // Turn off NeoPixel
  pixel.setPixelColor(0, pixel.Color(0, 0, 0)); // Set to off
  pixel.show(); // Update NeoPixel
}

void loop() {
  // Empty loop as per original request
}