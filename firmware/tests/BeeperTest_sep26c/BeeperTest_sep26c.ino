// Standalone Beeper Test Program for Pin 12 (ItsyBitsy M4 Express)
// Wire piezo buzzer: One leg to pin 12, other to GND
// Upload, open Serial Monitor (115200 baud) for confirmation

void setup() {
  pinMode(12, OUTPUT);  // Set pin 12 as output for buzzer
  Serial.begin(115200);
  while (!Serial) delay(10);  // Wait for USB Serial
  Serial.println("Beeper test starting—listen for tones on pin 7.");
}

void loop() {
  // Single beep: 1kHz for 200ms
  tone(12, 1000, 200);
  Serial.println("Single beep (1kHz, 200ms)");
  delay(1000);

  // Double beep: Two 1kHz, 100ms with 150ms pause
  tone(12, 1000, 100);
  delay(150);
  tone(12, 1000, 100);
  Serial.println("Double beep (1kHz, 100ms each, 150ms pause)");
  delay(1000);

  // Low buzz: 400Hz for 500ms
  tone(12, 400, 500);
  Serial.println("Low buzz (400Hz, 500ms)");
  delay(1000);

  // High chirp: 2000Hz for 100ms
  tone(12, 2000, 100);
  Serial.println("High chirp (2000Hz, 100ms)");
  delay(1000);

  noTone(12);  // Ensure off
  Serial.println("Quiet—cycle repeats in 2s");
  delay(2000);
}