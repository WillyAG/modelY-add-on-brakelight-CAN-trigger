// Simplest beeper test – one long beep at 2000 Hz for 1 second
// Works on ItsyBitsy M4, Arduino Uno, etc.

const int BEEPER_PIN = 12;  // ← CHANGE THIS to your actual beeper/piezo pin

void setup() {
  Serial.begin(115200);
  delay(2000);               // give time for Serial Monitor to open
  Serial.println("Starting 1-second test beep at 2000 Hz...");

  tone(BEEPER_PIN, 1000, 1000);   // 2000 Hz, duration 1000 ms = 1 second
  delay(1000);                    // wait for the tone to finish

  noTone(BEEPER_PIN);             // make sure it's off

  Serial.println("Beep finished. If you heard nothing:");
  Serial.println("  - Check wiring to pin " + String(BEEPER_PIN));
  Serial.println("  - Is the beeper/piezo active (needs 3–12V) or passive?");
  Serial.println("  - Try a different pin (some pins support tone better)");
  Serial.println("  - Test with lower frequency, e.g. 1000 Hz or 500 Hz");
}

void loop() {
  // empty – nothing repeats
}