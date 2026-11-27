

// Brakelight_Shield_v2.1 -  stripped out everything but essentials
// for operation.
// Works perfectly
// Kept in remote buttons and assigned them to raise or lower trigger values.
// Button D resets values to -0.7 and -0.4.  See the current default values below.
// Archive, no newer version yet.

// Brakelight_Shield_v1.7
// road test worked perfect but didn't record, needs work here
// but will strip out everything non-essential in v2.1


#include <Wire.h>  // Ensure this is at top
#include <SdFat.h>
#include <Adafruit_DotStar.h>
#include <SPI.h>   // Needed for software SPI on non-hardware pins
#include <CAN.h>

//
// ********************  For CAN readings *************************

const unsigned long TARGET_ID = 0x257;    // Change to 0x3AB for stationary testing
//const unsigned long TARGET_ID = 0x3AB;    // Change to 0x3AB for stationary testing
//const unsigned long TARGET_ID = 0x132;    // Change to 0x3AB for stationary testing
volatile float CAN_raw_MPH = 0.0f;
float CAN_Accel = 0.0f;
float CAN_DT = 0.0f;  // not used anymore but stored
volatile int frameCounts = 0;   // now a counter: 0 = fresh frame, >0 = how many ticks since last fresh frame
volatile uint8_t  targetBuffer[8] = {0};
volatile uint32_t rxCount         = 0;
volatile unsigned long lastRxMillis = 0;
const int CS_PIN = 7;
const int INT_PIN = 5;

// ******************** End CAN readings *************************

// ******************** Tuneable parameters  *********************
double brake_bar_threshold = -0.5;  // will change in detach mode
double brake_bar_upper_limit = -0.2;  // will change in detach mode

//#define MARK_POSITIONS_SIZE 1000  // Define array size as a constant
#define NUMPIXELS 1               // It's just one onboard LED
// DotStarPins: Data = 8, Clock = 6 (as per ItsyBitsy M4 pinout)
#define DATAPIN 8
#define CLOCKPIN 6
#define button_A A3
#define button_B A2
#define button_C A1
#define button_D A0
#define brake_real_PIN 10
#define brake_bar_PIN 9
#define beeper_PIN 12
// Initialize the strip: numPixels, dataPin, clockPin, colorOrder
Adafruit_DotStar strip(NUMPIXELS, DATAPIN, CLOCKPIN, DOTSTAR_BRG);

// global parameters
bool brake_real = false, brake_bar = false;
double ax_brake = 0.00;
unsigned long last_time = 0;
double DT = 0;                // Delta time in seconds
bool brake_real_was_on = false;
bool brake_bar_was_on = false;
volatile bool buttonPressed[4] = { false, false, false, false };
bool C_shift = false;
// // *****************  END GLOBAL  *****************************

// interupt functions:
// A: brake_bar_threshold
// B: brake_bar_upper_limit
// C is shift key for A and B
// if no C then + 0.1,  if C then - 0.1
// D is reset to orig vals
void buttonISR3() { //A
  //buttonPressed[3] = true;
  if (C_shift) brake_bar_threshold -= 0.1;
  else brake_bar_threshold += 0.1;
  C_shift = false;
  tone(12, 2500, 200);
} 
void buttonISR2() { //B
  //buttonPressed[2] = true;
  if (C_shift) brake_bar_upper_limit -= 0.1;
  else brake_bar_upper_limit += 0.1;
  C_shift = false;
  tone(12, 2500, 200);
}  
void buttonISR1() { //
  //buttonPressed[1] = true;
  C_shift = true;
  tone(12, 2500, 200);
}  
void buttonISR0() { //D
  //buttonPressed[0] = true;
  brake_bar_threshold = -0.7;
  brake_bar_upper_limit = -0.4;
  C_shift = false;
  tone(12, 2500, 200);
}  



void setup() {
  //1. Serial first — critical for debug and USB stability
  Serial.begin(115200);
  delay(2000);                      // Give USB CDC time to enumerate properly
  //while (!Serial);                  // Wait for Serial Monitor connection
  Serial.println("Brakelight starting...");

  // Clear any garbage in buffer
  while (Serial.available()) Serial.read();
  Serial.flush();

  // DotStar / LED strip init
  strip.begin();
  strip.setBrightness(25);
  strip.show();

  
  // Pin modes — common to all modes
  pinMode(brake_bar_PIN, OUTPUT);
  digitalWrite(brake_bar_PIN, LOW);   // Active-HIGH relay: LOW = off
  pinMode(brake_real_PIN, INPUT);
  pinMode(beeper_PIN, OUTPUT);

  // Buttons with pull-down and interrupts
  pinMode(button_A, INPUT_PULLDOWN);
  pinMode(button_B, INPUT_PULLDOWN);
  pinMode(button_C, INPUT_PULLDOWN);
  pinMode(button_D, INPUT_PULLDOWN);

  attachInterrupt(button_A, buttonISR3, RISING);
  attachInterrupt(button_B, buttonISR2, RISING);
  attachInterrupt(button_C, buttonISR1, RISING);
  attachInterrupt(button_D, buttonISR0, RISING);

  last_time = millis();

  CAN.setPins(CS_PIN, INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  Serial.print("Initializing CAN at 500 kbps... ");
  if (!CAN.begin(500E3)) {
    Serial.println("FAILED!");
    while (0);  // disabled
  } 
  else Serial.println("SUCCESS!");

}

double get_DT() {
  static double smoothed_DT = 0.07;           // initial / fallback value
  static unsigned long last_time   = 0UL;     // 0 = first call
  static unsigned long last_delta  = 700UL;   // initial guess ~0.7 ms in µs

  unsigned long current_time = micros();
  unsigned long delta = current_time - last_time;

  double raw_DT;

  if (last_time == 0UL || delta > 10000000UL) {  // first call or rollover (>10 s)
      // Use previous known good delta to avoid glitch
      delta = last_delta;
      // Do NOT update last_delta here — keep the good value
  } else {
      // Normal case: update last_delta with this valid measurement
      last_delta = delta;
  }

  raw_DT = static_cast<double>(delta) / 1000000.0;

  last_time = current_time;

  const double alpha = 0.3;
  smoothed_DT = alpha * raw_DT + (1.0 - alpha) * smoothed_DT;

  return smoothed_DT;
}

void fPrint(double var, int precision, int width, bool EOL) {
  //Serial.printf("%*.*f", width, precision, var);
  Serial.printf("%+*.*f", width, precision, var);
  if (!EOL) {
    Serial.print(",");
  } else {
    Serial.println();
  }
}

void button_control() {  // just keep in case buttons are used, code stripped out.
  // INTERRUPT FLAG HANDLING (pre-logic for immediate response, async during flush)
  static unsigned long lastPressTime[4] = { 0, 0, 0, 0 };
  const unsigned long debounce = 100;
  for (int i = 0; i < 4; i++) {
    if (buttonPressed[i] && (millis() - lastPressTime[i] > debounce)) {

      // Toggle logic (ignore duplicates; const write_mode, so A/B for stopped)
      if        (i == 3) {  //buttonA 

      } else if (i == 2) {  //buttonB
        
      } else if (i == 1) {  //buttonC

      } else if (i == 0) {  //buttonD  
      }

      buttonPressed[i] = false;  // Clear flag
      lastPressTime[i] = millis();
      break;  // Handle one at a time
    }
  }
}

void interruptibleDelay(unsigned long target_ms) {
  unsigned long start = millis();
  unsigned long end = start + target_ms;
  while (millis() < end) {
    // empty — just spin
  }
}

void brake_ops() {  
  if (digitalRead(brake_real_PIN)) digitalWrite(brake_bar_PIN, HIGH);  //makes sure Bar comes on with real


  // brake_real activation.
  brake_real = (digitalRead(brake_real_PIN) == HIGH);  
  
  // brake_bar activation,  brake_bar retained from previous cycle
  static bool keep_brake_bar_off = false;
    
  if (brake_real) {
    brake_real_was_on = true;
    brake_bar_was_on = true;
    brake_bar = true;
  } else {

    if (
      ax_brake <= brake_bar_threshold  && !keep_brake_bar_off) {
      brake_bar_was_on = true;
      brake_bar = true;
    }
    // when to turn brake_bar off
    if (brake_real_was_on && !brake_real) {  //trailing edge  ensures both turn off at same time
      brake_bar = false;
      brake_bar_was_on = false;
      keep_brake_bar_off = true;  // will keep bar off until upper is reached
    }
    if (ax_brake > brake_bar_upper_limit) { 
      brake_bar = false;
      brake_bar_was_on = false;
      keep_brake_bar_off = false;
    }
    brake_real_was_on = false;
  }
  // turn on / off bar light
  if (brake_bar) {  // bar light on
    // make a click on leading edge  -- NEEDS WORK
    if (!digitalRead(brake_bar_PIN)) {
      pinMode(beeper_PIN, OUTPUT);
      digitalWrite(beeper_PIN, HIGH);  // beeper
      delay(20);               // Short pulse (~20 ms)
      digitalWrite(beeper_PIN, LOW);
    }

    strip.fill(strip.Color(255, 80, 0));
    //strip.fill(strip.Color(255, 255, 255));
    strip.setBrightness(100);
    strip.show();
    // SSR trigger
    digitalWrite(brake_bar_PIN, HIGH);
  } else {  // bar light off
    strip.fill(strip.Color(0, 0, 0));
    strip.setBrightness(128);
    strip.show();
    digitalWrite(brake_bar_PIN, LOW);
  }
}

bool pollCAN() {
  const unsigned long MAX_WAIT_MS = 75;       // max wait per loop (adjust if needed)
  unsigned long waitStart = millis();
  bool gotMPH = false;
  while (millis() - waitStart < MAX_WAIT_MS) {
    int packetSize = CAN.parsePacket();
    if (packetSize > 0) {
      unsigned long id = CAN.packetId();
      if (id == TARGET_ID) {
        // Found it — copy the data
        int i = 0;
        while (i < packetSize && CAN.available()) {
          targetBuffer[i++] = CAN.read();
        }
        while (i < 8) targetBuffer[i++] = 0;
        gotMPH = true;
        rxCount++;
        lastRxMillis = millis();
        break;              // success — no need to keep draining
      }else {
        // Not MPH — discard and keep looking
        while (CAN.available()) CAN.read();
      }
    }  
    frameCounts++;  
    // Small yield to avoid 100% CPU during wait
    delayMicroseconds(100);
  }
  // After timeout or success
  return gotMPH;
}

float get_raw_MPH() { // no smoothing, raw reading from CAN
  static float raw_mph = 0.0f; 
  // *** Get New Data here  ****
  frameCounts = 0; // for troubleshooting, updates in pollCAN()
  if (!pollCAN()) {
    //Serial.println("made it here - 15 - ");
    return raw_mph;  // returns previous value
  }
  // ── New data arrived – process it
  // ── Decode – using the formula that matched your dashboard
  uint16_t raw = ((targetBuffer[2] & 0xFF) << 4) | ((targetBuffer[1] >> 4) & 0x0F);
  float kph = raw * 0.08f - 40.0f;
  raw_mph = max(0.0f, kph * 0.621371f);
  return raw_mph;
}

float get_Accel(float mph, float dt) {
  // ───────────────────────────────────────────────
  //  Persistent (static) state - lives between calls
  // ───────────────────────────────────────────────
  static float v_filt       = 0.0f;       // filtered velocity [m/s]
  static float prev_v_filt  = 0.0f;
  static float reported_v   = 0.0f;       // last actually received velocity
  static float estimated_v  = 0.0f;       // value fed to EMA (ramps during plateau)
  static float current_accel = 0.0f;      // last known accel — held during plateau
  static int   consec_same   = 0;
  static bool  first         = true;

  // ───────────────────────────────────────────────
  //              Constants (tune here)
  // ───────────────────────────────────────────────
  const float MPH_TO_MS   = 0.44704f;
  const float ALPHA       = 0.15f;         // EMA smoothing  → 0.08…0.25
  const float EPSILON     = 0.0005f;       // "considered the same" threshold
  const float MIN_MPH     = 0.05f;         // below this → force zero accel

  // ───────────────────────────────────────────────
  //                 Early exit / safety
  // ───────────────────────────────────────────────
  if (dt <= 0.0f) {
    return 0.0f;    // or you could return NAN / previous value — your choice
  }

  
  float new_v = mph * MPH_TO_MS;

  // ───────────────────────────────────────────────
  //              First call initialization
  // ───────────────────────────────────────────────
  if (first) {
    reported_v = estimated_v = v_filt = prev_v_filt = new_v;
    first = false;
    return 0.0f;                        // no acceleration on very first reading
  }

  // ───────────────────────────────────────────────
  //          Detect plateau vs new reading
  // ───────────────────────────────────────────────
  bool is_same = (fabsf(new_v - reported_v) < EPSILON);

  if (is_same) {
    // Plateau → continue extrapolating with last known acceleration
    consec_same++;
    estimated_v += current_accel * dt;
  }
  else {
    // New distinct value arrived → update slope over the whole plateau period
    float time_since_last_change = (consec_same + 1) * dt;
    if (time_since_last_change > 0.0f) {
      current_accel = (new_v - reported_v) / time_since_last_change;
    }
    reported_v   = new_v;
    estimated_v  = new_v;               // snap to fresh value
    consec_same  = 0;
  }

  // ───────────────────────────────────────────────
  //               Apply EMA smoothing
  // ───────────────────────────────────────────────
  v_filt = ALPHA * estimated_v + (1.0f - ALPHA) * v_filt;

  // ───────────────────────────────────────────────
  //          Compute final acceleration
  // ───────────────────────────────────────────────
  float accel = (v_filt - prev_v_filt) / dt;
  prev_v_filt = v_filt;

  // ───────────────────────────────────────────────
  //       Standstill safety (prevents drift)
  // ───────────────────────────────────────────────
  if (mph < MIN_MPH) {
    accel = 0.0f;
    current_accel = 0.0f;               // reset held slope too
  }

  return accel;
}

void loop() {
  unsigned long loopStart = millis();  
  if (digitalRead(10)) digitalWrite(brake_bar_PIN, HIGH);  //makes sure Bar comes on with real
  button_control();

  // both functions work with globals
  CAN_raw_MPH = get_raw_MPH(); //will be overwritten if in read mode
  DT = get_DT();  //will be overwritten if in read mode
  CAN_Accel = get_Accel(CAN_raw_MPH, DT);  // recomputed in read mode

  // Enforce 100 ms cycle with interruptible delay
  unsigned long elapsed = millis() - loopStart;
  if (elapsed < 100) {
      interruptibleDelay((100 - elapsed) );
  }

  ax_brake = CAN_Accel;
  brake_ops();

  fPrint(CAN_raw_MPH / 10, 7, 10, 0);  
  fPrint(CAN_Accel, 3, 7, 0);  
  fPrint(DT, 4, 7, 0);
  fPrint(brake_real, 2, 6, 0);
  fPrint(brake_bar, 2, 6, 0);
  fPrint(frameCounts, 0, 4, 0);  
  fPrint(brake_bar_threshold, 2, 6, 0);
  fPrint(brake_bar_upper_limit, 2, 6, 1);

}  // END loop()








