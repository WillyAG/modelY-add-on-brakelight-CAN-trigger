
// Brakelight_Shield_v2.3
// Removed remote button code — thresholds set via Tuneable parameters only.
// BNO085 and SD card removed from hardware.

// Brakelight_Shield_v2.2
// Minor changes, no DotStar light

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
#include <SPI.h>   // Needed for software SPI on non-hardware pins
#include <CAN.h>

// ******************** Tuneable parameters  *********************
double brake_bar_threshold = -0.5;
double brake_bar_upper_limit = -0.2;
int loopDelay = 100;  //in ms, throttles loop()

// ********************  For CAN readings *************************

const unsigned long TARGET_ID = 0x257;    // Change to 0x3AB for stationary testing
volatile float CAN_raw_MPH = 0.0f;
float CAN_Accel = 0.0f;
volatile int frameCounts = 0;
volatile uint8_t  targetBuffer[8] = {0};
volatile uint32_t rxCount         = 0;
volatile unsigned long lastRxMillis = 0;
const int MCP_CS_PIN = 7;
const int MCP_INT_PIN = 5;
const int SD_CS_PIN = 2;

#define brake_real_PIN 10
#define brake_bar_PIN 9
#define beeper_PIN 12

// global parameters
bool brake_real = false, brake_bar = false;
double ax_brake = 0.00;
unsigned long last_time = 0;
double DT = 0;
bool brake_real_was_on = false;
bool brake_bar_was_on = false;
// // *****************  END GLOBAL  *****************************

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Brakelight starting...");

  while (Serial.available()) Serial.read();
  Serial.flush();

  pinMode(brake_bar_PIN, OUTPUT);
  digitalWrite(brake_bar_PIN, LOW);
  pinMode(brake_real_PIN, INPUT);
  pinMode(beeper_PIN, OUTPUT);

  last_time = millis();

  CAN.setPins(MCP_CS_PIN, MCP_INT_PIN);
  CAN.setClockFrequency(16E6);
  CAN.setSPIFrequency(4000000);

  Serial.print("Initializing CAN at 500 kbps... ");
  if (!CAN.begin(500E3)) {
    Serial.println("FAILED!");
    while (0);
  }
  else Serial.println("SUCCESS!");
}

double get_DT() {
  static double smoothed_DT = 0.07;
  static unsigned long last_time   = 0UL;
  static unsigned long last_delta  = 700UL;

  unsigned long current_time = micros();
  unsigned long delta = current_time - last_time;

  double raw_DT;

  if (last_time == 0UL || delta > 10000000UL) {
      delta = last_delta;
  } else {
      last_delta = delta;
  }

  raw_DT = static_cast<double>(delta) / 1000000.0;
  last_time = current_time;

  const double alpha = 0.3;
  smoothed_DT = alpha * raw_DT + (1.0 - alpha) * smoothed_DT;

  return smoothed_DT;
}

void fPrint(double var, int precision, int width, bool EOL) {
  Serial.printf("%+*.*f", width, precision, var);
  if (!EOL) {
    Serial.print(",");
  } else {
    Serial.println();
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
  if (digitalRead(brake_real_PIN)) digitalWrite(brake_bar_PIN, HIGH);

  brake_real = (digitalRead(brake_real_PIN) == HIGH);

  static bool keep_brake_bar_off = false;

  if (brake_real) {
    brake_real_was_on = true;
    brake_bar_was_on = true;
    brake_bar = true;
  } else {

    if (ax_brake <= brake_bar_threshold && !keep_brake_bar_off) {
      brake_bar_was_on = true;
      brake_bar = true;
    }
    if (brake_real_was_on && !brake_real) {
      brake_bar = false;
      brake_bar_was_on = false;
      keep_brake_bar_off = true;
    }
    if (ax_brake > brake_bar_upper_limit) {
      brake_bar = false;
      brake_bar_was_on = false;
      keep_brake_bar_off = false;
    }
    brake_real_was_on = false;
  }

  if (brake_bar) {
    if (!digitalRead(brake_bar_PIN)) {
      pinMode(beeper_PIN, OUTPUT);
      digitalWrite(beeper_PIN, HIGH);
      delay(20);
      digitalWrite(beeper_PIN, LOW);
    }
    digitalWrite(brake_bar_PIN, HIGH);
  } else {
    digitalWrite(brake_bar_PIN, LOW);
  }
}

bool pollCAN() {
  const unsigned long MAX_WAIT_MS = 75;
  unsigned long waitStart = millis();
  bool gotMPH = false;
  while (millis() - waitStart < MAX_WAIT_MS) {
    int packetSize = CAN.parsePacket();
    if (packetSize > 0) {
      unsigned long id = CAN.packetId();
      if (id == TARGET_ID) {
        int i = 0;
        while (i < packetSize && CAN.available()) {
          targetBuffer[i++] = CAN.read();
        }
        while (i < 8) targetBuffer[i++] = 0;
        gotMPH = true;
        rxCount++;
        lastRxMillis = millis();
        break;
      } else {
        while (CAN.available()) CAN.read();
      }
    }
    frameCounts++;
    delayMicroseconds(100);
  }
  return gotMPH;
}

float get_raw_MPH() {
  static float raw_mph = 0.0f;
  frameCounts = 0;
  if (!pollCAN()) {
    return raw_mph;
  }
  uint16_t raw = ((targetBuffer[2] & 0xFF) << 4) | ((targetBuffer[1] >> 4) & 0x0F);
  float kph = raw * 0.08f - 40.0f;
  raw_mph = max(0.0f, kph * 0.621371f);
  return raw_mph;
}

float get_Accel(float mph, float dt) {
  static float v_filt       = 0.0f;
  static float prev_v_filt  = 0.0f;
  static float reported_v   = 0.0f;
  static float estimated_v  = 0.0f;
  static float current_accel = 0.0f;
  static int   consec_same   = 0;
  static bool  first         = true;

  const float MPH_TO_MS   = 0.44704f;
  const float ALPHA       = 0.15f;
  const float EPSILON     = 0.0005f;
  const float MIN_MPH     = 0.05f;

  if (dt <= 0.0f) return 0.0f;

  float new_v = mph * MPH_TO_MS;

  if (first) {
    reported_v = estimated_v = v_filt = prev_v_filt = new_v;
    first = false;
    return 0.0f;
  }

  bool is_same = (fabsf(new_v - reported_v) < EPSILON);

  if (is_same) {
    consec_same++;
    estimated_v += current_accel * dt;
  } else {
    float time_since_last_change = (consec_same + 1) * dt;
    if (time_since_last_change > 0.0f) {
      current_accel = (new_v - reported_v) / time_since_last_change;
    }
    reported_v   = new_v;
    estimated_v  = new_v;
    consec_same  = 0;
  }

  v_filt = ALPHA * estimated_v + (1.0f - ALPHA) * v_filt;

  float accel = (v_filt - prev_v_filt) / dt;
  prev_v_filt = v_filt;

  if (mph < MIN_MPH) {
    accel = 0.0f;
    current_accel = 0.0f;
  }

  return accel;
}

void loop() {
  unsigned long loopStart = millis();
  if (digitalRead(10)) digitalWrite(brake_bar_PIN, HIGH);

  CAN_raw_MPH = get_raw_MPH();
  DT = get_DT();
  CAN_Accel = get_Accel(CAN_raw_MPH, DT);

  unsigned long elapsed = millis() - loopStart;
  if (elapsed < loopDelay) {
      interruptibleDelay((loopDelay - elapsed));
  }

  ax_brake = CAN_Accel;
  brake_ops();

  fPrint(CAN_raw_MPH / 10, 7, 10, 0);
  fPrint(CAN_Accel, 3, 7, 0);
  fPrint(DT, 4, 7, 0);
  fPrint(brake_real, 2, 6, 0);
  fPrint(brake_bar, 2, 6, 1);
}
