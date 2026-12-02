// Brakelight_ESP32 v2.0
// v2.0: phone web page. Settings saved in flash, live readings, test buttons,
//       braking-event log, CAN monitor, home Wi-Fi setup, firmware updates over Wi-Fi.
//       CAN is received by its own background task; Wi-Fi and the web page run on
//       core 0 so the braking loop on core 1 keeps its timing.
//
// Wi-Fi:
//   - Always runs its own open hotspot "Brakelight". Phone -> join it -> http://192.168.4.1
//   - Also joins your home Wi-Fi when in range (set it on the page). Then use
//     http://brakelight.local (or the IP shown on the page) from your normal Wi-Fi.
//
// Arduino IDE settings (Tools menu):
//   Board: "ESP32S3 Dev Module"   Flash Size: 4MB   PSRAM: Disabled
//   Partition Scheme: "Default 4MB with spiffs"   USB CDC On Boot: "Enabled"
//   After the first USB upload, "brakelight" also appears under Tools > Port as a
//   network port for uploading over Wi-Fi.
//
// Safety: CAN runs in LISTEN-ONLY mode and the ADM3055E SILENT pin is held high,
// so this board can never transmit or acknowledge on the car's bus.
//
// ---- earlier versions ----
// v1.3: passive piezo driven with tone() at 2300 Hz.
// v1.2: power-up beep.
// v1.1: brake-light input read as analog (100K/22K divider).
// v1.0: port of Brakelight_Shield_v2.3 (ItsyBitsy M4 + MCP2515) to the ESP32-S3-Zero.

#include "driver/twai.h"
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include "webpage.h"

#define FW_VERSION "2.0"

// ******************** Defaults (used until you save other values) **********
const double DEF_THRESHOLD  = -0.5;   // m/s^2: bar turns on at or below this
const double DEF_UPPER      = -0.2;   // m/s^2: bar turns off above this
const int    DEF_LOOP_MS    = 100;    // loop period
const int    DEF_BRAKE_MV   = 1500;   // brake light counts as ON above this (mV at GP7)
const bool   DEF_BEEPER_ON  = true;

struct Settings {
  double thr, upper;
  int loopMs, brakeMv;
  bool beep;
};
Settings cfg = {DEF_THRESHOLD, DEF_UPPER, DEF_LOOP_MS, DEF_BRAKE_MV, DEF_BEEPER_ON};
Settings cur;                          // loop's private copy, refreshed every pass

// ******************** Pins (ESP32-S3-Zero) *********************
#define CAN_TX_PIN      GPIO_NUM_1   // to skpang TXD
#define CAN_RX_PIN      GPIO_NUM_2   // from skpang RXD
#define CAN_SILENT_PIN  4            // skpang SILENT: HIGH = listen-only
#define CAN_STBY_PIN    5            // skpang STBY:   LOW  = normal operation
#define beeper_PIN      6
#define brake_real_PIN  7            // car brake light via 100K/22K divider (analog, ADC1)
#define brake_bar_PIN   8            // 470R to AQV252G SSR

const int BEEP_HZ = 2300;            // passive piezo tone

// ********************  CAN  *************************
const uint32_t TARGET_ID = 0x257;    // vehicle speed. Change to 0x3AB for stationary testing
portMUX_TYPE canMux  = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;

uint8_t  speedData[8] = {0};         // latest TARGET_ID payload (written by CAN task)
volatile uint32_t speedSeq = 0;      // bumps on every TARGET_ID frame
volatile uint32_t rxCount = 0;       // TARGET_ID frames received
volatile unsigned long lastRxMillis = 0;
volatile uint32_t totalFrames = 0;   // all frames seen
bool canOK = false;

volatile bool canMonitorOn = false;
struct CanEntry { uint32_t id; uint32_t count; uint8_t dlc; uint8_t data[8]; uint32_t lastMs; bool ext; };
const int CAN_TABLE_MAX = 128;
CanEntry canTable[CAN_TABLE_MAX];
int canTableLen = 0;
volatile bool canTableFull = false;

uint8_t targetBuffer[8] = {0};       // loop's copy of the speed frame

// ********************  Live values (written by loop, read by web) **********
volatile float CAN_raw_MPH = 0.0f;
volatile float CAN_Accel = 0.0f;
volatile bool brake_real = false, brake_bar = false;
volatile float peakDecel = 0.0f;     // most negative accel since power-up / reset
volatile bool resetPeak = false;
volatile unsigned long testBarUntil = 0;
volatile bool testBeep = false;

double ax_brake = 0.00;
double DT = 0;
bool brake_real_was_on = false;
bool brake_bar_was_on = false;

// Braking-event log (ring buffer)
struct BrakeEvent { uint32_t startMs; float mph; float peak; uint32_t durMs; uint8_t src; bool open; };
const int EV_MAX = 20;
BrakeEvent events[EV_MAX];
int evHead = 0, evCount = 0;          // evHead = next slot to write

// ********************  Wi-Fi / web  *************************
WebServer server(80);
Preferences prefs;
String staSsid, staPass;
unsigned long lastStaAttempt = 0;
bool staTrying = false;
const char* AP_SSID  = "Brakelight";
const char* HOSTNAME = "brakelight";

// *****************  Settings storage  *****************************
void loadSettings() {
  Settings s = {DEF_THRESHOLD, DEF_UPPER, DEF_LOOP_MS, DEF_BRAKE_MV, DEF_BEEPER_ON};
  if (prefs.begin("brake", true)) {
    s.thr     = prefs.getDouble("thr",   DEF_THRESHOLD);
    s.upper   = prefs.getDouble("upper", DEF_UPPER);
    s.loopMs  = prefs.getInt("loop",     DEF_LOOP_MS);
    s.brakeMv = prefs.getInt("mv",       DEF_BRAKE_MV);
    s.beep    = prefs.getBool("beep",    DEF_BEEPER_ON);
    prefs.end();
  }
  portENTER_CRITICAL(&dataMux); cfg = s; portEXIT_CRITICAL(&dataMux);

  if (prefs.begin("net", true)) {
    staSsid = prefs.getString("ssid", "");
    staPass = prefs.getString("pass", "");
    prefs.end();
  }
}

Settings getCfg() {
  portENTER_CRITICAL(&dataMux); Settings s = cfg; portEXIT_CRITICAL(&dataMux);
  return s;
}

// *****************  CAN  *****************************
bool startCAN() {
  // Listen-only, 500 kbps, accept every frame; the CAN task picks out TARGET_ID.
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_LISTEN_ONLY);
  g_config.rx_queue_len = 64;
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) return false;
  if (twai_start() != ESP_OK) return false;
  return true;
}

void canRxTask(void*) {
  twai_message_t msg;
  for (;;) {
    if (twai_receive(&msg, pdMS_TO_TICKS(1000)) != ESP_OK) {
      if (!canOK) vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    totalFrames++;
    if (msg.rtr) continue;
    int n = min((int)msg.data_length_code, 8);
    uint32_t now = millis();

    if (msg.identifier == TARGET_ID && !msg.extd) {
      portENTER_CRITICAL(&canMux);
      memset(speedData, 0, 8);
      memcpy(speedData, msg.data, n);
      speedSeq++;
      rxCount++;
      lastRxMillis = now;
      portEXIT_CRITICAL(&canMux);
    }

    if (canMonitorOn) {
      portENTER_CRITICAL(&canMux);
      int i = 0;
      while (i < canTableLen && !(canTable[i].id == msg.identifier && canTable[i].ext == (bool)msg.extd)) i++;
      if (i == canTableLen) {
        if (canTableLen < CAN_TABLE_MAX) {
          canTable[i].id = msg.identifier; canTable[i].ext = msg.extd; canTable[i].count = 0;
          canTableLen++;
        } else { canTableFull = true; i = -1; }
      }
      if (i >= 0) {
        canTable[i].count++;
        canTable[i].dlc = n;
        memcpy(canTable[i].data, msg.data, n);
        canTable[i].lastMs = now;
      }
      portEXIT_CRITICAL(&canMux);
    }
  }
}

// Returns true when a new speed frame has arrived since the last call
// (copied into targetBuffer). Waits up to 75 ms for one, as before.
bool pollCAN() {
  static uint32_t lastSeq = 0;
  unsigned long start = millis();
  for (;;) {
    bool fresh = false;
    portENTER_CRITICAL(&canMux);
    if (speedSeq != lastSeq) {
      memcpy(targetBuffer, speedData, 8);
      lastSeq = speedSeq;
      fresh = true;
    }
    portEXIT_CRITICAL(&canMux);
    if (fresh) return true;
    if (millis() - start >= 75) return false;
    vTaskDelay(1);
  }
}

// *****************  Braking logic (unchanged from v2.3)  *****************
double get_DT() {
  static double smoothed_DT = 0.07;
  static unsigned long last_time   = 0UL;
  static unsigned long last_delta  = 700UL;

  unsigned long current_time = micros();
  unsigned long delta = current_time - last_time;

  if (last_time == 0UL || delta > 10000000UL) {
      delta = last_delta;
  } else {
      last_delta = delta;
  }

  double raw_DT = static_cast<double>(delta) / 1000000.0;
  last_time = current_time;

  const double alpha = 0.3;
  smoothed_DT = alpha * raw_DT + (1.0 - alpha) * smoothed_DT;
  return smoothed_DT;
}

void fPrint(double var, int precision, int width, bool EOL) {
  Serial.printf("%+*.*f", width, precision, var);
  if (!EOL) Serial.print(",");
  else Serial.println();
}

bool brakeLightOn() {
  return analogReadMilliVolts(brake_real_PIN) > cur.brakeMv;
}

void logEvent(bool barNow) {
  static bool barPrev = false;
  uint32_t now = millis();
  portENTER_CRITICAL(&dataMux);
  if (barNow && !barPrev) {                       // bar just came on
    BrakeEvent &e = events[evHead];
    e.startMs = now; e.mph = CAN_raw_MPH; e.peak = (float)ax_brake;
    e.durMs = 0; e.src = brake_real ? 1 : 2; e.open = true;
    evHead = (evHead + 1) % EV_MAX;
    if (evCount < EV_MAX) evCount++;
  } else if (evCount > 0) {
    BrakeEvent &e = events[(evHead + EV_MAX - 1) % EV_MAX];
    if (e.open) {
      if ((float)ax_brake < e.peak) e.peak = (float)ax_brake;
      if (!barNow) { e.durMs = now - e.startMs; e.open = false; }
    }
  }
  portEXIT_CRITICAL(&dataMux);
  barPrev = barNow;
}

void brake_ops() {
  bool real = brakeLightOn();
  brake_real = real;
  if (real) digitalWrite(brake_bar_PIN, HIGH);

  static bool keep_brake_bar_off = false;
  bool bar = brake_bar;

  if (real) {
    brake_real_was_on = true;
    brake_bar_was_on = true;
    bar = true;
  } else {
    if (ax_brake <= cur.thr && !keep_brake_bar_off) {
      brake_bar_was_on = true;
      bar = true;
    }
    if (brake_real_was_on && !real) {
      bar = false;
      brake_bar_was_on = false;
      keep_brake_bar_off = true;
    }
    if (ax_brake > cur.upper) {
      bar = false;
      brake_bar_was_on = false;
      keep_brake_bar_off = false;
    }
    brake_real_was_on = false;
  }
  brake_bar = bar;

  bool testing = (long)(testBarUntil - millis()) > 0;
  if (bar) {
    if (!digitalRead(brake_bar_PIN) && cur.beep) {
      tone(beeper_PIN, BEEP_HZ, 100);           // runs in the background
    }
    digitalWrite(brake_bar_PIN, HIGH);
  } else {
    digitalWrite(brake_bar_PIN, testing ? HIGH : LOW);
  }
  logEvent(bar);
}

float get_raw_MPH() {
  static float raw_mph = 0.0f;
  if (!pollCAN()) return raw_mph;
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

// *****************  Web handlers  *****************************
String jsonEscape(const String &s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c < 0x20) o += ' ';
    else o += c;
  }
  return o;
}

void sendJson(const String &s) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", s);
}

void handleRoot() { server.send(200, "text/html", INDEX_HTML); }

void handleLive() {
  unsigned long last; uint32_t rx;
  portENTER_CRITICAL(&canMux); last = lastRxMillis; rx = rxCount; portEXIT_CRITICAL(&canMux);
  long age = rx ? (long)(millis() - last) : -1;
  bool sta = WiFi.status() == WL_CONNECTED;
  char buf[420];
  snprintf(buf, sizeof(buf),
    "{\"mph\":%.2f,\"acc\":%.3f,\"real\":%s,\"bar\":%s,\"rx\":%lu,\"age\":%ld,\"frames\":%lu,"
    "\"peak\":%.3f,\"up\":%lu,\"can\":%s,\"mon\":%s,\"apn\":%d,\"sta\":%s,\"ssid\":\"%s\",\"ip\":\"%s\",\"ver\":\"%s\"}",
    (double)CAN_raw_MPH, (double)CAN_Accel, brake_real ? "true" : "false", brake_bar ? "true" : "false",
    (unsigned long)rx, age, (unsigned long)totalFrames, (double)peakDecel, millis() / 1000UL,
    canOK ? "true" : "false", canMonitorOn ? "true" : "false", WiFi.softAPgetStationNum(),
    sta ? "true" : "false", jsonEscape(staSsid).c_str(), sta ? WiFi.localIP().toString().c_str() : "",
    FW_VERSION);
  sendJson(buf);
}

void handleGetSettings() {
  Settings s = getCfg();
  char buf[300];
  snprintf(buf, sizeof(buf),
    "{\"thr\":%.3f,\"upper\":%.3f,\"loop\":%d,\"mv\":%d,\"beep\":%s,"
    "\"def\":{\"thr\":%.3f,\"upper\":%.3f,\"loop\":%d,\"mv\":%d,\"beep\":%s}}",
    s.thr, s.upper, s.loopMs, s.brakeMv, s.beep ? "true" : "false",
    DEF_THRESHOLD, DEF_UPPER, DEF_LOOP_MS, DEF_BRAKE_MV, DEF_BEEPER_ON ? "true" : "false");
  sendJson(buf);
}

void sendErr(const char* msg) {
  sendJson(String("{\"ok\":false,\"err\":\"") + msg + "\"}");
}

void handlePostSettings() {
  if (!server.hasArg("thr") || !server.hasArg("upper") || !server.hasArg("loop") || !server.hasArg("mv")) {
    sendErr("Missing value"); return;
  }
  Settings s;
  s.thr = server.arg("thr").toDouble();
  s.upper = server.arg("upper").toDouble();
  s.loopMs = server.arg("loop").toInt();
  s.brakeMv = server.arg("mv").toInt();
  s.beep = server.arg("beep") == "1" || server.arg("beep") == "true";

  if (s.thr < -5.0 || s.thr > -0.05)       { sendErr("On threshold must be between -5.00 and -0.05"); return; }
  if (s.upper < -5.0 || s.upper > 0.0)     { sendErr("Off threshold must be between -5.00 and 0.00"); return; }
  if (s.thr >= s.upper)                    { sendErr("On threshold must be lower (more negative) than off threshold"); return; }
  if (s.loopMs < 20 || s.loopMs > 500)     { sendErr("Loop time must be 20 to 500 ms"); return; }
  if (s.brakeMv < 300 || s.brakeMv > 3000) { sendErr("Brake input level must be 300 to 3000 mV"); return; }

  prefs.begin("brake", false);
  prefs.putDouble("thr", s.thr);
  prefs.putDouble("upper", s.upper);
  prefs.putInt("loop", s.loopMs);
  prefs.putInt("mv", s.brakeMv);
  prefs.putBool("beep", s.beep);
  prefs.end();
  portENTER_CRITICAL(&dataMux); cfg = s; portEXIT_CRITICAL(&dataMux);
  sendJson("{\"ok\":true}");
}

void handleDefaults() {
  prefs.begin("brake", false); prefs.clear(); prefs.end();
  Settings s = {DEF_THRESHOLD, DEF_UPPER, DEF_LOOP_MS, DEF_BRAKE_MV, DEF_BEEPER_ON};
  portENTER_CRITICAL(&dataMux); cfg = s; portEXIT_CRITICAL(&dataMux);
  sendJson("{\"ok\":true}");
}

void handleTestBar()   { testBarUntil = millis() + 1500; sendJson("{\"ok\":true}"); }
void handleTestBeep()  { testBeep = true; sendJson("{\"ok\":true}"); }
void handleResetPeak() { resetPeak = true; sendJson("{\"ok\":true}"); }

void handleEvents() {
  BrakeEvent copy[EV_MAX]; int head, count;
  portENTER_CRITICAL(&dataMux);
  memcpy(copy, events, sizeof(events)); head = evHead; count = evCount;
  portEXIT_CRITICAL(&dataMux);
  uint32_t now = millis();
  String s = "{\"now\":" + String(now) + ",\"ev\":[";
  for (int k = 0; k < count; k++) {
    const BrakeEvent &e = copy[(head + EV_MAX - 1 - k) % EV_MAX];   // newest first
    if (k) s += ",";
    s += "{\"t\":" + String(e.startMs) + ",\"mph\":" + String(e.mph, 1) + ",\"pk\":" + String(e.peak, 2) +
         ",\"dur\":" + String(e.open ? (long)(now - e.startMs) : (long)e.durMs) +
         ",\"open\":" + (e.open ? "true" : "false") + ",\"src\":\"" + (e.src == 1 ? "Brake pedal" : "Slowing") + "\"}";
  }
  s += "]}";
  sendJson(s);
}

void handleCanMon() {
  bool on = server.arg("on") == "1";
  portENTER_CRITICAL(&canMux);
  if (on && !canMonitorOn) { canTableLen = 0; canTableFull = false; }
  canMonitorOn = on;
  portEXIT_CRITICAL(&canMux);
  sendJson(String("{\"ok\":true,\"on\":") + (on ? "true" : "false") + "}");
}

void handleCan() {
  static CanEntry copy[CAN_TABLE_MAX];
  int n; bool full;
  portENTER_CRITICAL(&canMux);
  n = canTableLen; full = canTableFull;
  memcpy(copy, canTable, sizeof(CanEntry) * n);
  portEXIT_CRITICAL(&canMux);
  uint32_t now = millis();
  String s; s.reserve(64 + n * 60);
  s = "{\"on\":" + String(canMonitorOn ? "true" : "false") + ",\"full\":" + (full ? "true" : "false") +
      ",\"now\":" + String(now) + ",\"ids\":[";
  char hex[3 * 8 + 1], idbuf[12];
  for (int i = 0; i < n; i++) {
    const CanEntry &e = copy[i];
    char *p = hex; *p = 0;
    for (int b = 0; b < e.dlc; b++) p += sprintf(p, b ? " %02X" : "%02X", e.data[b]);
    snprintf(idbuf, sizeof(idbuf), e.ext ? "%08lX" : "%03lX", (unsigned long)e.id);
    if (i) s += ",";
    s += "{\"id\":\"" + String(idbuf) + "\",\"n\":" + String(e.count) + ",\"d\":\"" + hex +
         "\",\"age\":" + String(now - e.lastMs) + "}";
  }
  s += "]}";
  sendJson(s);
}

void handleScan() {
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_FAILED) { WiFi.scanNetworks(true); sendJson("{\"status\":\"scanning\"}"); return; }
  if (n == WIFI_SCAN_RUNNING) { sendJson("{\"status\":\"scanning\"}"); return; }
  String s = "{\"status\":\"done\",\"nets\":[";
  bool first = true;
  for (int i = 0; i < n; i++) {
    String name = WiFi.SSID(i);
    if (name.length() == 0) continue;
    bool dup = false;
    for (int j = 0; j < i; j++) if (WiFi.SSID(j) == name) { dup = true; break; }
    if (dup) continue;
    if (!first) s += ",";
    first = false;
    s += "{\"ssid\":\"" + jsonEscape(name) + "\",\"rssi\":" + String(WiFi.RSSI(i)) + "}";
  }
  s += "]}";
  WiFi.scanDelete();
  sendJson(s);
}

void handleWifiSave() {
  String ssid = server.arg("ssid"), pass = server.arg("pass");
  if (ssid.length() == 0) { sendErr("Choose a network"); return; }
  prefs.begin("net", false); prefs.putString("ssid", ssid); prefs.putString("pass", pass); prefs.end();
  staSsid = ssid; staPass = pass;
  WiFi.disconnect(false);
  staTrying = false; lastStaAttempt = 0;     // wifiMaintain() connects on its next pass
  sendJson("{\"ok\":true}");
}

void handleWifiForget() {
  prefs.begin("net", false); prefs.clear(); prefs.end();
  staSsid = ""; staPass = "";
  WiFi.disconnect(false);
  staTrying = false;
  sendJson("{\"ok\":true}");
}

// Joins home Wi-Fi when it can; retries once a minute, gives each try 15 s.
// The hotspot stays up the whole time.
void wifiMaintain() {
  if (staSsid.length() == 0) return;
  if (WiFi.status() == WL_CONNECTED) { staTrying = false; return; }
  unsigned long now = millis();
  if (staTrying && now - lastStaAttempt > 15000) {
    WiFi.disconnect(false);
    staTrying = false;
  }
  if (!staTrying && (lastStaAttempt == 0 || now - lastStaAttempt > 60000)) {
    WiFi.begin(staSsid.c_str(), staPass.c_str());
    staTrying = true;
    lastStaAttempt = now;
  }
}

void webTask(void*) {
  for (;;) {
    server.handleClient();
    ArduinoOTA.handle();
    wifiMaintain();
    vTaskDelay(2);
  }
}

void startNetwork() {
  WiFi.persistent(false);
  WiFi.setHostname(HOSTNAME);              // must be set before Wi-Fi starts
  WiFi.mode(WIFI_AP_STA);
  WiFi.setAutoReconnect(false);
  WiFi.softAP(AP_SSID);                    // open hotspot, http://192.168.4.1

  ArduinoOTA.setHostname(HOSTNAME);        // also starts mDNS: brakelight.local
  ArduinoOTA.begin();
  MDNS.addService("http", "tcp", 80);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/live", HTTP_GET, handleLive);
  server.on("/settings", HTTP_GET, handleGetSettings);
  server.on("/settings", HTTP_POST, handlePostSettings);
  server.on("/defaults", HTTP_POST, handleDefaults);
  server.on("/test/bar", HTTP_POST, handleTestBar);
  server.on("/test/beep", HTTP_POST, handleTestBeep);
  server.on("/peak/reset", HTTP_POST, handleResetPeak);
  server.on("/events", HTTP_GET, handleEvents);
  server.on("/canmon", HTTP_POST, handleCanMon);
  server.on("/can", HTTP_GET, handleCan);
  server.on("/scan", HTTP_GET, handleScan);
  server.on("/wifi", HTTP_POST, handleWifiSave);
  server.on("/wifi/forget", HTTP_POST, handleWifiForget);
  server.onNotFound([]() { server.sendHeader("Location", "/"); server.send(302, "text/plain", ""); });
  server.begin();

  xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);
}

// *****************  Setup / loop  *****************************
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Brakelight ESP32 v" FW_VERSION " starting...");

  pinMode(brake_bar_PIN, OUTPUT);
  digitalWrite(brake_bar_PIN, LOW);
  pinMode(brake_real_PIN, INPUT);
  analogSetPinAttenuation(brake_real_PIN, ADC_11db);   // 0 - ~3.1 V range
  pinMode(beeper_PIN, OUTPUT);

  // ADM3055E: awake (STBY low) and silent (SILENT high) before CAN starts
  pinMode(CAN_STBY_PIN, OUTPUT);
  digitalWrite(CAN_STBY_PIN, LOW);
  pinMode(CAN_SILENT_PIN, OUTPUT);
  digitalWrite(CAN_SILENT_PIN, HIGH);

  loadSettings();
  cur = getCfg();
  if (cur.beep) tone(beeper_PIN, BEEP_HZ, 150);    // power-up beep

  Serial.print("Initializing CAN (TWAI, listen-only) at 500 kbps... ");
  canOK = startCAN();
  Serial.println(canOK ? "SUCCESS!" : "FAILED!");
  xTaskCreatePinnedToCore(canRxTask, "canrx", 4096, NULL, 3, NULL, 1);

  startNetwork();
  Serial.printf("Wi-Fi hotspot \"%s\" up: http://192.168.4.1\n", AP_SSID);
  if (staSsid.length()) Serial.printf("Will also join home Wi-Fi \"%s\" (http://%s.local)\n", staSsid.c_str(), HOSTNAME);
}

void loop() {
  unsigned long loopStart = millis();
  cur = getCfg();
  if (brakeLightOn()) digitalWrite(brake_bar_PIN, HIGH);

  float mph = get_raw_MPH();
  DT = get_DT();
  float acc = get_Accel(mph, DT);
  CAN_raw_MPH = mph;
  CAN_Accel = acc;

  if (resetPeak) { peakDecel = 0.0f; resetPeak = false; }
  if (mph > 1.0f && acc < peakDecel) peakDecel = acc;

  if (testBeep) { testBeep = false; tone(beeper_PIN, BEEP_HZ, 200); }

  unsigned long elapsed = millis() - loopStart;
  if (elapsed < (unsigned long)cur.loopMs) delay(cur.loopMs - elapsed);

  ax_brake = acc;
  brake_ops();

  fPrint(mph / 10, 7, 10, 0);
  fPrint(acc, 3, 7, 0);
  fPrint(DT, 4, 7, 0);
  fPrint(brake_real, 2, 6, 0);
  fPrint(brake_bar, 2, 6, 1);
}
