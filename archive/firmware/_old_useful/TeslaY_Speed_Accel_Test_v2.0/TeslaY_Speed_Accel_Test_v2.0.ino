/* ======================================================================
   TeslaY_Speed_Accel_Test_v2.0
   Complete test program for ItsyBitsy M4 + MCP2515
   - Drains buffer fully every loop cycle
   - Decodes speed from 0x257 (Python-proven formula)
   - Derived accel + EMA smoothing
   - Prints every 100 ms, even with delay(100)
   - "No CAN" every 5s if idle
   ====================================================================== */

#include <SPI.h>

// -------------------------------------------------------------------
// MCP2515 register defines
// -------------------------------------------------------------------
#define MCP_READ      0x03
#define MCP_WRITE     0x02
#define MCP_BITMOD    0x05
#define MCP_RESET     0xC0

#define CANSTAT       0x0E
#define CANCTRL       0x0F
#define CNF1          0x2A
#define CNF2          0x29
#define CNF3          0x28
#define CANINTE       0x2B
#define CANINTF       0x2C
#define RXB0CTRL      0x60
#define RXB0SIDH      0x61
#define RXB0SIDL      0x62
#define RXB0DLC       0x65
#define RXB0D0        0x66

#define CAN_MSGAVAIL  0x01

// -------------------------------------------------------------------
// CAN frame struct
// -------------------------------------------------------------------
struct CanFrame {
  uint16_t id;
  byte dlc;
  byte data[8];
};


// -------------------------------------------------------------------
// Pin & SPI helpers
// -------------------------------------------------------------------
const int CS_PIN = 7;

void mcp_select()   { digitalWrite(CS_PIN, LOW); }
void mcp_unselect() { digitalWrite(CS_PIN, HIGH); }

byte mcp_read(byte addr) {
  mcp_select();
  SPI.transfer(MCP_READ);
  SPI.transfer(addr);
  byte v = SPI.transfer(0x00);
  mcp_unselect();
  return v;
}

void mcp_write(byte addr, byte val) {
  mcp_select();
  SPI.transfer(MCP_WRITE);
  SPI.transfer(addr);
  SPI.transfer(val);
  mcp_unselect();
}

void mcp_bitmod(byte addr, byte mask, byte data) {
  mcp_select();
  SPI.transfer(MCP_BITMOD);
  SPI.transfer(addr);
  SPI.transfer(mask);
  SPI.transfer(data);
  mcp_unselect();
}

void mcp_reset() {
  mcp_select();
  SPI.transfer(MCP_RESET);
  mcp_unselect();
  delay(10);
}


// -------------------------------------------------------------------
// read_frame - your original function
// -------------------------------------------------------------------
bool read_frame(CanFrame &f) {
  if (!(mcp_read(CANINTF) & 0x01))
    return false;

  byte sidh = mcp_read(RXB0SIDH);
  byte sidl = mcp_read(RXB0SIDL);
  f.id = (sidh << 3) | (sidl >> 5);

  f.dlc = mcp_read(RXB0DLC) & 0x0F;
  for (byte i = 0; i < f.dlc; i++)
    f.data[i] = mcp_read(RXB0D0 + i);

  mcp_bitmod(CANINTF, 0x01, 0x00);
  return true;
}

// -------------------------------------------------------------------
// Speed + accel state
// -------------------------------------------------------------------
float CAN_MPH = 0.0f;
float CAN_Accel = 0.0f;
float DT = 0.0f;

static float prevSpeed = 0.0f;
static unsigned long prevTs = 0;
static float filteredAccel = 0.0f;
const float EMA_ALPHA = 0.4f;

unsigned long lastUpdateTs = 0;

// -------------------------------------------------------------------
// Setup
// -------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Tesla Y Speed/Accel Test v2.0 ===");
  Serial.println("Drains buffer fully every loop cycle");

  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);

  SPI.begin();

  mcp_reset();

  // Bit timing for 500 kbps (assumes 16 MHz crystal - change if needed)
  mcp_write(CNF1, 0x00);
  mcp_write(CNF2, 0xF0);
  mcp_write(CNF3, 0x86);

  mcp_write(CANINTE, 0x01);
  mcp_write(RXB0CTRL, 0x60);

  // Listen-only mode
  mcp_write(CANCTRL, 0x60);   // REQOP = 011
  delay(10);

  if ((mcp_read(CANSTAT) >> 5) & 0x07 == 3) {
    Serial.println("MCP2515 ready - listen-only mode");
  } else {
    Serial.println("MCP2515 mode error");
    while (1) delay(1000);
  }

  Serial.println("Waiting for 0x257 frames...");
}

// -------------------------------------------------------------------
// Loop
// -------------------------------------------------------------------
void loop() {
  unsigned long now = millis();

  CanFrame f;
  while (read_frame(f)) {
    if (f.id == 0x257 && f.dlc >= 3) {
      // Decode speed
      uint16_t raw = ((f.data[2] & 0xFF) << 4) | ((f.data[1] >> 4) & 0x0F);
      float kph = raw * 0.08f - 40.0f;
      CAN_MPH = max(0.0f, kph * 0.621371f);

      // Derived accel + dt
      float accel = 0.0f;
      DT = 0.0f;
      if (prevTs > 0) {
        DT = (now - prevTs) / 1000.0f;
        if (DT > 0.0f) {
          float deltaMPH = CAN_MPH - prevSpeed;
          float deltaMPS = deltaMPH * 0.44704f;
          accel = deltaMPS / DT;
        }
      }

      filteredAccel = EMA_ALPHA * accel + (1.0f - EMA_ALPHA) * filteredAccel;
      CAN_Accel = filteredAccel;

      prevSpeed = CAN_MPH;
      prevTs = now;
      lastUpdateTs = now;
    }
  }

  // Print latest values every 100 ms
  static unsigned long lastPrint = 0;
  if (now - lastPrint >= 100) {
    Serial.print(CAN_MPH, 3); Serial.print(",");
    Serial.print(CAN_Accel, 3); Serial.print(",");
    Serial.println(DT, 3);
    lastPrint = now;
  }

  // No recent 0x257
  if (now - lastUpdateTs >= 5000) {
    Serial.println("No CAN (no recent 0x257)");
  }

  // Emulate BrakeLight loop timing
  delay(100);
}