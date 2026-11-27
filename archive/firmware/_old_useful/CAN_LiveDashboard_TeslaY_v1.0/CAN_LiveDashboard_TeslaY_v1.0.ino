/* ======================================================================
   CAN_LiveDashboard_TeslaY_v1.3   <--- updated version
   ----------------------------------------------------------------------
   Adds:
     - Millisecond timestamp column in RAW_MODE
     - Format: ts,ID 0x...,Data: ...
   ====================================================================== */

#include <SPI.h>

// -------------------------------------------------------------------
// ANSI Colors
// -------------------------------------------------------------------
#define C_RESET   "\033[0m"
#define C_GREEN   "\033[32m"
#define C_YELLOW  "\033[33m"
#define C_CYAN    "\033[36m"
#define C_MAGENTA "\033[35m"

// ===============================================================
// MODE SWITCH
// true  = print raw CAN frames with timestamp
// false = print dashboard (MPH, Accel, Brake, Steer, SOC)
// ===============================================================
bool RAW_MODE = true;   // <--- flip this to switch modes


// -------------------------------------------------------------------
// CAN frame struct
// -------------------------------------------------------------------
struct CanFrame {
    uint16_t id;
    byte dlc;
    byte data[8];
};

// -------------------------------------------------------------------
// Known Tesla CAN IDs (publicly documented)
// -------------------------------------------------------------------
struct CanDesc {
    uint16_t id;
    const char *desc;
};

const CanDesc CAN_LOOKUP[] = {
    {0x118, "BMS: Pack Voltage / Current"},
    {0x132, "BMS: Cell Temperatures"},
    {0x154, "BMS: State of Charge"},
    {0x208, "Drive Inverter: Torque / RPM"},
    {0x209, "Drive Inverter: Torque Request"},
    {0x20A, "Drive Inverter: Motor Temperature"},
    {0x231, "Brake Pedal Position"},
    {0x232, "Brake Pressure"},
    {0x241, "Steering Angle"},
    {0x242, "Steering Torque"},
    {0x256, "Accelerator Pedal"},
    {0x257, "Gear Selector"},
    {0x258, "Vehicle Speed (ABS)"},
    {0x2A4, "Wheel Speeds FL/FR"},
    {0x2A5, "Wheel Speeds RL/RR"},
    {0x318, "Thermal: Coolant Temps"},
    {0x319, "Thermal: Pump Speeds"},
    {0x370, "Charger Status"},
    {0x371, "Charger Voltage/Current"},
    {0x3D2, "Autopilot: Lane Lines"},
    {0x3D3, "Autopilot: Lead Vehicle"},
    {0x3E9, "Autopilot: Steering Cmd"},
    {0x3EA, "Autopilot: Accel Cmd"},
    {0x3F0, "Body: Doors / Locks"},
    {0x3F2, "Body: Lights"},
    {0x3F3, "Body: Wipers"},
    {0x4A2, "TPMS: Tire Pressures"},
    {0x4A3, "TPMS: Temperatures"},
};
const int CAN_LOOKUP_COUNT = sizeof(CAN_LOOKUP) / sizeof(CAN_LOOKUP[0]);

const char* lookup_can_desc(uint16_t id) {
    for (int i = 0; i < CAN_LOOKUP_COUNT; i++)
        if (CAN_LOOKUP[i].id == id)
            return CAN_LOOKUP[i].desc;
    return "Unknown CAN ID";
}

// -------------------------------------------------------------------
// MCP2515 SPI low-level helpers
// -------------------------------------------------------------------
const int MCP_CS_PIN = 7;   // <-- your corrected CS pin

#define MCP_RESET       0xC0
#define MCP_READ        0x03
#define MCP_WRITE       0x02
#define MCP_BITMOD      0x05

#define CANSTAT   0x0E
#define CANCTRL   0x0F
#define CNF1      0x2A
#define CNF2      0x29
#define CNF3      0x28
#define CANINTE   0x2B
#define CANINTF   0x2C
#define RXB0CTRL  0x60
#define RXB0SIDH  0x61
#define RXB0SIDL  0x62
#define RXB0DLC   0x65
#define RXB0D0    0x66

void mcp_select()   { digitalWrite(MCP_CS_PIN, LOW); }
void mcp_unselect() { digitalWrite(MCP_CS_PIN, HIGH); }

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
// Dashboard variables
// -------------------------------------------------------------------
float g_mph = 0.0;
float g_accel_pct = 0.0;
float g_brake_pct = 0.0;
float g_steer_deg = 0.0;
float g_soc_pct = 0.0;

// -------------------------------------------------------------------
// Decode CAN frame
// -------------------------------------------------------------------
void decode_frame(const CanFrame &f) {
    switch (f.id) {
        case 0x258: { // ABS speed
            uint16_t raw = (f.data[0] << 8) | f.data[1];
            float kmh = raw * 0.1f;
            g_mph = kmh * 0.621371f;
            break;
        }
        case 0x256: { g_accel_pct = (f.data[0] / 255.0f) * 100.0f; break; }
        case 0x231: { g_brake_pct = (f.data[0] / 255.0f) * 100.0f; break; }
        case 0x241: {
            int16_t raw = (f.data[0] << 8) | f.data[1];
            g_steer_deg = raw * 0.1f;
            break;
        }
        case 0x154: { g_soc_pct = f.data[0]; break; }
    }
}

// -------------------------------------------------------------------
// Read one frame from RXB0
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
// Print CAN ID + description
// -------------------------------------------------------------------
void print_frame_info(const CanFrame &f) {
    Serial.print(C_CYAN "ID 0x");
    Serial.print(f.id, HEX);
    Serial.print(C_RESET "  →  ");
    Serial.println(lookup_can_desc(f.id));
}

// -------------------------------------------------------------------
// Print dashboard snapshot
// -------------------------------------------------------------------
void print_dashboard() {
    // Clear screen + move cursor home 
    Serial.print("\033[2J\033[H");
    
    Serial.print(C_GREEN "MPH: " C_RESET);
    Serial.print(g_mph, 1);
    Serial.println("   ****");

    Serial.print(C_YELLOW "Accel: " C_RESET);
    Serial.print(g_accel_pct, 1);
    Serial.println("%");

    Serial.print(C_MAGENTA "Brake: " C_RESET);
    Serial.print(g_brake_pct, 1);
    Serial.println("%");

    Serial.print("Steer: ");
    Serial.print(g_steer_deg, 1);
    Serial.println(" deg");

    Serial.print("SOC: ");
    Serial.print(g_soc_pct, 1);
    Serial.println("%\n");
}

// -------------------------------------------------------------------
// MCP2515 init
// -------------------------------------------------------------------
bool mcp_init() {
    mcp_reset();

    // Bit timing (500 kbps)
    mcp_write(CNF1, 0x00);
    mcp_write(CNF2, 0xF0);
    mcp_write(CNF3, 0x86);

    // Enable RX0 interrupt
    mcp_write(CANINTE, 0x01);

    // Accept all frames
    mcp_write(RXB0CTRL, 0x60);

    // *** LISTEN-ONLY MODE ***
    mcp_write(CANCTRL, 0x60);   // REQOP = 011 (listen-only)
    delay(10);

    // Confirm mode
    return ((mcp_read(CANSTAT) >> 5) & 0x07) == 3;
}


void print_raw_frame(const CanFrame &f, unsigned long ts) {
    Serial.print(ts);                // <-- added timestamp in ms
    Serial.print(",");
    Serial.print("ID 0x");
    Serial.print(f.id, HEX);
    Serial.print("  Data: ");

    for (int i = 0; i < f.dlc; i++) {
        if (f.data[i] < 16) Serial.print("0");
        Serial.print(f.data[i], HEX);
        Serial.print(" ");
    }
    Serial.println();
}

// -------------------------------------------------------------------
// Setup / Loop
// -------------------------------------------------------------------
unsigned long lastPrint = 0;

void setup() {
    Serial.begin(115200);
    while (!Serial) {}

    Serial.println("\n=== CAN Live Dashboard – Tesla Model Y v1.3 with ms timestamp ===");

    pinMode(MCP_CS_PIN, OUTPUT);
    mcp_unselect();

    SPI.begin();
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0)); // safer speed

    if (!mcp_init())
        Serial.println("MCP2515 init FAILED");
    else
        Serial.println("MCP2515 init OK");
}

void loop() {
    CanFrame f;

    // Drain all pending frames
    while (read_frame(f)) {
        unsigned long ts = millis();  // <-- timestamp when frame is read

        if (RAW_MODE) {
            // Print raw CAN frames with ms timestamp
            print_raw_frame(f, ts);
        } else {
            // Decode for dashboard mode
            decode_frame(f);
        }
    }

    // Dashboard mode prints at 10 Hz
    if (!RAW_MODE) {
        if (millis() - lastPrint >= 100) {
            lastPrint = millis();
            // Optional: add timestamp to dashboard if desired
            // Serial.print("ts: "); Serial.print(lastPrint); Serial.println(" ms");
            print_dashboard();
        }
    }
}