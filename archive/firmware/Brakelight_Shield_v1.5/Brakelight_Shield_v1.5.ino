

// Brakelight_Shield_v1.5  
// Lots of changes but now CAN reading is screwed up.
// will Archive

// Brakelight_Shield_v1.4 
// tuned, disconnected BNO085 but left all coding (unused)
// archive

// Brakelight_Shield_v1.3 - continuing from v1.2 
// Fully assembled unit - everything works
// Program works perfectly, any more is just tuning and playing around.
// Archive


// Work on Shell handling during reading
// Need to finish hardware, but just use CAN_MPH for now
// 


// Brakelight_Shield_v1.2 - continuing from v1.1
// reviving shell from Brakelight_Full_BNO_v5.7
// writes and reads well - archiving

// Brakelight_Full_BNO_v5.7 - Work on turns - Made boolean curve_on to detect turns.
  // curve_on incomplete - haven't used it yet.
  // Archive - Ordered Shield to get MPH from car.  
  // Changing program name to Brakelight_Shield_v1.0


// Brakelight_Full_BNO_v5.6 - Abandoned external fusion model.  Back to Game vector
  // external fusion led to the old drift problems.
  // Calibration still has problems, new trip didn't save values.
  // No turn correction here, sometimes works and sometimes not.
  // Archiving before work on turns.

// Brakelight_Full_BNO_v5.4 - may need more tuning, stripped out linear reports.
  // doesn't work well but has all the basics. Going to try new code based on a mechanical
  // model passed by Grok - Archive

// Brakelight_Full_BNO_v5.3 - Working good on test data , may need tuning, too sensitive
//  Tuned some, tried linear reports - worthless.  WIll delete code next version - Archive

// Brakelight_Full_BNO_v5.2 - renaming variables
    // See if there is a difference in road trip ops vs data ops.  Seems different
    // Worked through calibration problems and the way slopes are used to trigger.
    //  Archived



#include <Wire.h>  // Ensure this is at top
#include <SdFat.h>
#include <vector>     // Add this at the top of your sketch if not already included
#include <algorithm>  // For std::sort
#include <Adafruit_BNO08x.h>
#include <math.h>    // For M_PI, sin, asin, constrain
#include <string.h>  // For strncpy
#include <Adafruit_DotStar.h>
#include <SPI.h>   // Needed for software SPI on non-hardware pins
#include <string>  // Still required
#include <cmath>      // For std::round
#include <FlashStorage.h>  // for calibration storage (SD not)
#include <SAMD51_InterruptTimer.h>
#include <CAN.h>

// Debug and modes
bool        debug_mode = 0;
const bool   read_mode = 0;
const bool  write_mode = 0;
const bool    sim_mode = 0;  // won't work in read
const bool   beeper_on = 1;
const bool USE_SD_FOR_CAL = 1;   // true during development, false in final production
//const bool calibration = 1;

Adafruit_BNO08x bno08x;
sh2_SensorValue_t sensorValue;
SdFat sd;


// ********************  For CAN readings *************************

const unsigned long TARGET_ID = 0x257;    // MPH
//const unsigned long TARGET_ID = 0x3AB;    // Change to 0x3AB for stationary testing
//const unsigned long TARGET_ID = 0x132;    // Change to 0x3AB for stationary testing
TC_Timer TC3_Timer;                       // Timer instance
volatile float CAN_MPH = 0.0f;
float CAN_Accel = 0.0f;
float CAN_DT = 0.0f;  // not used anymore but stored
volatile int newTargetData = 0;   // now a counter: 0 = fresh frame, >0 = how many ticks since last fresh frame
volatile uint8_t  targetBuffer[8] = {0};
volatile uint32_t rxCount         = 0;
volatile unsigned long lastRxMillis = 0;
volatile uint32_t isrCount        = 0;
const int CS_PIN = 7;
const int INT_PIN = 5;

// ******************** End CAN readings *************************

// ******************** Tuneable parameters  *********************
static const uint8_t CAL_VALID = 0xAB;
static const unsigned long WINDOW_MS = 5000;
static const int REQUIRED_PRESS_COUNT = 5;
double brake_bar_threshold = -0.7;  // will change in detach mode
double brake_bar_upper_limit = -0.4;  // will change in detach mode
const int MPU_READINGS = 3;  
const int chipSelect = 2;  // SD card CS pin (D10 on Flora)
const int BACKTRACK = 200;  // key B in read_mode


// Persisted calibration payload
typedef struct {
  uint8_t validFlag;  // 0xAB when calibration is valid
  float qInstall_w;
  float qInstall_x;
  float qInstall_y;
  float qInstall_z;
} CalibrationPayload;

// Flash storage object (one slot for the payload)
FlashStorage(calStore, CalibrationPayload);

// BNO report variables : Do Not Modify outside of read_BNO()
double ax_raw_avg_bno = 0.00, ay_raw_avg_bno = 0.00, az_raw_avg_bno = 0.00;
double ax_lin_avg_bno = 0.00, ay_lin_avg_bno = 0.00, az_lin_avg_bno = 0.00;  // not used but in SD datafile as zero
double qw_last_bno = 0.00, qx_last_bno = 0.00, qy_last_bno = 0.00, qz_last_bno = 0.00;
double gx_gyro_last_bno = 0.00, gy_gyro_last_bno = 0.00, gz_gyro_last_bno = 0.00;  // not used anymore
double all_cal_bno = 0.00;


// Globals
double qw_norm = 0.00, qx_norm = 0.00, qy_norm = 0.00, qz_norm = 0.00;
bool brake_real = false, brake_bar = false;
double ax_lin_avg_filt = 0.00, ay_lin_avg_filt = 0.00, az_lin_avg_filt = 0.00;

double ax_brake = 0.00;
//bool raw_slope_neg = false;

double ax_raw_avg_filt = 0.0, ay_raw_avg_filt = 0.0, az_raw_avg_filt = 0.0;
double ax_raw_avg_filt_g_rot = 0.0, ay_raw_avg_filt_g_rot = 0.0, az_raw_avg_filt_g_rot = 0.0 ;
double pitch_deg = 0.00, pitch_rad = 0.0, gx = 0.0, gy = 0.0, gz = 0.0;

// Installation quaternion (vehicle-frame alignment)
// Declared at file scope so both cal_and_brakeCheck() and filter_calc_BNO_Globals() can access
float qInstall_w = 1.0f;
float qInstall_x = 0.0f;
float qInstall_y = 0.0f;
float qInstall_z = 0.0f;



#define MARK_POSITIONS_SIZE 1000  // Define array size as a constant
#define NUMPIXELS 1               // It's just one onboard LED
// DotStarPins: Data = 8, Clock = 6 (as per ItsyBitsy M4 pinout)
#define DATAPIN 8
#define CLOCKPIN 6
#define button_A A3
#define button_B A2
#define button_C A1
#define button_D A0
#define EEPROM_SIZE 64
#define brake_real_PIN 10
#define brake_bar_PIN 9
#define beeper_PIN 12


// Initialize the strip: numPixels, dataPin, clockPin, colorOrder
Adafruit_DotStar strip(NUMPIXELS, DATAPIN, CLOCKPIN, DOTSTAR_BRG);


// global parameters
uint32_t mark_positions[MARK_POSITIONS_SIZE];  // Global array declaration
uint32_t mark_index;                           // Global index variable
bool start_writing = false;
bool stopped = false;
int skip_mark = 10000;  //10000 is the reset value which won't be acted on
char mark_event[4];
bool mark_data = false;  //, brake_real, brake_bar, brake_bar_throwAway = false;
bool brake_real_sim = false;
int current_mark_index = 0;
String str_current_mark_index = "";
unsigned long last_time = 0;
double DT = 0;                // Delta time in seconds
unsigned long timestamp = 0;  // Matches DataRecord’s unsigned long timestamp
static uint8_t writeCount = 0;
bool simulate_five_B = false;

bool brake_real_was_on = false;
bool brake_bar_was_on = false;
double ax_slope = 0.0;
File dataFile, markedFile;
String dataName = "data.csv";
String markedName = "marked.csv";  // Defaults. Read_mode mat select others
int selection = 0;

#pragma pack(push, 1)
struct DataRecord {
  bool dr_mark_data;           // 1 byte
  bool dr_brake_real;          // 1 byte
  double dr_ax_raw_avg_bno;        // 8 bytes
  double dr_ay_raw_avg_bno;        // 8 bytes
  double dr_az_raw_avg_bno;        // 8 bytes
  double dr_CAN_MPH;            // 8 bytes  
  double dr_CAN_Accel;            // 8 bytes  
  double dr_CAN_DT;            // 8 bytes  
  double dr_qw_last_bno;           // 8 bytes
  double dr_qx_last_bno;           // 8 bytes
  double dr_qy_last_bno;           // 8 bytes
  double dr_qz_last_bno;           // 8 bytes
  double dr_gx_gyro_last_bno;      // 8 bytes   // not used anymore
  double dr_gy_gyro_last_bno;      // 8 bytes   // not used anymore
  double dr_gz_gyro_last_bno;      // 8 bytes   // not used anymore
  char dr_mark_event[4];       // 4 bytes
  unsigned long dr_timestamp;  // 4 bytes
  double dr_DT;                // 8 bytes
  double dr_all_cal_bno;           // 8 bytes  
};                             // Total: **138 bytes** (+24)
#pragma pack(pop)

std::vector<DataRecord> dataBuffer;  // RAM buffer for records
const size_t BUFFER_LIMIT = 1000;    // ~37s at 25ms DT; tune if needed

volatile bool buttonPressed[4] = { false, false, false, false };
// 3=button_A(A resume), 2=button_B(B stop), 1=button_C(C full start), 0=button_D(D full stop)
bool xxx = false;  // deletes datafiles
double DT_frozen = 0.0;
double theta = 0.0;

// filter globals
//double ara_long_term = 0.00;
//double ara_slope = 0.00;
bool is_accel = 0.00;
int BNOstability = 0;
double estimated_speed = 0.0;  // m/s
//double ax_raw_real = 0;
double ax_real_confirm = 0;

// permanent tuneables
double numberX = 9;  // speed of playback , 9 is same as when written
double numberY = 0;  // turns on / off debug_mode
double numberZ = 0; // spare


// // *****************  END GLOBAL  *****************************

/*
void handleSerialCommands() {
  extern double numberA, numberB, numberC, numberD, numberE, numberF, numberG, numberX, numberY, numberZ;
  extern bool simulate_five_B;     // <-- ensure this is declared globally
  extern bool brake_real_sim;      // existing
  extern bool brake_real_was_on;   // existing
  static int last_skip_mark = 0;

  if (!Serial.available()) return;
  String input = Serial.readStringUntil('\n');
  input.trim();
  input.toUpperCase();  // "bbbbb" -> "BBBBB"

  // --- Global hotkeys (work in all modes) ---
  if (input == "BBBBB") {

    //Serial.print("made it here - 5 - ");

    simulate_five_B = true;      // your requested flag
    return; // don't let mode-specific blocks consume this
  }

  // Handle numeric assignment (e.g., NA123.45)
  if (input.length() > 2) {
    String varPrefix = input.substring(0, 2);
    String varValueStr = input.substring(2);
    double value = varValueStr.toDouble();
    if (value != 0.0 || varValueStr == "0.0" || varValueStr == "0") {
      if (varPrefix == "NA") { numberA = value; return; }
      if (varPrefix == "NB") { numberB = value; return; }
      if (varPrefix == "NC") { numberC = value; return; }
      if (varPrefix == "ND") { numberD = value; return; }
      if (varPrefix == "NE") { numberE = value; return; }
      if (varPrefix == "NF") { numberF = value; return; }
      if (varPrefix == "NG") { numberG = value; return; }
      if (varPrefix == "NX") { numberX = value; return; }
      if (varPrefix == "NY") { numberY = value; return; }
      if (varPrefix == "NZ") { numberZ = value; return; }
    }
  }

  // --- Mode-specific commands ---
  if (write_mode) {
    if (input == "") {
      if (!stopped) {
        if (!dataBuffer.empty()) {
          dataBuffer.pop_back();
        }
        strcpy(mark_event, "SL");
        mark_data = true;
        write_SD_data();
        flushBufferToSD();
        stopped = true;
        DT_frozen = DT;
      } else {
        stopped = false;
        DT_frozen = 0.0;
      }
    } else if (input == "HUP") {  // hill up
      strcpy(mark_event, "HUP");
      mark_data = true;

    } else if (input == "HDN") {  // hill down
      strcpy(mark_event, "HDN");
      mark_data = true;

    } else if (input == "WON") {  // Want light on
      strcpy(mark_event, "WON");
      mark_data = true;

    } else if (input == "WOF") {  // Want light off
      strcpy(mark_event, "WOF");
      mark_data = true;

    } else if (input == "RTN") {  // right turn
      strcpy(mark_event, "RTN");
      mark_data = true;

    } else if (input == "LTN") {  // left turn
      strcpy(mark_event, "LTN");
      mark_data = true;

    } else if (input == "B") {  // simulate single brake press (write mode)
      brake_real_sim = true;
      brake_real_was_on = false;

    } else if (input == "XXX") {
      Serial.println("This will delete ALL datafiles, are you sure?  Press 'Y', 'C' to cancel. ");
      xxx = true;
      return;

    } else if (input == "P") {
      Serial.println();
      printCSVData();
      Serial.println();
      return;

    } else if (input == "Y") {
      deleteAllFiles();

    } else if (input == "C") {
      start_writing = true;
      xxx = false;
      stopped = false;
    }

  } else { // read_mode - not write_mode
    if (input == "" || input == "'") {
      stopped = !stopped;
    }
  }

  if (read_mode) {
    //Serial.println("made it here - 16a ");
    if (input.startsWith("S")) {
      skip_mark = 10000;
      if (input.length() >= 2 && input.length() <= 4) {
        String numStr = input.substring(1);
        skip_mark = numStr.toInt();
        last_skip_mark = skip_mark;
      } else {
        if (input.length() == 1) skip_mark = current_mark_index + 1;
      }

    } else if (input == "B") {  // backtrack in playback
      skip_mark = -BACKTRACK;

      // number 0 to 9 input
    } else if (input.length() == 1 && isDigit(input[0])) {
        // input is exactly one character and it is '0' to '9'
        numberX = input.toDouble();

    } else if (input.startsWith("D")) {
      if (input.length() >= 2 && input.length() <= 4) {
        String numStr = input.substring(1);
        selection = numStr.toInt();
      } else {
        if (input.length() == 1) selection = -1;
      }
    }
  }

  if (input == "L") {
    listSDFiles();

  } else if (input == "Z") {
    flushBufferToSD();
    dataFile.close();
    markedFile.close();
    digitalWrite(13, LOW);
    Serial.println();
    Serial.println();
    Serial.println("Files closed, buffer flushed, serial closed.");
    Serial.println();
    if (Serial.available() > 0) {
      String command = Serial.readStringUntil('\n');
      command.trim();
      Serial.end();
    }
    NVIC_SystemReset();
    while (1) ;
  }
}*/

void handleSerialCommands() {
  extern double numberA, numberB, numberC, numberD, numberE, numberF, numberG, numberX, numberY, numberZ;
  extern bool simulate_five_B;     // <-- ensure this is declared globally
  extern bool brake_real_sim;      // existing
  extern bool brake_real_was_on;   // existing
  static int last_skip_mark = 0;

  if (!Serial.available()) return;
  String input = Serial.readStringUntil('\n');
  input.trim();
  input.toUpperCase();  // "bbbbb" -> "BBBBB"

  // --- Global hotkeys (work in all modes) ---
  if (input == "BBBBB") {
    simulate_five_B = true;      // your requested flag
    return; // don't let mode-specific blocks consume this
  }

  // Handle numeric assignment (e.g., NA123.45)
  if (input.length() > 2) {
    String varPrefix = input.substring(0, 2);
    String varValueStr = input.substring(2);
    double value = varValueStr.toDouble();
    if (value != 0.0 || varValueStr == "0.0" || varValueStr == "0") {
      if (varPrefix == "NA") { numberA = value; return; }
      if (varPrefix == "NB") { numberB = value; return; }
      if (varPrefix == "NC") { numberC = value; return; }
      if (varPrefix == "ND") { numberD = value; return; }
      if (varPrefix == "NE") { numberE = value; return; }
      if (varPrefix == "NF") { numberF = value; return; }
      if (varPrefix == "NG") { numberG = value; return; }
      if (varPrefix == "NX") { numberX = value; return; }
      if (varPrefix == "NY") { numberY = value; return; }
      if (varPrefix == "NZ") { numberZ = value; return; }
    }
  }

  // --- Mode-specific commands ---
  if (write_mode) {
    if (input == "") {
      if (!stopped) {
        if (!dataBuffer.empty()) {
          dataBuffer.pop_back();
        }
        strcpy(mark_event, "SL");
        mark_data = true;
        write_SD_data();
        flushBufferToSD();
        stopped = true;
        DT_frozen = DT;
      } else {
        stopped = false;
        DT_frozen = 0.0;
      }
    } else if (input == "HUP") {  // hill up
      strcpy(mark_event, "HUP");
      mark_data = true;

    } else if (input == "HDN") {  // hill down
      strcpy(mark_event, "HDN");
      mark_data = true;

    } else if (input == "WON") {  // Want light on
      strcpy(mark_event, "WON");
      mark_data = true;

    } else if (input == "WOF") {  // Want light off
      strcpy(mark_event, "WOF");
      mark_data = true;

    } else if (input == "RTN") {  // right turn
      strcpy(mark_event, "RTN");
      mark_data = true;

    } else if (input == "LTN") {  // left turn
      strcpy(mark_event, "LTN");
      mark_data = true;

    } else if (input == "P") {  // simulate single brake press (write mode)
      brake_real_sim = true;
      brake_real_was_on = false;

    } else if (input == "XXX") {
      Serial.println("This will delete ALL datafiles, are you sure?  Press 'YYY', 'C' to cancel. ");
      xxx = true;
      return;

    } else if (input == "YYY" ) {
      //Serial.println("made it here - 20 ");
      deleteAllFiles();
      xxx = false;
      return;

    } else if (input == "P") {
      Serial.println();
      printCSVData();
      Serial.println();
      return;

    } else if (input == "C") {
      start_writing = true;
      xxx = false;
      stopped = false;
    
    } else if (input == "" || input == "'") {
        stopped = !stopped;
      

    // ── New: Simulate remote button presses A–D by setting ISR flags directly
    } else if (input.length() == 1) {
      char ch = input[0];
      ch = toupper(ch);  // make case-insensitive
      switch (ch) {
        case 'A':
          buttonPressed[3] = true;  // A3 → index 3
          Serial.println("Simulated Button A pressed (flag set)");
          break;
        case 'B':
          buttonPressed[2] = true;  // A2 → index 2
          Serial.println("Simulated Button B pressed (flag set)");
          break;
        case 'C':
          buttonPressed[1] = true;  // A1 → index 1
          Serial.println("Simulated Button C pressed (flag set)");
          break;
        case 'D':
          buttonPressed[0] = true;  // A0 → index 0
          Serial.println("Simulated Button D pressed (flag set)");
          break;
        default:
          break;
      }
    }
  }

  if (read_mode) {
    //Serial.println("made it here - 16a ");
    if (input.startsWith("S")) {
      skip_mark = 10000;
      if (input.length() >= 2 && input.length() <= 4) {
        String numStr = input.substring(1);
        skip_mark = numStr.toInt();
        last_skip_mark = skip_mark;
      } else {
        if (input.length() == 1) skip_mark = current_mark_index + 1;
      }

    } else if (input == "B") {  // backtrack in playback
      skip_mark = -BACKTRACK;

      // number 0 to 9 input
    } else if (input.length() == 1 && isDigit(input[0])) {
        // input is exactly one character and it is '0' to '9'
        numberX = input.toDouble();

    } else if (input.startsWith("D")) {
      if (input.length() >= 2 && input.length() <= 4) {
        String numStr = input.substring(1);
        selection = numStr.toInt();
      } else {
        if (input.length() == 1) selection = -1;
      }
    }
  }

  if (input == "L") {
    listSDFiles();

  } else if (input == "Z") {
    flushBufferToSD();
    dataFile.close();
    markedFile.close();
    digitalWrite(13, LOW);
    Serial.println();
    Serial.println();
    Serial.println("Files closed, buffer flushed, serial closed.");
    Serial.println();
    if (Serial.available() > 0) {
      String command = Serial.readStringUntil('\n');
      command.trim();
      Serial.end();
    }
    NVIC_SystemReset();
    while (1) ;
  }
}

bool write_SD_data() {
  static int bufferCount = 0;

  digitalWrite(13, stopped ? LOW : HIGH);
  if (!write_mode || stopped) return false;

  DataRecord record = {0};

  // *** FILL FIELDS IN STRUCT ORDER ***
  record.dr_mark_data = mark_data;
  record.dr_brake_real = brake_real;
  record.dr_ax_raw_avg_bno = ax_raw_avg_bno;
  record.dr_ay_raw_avg_bno = ay_raw_avg_bno;
  record.dr_az_raw_avg_bno = az_raw_avg_bno;
  record.dr_CAN_MPH = CAN_MPH;  
  record.dr_CAN_Accel = CAN_Accel;  
  record.dr_CAN_DT = CAN_DT;  
  record.dr_qw_last_bno = qw_last_bno;
  record.dr_qx_last_bno = qx_last_bno;
  record.dr_qy_last_bno = qy_last_bno;
  record.dr_qz_last_bno = qz_last_bno;
  record.dr_gx_gyro_last_bno = 0.0;  // not used anymore
  record.dr_gy_gyro_last_bno = 0.0;  // not used anymore
  record.dr_gz_gyro_last_bno = 0.0;  // not used anymore
  strncpy(record.dr_mark_event, mark_event, 3);
  record.dr_mark_event[3] = '\0';
  record.dr_timestamp = timestamp;
  record.dr_DT = DT;
  record.dr_all_cal_bno = all_cal_bno;

  // *** CSV fPrint = STRUCT ORDER ***
  if (false) {
    //Serial.print(record.dr_mark_data ? "1" : "0", 0); Serial.print(",");  // *** BOOL FIX ***
    //Serial.print(record.dr_brake_real ? "1" : "0", 0); Serial.print(","); // *** BOOL FIX ***

    fPrint(mark_data, 0, 2, 0);
    fPrint(brake_real, 0, 2, 0);
    fPrint(record.dr_ax_raw_avg_bno, 4, 8, 0);
    fPrint(record.dr_ay_raw_avg_bno, 4, 8, 0);
    fPrint(record.dr_az_raw_avg_bno, 4, 8, 0);
    fPrint(record.dr_CAN_MPH, 4, 8, 0);  
    fPrint(record.dr_CAN_Accel, 4, 8, 0);  
    fPrint(record.dr_CAN_DT, 4, 8, 0);  
    fPrint(record.dr_qw_last_bno, 4, 8, 0);
    fPrint(record.dr_qx_last_bno, 4, 8, 0);
    fPrint(record.dr_qy_last_bno, 4, 8, 0);
    fPrint(record.dr_qz_last_bno, 4, 8, 0);
    fPrint(record.dr_gx_gyro_last_bno, 4, 8, 0);  // not used anymore
    fPrint(record.dr_gy_gyro_last_bno, 4, 8, 0);  // not used anymore
    fPrint(record.dr_gz_gyro_last_bno, 4, 8, 0);  // not used anymore
    
    Serial.printf("%-3s", record.dr_mark_event); Serial.print(",");  // *** MIDDLE ***
    fPrint(record.dr_timestamp / 1000.0, 0, 8, 0);                   // *** AFTER ***
    fPrint(record.dr_DT, 4, 7, 0);
    fPrint(record.dr_all_cal_bno, 0, 5, 1);  // EOL
  }

  dataBuffer.push_back(record);
  bufferCount++;

  if (bufferCount % 1000 == 0) {
    Serial.print("Buffered "); Serial.print(dataBuffer.size()); Serial.println(" records");
  }

  if (dataBuffer.size() >= BUFFER_LIMIT) {
    flushBufferToSD();
    bufferCount = 0;
  }

  return true;
}

bool readRecord() {
  if (!read_mode || !dataFile) return false;
  digitalWrite(13, HIGH);

  String line = dataFile.readStringUntil('\n');
  if (line.length() == 0) return false;

  line.trim();
  line.replace("\r", "");

  // *** 19 FIELDS - CORRECT ORDER ***
  int fieldCount = 0;
  DataRecord record = {0};  // *** ZEROED ***
  int commaPos = 0;
  String field;
  
  while (commaPos >= 0 && fieldCount < 19) {
    int nextComma = line.indexOf(',', commaPos);
    if (nextComma == -1) nextComma = line.length();
    field = line.substring(commaPos, nextComma);
    field.trim();

    switch (fieldCount) {
      case 0: record.dr_mark_data = field.toInt(); break;
      case 1: record.dr_brake_real = field.toInt(); break;
      case 2: record.dr_ax_raw_avg_bno = field.toDouble(); break;
      case 3: record.dr_ay_raw_avg_bno = field.toDouble(); break;
      case 4: record.dr_az_raw_avg_bno = field.toDouble(); break;
      case 5: record.dr_CAN_MPH = field.toDouble(); break;  
      case 6: record.dr_CAN_Accel = field.toDouble(); break; 
      case 7: record.dr_CAN_DT = field.toDouble(); break;  
      case 8: record.dr_qw_last_bno = field.toDouble(); break;
      case 9: record.dr_qx_last_bno = field.toDouble(); break;
      case 10: record.dr_qy_last_bno = field.toDouble(); break;
      case 11: record.dr_qz_last_bno = field.toDouble(); break;
      case 12: record.dr_gx_gyro_last_bno = field.toDouble(); break;  // not used anymore
      case 13: record.dr_gy_gyro_last_bno = field.toDouble(); break;  // not used anymore
      case 14: record.dr_gz_gyro_last_bno = field.toDouble(); break;  // not used anymore
      case 15: 
        strncpy(record.dr_mark_event, field.c_str(), 3);
        record.dr_mark_event[3] = '\0';
        break;
      case 16: record.dr_timestamp = strtoul(field.c_str(), NULL, 10); break;
      case 17: record.dr_DT = field.toDouble(); break;
      case 18: record.dr_all_cal_bno = field.toDouble(); break;
    }

    fieldCount++;
    commaPos = nextComma + 1;
  }

  if (fieldCount < 19) {
    Serial.print("Parse failure: "); Serial.print(fieldCount); Serial.println(" fields");
    digitalWrite(13, LOW);
    return false;
  }

  // Assign to globals
  mark_data = record.dr_mark_data;
  brake_real = record.dr_brake_real;
  ax_raw_avg_bno = record.dr_ax_raw_avg_bno;
  ay_raw_avg_bno = record.dr_ay_raw_avg_bno;
  az_raw_avg_bno = record.dr_az_raw_avg_bno;
  CAN_MPH = record.dr_CAN_MPH;  
  CAN_Accel = record.dr_CAN_Accel;  
  CAN_DT = record.dr_CAN_DT;  
  qw_last_bno = record.dr_qw_last_bno;
  qx_last_bno = record.dr_qx_last_bno;
  qy_last_bno = record.dr_qy_last_bno;
  qz_last_bno = record.dr_qz_last_bno;
  gx_gyro_last_bno = record.dr_gx_gyro_last_bno;  // not used anymore
  gy_gyro_last_bno = record.dr_gy_gyro_last_bno;  // not used anymore
  gz_gyro_last_bno = record.dr_gz_gyro_last_bno;  // not used anymore
  strcpy(mark_event, record.dr_mark_event);  
  timestamp = record.dr_timestamp;
  DT = record.dr_DT;
  all_cal_bno = record.dr_all_cal_bno;

  // *** fPrint MATCHES NEW ORDER ***
  if (false) {
    fPrint(mark_data, 0, 2, 0);
    fPrint(brake_real, 0, 2, 0);
    fPrint(ax_raw_avg_bno, 4, 8, 0);
    fPrint(ay_raw_avg_bno, 4, 8, 0);
    fPrint(az_raw_avg_bno, 4, 8, 0);
    fPrint(CAN_MPH, 4, 8, 0);  
    fPrint(CAN_Accel, 4, 8, 0);  
    fPrint(CAN_DT, 4, 8, 0);  
    fPrint(qw_last_bno, 4, 8, 0);
    fPrint(qx_last_bno, 4, 8, 0);
    fPrint(qy_last_bno, 4, 8, 0);
    fPrint(qz_last_bno, 4, 8, 0);
    fPrint(gx_gyro_last_bno, 4, 8, 0);  // not used anymore
    fPrint(gy_gyro_last_bno, 4, 8, 0);  // not used anymore
    fPrint(gz_gyro_last_bno, 4, 8, 0);  // not used anymore
    Serial.printf("%-3s", mark_event); Serial.print(",");
    fPrint(timestamp / 1000.0, 0, 6, 0);         
    fPrint(DT, 4, 8, 0);                          
    fPrint(all_cal_bno, 0, 5, 1);                          // EOL
  }
  if (DT > 0.2) DT = 0.09;
  
  if (numberX < 9) {  // number 9 puts delay back to DT
    delay(numberX * 20); 
    //Serial.print("made it here - 19 : numberX = "); Serial.println(numberX);
  }  
  else delay(DT * 1000);
  
  digitalWrite(13, LOW);
  return true;
}


void switchFileMode(File& file, String filename, uint8_t mode) {
  bool filenameChanged = false;  // Optional: Track if switching files (for logging)

  if (file) {
    file.flush();  // Sync any buffered data before close
    file.close();  // Close current
  }

  // Optional: Compare to previous filename if you track it globally (e.g., String currentDataName;)
  // if (currentDataName != filename) { filenameChanged = true; currentDataName = filename; }

  // Create a const char* from the String for reliable opening
  const char* filePath = filename.c_str();
  file = sd.open(filePath, mode);  // Reopen in mode (FILE_READ or FILE_WRITE)—handles new or same file

  if (!file) {
    Serial.println("Re-open failed: " + filename);
  } else {
    String modeStr = (mode == FILE_READ ? "READ" : "WRITE");
    Serial.println("Switched to " + filename + " in " + modeStr + " mode.");
    if (filenameChanged) Serial.println("  (New file selected)");
  }
}

void flushBufferToSD() {
  if (dataBuffer.empty() || !dataFile) return;

  Serial.println("Flushing buffer to SD...");

  // disable CAN timer interrupt during flush (as discussed earlier)
  NVIC_DisableIRQ(TC3_IRQn);

  if (dataFile.size() == 0) {
    dataFile.println(F("mark_data,brake_real,..."));  // your header
  }

  char line[384];

  // Capture the count BEFORE flushing/clearing
  size_t numRecords = dataBuffer.size();

  for (const auto& r : dataBuffer) {
    snprintf(line, sizeof(line),
      "%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%-3s,%lu,%.6f,%.1f",
      (int)r.dr_mark_data,
      (int)r.dr_brake_real,
      r.dr_ax_raw_avg_bno, r.dr_ay_raw_avg_bno, r.dr_az_raw_avg_bno,
      r.dr_CAN_MPH, r.dr_CAN_Accel, r.dr_CAN_DT,
      r.dr_qw_last_bno, r.dr_qx_last_bno, r.dr_qy_last_bno, r.dr_qz_last_bno,
      r.dr_gx_gyro_last_bno, r.dr_gy_gyro_last_bno, r.dr_gz_gyro_last_bno,
      r.dr_mark_event,  // add .c_str() if it's String
      r.dr_timestamp,
      r.dr_DT,
      r.dr_all_cal_bno
    );

    dataFile.println(line);
  }

  dataFile.flush();

  // Now print the real count
  Serial.print("Flushed ");
  Serial.print(numRecords);
  Serial.println(" records to SD");

  dataBuffer.clear();

  NVIC_EnableIRQ(TC3_IRQn);  // re-enable if you disabled
  //Serial.println("made it here - 18");
}

void printCSVData() {
  Serial.println("=== dataFile Contents ===");
  while (dataFile.available()) {
    String line = dataFile.readStringUntil('\n');
    line.trim();  // Clean trailing whitespace
    if (line.length() > 0) {
      Serial.println(line);
    }
  }
  Serial.println("=== End of data.csv ===");

  dataFile.close();
}

// interupt functions:
void buttonISR3() {
  buttonPressed[3] = true;
}  // A
void buttonISR2() {
  buttonPressed[2] = true;
}  // B
void buttonISR1() {
  buttonPressed[1] = true;
}  // C
void buttonISR0() {
  buttonPressed[0] = true;
}  // D

void beep(int count, unsigned long pause_ms, int freq_hz, int duration_ms) {
  /**
  * Plays a series of beeps on the beeper_PIN.
  * Blocking function – disables CAN timer interrupt during the entire sequence.
  * 
  * @param count        Number of beeps to play
  * @param pause_ms     Pause between beeps (in milliseconds)
  * @param freq_hz      Frequency of each beep (Hz)
  * @param duration_ms  Duration of each beep (ms)
  */

    if (!beeper_on || count <= 0 || duration_ms <= 0) {
        return;
    }

    // Disable CAN timer interrupt to prevent SPI / timer conflicts during tone()
    NVIC_DisableIRQ(TC3_IRQn);

    for (int i = 0; i < count; i++) {
        tone(beeper_PIN, freq_hz, duration_ms);
        delay(duration_ms);               // wait for beep to finish

        if (i < count - 1) {
            delay(pause_ms);              // pause between beeps
        }
    }

    noTone(beeper_PIN);                   // ensure it's fully off

    // Re-enable CAN timer interrupt
    NVIC_EnableIRQ(TC3_IRQn);
    //Serial.println("made it here - 17 ");

}


void deleteAllFiles() {

  if (!sd.begin(chipSelect, SD_SCK_MHZ(4))) {  // Init SD (adjust chipSelect/SD_SCK_MHZ as needed)
    Serial.println("SD initialization failed! Cannot delete files.");
    return;
  }
  Serial.println("=== Deleting ALL files on SD card ===");
  File root = sd.open("/");
  if (!root) {
    Serial.println("Failed to open root directory.");
    return;
  }
  File file;
  int deletedCount = 0;
  char name[64];  // Buffer for filename

  // Iterate and delete files (skip directories)
  file = root.openNextFile();
  while (file) {
    file.getName(name, sizeof(name));
    String filename = name;
    if (!file.isDirectory()) {
      if (sd.remove(filename.c_str())) {  // Use .c_str() if filename is String
        Serial.println("Deleted: " + filename);
        deletedCount++;
      } else {
        Serial.println("Failed to delete: " + filename);
      }
    } else {
      Serial.println("Skipped directory: " + filename);
    }
    file.close();  // Close each file
    file = root.openNextFile();
  }
  root.close();

  Serial.println("=== Deletion complete: " + String(deletedCount) + " files removed ===");
  // Optional: Re-list files to verify
  listSDFiles();
}

bool skipToNextMark(int n) {
  if (!read_mode || !dataFile) return false;
  const uint32_t EST_LINE_BYTES = 200;  // Better estimate for CSV line length (tune based on avg row: e.g., 8 commas + numbers ~150-250 bytes)

  if (n == 0) {
    dataFile.seek(0);
    alignToLineStart();  // Ensure starts at record boundary
    return true;
  }

  if (n > 0) {                // Forward skip
    int target_mark = n - 1;  // 0-based index
    if (target_mark < mark_index) {
      uint32_t mark_pos = mark_positions[target_mark];
      uint32_t back_bytes = BACKTRACK * EST_LINE_BYTES;
      uint32_t target_pos = (mark_pos >= back_bytes) ? mark_pos - back_bytes : 0;
      dataFile.seek(target_pos);
      alignToLineStart();  // Skip to next full record start
      return true;
    }
  } else if (n < 0) {  // Backward skip
    Serial.print("Going back ");
    Serial.print(String(n));
    Serial.println(" records");
    uint32_t current_pos = dataFile.position();
    uint32_t back_bytes = (uint32_t)(-n) * EST_LINE_BYTES;
    uint32_t target_pos = (current_pos >= back_bytes) ? current_pos - back_bytes : 0;
    dataFile.seek(target_pos);
    alignToLineStart();  // Align to record start
    skip_mark = 10000;   // Reset
    return true;
  }
  return false;
}

void alignToLineStart() {
  // Helper: After approx seek, skip partial line to land on next record start
  if (!dataFile) return;
  char c;
  while (dataFile.available() && dataFile.read(&c, 1) == 1) {
    if (c == '\n') {
      break;  // Now at start of next line/record
    }
  }
  // If EOF or no \n found, we're at a boundary anyway
}

int scanMarkPositions() {
  String line = "";
  mark_index = 0;
  for (uint32_t& pos : mark_positions) pos = 0;  // Initialize array
  switchFileMode(markedFile, markedName, FILE_READ);
  // Check if marked.csv has data
  if (markedFile.size() > 0) {
    line = markedFile.readStringUntil('\n');
    mark_index = line.toInt();  // First line is mark_index

    for (int i = 0; i < mark_index; i++) {
      line = markedFile.readStringUntil('\n');
      // Parse "index,position" - ignore first, toInt second
      int commaPos = line.indexOf(',');
      if (commaPos > 0) {
        String posStr = line.substring(commaPos + 1);
        posStr.trim();
        mark_positions[i] = posStr.toInt();  // Parse position after comma

        // keep for debug
        //Serial.print("mark_positions : "); Serial.print(i); Serial.print(", " );  Serial.println(mark_positions[i]);

      } else {
        mark_positions[i] = 0;  // Fallback if no comma
      }
    }
    return 0;  // Success

  } else {
    // Scan dataFile
    Serial.println("Building " + markedName + " ... May take awhile");
    switchFileMode(dataFile, dataName, FILE_READ);
    while (dataFile.available()) {
      uint32_t pos = dataFile.position();            // Position before line
      String line = dataFile.readStringUntil('\n');  // Read full line
      if (line.length() == 0) break;                 // EOF
      int mark_data_val;
      // Parse first field (mark_data) with sscanf
      if (sscanf(line.c_str(), "%d", &mark_data_val) == 1 && mark_data_val == 1 && mark_index < MARK_POSITIONS_SIZE) {
        mark_positions[mark_index++] = pos;  // Store start position of line
      }
    }
    switchFileMode(dataFile, dataName, FILE_READ);  // repositions to beginning

    // Save to marked.csv
    switchFileMode(markedFile, markedName, FILE_WRITE);
    markedFile.println(mark_index);  // First line: mark_index
    for (int i = 0; i < mark_index; i++) {
      markedFile.print(i);
      markedFile.print(",");
      markedFile.println(mark_positions[i]);  // CSV: index,position
    }
    switchFileMode(markedFile, markedName, FILE_READ);
  }
  return 0;  // Success
}

void printCurrentMarkIndex() {
  if (!read_mode || !dataFile) return;
  static float last_mark_index = -1;  // Last printed index
  static float iterations = 0.0;
  // Get current file position
  uint32_t current_pos = dataFile.position();
  // Find current mark index (last mark where mark_positions[i] <= current_pos)
  current_mark_index = 0;
  for (int i = 0; i < mark_index; i++) {
    if (mark_positions[i] <= current_pos) {
      current_mark_index = i + 1;  // 1-based index for printing
    } else {
      break;
    }
  }
  /*
  if (current_mark_index == last_mark_index) iterations++; else iterations = 0.0;
  last_mark_index = current_mark_index;  // just the integer part
  
  int digits = (iterations == 0) ? 1 : (int)log10(iterations) + 1;
  float decimalPart = (float)iterations / pow(10.0, digits);
  float result = current_mark_index + decimalPart;

  str_current_mark_index = std::to_string(current_mark_index) + "." + std::to_string(decimalPart);
  */

  if (current_mark_index == last_mark_index) iterations++;
  else iterations = 0;
  last_mark_index = current_mark_index;  // integer part (now fully integer)

  int digits = (iterations == 0) ? 1 : static_cast<int>(std::log10(static_cast<double>(iterations))) + 1;
  int decimalPart = iterations;  // Now integer (full value for string formatting)

  float result = current_mark_index + static_cast<float>(iterations) / std::pow(10.0, static_cast<double>(digits));  // Preserve float addition for result

  str_current_mark_index = String(current_mark_index) + "." + String(decimalPart) + " ";

  //current_mark_index = result;
}

void assignAndOpenFiles(bool baseSet) {  // only assigns file names, opens in read mode
  // Check if only defaults exist (data.csv, marked optional)
  bool onlyDefaults = sd.exists("data.csv") && !hasNumberedFiles();
  bool doLoop = true;

  while (doLoop) {
    if (onlyDefaults || baseSet) {
      // Auto-select defaults (no prompt)
      dataName = "data.csv";
      markedName = "marked.csv";  // Open empty if not exists
    } else {

      // Fallback to interactive if numbered files exist
      listSDFiles();  // List current files
      Serial.print("Choose the set number and enter as 'd#', d for base.");
      selection = 0;
      // Wait for serial input to set selection non-zero
      while (selection == 0) {
        handleSerialCommands();  // Your handler sets selection based on "d5" etc.
      }

      // global : dataName, markedName;
      if (selection == -1) {  // "d0" for default/current files
        dataName = "data.csv";
        markedName = "marked.csv";
        Serial.println("Selected default files (no number).");
      } else if (selection > 0) {  // "d5" for numbered
        dataName = "data" + String(selection) + ".csv";
        markedName = "marked" + String(selection) + ".csv";
      }
    }

    doLoop = false;
    if (dataFile = sd.open(dataName, FILE_READ)) {
      // File opened successfully, do nothing
    } else {
      Serial.println("Failed opening: " + dataName);
      if (!baseSet) doLoop = true;
    }

    if (markedFile = sd.open(markedName, FILE_READ)) {
      // File opened successfully, do nothing
    } else {
      Serial.println("Failed opening: " + markedName);
      if (!baseSet) doLoop = true;
    }
  }  // end of loop

  Serial.println("Selected: " + dataName + ", " + markedName);
  selection = 0;  // global. Reset for next use
}

// Helper function to check for numbered files (add after assign_openFiles)
bool hasNumberedFiles() {
  for (int num = 1; num <= 999; num++) {
    String testFile = "data" + String(num) + ".csv";
    if (sd.exists(testFile.c_str())) return true;  // Any numbered data.csv means numbered set
  }
  return false;
}

void light_show() {
  // Red
  strip.fill(strip.Color(255, 0, 0));
  strip.show();
  delay(500);

  // Green
  strip.fill(strip.Color(0, 255, 0));
  strip.show();
  delay(500);

  // Blue
  strip.fill(strip.Color(0, 0, 255));
  strip.show();
  delay(500);

  // White
  strip.fill(strip.Color(255, 255, 255));
  strip.show();
  delay(500);
}

void load_calibration() {
  if (USE_SD_FOR_CAL) {
    if (!sd.exists("cal.bin")) {
      Serial.println(F("Creating default cal.bin"));
      File calFile = sd.open("cal.bin", FILE_WRITE);
      CalibrationPayload defaultPayload;
      defaultPayload.validFlag = CAL_VALID;
      defaultPayload.qInstall_w = 1.0f;
      defaultPayload.qInstall_x = defaultPayload.qInstall_y = defaultPayload.qInstall_z = 0.0f;
      calFile.write((uint8_t*)&defaultPayload, sizeof(defaultPayload));
      calFile.close();
    }

    // Load from SD
    File calFile = sd.open("cal.bin", FILE_READ);
    if (calFile && calFile.size() == sizeof(CalibrationPayload)) {
      CalibrationPayload payload;
      calFile.read((uint8_t*)&payload, sizeof(payload));
      calFile.close();
      if (payload.validFlag == CAL_VALID) {
        
        //DEBUG
        // qInstall_w = payload.qInstall_w;
        // qInstall_x = payload.qInstall_x;
        // qInstall_y = payload.qInstall_y;
        // qInstall_z = payload.qInstall_z;
        
        qInstall_w = 0.9999;
        qInstall_x = -0.0079;
        qInstall_y = 0.0068;
        qInstall_z = 0.0000;


        Serial.println(F("Calibration loaded from SD (cal.bin)"));
      } else {
        Serial.println(F("Invalid cal.bin on SD — using defaults"));
      }
    } else {
      // shouldn't get here
      Serial.println(F("No cal.bin on SD — using defaults"));
      calFile.close();
    }
  } else {
    // Your existing flash load
    CalibrationPayload payload = calStore.read();
    if (payload.validFlag == CAL_VALID) {
      qInstall_w = payload.qInstall_w;
      qInstall_x = payload.qInstall_x;
      qInstall_y = payload.qInstall_y;
      qInstall_z = payload.qInstall_z;
      Serial.println(F("Calibration loaded from flash"));
    } else {
      Serial.println(F("No valid calibration in flash — using defaults"));
    }
  }
  // Always normalize defensively
  double qi_norm = sqrt(qInstall_w*qInstall_w + qInstall_x*qInstall_x +
                        qInstall_y*qInstall_y + qInstall_z*qInstall_z);
  if (qi_norm > 0.0) {
    qInstall_w /= qi_norm;
    qInstall_x /= qi_norm;
    qInstall_y /= qi_norm;
    qInstall_z /= qi_norm;
  }

  // Print values
  Serial.print("Cal values (qInstall_*) = ");
  fPrint(qInstall_w, 4, 7, 0);
  fPrint(qInstall_x, 4, 7, 0);
  fPrint(qInstall_y, 4, 7, 0);
  fPrint(qInstall_z, 4, 7, 1);
  //  *****************  END calibration ********************
}

void setup() {
  // 1. Serial first — critical for debug and USB stability
  Serial.begin(115200);
  delay(2000);                      // Give USB CDC time to enumerate properly
  while (!Serial);                  // Wait for Serial Monitor connection
  Serial.println("Brakelight starting...");

  // Clear any garbage in buffer
  while (Serial.available()) Serial.read();
  Serial.flush();

  // DotStar / LED strip init
  strip.begin();
  strip.setBrightness(25);
  strip.show();

  // Mode validation — must be first logical check
  if (write_mode && read_mode) {
    Serial.println("ERROR: write_mode and read_mode cannot both be true");
    while (1);
  }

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

  // SD card — common, fail hard if broken
  if (!sd.begin(chipSelect, SD_SCK_MHZ(4))) {
    Serial.println("SD card failure - cannot continue");
    while (1);
  }

  // Ensure files exist (create if missing)
  dataFile = sd.open("data.csv", FILE_WRITE);
  dataFile.close();
  markedFile = sd.open("marked.csv", FILE_WRITE);
  markedFile.close();

  // Load calibration (assumed common)
  //load_calibration();

  last_time = millis();

  if (write_mode) {  //from v5.7
    static unsigned long lastAPress = 0;
    const unsigned long aDebounce = 100;
    static unsigned long lastCPress = 0;
    const unsigned long cDebounce = 100;
    bool hasData = true;

    switchFileMode(dataFile, "data.csv", FILE_WRITE);  // always writes to basic set
    // test if data.csv is empty
    if (dataFile.size() == 0) {
      hasData = false;
      Serial.println("New Files - Press C to start fresh");
    } else {
      Serial.println("Press A to continue, C to start fresh");
    }
    bool fresh_pressed = false;
    while (!start_writing) {
      if (hasData && 
          (digitalRead(button_A) || buttonPressed[3]) && 
          (millis() - lastAPress > aDebounce)) {  //A for normal start
        beep(2, 200, 2300, 1000);                                                     // doesn't sound immediately
        lastAPress = millis();
        start_writing = true;
        buttonPressed[3] = false;
        break;
      }
      if ((digitalRead(button_C) || buttonPressed[1]) && 
          (millis() - lastCPress > cDebounce)) {  //C for start
        beep(3, 200, 2300, 1000);                                          // doesn't sound immediately
        lastCPress = millis();
        if (hasData) archiveOldFiles();                    // Rename old files
        switchFileMode(dataFile, "data.csv", FILE_WRITE);  // always writes to basic set

        start_writing = true;  // Bypass prompt
        fresh_pressed = true;  // Set flag for archive
        Serial.println("Button A: started writing.");
        buttonPressed[1] = false;
        break;
      }
      handleSerialCommands();  // Serial 'c' fallback
    }                          // end while

    writeCount = 0;
    Serial.println("SD OK; recording started.");
  }


  // Read mode setup
  if (read_mode) {
    // Choose from list of files. if only base files exist, no list shows
    assignAndOpenFiles(false);  // false = search and open read mode
    
    // should be already in read mode but for formality:
    switchFileMode(dataFile, dataName, FILE_READ);
    switchFileMode(markedFile, markedName, FILE_READ);

    scanMarkPositions();
    Serial.println("Use monitor 'Message' field. Enter for go-stop, s.. for mark, b - go back 200");
  }

  // // BNO08x — only if not in read_mode
  if (!read_mode) {
  //   delay(1000);  // Stabilize
  //   if (!bno08x.begin_I2C()) {
  //     Serial.println("Failed to find BNO08x!");
  //     // Optional I2C scan for debug
  //     for (uint8_t addr = 1; addr < 127; addr++) {
  //       Wire.beginTransmission(addr);
  //       if (Wire.endTransmission() == 0) {
  //         Serial.print("Found I²C device at 0x");
  //         Serial.println(addr, HEX);
  //       }
  //     }
  //     while (false);  // Halt on failure  disabled, changed from true
  //   }
  //   bno08x.enableReport(SH2_ACCELEROMETER, 20000);
  //   bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 20000);

    // CAN setup — only if not in read_mode
    CAN.setPins(CS_PIN, INT_PIN);
    CAN.setClockFrequency(16E6);
    CAN.setSPIFrequency(4000000);

    Serial.print("Initializing CAN at 500 kbps... ");
    if (!CAN.begin(500E3)) {
      Serial.println("FAILED!");
      while (0);  // disabled
    } 
    else Serial.println("SUCCESS!");

  // Start 1 ms timer (1000 µs interval)
    TC3_Timer.startTimer(1000, canISR);
    Serial.println("TC3 timer started – waiting 1 second to confirm...");
    delay(1000);
    Serial.print("ISR count after 1 sec: ");
    Serial.println(isrCount);
    if (isrCount > 900 && isrCount < 1100) {
        Serial.println("Timer looks good (~1000 Hz)");
    } else {
        Serial.println("WARNING: Timer may not be running correctly!");
    }
  }  
  
  // SPI clock adjustment (if needed)
  // if (write_mode || read_mode) {
  //   SPI.setClockDivider(SPI_CLOCK_DIV16);
  //   Serial.println("SPI clock slowed for ISR reliability.");
  // }
 
}

void listSDFiles() {
  // Helper struct to hold file info for sorting
  struct FileInfo {
    String name;
    size_t size;
  };

  if (!sd.begin(chipSelect, SD_SCK_MHZ(4))) {  // SdFat init with speed
    Serial.println("SdFat initialization failed!");
    return;
  }

  Serial.println("=== SD Card Files (Alphabetical) ===");
  File root = sd.open("/");
  if (!root) {
    Serial.println("Failed to open root directory.");
    return;
  }

  // Collect all files first
  std::vector<FileInfo> files;
  char name[64];  // Buffer for filename
  File file = root.openNextFile();
  while (file) {
    file.getName(name, sizeof(name));
    String filename = name;
    if (!file.isDirectory()) {
      files.push_back({ filename, file.size() });
    }
    file.close();  // Close each file explicitly to avoid resource leaks
    file = root.openNextFile();
  }
  root.close();

  // Sort by name (alphabetical, case-sensitive)
  std::sort(files.begin(), files.end(), [](const FileInfo& a, const FileInfo& b) {
    return a.name < b.name;
  });

  // Print sorted list
  for (const auto& info : files) {
    Serial.print(info.name);
    Serial.print(" (");
    Serial.print(info.size);
    Serial.println(" bytes)");
  }

  Serial.println("=== End of List ===");
  stopped = true;
}

void archiveOldFiles() {
  if (!sd.exists("data.csv")) return;  // No files to archive

  // Find next number (scan data1.csv, data2.csv... up to max 999)
  int nextNum = 1;
  while (nextNum <= 999) {
    String testFile = "data" + String(nextNum) + ".csv";
    if (!sd.exists(testFile.c_str())) break;
    nextNum++;
  }
  if (nextNum > 999) {
    Serial.println("Warning: Max archive files reached (999)—overwriting data.csv.");
    return;
  }

  // Rename data.csv to dataN.csv
  String newData = "data" + String(nextNum) + ".csv";
  if (sd.rename("data.csv", newData.c_str())) {
    Serial.print("Archived data.csv to ");
    Serial.println(newData);
  } else {
    Serial.println("Failed to rename data.csv — manual copy fallback.");
  }

  // Rename marked.csv to markedN.csv
  if (sd.exists("marked.csv")) {
    String newMarked = "marked" + String(nextNum) + ".csv";
    if (sd.rename("marked.csv", newMarked.c_str())) {
      Serial.print("Archived marked.csv to ");
      Serial.println(newMarked);
    } else {
      Serial.println("Failed to rename marked.csv — manual copy fallback.");
    }
  }
  // now create new basic set files:
  dataFile = sd.open("data.csv", FILE_WRITE);
  dataFile.close();
  markedFile = sd.open("marked.csv", FILE_WRITE);
  markedFile.close();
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


void button_control() {
  // INTERRUPT FLAG HANDLING (pre-logic for immediate response, async during flush)
  static unsigned long lastPressTime[4] = { 0, 0, 0, 0 };
  const unsigned long debounce = 100;
  for (int i = 0; i < 4; i++) {
    if (buttonPressed[i] && (millis() - lastPressTime[i] > debounce)) {

      // Toggle logic (ignore duplicates; const write_mode, so A/B for stopped)
      if (i == 3) {     //buttonA (resume)
        if (stopped) {  // Only if stopped
          stopped = false;
          DT_frozen = 0;
          Serial.println("Button A pressed: Started writing.");
          beep(2, 150, 2300, 300);  // 2 beeps, 150ms pause, 1kHz, 100ms each
        }

      } else if (i == 2) {  //ButtonB (stop)
        if (!stopped) {     // Only stop if writing
          if (!dataBuffer.empty()) {
            dataBuffer.pop_back();  // Erase previous record
          }
          mark_data = true;
          strcpy(mark_event, "SL");
          write_SD_data();  // Adds record with SL mark from globals
          flushBufferToSD();
          stopped = true;
          DT_frozen = DT;  // local var
          Serial.println("Button B pressed: Stopped writing (SL mark buffered).");
          beep(1, 0, 2300, 300);  // 1 beep, no pause, 1kHz, 200ms
        }
        lastPressTime[0] = millis();

      } else if (i == 1) {  //ButtonC (placeholder, since write_mode const)
        mark_data = true;
        strcpy(mark_event, "EV");
        write_SD_data();  // Adds record with SL mark from globals
        flushBufferToSD();
        Serial.println("Button C pressed: EV event.");
        beep(4, 0, 2300, 100);  // 1 beeps, 0 pause, 1kHz, 100ms each

      } else if (i == 0) {  //buttonD (placeholder, since write_mode const)
        if (write_mode) {   // Only if recording
          stopped = true;
          mark_data = true;
          strcpy(mark_event, "SL");  // Or "SL" if preferred
          write_SD_data();           // Adds final record with SL mark
          flushBufferToSD();         // Flush including DX
          dataBuffer.clear();
          dataFile.close();
          markedFile.close();
          Serial.println("Button D pressed: Stopped program (files closed).");
          if (beeper_on) tone(beeper_PIN, 2300, 2000);  // can't use beep(), stops below
           while (1)
            ;  // Halt (remove if continue loop)

          // Serial.println("Button D pressed: Stopped recording (files closed).");
          // while (1) {
          //   numberA = 2300;  // sounds loudest to me
          //   if (beeper_on)  tone(beeper_PIN, numberA, 2000);  // can't use beep(), stops below
          //   handleSerialCommands();  // take advantage of the D button,just a test for beeper loudness
          // }
        }
      }

      buttonPressed[i] = false;  // Clear flag
      lastPressTime[i] = millis();
      break;  // Handle one at a time
    }
  }
}

void dummyDelay(unsigned long target_ms) {
  unsigned long start = millis();
  unsigned long end = start + target_ms;
  while (millis() < end) {
    // empty — just spin
  }
}

void brake_ops() {  
  if (digitalRead(brake_real_PIN)) digitalWrite(brake_bar_PIN, HIGH);  //makes sure Bar comes on with real


  // brake_real activation.
  if (!read_mode) {                                            // else brake_real was already read in from binFile
    brake_real = (digitalRead(brake_real_PIN) == HIGH || brake_real_sim);  // simulation from key B
    brake_real_sim = false;

    // set mark if brake turned on since the last cycle
    if (write_mode && brake_real && !brake_real_was_on) {  // leading edge
      mark_data = true;
      strcpy(mark_event, "BR");
    }
    // Can't make a record for calculated brake_bar. Too iffy.
  }

  // brake_bar activation,  brake_bar retained from previous cycle
  static bool keep_brake_bar_off = false;
    
  if (brake_real) {
    brake_real_was_on = true;
    brake_bar_was_on = true;
    brake_bar = true;
  } else {

    if (
      ax_brake <= brake_bar_threshold 
      //&& fabs(ay_raw_avg_filt_g_rot) < xxx
      && !keep_brake_bar_off)
    {
      if (write_mode && !brake_bar_was_on) {  // leading edge brake_bar
        strcpy(mark_event, "BB");
      }
      brake_bar_was_on = true;
      brake_bar = true;
    }
    // when to turn brake_bar off
    if (brake_real_was_on && !brake_real) {  //trailing edge  ensures both turn off at same time
      brake_bar = false;
      brake_bar_was_on = false;
      keep_brake_bar_off = true;  // will keep bar off until upper is reached
      // // good place to reset speed
      // if (deep_ax_real >= -0.01 && deep_ax_real <= 0.01) {
      //   estimated_speed = 0;
      // }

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

void read_BNO() {

  sh2_SensorValue_t sensorValue;

  // *** BULLETPROOF SELF-TUNING DELAY ***
  static double adaptive_delay = 20.0;  // Starts with your proven value

  // *** LOCAL SUMS (zero every loop) ***
  double ax_raw_sum = 0, ay_raw_sum = 0, az_raw_sum = 0;
  int accel_count = 0;

  // Keep statics for fallback + single values
  static double qw = 0, qx = 0, qy = 0, qz = 0;
  static double gx_gyro = 0, gy_gyro = 0, gz_gyro = 0;
  static double accel_cal = 0.0, rot_cal = 0.0;

  //if (digitalRead(brake_real_PIN)) digitalWrite(brake_bar_PIN, HIGH);
  //if (debug_mode) Serial.println("made it here -  one loop() - ");

  // *** DELAY _ SELF-TUNING FOR LOOP ***
  for (int i = 0; i < MPU_READINGS; i++) {  
    //if (debug_mode) Serial.println();
    //if (debug_mode) Serial.println("made it here -          MPU_READINGS times - ");

    // *** ONE LINE: SELFT-TUNING DELAY ***
    delay(adaptive_delay / MPU_READINGS);

    while (bno08x.getSensorEvent(&sensorValue)) {
      //if (debug_mode) Serial.println("made it here -                   single reading - ");
      switch (sensorValue.sensorId) {  
        case SH2_ACCELEROMETER:
          ax_raw_sum += sensorValue.un.accelerometer.x;
          ay_raw_sum += sensorValue.un.accelerometer.y;
          az_raw_sum += sensorValue.un.accelerometer.z;
          accel_cal = sensorValue.status;
          if (debug_mode) Serial.print("made it here - B) Accel : accel_cal = ");
          if (debug_mode) Serial.print(accel_cal);
          if (debug_mode) Serial.print("   ax_raw = "); 
          if (debug_mode) Serial.println(sensorValue.un.accelerometer.x, 6);
          accel_count++;
          break;

        case SH2_GAME_ROTATION_VECTOR:
          qw = sensorValue.un.rotationVector.real;
          qx = sensorValue.un.rotationVector.i;
          qy = sensorValue.un.rotationVector.j;
          qz = sensorValue.un.rotationVector.k;
          rot_cal = sensorValue.status;
          if (debug_mode) Serial.print("made it here - C) Game: - rot_cal = ");
          if (debug_mode) Serial.print(rot_cal);
          if (debug_mode) Serial.print("   qx = "); 
          if (debug_mode) Serial.println(sensorValue.un.rotationVector.i, 6);
          break;


      }
    }

    // LED toggle
    static bool led_on = false;
    digitalWrite(13, led_on ? HIGH : LOW);
    led_on = !led_on;
  }

  // Update all_cal with latest status (Adafruit better at persistence)
  all_cal_bno = 10 * accel_cal + rot_cal;

  // *** PERFECT AVERAGING BY ACTUAL COUNTS ***
  if (accel_count > 0) {  
    ax_raw_avg_bno = ax_raw_sum / accel_count;
    ay_raw_avg_bno = ay_raw_sum / accel_count;
    az_raw_avg_bno = az_raw_sum / accel_count;
  }  


  // Find q*_last final values
  qw_last_bno = qw;
  qx_last_bno = qx;
  qy_last_bno = qy;
  qz_last_bno = qz;

  // q*_last will be normalized and calibrated in filters


  // *** SELF-TUNING FEEDBACK LOOP ***
  if (DT > 0.075) {        // Too slow → reduce delay
    adaptive_delay *= 0.95;
  } else if (DT < 0.065) { // Too fast → increase delay
    adaptive_delay *= 1.05;
  }
  adaptive_delay = constrain(adaptive_delay, 5.0, 50.0);

  // ???? doesn't print *** DEBUG: Show tuning progress ***
  static int debug_count = 0;
  debug_count++;
  if (debug_mode && debug_count % 10 == 0) {
    Serial.print("*** AUTO-DELAY: "); Serial.print(adaptive_delay, 1);
    Serial.print(" Accel: "); Serial.println(accel_count);
  }
}

bool sustained_turn = false;

double numberA, numberB, numberC, numberD, numberE, numberF, numberG;  
void filter_calc_BNO_Globals() {                         // v11.0 – Removed adaptive gx/gy filtering to baseline without lateral drift corrections
  double numberA = 0.3;  
  double numberB = 0.05;
  double numberC = 0.05;
  double numberD = 0.0;
  double numberE = 0.0;
  double numberF = 0.0;
  double numberG = 0.0;


  // This routine ingests raw sensor measurements, normalizes the orientation quaternion,
  // applies calibration transforms, subtracts gravity to isolate linear acceleration,
  // rotates into the vehicle frame, and smooths the results using exponential moving averages.
  // New in v11.0: Reverted to direct gravity subtraction (no adaptive EMAs) for clean baseline data without turn-handling attempts.


  // Normalize quaternion defensively (done once per loop) note: stored as normalized and normalizing again is OK.

  double norm = sqrt(qw_last_bno*qw_last_bno + qx_last_bno*qx_last_bno +
                     qy_last_bno*qy_last_bno + qz_last_bno*qz_last_bno);
  if (norm > 0.0) {
    qw_norm = qw_last_bno / norm;
    qx_norm = qx_last_bno / norm;
    qy_norm = qy_last_bno / norm;
    qz_norm = qz_last_bno / norm;
  }

  // Handle calibration and brake press detection
  // NOTE: cal_and_brakeCheck() now ONLY updates qInstall and handles presses,
  // it no longer recomputes gravity or ax_raw_avg_filt_g_rot.
  cal_and_brakeCheck();

  // ===========================================
  // SECTION 1: Built-in BNO linear accel (diagnostic only)
  // ===========================================
  
  ax_raw_avg_filt = EMA(ax_raw_avg_filt, ax_raw_avg_bno, numberA);  // 0.3
  ay_raw_avg_filt = EMA(ay_raw_avg_filt, ay_raw_avg_bno, numberB);  // 0.05
  az_raw_avg_filt = EMA(az_raw_avg_filt, az_raw_avg_bno, numberC);  // 0.05
  

  // fPrint(ax_raw_avg_filt, 3, 6, 0);  
  // fPrint(ay_raw_avg_filt, 3, 7, 0);  
  // fPrint(az_raw_avg_filt, 3, 7, 0);  


  // ===========================================
  // SECTION 2:  gravity subtraction + vehicle-frame rotation
  // ===========================================
  const double g = 9.80665;
  double gx = 2.0 * (qx_norm * qz_norm - qw_norm * qy_norm) * g;
  double gy = 2.0 * (qy_norm * qz_norm + qw_norm * qx_norm) * g;
  double gz = (qw_norm*qw_norm - qx_norm*qx_norm - qy_norm*qy_norm + qz_norm*qz_norm) * g;

  // === REVERTED: No adaptive filtering – use raw computed gravity components directly ===
  double gx_use = gx;                    // direct – no EMA or lateral resistance
  double gy_use = gy;                    // direct – no EMA or lateral resistance
  double gz_use = gz;                    // unfiltered (as before)

  // Gravity-corrected acceleration in device frame
  double ax_raw_dev = ax_raw_avg_filt - gx_use;
  double ay_raw_dev = ay_raw_avg_filt - gy_use;
  double az_raw_dev = az_raw_avg_filt - gz_use;

  // Rotate into vehicle frame using installation quaternion
  double ax_raw_veh, ay_raw_veh, az_raw_veh;
  
  rotateVectorByQuaternion(qInstall_w, qInstall_x, qInstall_y, qInstall_z,
                             ax_raw_dev, ay_raw_dev, az_raw_dev,
                           ax_raw_veh, ay_raw_veh, az_raw_veh);

  

  ax_raw_avg_filt_g_rot = ax_raw_veh;
  ay_raw_avg_filt_g_rot = ay_raw_veh;
  az_raw_avg_filt_g_rot = az_raw_veh;

}

double best_fit_slope(const double* buffer, uint8_t size, uint8_t start_idx = 0) {

  //  * Compute the best-fit slope through an array of values using least squares.
  //  * buffer[0] = oldest sample, buffer[size-1] = newest sample
  //  * 
  //  * @param buffer  Pointer to array of doubles
  //  * @param size    Number of elements in the buffer
  //  * @return        Slope (change per index step)

  if (size < 2) return 0.0;

  double sum_x  = 0.0;
  double sum_x2 = 0.0;
  double sum_y  = 0.0;
  double sum_xy = 0.0;

  for (uint8_t i = 0; i < size; i++) {
    double x = i;                          // x = 0, 1, 2, ... for the sub-range
    double y = buffer[start_idx + i];      // offset into original buffer

    sum_x  += x;
    sum_x2 += x * x;
    sum_y  += y;
    sum_xy += x * y;
  }

  double denominator = size * sum_x2 - sum_x * sum_x;
  if (denominator == 0.0) return 0.0;

  double slope = (size * sum_xy - sum_x * sum_y) / denominator;
  return slope;
}

bool debug_func = 0;  // Set to false to disable prints
bool curve_on = false;  // now persistent across calls
double integral_sum = 0.0;

double compute_ax_brake() {                     // v10.0 – Added curve_on suppression to prevent turn-induced detachment
  /*
  * compute_ax_brake() – Early brake light trigger using BNO085 drift detection
  *
  * Flow overview:
  * 1. "raw" (ax_raw_avg_filt) = filtered raw accelerometer X (device frame)
  * 2. Gravity vector gx is computed from quaternion and subtracted → temporary linear accel in device frame
  * 3. This linear accel is rotated using installation quaternion → 
       "fused" (ax_raw_avg_filt_g_rot) = gravity-compensated accel in vehicle frame - Calibration procedures
  * 4. Normally, ax_brake follows "fused" (trusted output from BNO085 fusion)
  * 5. When fusion drift is detected (sustained deceleration mistaken for tilt):
  *    - We lock the difference D = raw - fused at the moment drift begins
  *    - From then on, ax_brake = raw - locked_D
  *    - This removes the false gravity bias the fusion introduced
  *    - Result: ax_brake follows the true shape of raw acceleration but offset to match the correct vehicle-frame value at drift onset
  *
  * Key advantage: After drift starts, we ignore the drifting fusion and trust raw (which never drifts),
  * using the locked offset to keep perfect gravity compensation.
  */

  extern bool debug_func;
  extern double DT;  // assume global from timing

  static bool    detached       = false;
  static double  locked_D       = 0.0;
  static int     brake_duration = 0;

  double ax_fused = ax_raw_avg_filt_g_rot;

  // ── 1. Brake duration + reset ────────────────────────────────────────
  if (ax_fused < -0.1) brake_duration++; else brake_duration = 0;
  const uint16_t BRAKE_DURATION_MIN = 6;
  bool braked_enough = brake_duration >= BRAKE_DURATION_MIN;

  // ── 2. Update buffers and compute trends ─────────────────────────────
  // Raw
  const uint8_t raw_period = 20;
  static double raw_history[raw_period] = {0};
  for (uint8_t i = 0; i < raw_period - 1; i++) raw_history[i] = raw_history[i + 1];
  raw_history[raw_period - 1] = ax_raw_avg_filt;
  double trend_raw_slope = best_fit_slope(raw_history, raw_period);
  bool raw_slope_neg = trend_raw_slope <= -0.01;

  // Fused
  const uint8_t fused_period = 20;
  static double fused_history[fused_period] = {0};
  for (uint8_t i = 0; i < fused_period - 1; i++) fused_history[i] = fused_history[i + 1];
  fused_history[fused_period - 1] = ax_fused;

  const int idx_divider = 8;
  double trend_fused_slope_newest = best_fit_slope(fused_history, idx_divider, fused_period - idx_divider);
  double trend_fused_slope_oldest = best_fit_slope(fused_history, fused_period - idx_divider, 0);
  
  bool fused_slope_newest_pos = trend_fused_slope_newest >= -0.001;
  bool fused_slope_oldest_neg = trend_fused_slope_oldest < -0.003;
  
  // D (gravity_on_X)
  const uint8_t D_period = 4;
  static double D_history[D_period] = {0};
  double gravity_on_X = ax_raw_avg_filt - ax_fused;
  for (uint8_t i = 0; i < D_period - 1; i++) D_history[i] = D_history[i + 1];
  D_history[D_period - 1] = gravity_on_X;

  // ***************************=== curve_on detection (ongoing turn) ===
  
  const uint8_t CURVE_BUFFER_SIZE = 15;
  static double curve_buffer[CURVE_BUFFER_SIZE] = {0};
  static bool initialized = false;

  if (!initialized) {  // one-time init to avoid garbage on first subtract
    initialized = true;
    integral_sum = 0.0;
  }

  // Shift buffer
  integral_sum -= curve_buffer[0];
  for (uint8_t i = 0; i < CURVE_BUFFER_SIZE - 1; i++) {
    curve_buffer[i] = curve_buffer[i + 1];
  }

  double lateral_delta = fabs(ay_raw_avg_filt_g_rot * DT);
  curve_buffer[CURVE_BUFFER_SIZE - 1] = lateral_delta;
  integral_sum += lateral_delta;

  const double CURVE_ON_THRESH  = 0.1;
  const double CURVE_OFF_THRESH = 0.05;

  if (integral_sum > CURVE_ON_THRESH) {
    curve_on = true;
  } else if (integral_sum < CURVE_OFF_THRESH) {
    curve_on = false;
  }
  // else hold state

  // Optional debug
  if (false) {
    Serial.print(F("Curve sum: ")); Serial.println(integral_sum, 3);
  }

  // ── Detachment logic (now suppresses during curves) ──────────────────
  if (!detached &&
      brake_duration >= BRAKE_DURATION_MIN &&
      raw_slope_neg &&
      fused_slope_newest_pos &&
      fused_slope_oldest_neg &&
      !curve_on) {                                      // <<< NEW: no detach in curve
    locked_D = D_history[0];                        // retroactive earliest D
    brake_bar_threshold = -0.5;
    brake_bar_upper_limit = -0.2;
    detached = true;
    if (debug_func) Serial.println(F("  <<< DETACHED (oldest D) >>>"));
  }

  // Re-attach when braking ends
  if (detached && !raw_slope_neg) {
    brake_bar_threshold = -0.7;
    brake_bar_upper_limit = -0.4;
    detached = false;
    locked_D = 0.0;
    if (debug_func) Serial.println(F("<<< RE-ATTACHED >>>"));
  }

  // ── Output ───────────────────────────────────────────────────────────
  return detached ? ax_raw_avg_filt - locked_D : ax_fused;
}


// Rotate a vector v by quaternion q (q ⊗ v ⊗ q_conj)
static void rotateVectorByQuaternion(const double q_w, const double q_x,
                                     const double q_y, const double q_z,
                                     const double vx, const double vy, const double vz,
                                     double &rx, double &ry, double &rz) {
  // Compute t = 2 * cross(q_vec, v)
  double tx = 2.0 * (q_y * vz - q_z * vy);
  double ty = 2.0 * (q_z * vx - q_x * vz);
  double tz = 2.0 * (q_x * vy - q_y * vx);
  // v' = v + q_w * t + cross(q_vec, t)
  rx = vx + q_w * tx + (q_y * tz - q_z * ty);
  ry = vy + q_w * ty + (q_z * tx - q_x * tz);
  rz = vz + q_w * tz + (q_x * ty - q_y * tx);
}

void cal_and_brakeCheck() {                         // v13.0 – Removed forced qz=0 in static phase so dynamic yaw correction applies properly
  const bool USE_SD_FOR_CAL = true;             // change for production

  static int pressCount = 0;
  static unsigned long windowStart = 0;
  static bool lastState = LOW;

  // Dynamic phase state
  static bool static_cal_done = false;
  static float static_qw = 0.0f, static_qx = 0.0f, static_qy = 0.0f, static_qz = 0.0f;
  static unsigned long waiting_start = 0;
  static bool waiting_for_motion = false;
  static unsigned long dynamic_start = 0;
  static bool in_dynamic_phase = false;
  static double accel_sum_x = 0.0;
  static double accel_sum_y = 0.0;   // sum lateral accel for yaw correction
  static int accel_samples = 0;

  // Tunable
  static unsigned long DYNAMIC_TIMEOUT_MS = 60000;  // 1 minute
  if (simulate_five_B) DYNAMIC_TIMEOUT_MS = 5000;  // 5 seconds
  const double MOTION_THRESH = 0.8;                // ax > this to start dynamic

  bool currentState = digitalRead(brake_real_PIN);

  // === 5-press detection (static phase) ===
  if (simulate_five_B || (currentState == HIGH && lastState == LOW)) {
    unsigned long now = millis();

    if (now - windowStart > WINDOW_MS) {
      windowStart = now;
      pressCount = 0;
    }

    pressCount++;

    if (simulate_five_B || (pressCount >= REQUIRED_PRESS_COUNT && (now - windowStart) <= WINDOW_MS)) {
      pressCount = 0;

      // Capture current normalized quaternion as conjugate
      static_qw = (float)qw_norm;
      static_qx = (float)(-qx_norm);
      static_qy = (float)(-qy_norm);
      static_qz = (float)(-qz_norm);  // KEEP qz — crucial for dynamic yaw

      // Normalize defensively
      double norm = sqrt(static_qw*static_qw + static_qx*static_qx +
                         static_qy*static_qy + static_qz*static_qz);
      if (norm > 0.0) {
        static_qw /= norm;
        static_qx /= norm;
        static_qy /= norm;
        static_qz /= norm;
      }

      // Static phase error check (5–20° total angle)
      double total_angle_deg = acos(fabs(static_qw)) * 2.0 * 180.0 / PI;
      if (total_angle_deg > 20.0) {
        Serial.println(F("STATIC CAL ERROR: Large rotation (>20°)"));
        Serial.print(F("Angle: "));
        Serial.println(total_angle_deg, 1);
        beep(10, 100, 1000, 200);
        static_cal_done = false;
      } else {
        Serial.println(F("Static calibration OK"));
        Serial.print(F("Angle: "));
        Serial.println(total_angle_deg, 1);
        beep(1, 500, 2000, 0);

        // REMOVED: No longer force static_qz = 0 — we want to preserve heading for dynamic yaw

        // Save static cal (temporary — will be overwritten if dynamic succeeds)
        CalibrationPayload payload;
        payload.validFlag = CAL_VALID;
        payload.qInstall_w = static_qw;
        payload.qInstall_x = static_qx;
        payload.qInstall_y = static_qy;
        payload.qInstall_z = static_qz;  // now includes actual z from static

        if (USE_SD_FOR_CAL) {
          File calFile = sd.open("cal.bin", FILE_WRITE);
          if (calFile) {
            calFile.seek(0);
            calFile.write((uint8_t*)&payload, sizeof(payload));
            calFile.close();
            Serial.println(F("Static calibration saved to SD"));
          }
        } else {
          calStore.write(payload);
          Serial.println(F("Static calibration saved to flash"));
        }
        Serial.print(F("Saved static qInstall: w=")); Serial.print(payload.qInstall_w, 6);
        Serial.print(F(" x=")); Serial.print(payload.qInstall_x, 6);
        Serial.print(F(" y=")); Serial.print(payload.qInstall_y, 6);
        Serial.print(F(" z=")); Serial.println(payload.qInstall_z, 6);        

        // Start waiting for motion
        static_cal_done = true;
        waiting_for_motion = true;
        waiting_start = now;
        dynamic_start = 0;
        in_dynamic_phase = false;
        accel_sum_x = 0.0;
        accel_sum_y = 0.0;
        accel_samples = 0;
      }

      simulate_five_B = false;
    }
  }
  lastState = currentState;

  // === Waiting for motion ===
  if (static_cal_done && waiting_for_motion) {
    unsigned long now = millis();

    if (now - waiting_start > DYNAMIC_TIMEOUT_MS) {
      Serial.println(F("DYNAMIC CAL TIMEOUT: no motion detected"));
      beep(10, 100, 1000, 200);
      waiting_for_motion = false;
      static_cal_done = false;
      return;
    }

    if (ax_raw_avg_filt_g_rot > MOTION_THRESH) {
      Serial.println(F("Forward motion detected — dynamic cal starting"));
      waiting_for_motion = false;
      in_dynamic_phase = true;
      dynamic_start = now;
      accel_sum_x = 0.0;
      accel_sum_y = 0.0;
      accel_samples = 0;
    }
  }

  // === Dynamic yaw phase ===
  if (static_cal_done && in_dynamic_phase) {
    unsigned long now = millis();

    // Collect samples during 5-second window
    if (now - dynamic_start < 5000) {
      accel_sum_x += ax_raw_avg_filt_g_rot;  // fused forward (better than raw)
      accel_sum_y += ay_raw_avg_filt_g_rot;  // fused lateral
      accel_samples++;
    } else {
      in_dynamic_phase = false;

      if (accel_samples < 50 || accel_sum_x / accel_samples < 0.1) {
        Serial.println(F("DYNAMIC CAL FAILED: insufficient forward acceleration"));
        beep(10, 100, 1000, 200);
        static_cal_done = false;
        return;
      }

      // Compute average forward and lateral acceleration in current frame
      double avg_forward = accel_sum_x / accel_samples;
      double avg_lateral = accel_sum_y / accel_samples;

      // Yaw correction angle (atan2(lateral, forward))
      double yaw_correction_rad = atan2(avg_lateral, avg_forward);

      // Create yaw correction quaternion (rotation around Z)
      float cy = cosf(yaw_correction_rad * 0.5f);
      float sy = sinf(yaw_correction_rad * 0.5f);
      float yaw_qw = cy;
      float yaw_qx = 0.0f;
      float yaw_qy = 0.0f;
      float yaw_qz = sy;

      // Apply yaw correction to static quaternion: qInstall = yaw_q * static_q
      float qw = yaw_qw * static_qw - yaw_qx * static_qx - yaw_qy * static_qy - yaw_qz * static_qz;
      float qx = yaw_qw * static_qx + yaw_qx * static_qw + yaw_qy * static_qz - yaw_qz * static_qy;
      float qy = yaw_qw * static_qy - yaw_qx * static_qz + yaw_qy * static_qw + yaw_qz * static_qx;
      float qz = yaw_qw * static_qz + yaw_qx * static_qy - yaw_qy * static_qx + yaw_qz * static_qw;

      // Normalize final qInstall
      double norm = sqrt(qw*qw + qx*qx + qy*qy + qz*qz);
      if (norm > 0.0) {
        qw /= norm;
        qx /= norm;
        qy /= norm;
        qz /= norm;
      }

      // Save full corrected calibration
      qInstall_w = (float)qw;
      qInstall_x = (float)qx;
      qInstall_y = (float)qy;
      qInstall_z = (float)qz;

      CalibrationPayload payload;
      payload.validFlag = CAL_VALID;
      payload.qInstall_w = qInstall_w;
      payload.qInstall_x = qInstall_x;
      payload.qInstall_y = qInstall_y;
      payload.qInstall_z = qInstall_z;

      if (USE_SD_FOR_CAL) {
        File calFile = sd.open("cal.bin", FILE_WRITE);
        if (calFile) {
          calFile.seek(0);
          calFile.write((uint8_t*)&payload, sizeof(payload));
          calFile.close();
          Serial.println(F("Full calibration (with yaw correction) saved to SD"));
          Serial.print(F("Yaw correction angle: "));
          Serial.println(yaw_correction_rad * 180.0 / PI, 2);
        }
      } else {
        calStore.write(payload);
        Serial.println(F("Full calibration (with yaw correction) saved to flash"));
      }
      Serial.print(F("Saved dynamic qInstall: w=")); Serial.print(payload.qInstall_w, 6);
      Serial.print(F(" x=")); Serial.print(payload.qInstall_x, 6);
      Serial.print(F(" y=")); Serial.print(payload.qInstall_y, 6);
      Serial.print(F(" z=")); Serial.println(payload.qInstall_z, 6);

      Serial.println(F("CALIBRATION COMPLETE"));
      beep(1, 3000, 2300, 1000);  // success
      static_cal_done = false;
    }
  }
}

// Generic EMA update
double EMA(double prior, double raw, double alpha) {
 return alpha * raw + (1.0 - alpha) * prior;
} 

bool car_stopped() {
  // *** GYRO OPTIONAL - ACCEL = ENOUGH ***
  bool accel_still = (fabs(ax_raw_avg_filt_g_rot) < 0.15 && fabs(ay_raw_avg_filt_g_rot) < 0.15 && fabs(az_raw_avg_filt_g_rot) < 0.15);
  
  // Gyro = bonus only (now always 0 = "calm")
  bool gyro_calm = true;  // 0.0 < 0.05 ✅
  
  return accel_still && gyro_calm;
}

double ax_speed() {                         // v4.0 – Speed estimate (bias-corrected integration + EMA) with instantaneous deceleration rate
  // Very long EMA on raw accel for slow bias removal
  static double long_term_avg = 0.0;
  const double LONG_ALPHA = 0.5;              // ~minutes time constant

  double short_term = ax_raw_avg_bno;            // current filtered accel

  // Update long-term bias estimate
  long_term_avg = LONG_ALPHA * short_term + (1.0 - LONG_ALPHA) * long_term_avg;

  // Bias-corrected acceleration
  double corrected_accel = short_term - long_term_avg;

  // Integrate to speed with EMA smoothing
  static double speed_mps = 0.0;
  const double SPEED_ALPHA = 0.15;               // speed smoothing

  double raw_delta = corrected_accel * DT;
  speed_mps = SPEED_ALPHA * (speed_mps + raw_delta) + (1.0 - SPEED_ALPHA) * speed_mps;

  if (speed_mps < 0.0) speed_mps = 0.0;

  // === NEW: Instantaneous rate of speed change (deceleration in m/s²) ===
  static double prev_speed = 0.0;
  double speed_accel = (speed_mps - prev_speed) / DT;   // d(speed)/dt ≈ acceleration felt in speed estimate
  prev_speed = speed_mps;

  // // For testing: print inside the function (remove or comment out later)
  // static unsigned long last_print = 0;
  // if (millis() - last_print >= 500) {            // print twice per second
  //   Serial.print(F("Speed: "));
  //   Serial.print(speed_mps, 2);
  //   Serial.print(F(" m/s   Decel rate: "));
  //   Serial.print(speed_accel, 3);
  //   Serial.println(F(" m/s²"));
  //   last_print = millis();
  // }

    fPrint(ax_raw_avg_bno, 3, 6, 0);  
    fPrint(long_term_avg, 3, 7, 0);  
    fPrint(corrected_accel, 3, 7, 0);  
    fPrint(speed_mps, 3, 7, 0);  
    fPrint(speed_accel * 5, 3, 7, 0);  
    //fPrint(numberG, 5, 9, 0);  



  // Return speed (main output); speed_accel is available as global if needed later
  // If you want to return both, we can change to struct or separate function
  return speed_mps;
}

void canISR() {
  isrCount++;

  int packetSize;
  bool gotFreshFrame = false;

  while ((packetSize = CAN.parsePacket()) > 0) {
    unsigned long id = CAN.packetId();

    if (id == TARGET_ID) {
      int i = 0;
      while (i < packetSize && CAN.available()) {
        targetBuffer[i++] = CAN.read();
      }
      while (i < 8) targetBuffer[i++] = 0;

      gotFreshFrame = true;
      rxCount++;
      lastRxMillis = millis();
    } else {
      while (CAN.available()) CAN.read();  // discard
    }
  }

  if (gotFreshFrame) {
    newTargetData = 0;           // reset counter — fresh frame arrived
  } else {
    newTargetData++;             // no fresh frame this tick → increment missed count
  }
}

// The function now handles the flag and processing
void get_CAN_MPH() {
  static float smoothed_mph = 0.0f;           // persistent smoothed value

  // If no new data arrived since last call → return current smoothed value
  if (!newTargetData == 0) {
    CAN_MPH = smoothed_mph;
    //Serial.println("made it here - 15 - ");
    return;
  }

  // ── New data arrived – process it
  newTargetData = false;                      // consume the flag

  // ── Decode – using the formula that matched your dashboard
  uint16_t raw = ((targetBuffer[2] & 0xFF) << 4) | ((targetBuffer[1] >> 4) & 0x0F);
  float kph    = raw * 0.08f - 40.0f;
  float mph    = max(0.0f, kph * 0.621371f);

  // ── EMA smoothing (strong but responsive)
  //const float alpha = 0.85f;
  const float alpha = 1.0f;
  smoothed_mph = alpha * mph + (1.0f - alpha) * smoothed_mph;

  static unsigned long lastReport = 0;
  static uint32_t lastRx   = 0;
  static uint32_t lastIsr  = 0;

  unsigned long now = millis();
  //Serial.println("made it here - 16 - ");
  // ── Stats every second (for monitoring)
  if (false) {  // Use this after testing
  //if (now - lastReport >= 1000) {
      uint32_t rxThisSec  = rxCount - lastRx;
      uint32_t isrThisSec = isrCount - lastIsr;

      Serial.print("CAN_MPH: "); Serial.print(CAN_MPH, 1);
      Serial.print("  |  Frames/sec: "); Serial.print(rxThisSec);
      Serial.print("  |  ISR/sec: "); Serial.print(isrThisSec);

      if (now - lastRxMillis > 500 && TARGET_ID != 0x3AB) {
          Serial.print("  [STALE – no 0x"); Serial.print(TARGET_ID, HEX); Serial.print("]");
      }
      Serial.println();

      lastRx  = rxCount;
      lastIsr = isrCount;
      lastReport = now;
  }
  CAN_MPH = smoothed_mph;
  return;
}

void get_CAN_Accel() {
    static float prevSpeed       = 0.0f;
    static float lastAccel       = 0.0f;      // ← moved here, now properly in scope
    static float filteredAccel   = 0.0f;
    
    // Ring buffer for last 3 valid raw accelerations + their DT
    static float   accelHistory[3] = {0.0f, 0.0f, 0.0f};
    static float   dtHistory[3]    = {0.0f, 0.0f, 0.0f};
    static int     histIndex       = 0;           // 0,1,2 cycling
    
    const float EMA_ALPHA    = 0.08f;
    const float CHANGE_DEADBAND = 0.005f;

    float deltaMPH = CAN_MPH - prevSpeed;

    if (fabs(deltaMPH) > CHANGE_DEADBAND && DT > 0.0f) {
        // ── New valid speed change ──
        float deltaMPS = deltaMPH * 0.44704f;              // mph → m/s
        float rawAccel = deltaMPS / DT;

        // Store in history
        accelHistory[histIndex] = rawAccel;
        dtHistory[histIndex]    = DT;
        histIndex = (histIndex + 1) % 3;

        lastAccel = rawAccel;                              // ← update lastAccel here
        prevSpeed = CAN_MPH;
    }
    else {
        // ── Duplicate / stale ── project from last two points
        int prevIdx = (histIndex + 2) % 3;   // most recent before current index
        int prevPrevIdx = (histIndex + 1) % 3;

        if (dtHistory[prevIdx] > 0.0f && dtHistory[prevPrevIdx] > 0.0f) {
            float a1 = accelHistory[prevPrevIdx];
            float a2 = accelHistory[prevIdx];
            float dt_between = dtHistory[prevIdx];

            if (dt_between > 0.0f) {
                float slope = (a2 - a1) / dt_between;
                float projected = a2 + slope * DT;
                lastAccel = projected;
            } else {
                lastAccel = accelHistory[prevIdx];
            }
        } else {
            // Not enough history → freeze
            lastAccel = accelHistory[prevIdx];
        }
    }

    // Always EMA smooth
    filteredAccel = EMA_ALPHA * lastAccel + (1.0f - EMA_ALPHA) * filteredAccel;

    CAN_Accel = filteredAccel;
}

void loop() {

  //Serial.println("made it here - 9 - ");

  // not needed in final version
  if (!read_mode) {
    //delay(50);
    dummyDelay(200);
  }  

  unsigned long loopStartTime = micros();      // Timestamp at top for DT maintenance

  DT = get_DT();  //will be overwritten if in read mode
  timestamp = micros();

  if (digitalRead(10)) digitalWrite(brake_bar_PIN, HIGH);  //makes sure Bar comes on with real
  
  debug_func = int(numberY);

  // clear before handleSerialCommands
  strcpy(mark_event, "");  // Clear mark_event
  mark_data = false;       // Clear mark_data

  if (!write_mode) {  // write_mode "stopped" handled in write_SD_data.
    while (stopped) handleSerialCommands();
  }

  //if(!read_mode) delay(50);  // slow it down a little, read_mode uses stored DT

  //Serial.println("made it here - 10 - ");

  handleSerialCommands();
  if (xxx) return;  // deleting data files in handler

  button_control();

  //Serial.println("made it here - 11 - ");


  if (read_mode) {
    if (skip_mark < 10000) {
      skipToNextMark(skip_mark);
      skip_mark = 10000;  // Reset after skip
    }
    // reads record HERE
    if (!readRecord()) {
      stopped = true;
      Serial.print("EOF reached");
      strip.fill(strip.Color(0, 0, 0));
      strip.setBrightness(128);
      strip.show();
      digitalWrite(brake_bar_PIN, LOW);
      return;  // returns to beginning
    }
    printCurrentMarkIndex();  // shows which mark has been reached
    // want to re-calculate acceleration and not use stored value
    // Changes in get_CAN_Accel() will be used when writing next time
    get_CAN_Accel();
  } 

  if (!read_mode) { // NORMAL and write_mode - read MPU and cal factors

    // ****** read sensor here  *******
    //Serial.println("made it here - 12 - ");
    //read_BNO();  // fills in globals

    // both functions work with globals
    get_CAN_MPH();
    get_CAN_Accel();

   
  }

  // **********************************************************************************
  //         Here the read variables have been found either from MPU or data.bin
  //         Continue on...
  
  //filter_calc_BNO_Globals();  // Must be first after BNO values are determined
  //ax_brake = compute_ax_brake();
  // CAN version:
  ax_brake = CAN_Accel;


  // ****** handle brake operations here   ********
  brake_ops();

  // buffer call with time-based flush
  static unsigned long lastFlushTime = 0;
  if (millis() - lastFlushTime > 30000) {  // 30s only
    flushBufferToSD();
    dataBuffer.clear();
    lastFlushTime = millis();
  }

  // write records
  if (write_mode) write_SD_data();  // always writes to "data.csv"

  //beep(0, 0, 0, 0);  // Handles beeper timing non-blocking

  print_csv();


  //Serial.println("made it here - 13 - ");

  // Maintain DT timing when stopped (simulate writing loop speed)
  unsigned long elapsed = (micros() - loopStartTime) / 1000;  // Elapsed ms
  if (stopped && DT_frozen > 0) {
    unsigned long target = DT_frozen * 1000;  // Target ms
    if (elapsed < target) {
      delay(target - elapsed);  // Delay remainder
    }
  }


  //Serial.println("made it here - 14 - ");


}  // END loop()


void fPrint(double var, int precision, int width, bool EOL) {
  //Serial.printf("%*.*f", width, precision, var);
  Serial.printf("%+*.*f", width, precision, var);
  if (!EOL) {
    Serial.print(",");
  } else {
    Serial.println();
  }
}

void print_csv() {
  
  //if (write_mode) return;
  double b_real = brake_real / 2.0;
  double b_bar = brake_bar / 1.5;
  static double highest_speed = 0;
  if (estimated_speed > highest_speed) highest_speed = estimated_speed;


  static double highest_ax_avg = 0;
  if (CAN_MPH > highest_ax_avg) highest_ax_avg = CAN_MPH;

  fPrint(CAN_MPH / 10, 7, 10, 0);  
  fPrint(CAN_Accel, 3, 7, 0);  
  fPrint(timestamp, 0, 11, 0); // + 500) / 1000, 0, 7, 0);
  fPrint(DT, 4, 7, 0);
  fPrint(b_real, 2, 6, 0);
  fPrint(b_bar, 2, 6, 0);
  fPrint(newTargetData, 0, 4, 0);  
  // fPrint(-1, 0, 2, 0); Serial.print(" ");
  // Serial.printf("%8s", str_current_mark_index.c_str()); Serial.print(", "); 
  // fPrint(numberA, 4, 8, 0);
  // fPrint(numberB, 4, 8, 0);
  // fPrint(numberC, 4, 8, 0);
  // // fPrint(numberD, 4, 8, 0);
  // // fPrint(numberE, 4, 8, 0);
  // //fPrint(all_cal_bno, 0, 5, 0);
  // Serial.print(mark_event);

  if (debug_func) Serial.println();
  Serial.println();
  Serial.flush();
}

/*
void print_csv() {
  
  //if (write_mode) return;
  double b_real = brake_real / 2.0;
  double b_bar = brake_bar / 1.5;
  static double highest_speed = 0;
  if (estimated_speed > highest_speed) highest_speed = estimated_speed;


  static double highest_ax_avg = 0;
  if (ax_lin_avg_bno > highest_ax_avg) highest_ax_avg = ax_lin_avg_bno;

  fPrint(ax_raw_avg_filt_g_rot, 3, 6, 0);  
  fPrint(ay_raw_avg_filt_g_rot, 3, 7, 0);  
  if (curve_on) fPrint(integral_sum, 3, 7, 0); else fPrint(-integral_sum, 3, 7, 0);
  fPrint(ax_brake, 3, 7, 0);  
  fPrint(b_real, 2, 6, 0);
  fPrint(b_bar, 2, 6, 0);
  fPrint(ax_raw_avg_filt, 3, 7, 0);  
  fPrint(-1, 0, 2, 0); Serial.print(" ");
  Serial.printf("%8s", str_current_mark_index.c_str()); Serial.print(", "); 
  fPrint(DT, 4, 7, 0);
  fPrint(numberA, 4, 8, 0);
  fPrint(numberB, 4, 8, 0);
  fPrint(numberC, 4, 8, 0);
  // fPrint(numberD, 4, 8, 0);
  // fPrint(numberE, 4, 8, 0);
  //fPrint(all_cal_bno, 0, 5, 0);
  Serial.print(mark_event);




  //fPrint(DT, 4, 7, 0);
  //fPrint(timestamp, 0, 11, 0); // + 500) / 1000, 0, 7, 0);


  //fPrint(az_raw_avg_bno - 9.80665, 4, 8, 0);  
  //fPrint(highest_ax_avg, 4, 8, 0);
  //fPrint(deep_ax_real, 4, 8, 0);
  //fPrint(ax_lin_avg_filt, 4, 8, 0);  
  //fPrint(ax_real_confirm, 4, 8, 0);  
  //fPrint(estimated_speed * 2.23694, 4, 8, 0);  // 2.23694 conversion factor to MPH
  //fPrint(highest_speed * 2.23694, 4, 8, 0);  // 2.23694 conversion factor to MPH
  //fPrint(b_real, 2, 6, 0);
  //fPrint(b_bar, 2, 6, 0);
  //fPrint(+1, 0, 3, 0);
  //fPrint(-1, 0, 2, 0);
  //fPrint(numberA, 2, 6, 0);
  //fPrint(numberB, 2, 6, 0);
  //Print(numberC, 2, 6, 0);
  //fPrint(brake_bar_threshold, 2, 6, 0);
  //fPrint(numberE, 1, 8, 0);
  //fPrint(numberF, 1, 5, 0);
  //fPrint((timestamp + 500) / 1000, 0, 7, 0);
  //fPrint(all_cal, 0, 5, 0);
  //Print(DT, 4, 7, 0);
  //Serial.printf("%8s", str_current_mark_index.c_str());  // Right-aligned, e.g., "  123.45" or "1234567"
  //Serial.print(mark_event);



  // fPrint(mark_data, 0, 3, 0);
  // fPrint(brake_real, 0, 3, 0);
  // fPrint(ax_raw_avg_bno, 4, 8, 0);
  // fPrint(ay_raw_avg_bno, 4, 8, 0);
  // fPrint(az_raw_avg_bno, 4, 8, 0);
  // fPrint(ax_lin_avg_bno, 4, 8, 0);
  // fPrint(ay_lin_avg_bno, 4, 8, 0);
  // fPrint(az_lin_avg_bno, 4, 8, 0);
  // fPrint(qw_last_bno, 4, 8, 0);
  // fPrint(qx_norm, 4, 8, 0);
  // fPrint(qy_norm, 4, 8, 0);
  // fPrint(qz_last_bno, 4, 8, 0);
  // fPrint((timestamp + 500) / 1000, 0, 7, 0);
  // fPrint(DT, 4, 7, 0);
  // fPrint(all_cal, 0, 5, 0);
  // Serial.print(mark_event);

  //fPrint(gravity, 4, 7, 0);
  // fPrint(ax_raw_avg_bno, 4, 7, 0);
  // fPrint(az_raw, 4, 7, 0);
  // fPrint(ax, 4, 7, 0);
  // fPrint(az, 4, 7, 0);
  // fPrint(ax_lin_avg_filt, 4, 7, 0);
  // fPrint(label, 1, 3, 0);
  // fPrint(brake_real / 2.0, 1, 3, 0);
  // fPrint(brake_bar / 1.5 , 1, 3, 0);
  // fPrint(numberA, 4, 7, 0);
  // fPrint(numberB, 4, 7, 0);
  // fPrint(numberC, 4, 7, 0);
  //fPrint(numberD, 4, 7, 0);
  //fPrint(DT, 4, 7, 0);
  // fPrint((double)current_mark_index, 0, 2, 0);
  // Serial.print(mark_event);


  // fPrint(ax, 4, 7, 0);
  // fPrint(ay, 4, 7, 0);
  //fPrint(label, 1, 3, 0);
  // fPrint(ax_lin_avg_filt, 4, 7, 0);
  // Serial.print(+1); Serial.print(",");
  // Serial.print(-1); Serial.print(",");


  // fPrint(gravity, 6, 9, 0);
  // fPrint(ax_raw_avg_bno, 4, 7, 0);
  // fPrint(az_raw, 4, 7, 0);
  // fPrint(ax, 4, 7, 0);
  // //fPrint(ay, 4, 7, 0);
  // fPrint(az, 4, 7, 0);
  // fPrint(ax_lin_avg_filt, 4, 7, 0);
  // //fPrint(label, 1, 3, 0);
  // //fPrint(brake_real / 2.0, 1, 3, 0);
  // // fPrint(brake_bar / 1.5 , 1, 3, 0);
  // Serial.print(+1); Serial.print(",");
  // // fPrint(numberA, 4, 7, 0);
  // // fPrint(numberB, 4, 7, 0);
  // // fPrint(numberC, 4, 7, 0);
  // // fPrint(numberD, 4, 7, 0);
  // // fPrint(DT, 4, 7, 0);
  // // fPrint((double)current_mark_index, 0, 2, 0);
  // // Serial.print(mark_event);
  if (debug_func) Serial.println();
  Serial.println();
  Serial.flush();
}*/







