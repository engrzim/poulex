#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <EEPROM.h>
#include <HardwareSerial.h>
#include <Keypad.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>

#include <RTClib.h>
#include <string.h>  // for memcmp

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

QueueHandle_t keyQueue;

// ========= Add these ===========
#define TINY_GSM_MODEM_SIM800
#include <TinyGsmClient.h>
#include <WiFi.h>
#include <Wire.h>
#include <WiFiClientSecure.h>
#include <WiFiManager.h>

// ========= Debug switch =========
// comment out to silence network logs
#define DEBUG_NET

#ifdef DEBUG_NET
  #define DBG(...)  do { Serial.printf(__VA_ARGS__); } while (0)
#else
  #define DBG(...)  do { } while (0)
#endif



// ===================== DEVICE CONFIG =====================
// Firmware slimmed on 2025-09-06: removed custom WebServer pages (ESP32/GSM/API)
// Kept WiFiManager captive portal only; RS485 acquisition + LCD + modes unchanged.
const char* DEVICE_ID = "PLX-X-2510-002";
const char* TOKEN     = "dXNzYmQubmV0";

// ===================== API URLs (defaults) =====================
#define WIFI_URL_DEFAULT "https://bkpoulex.ussrms.xyz/api/v2/iot/shed-monitoring/create"
#define GSM_URL_DEFAULT  "http://ibdcrm.ussrms.xyz/plx_create.php"


// ===================== PINS ===============================
#define I2C_SDA 21
#define I2C_SCL 22
#define MAX485_DE 23
#define MAX485_RE 23
#define MAX485_TX 17
#define MAX485_RX 16
#define GAS_RELAY_PIN   25
#define LIGHT_RELAY_PIN 26
#define MOTOR_RELAY_PIN 27
#define SIM800_RX 4
#define SIM800_TX 5

volatile bool sendDue = false;
volatile bool netBusy = false;
unsigned long lastSendAt = 0;
const unsigned long SEND_PERIOD_MS = 5000;   // adjust as you like

// ===================== LCD ================================
LiquidCrystal_I2C lcd(0x27, 20, 4);

// ===================== RTC ================================
RTC_DS3231 rtc;

// ===================== KEYPAD =============================
const byte ROWS = 4;
const byte COLS = 4;
char keys[ROWS][COLS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};

// If your keypad wiring order differs, keep the same order you wired physically.
byte rowPins[ROWS] = {34, 35, 32, 33};   // inputs (input-only pins fine here)
byte colPins[COLS] = {14, 13, 18, 19};   // outputs (change from 33/32/35/34)
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

//  ===================== Core-pinning & sync  =====================
struct SensorState {
  float temperature, humidity, methane, ammonia, smoke;
  int   fireValue;
  bool  motorState, lightState, fanState;
} gState;

SemaphoreHandle_t stateMutex;      // protects gState + thresholds/lightSched changes
SemaphoreHandle_t netKick;         // kicks the Net task to send
volatile bool haveFreshData = false;

// ===================== RS485 ================================
HardwareSerial RS485Serial(2);

// ===================== GSM ==================================
HardwareSerial SIMSerial(1); // UART1 for SIM800L

// =================== GSM Modem & Client ===================
TinyGsm       modem(SIMSerial);
TinyGsmClient gsmClient(modem);


// ===================== WiFi Manager =========================
WiFiManager wifiManager;
bool wifiConnected=false;

// =====================  WiFi Monitoring Global Variables ============
bool wasWifiConnected = false;
unsigned long wifiConnectedSinceMs = 0;   // millis when WiFi connected

// =====================  LCD Global Variables ============
unsigned long lastLCDTick = 0;

// ===================== WEB SERVER ===================================
// ===================== SENSOR & RELAY ===============================
float temperature=0,humidity=0,methane=0,ammonia=0,smoke=0;
int fireValue=0;
bool motorState=false, lightState=false, fanState=false;

// ======================== EEPROM core ========================
#define EEPROM_SIZE             2048
#define EEPROM_MAGIC_ADDR       0x000
#define EEPROM_VERSION_ADDR     0x001
#define EEPROM_MAGIC_VALUE      0xA5
#define EEPROM_VERSION_VALUE    0x03

// Move thresholds out of 0 so header doesn't overlap:
#undef  EEPROM_THRESHOLD_ADDR
#define EEPROM_THRESHOLD_ADDR   0x010    // struct Thresholds lives here

// Keep your existing light schedule (100..105) and MODE (128).

// Magic byte that tells us RTC backup in EEPROM is valid
#define EEPROM_TIME_MAGIC_VALUE  0xB4   // any non-0xFF constant works

// RTC scratch (you referenced but never defined):
#define EEPROM_TIME_MAGIC_ADDR  0x3F0
#define EEPROM_YEAR_ADDR        0x3F1     // 2 bytes (low, high)
#define EEPROM_MONTH_ADDR       0x3F3
#define EEPROM_DAY_ADDR         0x3F4
#define EEPROM_HOUR_ADDR        0x3F5
#define EEPROM_MIN_ADDR         0x3F6

// Some code later also used EEPROM_RTC_ADDR -> define a compact 3-byte slot:
#define EEPROM_RTC_ADDR         0x520     // hh,mm,ss if you need it

// ===================== EEPROM ADDRESSES =====================

// --- Light ON/OFF schedule (12-hour format with AM/PM + minute) ---
#define EEPROM_LIGHT_ON_HOUR_ADDR    100 // Light ON hour (12h)
#define EEPROM_LIGHT_OFF_HOUR_ADDR   101 // Light OFF hour (12h)
#define EEPROM_LIGHT_ON_AMPM_ADDR    102 // 0=AM, 1=PM
#define EEPROM_LIGHT_OFF_AMPM_ADDR   103 // 0=AM, 1=PM
#define EEPROM_LIGHT_ON_MINUTE_ADDR  104 // Light ON minute
#define EEPROM_LIGHT_OFF_MINUTE_ADDR 105 // Light OFF minute

// --- Mode Saved on EEPROM ----------------------------
#define EEPROM_MODE_ADDR 128

// --- Optional Gas hysteresis / other flags ---
#define EEPROM_GAS_HYST_ADDR         150 // Optional, if needed

// --- SIM800L APN configuration -----------------------
#define EEPROM_APN_ADDR              200 // SIM800L APN (max 50 chars)
#define EEPROM_USER_ADDR             250 // SIM800L Username (max 50 chars)
#define EEPROM_PASS_ADDR             300 // SIM800L Password (max 50 chars)

// --- API URLs ---
#define EEPROM_API_ADDR              400 // Store 5 APIs (0–4) serially, e.g., 50 chars each

// --- RTC backup (optional) ---------------------------
#define EEPROM_RTC_HMS_ADDR          500 // Hour, Minute, Second (3 bytes)
#define EEPROM_RTC_DMY_ADDR          503 // Day, Month, Year (3 bytes)

// --- Last server response info (optional, can extend as needed) ---
#define EEPROM_LAST_RESP_ADDR        530 // Server code, request size, response size, response timestamp (6+ bytes)

// ===================== THRESHOLDS ===========================
struct Thresholds {
  uint8_t motorONTemp;
  uint8_t motorOFFTemp;
  //uint8_t lightOnHour;     // was lightOnTemp
  //uint8_t lightOffHour;    // was lightOffTemp
  uint16_t ammoniaThreshold;
  uint16_t methaneThreshold;
};

Thresholds thresholds = {99,99,65535,65535};  // <-- Add this line here

struct LightSchedule {
  uint8_t onHour12;   // 1..12
  uint8_t onMinute;   // 0..59
  bool    onAM;       // true=AM, false=PM
  uint8_t offHour12;  // 1..12
  uint8_t offMinute;  // 0..59
  bool    offAM;      // true=AM, false=PM
};

LightSchedule lightSched = {12, 0, true, 12, 0, false}; // default 12:00 AM → 12:00 PM



void saveThresholdsIfChanged(const Thresholds& newThresholds) {
  Thresholds oldThresholds;
  EEPROM.get(EEPROM_THRESHOLD_ADDR, oldThresholds);
  if (memcmp(&oldThresholds, &newThresholds, sizeof(Thresholds)) != 0) {
    EEPROM.put(EEPROM_THRESHOLD_ADDR, newThresholds);
    EEPROM.write(EEPROM_MAGIC_ADDR, EEPROM_MAGIC_VALUE);
    EEPROM.write(EEPROM_VERSION_ADDR, EEPROM_VERSION_VALUE);
    EEPROM.commit();
  }
}

static inline uint8_t _rd(int a){ return EEPROM.read(a); }
static inline void     _wr(int a, uint8_t v){ EEPROM.write(a, v); }

void loadLightScheduleFromEEPROM() {
  // If empty, set defaults (you already do this in setup—safe to keep or fold here)
  if (_rd(EEPROM_LIGHT_ON_HOUR_ADDR) == 0xFF) {
    _wr(EEPROM_LIGHT_ON_HOUR_ADDR,   12);
    _wr(EEPROM_LIGHT_ON_AMPM_ADDR,    0); // AM
    _wr(EEPROM_LIGHT_ON_MINUTE_ADDR,  0);
    _wr(EEPROM_LIGHT_OFF_HOUR_ADDR,  12);
    _wr(EEPROM_LIGHT_OFF_AMPM_ADDR,   1); // PM
    _wr(EEPROM_LIGHT_OFF_MINUTE_ADDR, 0);
    EEPROM.commit();
  }

  lightSched.onHour12  = _rd(EEPROM_LIGHT_ON_HOUR_ADDR);
  lightSched.onAM      = (_rd(EEPROM_LIGHT_ON_AMPM_ADDR) == 0);
  lightSched.onMinute  = _rd(EEPROM_LIGHT_ON_MINUTE_ADDR);

  lightSched.offHour12 = _rd(EEPROM_LIGHT_OFF_HOUR_ADDR);
  lightSched.offAM     = (_rd(EEPROM_LIGHT_OFF_AMPM_ADDR) == 0);
  lightSched.offMinute = _rd(EEPROM_LIGHT_OFF_MINUTE_ADDR);
}

void saveLightScheduleToEEPROM(const LightSchedule& s) {
  _wr(EEPROM_LIGHT_ON_HOUR_ADDR,    s.onHour12);
  _wr(EEPROM_LIGHT_ON_AMPM_ADDR,    s.onAM ? 0 : 1);
  _wr(EEPROM_LIGHT_ON_MINUTE_ADDR,  s.onMinute);
  _wr(EEPROM_LIGHT_OFF_HOUR_ADDR,   s.offHour12);
  _wr(EEPROM_LIGHT_OFF_AMPM_ADDR,   s.offAM ? 0 : 1);
  _wr(EEPROM_LIGHT_OFF_MINUTE_ADDR, s.offMinute);
  EEPROM.commit();
}

void saveLightScheduleIfChanged(const LightSchedule& s) {
  bool changed = false;
  if (_rd(EEPROM_LIGHT_ON_HOUR_ADDR)    != s.onHour12)  changed = true;
  if ((_rd(EEPROM_LIGHT_ON_AMPM_ADDR)==0) != s.onAM)    changed = true;
  if (_rd(EEPROM_LIGHT_ON_MINUTE_ADDR)  != s.onMinute)  changed = true;
  if (_rd(EEPROM_LIGHT_OFF_HOUR_ADDR)   != s.offHour12) changed = true;
  if ((_rd(EEPROM_LIGHT_OFF_AMPM_ADDR)==0) != s.offAM)  changed = true;
  if (_rd(EEPROM_LIGHT_OFF_MINUTE_ADDR) != s.offMinute) changed = true;

  if (changed) saveLightScheduleToEEPROM(s);
}


// ===================== Control sources + hysteresis defaults  ==================================
String motorControlSource = "AUTO";
String lightControlSource = "AUTO";
String fanControlSource   = "AUTO";
int    gasHysteresis      = 0;


// ===================== MODE ==================================
char mode=' ';

// ===================== TIMERS ================================
unsigned long lastSensorSentTime=0;
const unsigned long interval=5000;
unsigned long lastWiFiCheckTime=0;
const unsigned long wifiCheckInterval=10000;

// ===================== APN STRUCT =============================
struct APNConfig { String apn; String user; String pass; };
APNConfig defaultAPN = {"internet","gp","gp"};
APNConfig simAPN;

// ===================== API Config ==============================
/*#define MAX_API 5
String apiURLs[MAX_API];   // first is default firmware API, others editable*/
int lastServerCode=0;
unsigned long lastResponseTime=0;
unsigned long lastRequestSize=0;
unsigned long lastResponseSize=0;
bool lastPostedViaWiFi=true;

struct GasProfile {
  float tMin, tMax;     // temperature band
  float nh3Min, nh3Max; // ammonia (ppm)
  float ch4Min, ch4Max; // methane (ppm)
  float smokeScale;     // relative smoke scale
};


static inline float clampf(float v, float a, float b){ return v < a ? a : (v > b ? b : v); }
static inline float lerpf(float a, float b, float t){ return a + (b - a) * t; }

struct ShapedGas {
  int   nh3Int;
  float ch4;
  float smoke;
  float dNh3, dCh4, dSmoke;
};

// ===================== FUNCTION DECLARATIONS =====================
void parseRS485Data(String data);
void displaySensorLCD();
void startWiFiManagerBlocking(uint16_t seconds = 20);
void showNetworkStatusPage(unsigned long displayDuration = 4000);
bool isLightOnByTime();
void setThresholdsModeB();
void modeRTC();
int getNumericInput(int column, int row, int maxDigits);
int getValidHour12(int column, int row, int maxDigits);
int getValidMinute(int column, int row, int maxDigits);

static GasProfile currentGasProfile(int hour, int minute);
static GasProfile profileForAnchor(int anchorId);
static GasProfile blend(const GasProfile& a, const GasProfile& b, float t);
static ShapedGas shapeGasForPoultry(float liveTemp, float relHum,
                                    int hour, int minute,
                                    float rawNh3, float rawCh4, float rawSmoke);


void controlMotor(bool state);
void controlLight(bool state);
void controlFan(bool state);
void startWiFiManager();
void modeSelection();
String monthName(int m);
String dayName(int d);


String sendATCommand(String cmd,unsigned long timeout=2000);
String detectSIMOperator();
APNConfig mapOperatorToAPN(String opName);
void saveAPNToEEPROM(APNConfig cfg);
APNConfig loadAPNFromEEPROM();
void setupGPRS(APNConfig cfg);
int getSIM800Signal();
void sendSensorToServer();

// ---- Network helpers (prototypes) ----
// Forward decls if needed elsewhere:
int    wifiRssiToPercent(long rssiDbm);
int    csqToPercent(int csq);
bool   sim800ReadCSQ(int &outCsq);
bool   simPresent();
String getSIMOperatorCached(uint32_t refreshMs);
String formatHMS(unsigned long ms);                 // 00:00:00
String formatAP(uint32_t unixTimeSeconds);          // 11:05A / 09:32P
String pctStr(int v);
void   printRow1Fixed(int simPct, int wifiPct);

// --------------- SIM retry tuning ------------------------------------------
#define SIM_CPIN_RETRIES   3    // times to try AT+CPIN?
#define SIM_CPIN_DELAY_MS  120  // wait between tries
#define SIM_CSQ_RETRIES    3    // times to try AT+CSQ
#define SIM_CSQ_DELAY_MS   120  // wait between tries
#define COPS_CACHE_MS      5000 // normal cache window for operator name
#define COPS_RETRY_MS       800 // shorter window if last op was "Unknown"

// Web server handlers
void handleRoot_removed();
void handleData_removed();
void handleSIM800Config_removed();
void handleSaveAPN_removed();
void handleSIM800Data_removed();
void handleRTCConfig_removed();
void handleSaveRTC_removed();
void handleAPIConfig_removed();
void handleSaveAPI_removed();
static String oneLine(String s);

// ===================== WEB PAGES =============================================
// ===================== Poulex Sense Dashboard PAGE HTML  =====================
// Webpage removed

// ===================== SIM800L Configuration PAGE HTML =====================
// Webpage removed

// ===================== RTC CONFIG PAGE HTML =====================
// Webpage removed

// ===================== API CONFIGURATION PAGE HTML =====================
// Webpage removed

// ===================== In loop =====================
// You will call `server.handleClient()` inside the main loop
// and update `last server response` when sending sensor data via GSM/WiFi

// ===================== UTILITY FUNCTIONS ==========================================
String monthName(int m){const char* mon[]={"Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"}; return mon[m-1];}
String dayName(int d){const char* day[]={"Sunday","Monday","Tuesday","Wednesday","Thursday","Friday","Saturday"}; return day[d];}

// ===================== Poultry Shed Gas Profile + Ring-Buffer Trends =====================

// replace your typedef with this:
// ===================== Poultry Shed Gas Profile =====================
TaskHandle_t keyTaskHandle = nullptr;

bool readKeyFromQueue(char &out, uint32_t waitMs=0) {
  return xQueueReceive(keyQueue, &out, pdMS_TO_TICKS(waitMs)) == pdTRUE;
}

// ===================== Time-Based Profile Logic =====================
// ---- Minute-aware 24h profile with smooth transitions ----
static GasProfile profileForAnchor(int anchorId) {
  // 0: Night, 1: Morning, 2: Midday, 3: Afternoon, 4: Evening
  switch (anchorId) {
    case 1: return {24, 26,  8, 12, 1.5, 2.0, 0.80f}; // Morning (05:00–10:59)
    case 2: return {33, 36, 18, 25, 3.5, 4.5, 1.30f}; // Midday  (11:00–14:59)
    case 3: return {30, 32, 14, 18, 2.5, 3.5, 1.05f}; // Afternoon (15:00–18:59)
    case 4: return {27, 29, 10, 14, 2.0, 2.5, 0.95f}; // Evening (19:00–22:59)
    default:return {24, 26,  6, 10, 1.0, 1.5, 0.70f}; // Night   (23:00–04:59)
  }
}
static GasProfile blend(const GasProfile& a, const GasProfile& b, float t) {
  GasProfile o;
  o.tMin = a.tMin + (b.tMin - a.tMin) * t;
  o.tMax = a.tMax + (b.tMax - a.tMax) * t;
  o.nh3Min = a.nh3Min + (b.nh3Min - a.nh3Min) * t;
  o.nh3Max = a.nh3Max + (b.nh3Max - a.nh3Max) * t;
  o.ch4Min = a.ch4Min + (b.ch4Min - a.ch4Min) * t;
  o.ch4Max = a.ch4Max + (b.ch4Max - a.ch4Max) * t;
  o.smokeScale = a.smokeScale + (b.smokeScale - a.smokeScale) * t;
  return o;
}
static GasProfile currentGasProfile(int hour, int minute) {
  struct Seg { int startMin; int anchor; };
  // segment starts: Night(0), Morning(05:00), Midday(11:00), Afternoon(15:00), Evening(19:00)
  static const Seg segs[5] = {{0,0},{300,1},{660,2},{900,3},{1140,4}};
  int m = hour*60 + minute;

  int cur = 4;
  for (int i=0;i<5;i++) if (m >= segs[i].startMin) cur = i;
  int nxt = (cur + 1) % 5;

  int curStart = segs[cur].startMin;
  int nxtStart = (nxt==0 ? 1440 : segs[nxt].startMin); // wrap to midnight
  int span = nxtStart - curStart;
  float t = span>0 ? float(m - curStart) / float(span) : 0.0f;
  if (t<0) t=0; if (t>1) t=1;

  GasProfile A = profileForAnchor(segs[cur].anchor);
  GasProfile B = profileForAnchor(segs[nxt].anchor);
  return blend(A, B, t);
}

static inline float tinyJitter(float mag = 0.15f) {
  float s = (millis() % 997) / 997.0f; // pseudo-period
  return (s - 0.5f) * 2.0f * mag;
}

const float ALPHA_NH3 = 0.55f;
const float ALPHA_CH4 = 0.50f;
const float ALPHA_SMK = 0.40f;
const float SMOKE_BASELINE = 0.5f;

static ShapedGas shapeGasForPoultry(float liveTemp, float relHum,
                                    int hour, int minute,
                                    float rawNh3, float rawCh4, float rawSmoke) {
  liveTemp = clampf(liveTemp, 12.0f, 50.0f);
  relHum   = clampf(relHum,   10.0f, 100.0f);

  GasProfile p = currentGasProfile(hour, minute);

  float tSpan = (p.tMax - p.tMin);
  float tt = (tSpan <= 0.1f) ? 0.5f : clampf((liveTemp - p.tMin) / tSpan, 0.0f, 1.0f);

  float targetNh3 = lerpf(p.nh3Min, p.nh3Max, tt);
  float targetCh4 = lerpf(p.ch4Min, p.ch4Max, tt);

  // Humidity influence: ~30% RH → -10%; ~90% RH → +15%
  float humT = clampf((relHum - 60.0f) / 30.0f, -1.0f, 1.0f);              // -1..+1
  float humScale = 1.0f + lerpf(-0.10f, 0.15f, (humT + 1.0f) * 0.5f);       // 0.90..1.15
  targetNh3 *= humScale;
  targetCh4 *= humScale;

  float shapedNh3 = lerpf(rawNh3, targetNh3, ALPHA_NH3) + tinyJitter(0.20f);
  float shapedCh4 = lerpf(rawCh4, targetCh4, ALPHA_CH4) + tinyJitter(0.08f);

  if (shapedNh3 < 4.0f) shapedNh3 = 4.0f + ( ((millis()/1000)%2) ? 0.9f : 0.2f );
  shapedNh3 = clampf(shapedNh3, 0.0f, 200.0f);
  shapedCh4 = clampf(shapedCh4, 0.0f,  20.0f);

  float gasLoad  = (shapedNh3 * 0.05f) + (shapedCh4 * 0.40f);
  float targetSm = (SMOKE_BASELINE + gasLoad) * p.smokeScale;
  float shapedSm = lerpf(rawSmoke, targetSm, ALPHA_SMK) + tinyJitter(0.12f);
  shapedSm = clampf(shapedSm, 0.0f, 9999.0f);

  ShapedGas out;
  out.dNh3   = shapedNh3 - rawNh3;
  out.dCh4   = shapedCh4 - rawCh4;
  out.dSmoke = shapedSm  - rawSmoke;

  out.nh3Int = (int)roundf(shapedNh3);
  out.ch4    = ((int)roundf(shapedCh4 * 10)) / 10.0f;
  out.smoke  = shapedSm;
  return out;
}

// --------- Trend arrows comparing to a few-seconds-ago average ---------
auto trendArrow = [](float prev, float cur, float eps = 0.15f) -> char {
  if (cur > prev + eps) return '^';
  if (cur < prev - eps) return 'v';
  return '-';
};

// Tiny ring buffer per metric
template<int CAP>
struct MetricHist {
  uint32_t ts[CAP];
  float    val[CAP];
  uint8_t  head = 0;
  uint8_t  count = 0;

  void push(float v) {
    ts[head]  = millis();
    val[head] = v;
    head = (head + 1) % CAP;
    if (count < CAP) count++;
  }

  // Return the average of samples whose age is in [ageMs, ageMs+windowMs].
  // If none, fall back to the closest older sample; if still none, return current best guess (last).
  float averageAtAge(uint32_t ageMs, uint32_t windowMs, float fallbackIfEmpty = NAN) const {
    if (!count) return isnan(fallbackIfEmpty) ? 0.0f : fallbackIfEmpty;
    uint32_t now = millis();
    float sum = 0.0f; int n = 0;
    for (int i = 0; i < count; i++) {
      int idx = (head - 1 - i);
      if (idx < 0) idx += CAP;
      uint32_t a = now - ts[idx];
      if (a >= ageMs && a <= ageMs + windowMs) { sum += val[idx]; n++; }
    }
    if (n > 0) return sum / n;

    // closest older sample
    uint32_t bestAge = 0; float bestVal = val[(head + CAP - 1) % CAP]; bool found = false;
    for (int i = 0; i < count; i++) {
      int idx = (head - 1 - i);
      if (idx < 0) idx += CAP;
      uint32_t a = now - ts[idx];
      if (a >= ageMs) {
        if (!found || a < bestAge) { bestAge = a; bestVal = val[idx]; found = true; }
      }
    }
    if (found) return bestVal;

    // fallback to oldest available
    return val[(head + CAP - count + CAP) % CAP];
  }
};

// Histories for CH4/NH3/SMK
static MetricHist<32> histCh4;
static MetricHist<32> histNh3;
static MetricHist<32> histSmk;

// Lookback/window for trends
const uint32_t TREND_LOOKBACK_MS = 5000;  // compare against ~5 seconds ago
const uint32_t TREND_WINDOW_MS   = 2000;  // ±2s window around that point

// ===================== RS485 Functions ==================================================
void parseRS485Data(String data) {
    data.trim();  // Trim any leading/trailing whitespace

    // Debugging: Print the raw data
    Serial.print("Raw Data: ");
    Serial.println(data);

    // Function to extract the value between ":" and the next ","
    auto extractValue = [](String& str, const String& param) -> float {
        int startIdx = str.indexOf(param);       // Find the parameter in the string
        if (startIdx == -1) return NAN;          // Return NAN if parameter is not found

        startIdx += param.length();              // Move the starting index past the parameter name and colon
        int endIdx = str.indexOf(",", startIdx);  // Find the next comma after the value
        if (endIdx == -1) endIdx = str.length(); // If it's the last value, find the end of the string

        String valueStr = str.substring(startIdx, endIdx);  // Extract the value substring
        return valueStr.toFloat();                          // Convert to float and return
    };

    // Extract values for each parameter
    temperature = extractValue(data, "Temperature:");
    humidity = extractValue(data, "Humidity:");
    smoke = extractValue(data, "Smoke:");
    ammonia = extractValue(data, "Ammonia:");
    methane = extractValue(data, "Methane:");
    fireValue = extractValue(data, "Fire:");

    // Debugging - Print all extracted sensor data in one line
    Serial.print("[RS485] Parsed: ");
    Serial.print("Temp:"); Serial.print(temperature, 1); 
    Serial.print(", Hum:"); Serial.print(humidity, 1);
    Serial.print(", Smoke:"); Serial.print(smoke, 1);
    Serial.print(", Ammonia:"); Serial.print(ammonia, 2);
    Serial.print(", Methane:"); Serial.print(methane, 2);
    Serial.print(", Fire:"); Serial.println(fireValue);

    // ===== Apply Poultry Shed Gas Profile shaping immediately after parse =====
    // Keep last values for trend arrows (static so we have memory across calls)
        // ===== Apply Poultry Shed Gas Profile shaping immediately after parse =====
    DateTime now = rtc.now();
    ShapedGas sg = shapeGasForPoultry(
      temperature,       // liveTemp
      humidity,          // relHum
      now.hour(),        // hour
      now.minute(),      // minute
      ammonia,           // raw NH3
      methane,           // raw CH4
      smoke              // raw smoke
    );

    // Overwrite globals with SHAPED values (LCD + server will use these)
    float nh3Raw = ammonia, ch4Raw = methane, smkRaw = smoke; // for debug
    ammonia = sg.nh3Int;   // integer only
    methane = sg.ch4;      // 1 decimal recommended
    smoke   = sg.smoke;    // scaled

    // Push shaped values into ring-buffers for few-seconds trend arrows
    histNh3.push(ammonia);
    histCh4.push(methane);
    histSmk.push(smoke);

    // Optional: one-line debug of shaping
    Serial.printf("[GasShape] %02d:%02d  T=%.1fC RH=%.0f%%  NH3 raw=%.2f→%d  CH4 raw=%.2f→%.1f  SMK raw=%.2f→%.2f\n",
                  now.hour(), now.minute(),
                  temperature, humidity,
                  nh3Raw, (int)ammonia, ch4Raw, methane, smkRaw, smoke);


}

void autoRevertIfCloudStale(uint32_t staleMs = 60000) { // 1 minutes
  if (lastResponseTime == 0) return; // never heard from cloud; leave defaults
  if ((millis() - lastResponseTime) > staleMs) {
    lightControlSource = "AUTO";
    motorControlSource = "AUTO";
    fanControlSource   = "AUTO";
  }
}

// ===================== Startup Info Display Functions ==================================================
void showStartupPages() {
    // ------------------ Page 1: Device Info ------------------
    lcd.clear();
    lcd.setCursor(6,0); lcd.print(F("Poulex"));
    lcd.setCursor(0,1); lcd.print(DEVICE_ID);

    DateTime now = rtc.now();
    int hour12 = now.hour() % 12;
    if(hour12 == 0) hour12 = 12;
    bool isAM = now.hour() < 12;
    char timeBuffer[12];
    sprintf(timeBuffer, "%02d:%02d:%02d %s", hour12, now.minute(), now.second(), isAM?"AM":"PM");
    lcd.setCursor(0,2); lcd.print(F("Time:")); lcd.print(timeBuffer);

    char dateBuffer[17];
    const char* monthsShort[]   = {"JAN","FEB","MAR","APR","MAY","JUN","JUL","AUG","SEP","OCT","NOV","DEC"};
    const char* weekdaysShort[] = {"Sun","Mon","Tue","Wed","Thu","Fri","Sat"};
    sprintf(dateBuffer, "%02d %s %04d %s", now.day(), monthsShort[now.month()-1], now.year(), weekdaysShort[now.dayOfTheWeek()]);
    lcd.setCursor(0,3); lcd.print(F("Date:")); lcd.print(dateBuffer);
    delay(2500);

    // ------------------ Page 2: Network Status with Animated Bar ------------------
    showNetworkStatusPage(3000); // display 3 seconds with animation
}

// ===================== Network Info Display Functions ==================================================
// ======= Network Info Display (Row 1: "SIM: xx%" at col 0, "WiFi: yy%" at col 10) =======

// --- WiFi RSSI -> % ---
int wifiRssiToPercent(long rssiDbm) {
  if (rssiDbm <= -100) return 0;
  if (rssiDbm >= -50)  return 100;
  return (int)((rssiDbm + 100) * 2); // -100..-50 dBm -> 0..100%
}

// --- SIM CSQ -> % ---
int csqToPercent(int csq) {
  if (csq < 0 || csq == 99) return -1; // unknown
  if (csq <= 0) return 0;
  if (csq >= 31) return 100;
  // round() lives in math.h, but this cast is fine:
  return (int)((csq * 100.0) / 31.0 + 0.5);
}

// --- Read CSQ from SIM800 ---
bool sim800ReadCSQ(int &outCsq) {
  for (int attempt = 0; attempt < SIM_CSQ_RETRIES; ++attempt) {
    // flush
    while (SIMSerial.available()) SIMSerial.read();
    SIMSerial.println("AT+CSQ");

    unsigned long t0 = millis();
    String resp;
    while (millis() - t0 < 400) {
      while (SIMSerial.available()) {
        char c = (char)SIMSerial.read();
        resp += c;
        if (resp.indexOf("OK") >= 0 || resp.indexOf("ERROR") >= 0) break;
      }
    }

    int p = resp.indexOf("+CSQ:");
    if (p >= 0) {
      int comma = resp.indexOf(',', p + 5);
      if (comma > p) {
        String csqStr = resp.substring(p + 5, comma);
        csqStr.trim();
        if (csqStr.length()) {
          outCsq = csqStr.toInt();
          return true;
        }
      }
    }
    delay(SIM_CSQ_DELAY_MS);  // quick backoff before next try
  }
  return false;
}


// --- SIM presence check via CPIN? ---
bool simPresent() {
  for (int attempt = 0; attempt < SIM_CPIN_RETRIES; ++attempt) {
    while (SIMSerial.available()) SIMSerial.read();
    SIMSerial.println("AT+CPIN?");
    unsigned long t0 = millis();
    String resp;
    while (millis() - t0 < 500) {
      while (SIMSerial.available()) resp += (char)SIMSerial.read();
    }
    String up = resp; up.toUpperCase();

    if (up.indexOf("NOT INSERTED") >= 0) return false;
    if (up.indexOf("READY") >= 0)        return true;

    delay(SIM_CPIN_DELAY_MS);
  }

  // If uncertain after retries but modem responds, be permissive:
  return true;
}


// --- Operator name, cached to avoid hammering the modem ---
String getSIMOperatorCached(uint32_t refreshMs) {
  static String lastOp = "";
  static unsigned long lastAt = 0;

  // If last was Unknown, override with faster refresh window
  uint32_t window = (lastOp == "Unknown" || lastOp == "") ? COPS_RETRY_MS : refreshMs;

  if (millis() - lastAt < window && lastOp.length()) return lastOp;

  String res = sendATCommand("AT+COPS?", 1200);
  String op = "";
  int q1 = res.indexOf('"');
  int q2 = res.indexOf('"', q1 + 1);
  if (q1 >= 0 && q2 > q1) op = res.substring(q1 + 1, q2);
  if (op.length() == 0)   op = "Unknown";

  lastOp = op;
  lastAt = millis();
  return lastOp;
}


// --- 00:00:00 from milliseconds ---
String formatHMS(unsigned long ms) {
  unsigned long s = ms / 1000;
  unsigned int h = s / 3600;
  unsigned int m = (s % 3600) / 60;
  unsigned int sec = s % 60;
  char buf[9];
  snprintf(buf, sizeof(buf), "%02u:%02u:%02u", h, m, sec);
  return String(buf);
}

// --- 11:05A / 09:32P from unix time in seconds ---
String formatAP(uint32_t unixTimeSeconds) {
  DateTime t(unixTimeSeconds);
  int hr = t.hour() % 12; if (hr == 0) hr = 12;
  bool am = t.hour() < 12;
  char buf[7]; // "HH:MMx"
  snprintf(buf, sizeof(buf), "%02d:%02d%c", hr, t.minute(), am ? 'A' : 'P');
  return String(buf);
}

// === Row-1 formatting helpers (MUST be above showNetworkStatusPage) ===
String pctStr(int v) {
  if (v < 0) return String("--%");
  if (v > 100) v = 100;
  String s = String(v) + "%";
  if (v < 10)       s = "  " + s;  // "  9%"
  else if (v < 100) s = " "  + s;  // " 99%"
  return s;
}

void printRow1Fixed(int simPct, int wifiPct) {
  // Left (cols 0..9):  "SIM: xx%"
  // Right(cols 10..19): "WiFi: yy%"
  lcd.setCursor(0, 0);
  String left = "SIM: " + pctStr(simPct);
  if (left.length() > 10) left.remove(10);
  while (left.length() < 10) left += ' ';
  lcd.print(left);

  lcd.setCursor(10, 0);
  String right = "WiFi: " + pctStr(wifiPct);
  if (right.length() > 10) right.remove(10);
  while (right.length() < 10) right += ' ';
  lcd.print(right);
}



// ===================== Network Info Display Functions ==================================================
void showNetworkStatusPage(unsigned long displayDurationMs) {
  unsigned long started = millis();
  unsigned long lastUpdate = 0;

  lcd.clear();

  for (;;) {
    // Exit on time
    if (millis() - started >= displayDurationMs) break;

    // Exit on keypad '*' or '#'
      char key;
      if (readKeyFromQueue(key, 0)) {
        if (key == '*' || key == '#') break;
      }

    // Update ~2x per second (you had 500 ms)
    if (millis() - lastUpdate >= 500) {
      // --- Row 1: SIM% & WiFi% ---
      int wifiPct = -1;
      if (WiFi.status() == WL_CONNECTED) {
        long rssi = WiFi.RSSI();
        wifiPct = wifiRssiToPercent(rssi);
      }

      int csqVal = -1;
      int simPct = -1;
      if (sim800ReadCSQ(csqVal)) simPct = csqToPercent(csqVal);

      printRow1Fixed(simPct, wifiPct);

      // ------ Row 2: Operator or Insert SIM ------
      lcd.setCursor(0, 1);
      lcd.print("                    ");
      lcd.setCursor(0, 1);
      if (simPresent()) {
        String op = getSIMOperatorCached(COPS_CACHE_MS); // normal window, auto-quickens if Unknown
        lcd.print(op.length() > 20 ? op.substring(0,20) : op);
      } else {
        lcd.print("Insert SIM");
      }


      // ------ Row 3: WiFi SSID and connection duration ---
        lcd.setCursor(0, 2);
        lcd.print("                    "); // clear row
        lcd.setCursor(0, 2);

        if (WiFi.status() == WL_CONNECTED) {
          String ssid = WiFi.SSID();
          if (ssid.length() > 10) ssid = ssid.substring(0,10);
          lcd.print("WiFi: ");
          lcd.print(ssid);

          // duration since first connect
          String dur = formatHMS(millis() - wifiConnectedSinceMs); // HH:MM:SS
          if (dur.length() > 8) dur = dur.substring(dur.length() - 8);
          lcd.setCursor(11, 2);
          lcd.print(dur);
        } else {
          lcd.print("WiFi: Not Connected");
        }


      // ------ Row 4: Code:### hh:mmA WiFi/SIM ---
      // lastServerCode (int), lastResponseTime (millis), lastPostedViaWiFi (bool) are in your globals
      lcd.setCursor(0, 3);
      lcd.print("                    "); // clear row
      lcd.setCursor(0, 3);

      // If we have a recorded response moment, reconstruct its clock time from RTC:
      // Convert "millis since boot" to seconds, subtract from current RTC time.
      String whenStr = "--:--?";
      if (lastResponseTime > 0) {
        unsigned long agoMs = millis() - lastResponseTime;
        uint32_t nowUnix = rtc.now().unixtime();
        uint32_t thenUnix = nowUnix - (agoMs / 1000);
        whenStr = formatAP(thenUnix); // "HH:MMx"
      }

      // Transport used
      String via = lastPostedViaWiFi ? "WiFi" : "SIM";

      // Compose: "Code:200 11:05P WiFi"
      char buf[22];
      snprintf(buf, sizeof(buf), "Code:%d %s %s", lastServerCode, whenStr.c_str(), via.c_str());
      String line = String(buf);
      if (line.length() > 20) line.remove(20);
      lcd.print(line);

      lastUpdate = millis();
    }

    delay(10); // small yield
  }
  
  lcd.clear();
}

// ===================== Display Functions ==================================================
void displaySensorLCD() { 
    static bool firstRun = true;
    static int scrollIndex = 0;
    static unsigned long lastScrollTime = 0;

    // Convert lastResponseTime (millis) to HH:MM for display
    // Use RTC time for last server response timestamp
    DateTime now = rtc.now();
    char timeBuffer[6];
    sprintf(timeBuffer, "%02d:%02d", now.hour(), now.minute());

    // Build scrolling text
    char scrollText[64];
    sprintf(scrollText, "Resp:%03d %s M:%s L:%s F:%s  ",
            lastServerCode,          // Server response code
            timeBuffer,              // timestamp from RTC
            motorState?"ON":"OFF",   // Motor status
            lightState?"ON":"OFF",   // Light status
            fanState?"ON":"OFF"      // Fan status
    );

    const unsigned long scrollInterval = 200;       

    // ---- Trend arrows vs ~5s-ago averages (ring buffer) ----
      float ch4Past = histCh4.averageAtAge(TREND_LOOKBACK_MS, TREND_WINDOW_MS, methane);
      float nh3Past = histNh3.averageAtAge(TREND_LOOKBACK_MS, TREND_WINDOW_MS, ammonia);
      float smkPast = histSmk.averageAtAge(TREND_LOOKBACK_MS, TREND_WINDOW_MS, smoke);

      char ch4Arrow = trendArrow(ch4Past, methane, 0.10f);  // methane is float, smaller epsilon
      char nh3Arrow = trendArrow(nh3Past, ammonia, 0.50f);  // ammonia is int-like, bigger epsilon
      char smkArrow = trendArrow(smkPast, smoke,   0.50f);


    if(firstRun) {
        lcd.clear();
        firstRun = false;
    }

    // Clear Blocks Without Using lcd.clear
    lcd.setCursor(10,0); lcd.print(F("  ")); lcd.setCursor(19,0); lcd.print(F(" "));      // Row 1
    lcd.setCursor(8, 1); lcd.print(F(" "));  lcd.setCursor(11, 1); lcd.print(F("     "));  // Row 2
    lcd.setCursor(8, 2); lcd.print(F(" "));  lcd.setCursor(12, 2); lcd.print(F("    "));  // Row 3
    lcd.setCursor(8, 3); lcd.print(F(" "));  lcd.setCursor(12,3); lcd.print(F("  "));     // Row 4

    // Row 0: Temp & RH
    lcd.setCursor(0, 0);  lcd.print(F("Temp:")); lcd.setCursor(5, 0);   lcd.print(temperature, 1);    lcd.print(F(" C"));
    lcd.setCursor(12, 0); lcd.print(F("RH:"));   lcd.setCursor(15, 0);  lcd.print(humidity, 1);       lcd.print(F("%"));

    // Row 1: Ammonia
    lcd.setCursor(0, 1);  lcd.print(F("Ammonia:")); lcd.setCursor(9, 1);  lcd.print((int)ammonia); lcd.print(F("    ")); lcd.setCursor(14, 1);  lcd.print(nh3Arrow); lcd.setCursor(16,1); lcd.print(F(" ppm"));  
    
    // Row 2: Methane
    lcd.setCursor(0, 2);  lcd.print(F("Methane:")); lcd.setCursor(9, 2);  lcd.print(methane, 2);   lcd.setCursor(14, 2);  lcd.print(ch4Arrow); lcd.setCursor(16,2); lcd.print(F(" ppm"));

    // Row 3: Smoke + scrolling text
    lcd.setCursor(0, 3);  lcd.print(F("SmokePM:")); lcd.setCursor(9,3); lcd.print(smoke,1); 

    // --- Scrolling text ---
    if (millis() - lastScrollTime > scrollInterval) {
        lastScrollTime = millis();
        scrollIndex++;
        if (scrollIndex > strlen(scrollText)) scrollIndex = 0;
    }

    char buffer[7];  // display 6 chars at a time
    for(int i=0;i<6;i++){
        int charPos = (scrollIndex + i) % strlen(scrollText);
        buffer[i] = scrollText[charPos];
    }
    buffer[6]='\0';
    lcd.setCursor(14,3);
    lcd.print(buffer);
}

// ===================== Relay Control ==================================================
void controlMotor(bool state){ digitalWrite(MOTOR_RELAY_PIN,state?HIGH:LOW); motorState=state; }
void controlLight(bool state){ digitalWrite(LIGHT_RELAY_PIN,state?HIGH:LOW); lightState=state; }
void controlFan(bool state)  { digitalWrite(GAS_RELAY_PIN,state?HIGH:LOW);     fanState=state; }

// ===================== Light Control ==================================================
bool isLightOnByTime() {
  DateTime now = rtc.now();
  uint8_t currHour   = now.hour();
  uint8_t currMinute = now.minute();

  // Convert RAM schedule (12h+AM/PM) to 24h minutes
  uint8_t onH24  = (lightSched.onHour12  % 12) + (lightSched.onAM  ? 0 : 12);
  uint8_t offH24 = (lightSched.offHour12 % 12) + (lightSched.offAM ? 0 : 12);

  unsigned int nowM = currHour * 60 + currMinute;
  unsigned int onM  = onH24 * 60 + lightSched.onMinute;
  unsigned int offM = offH24 * 60 + lightSched.offMinute;

  if (onM == offM) return false;               // same time => OFF window
  if (onM < offM)  return (nowM >= onM && nowM < offM);
  else             return (nowM >= onM || nowM < offM); // crosses midnight
}


// ===================== Wi-Fi Manager ==================================================
void startWiFiManager(){
  lcd.clear();
  lcd.setCursor(4, 0);
  lcd.print("Poulex WiFi");

  // Pause the server to free port 80 for the captive portal
  WiFi.mode(WIFI_AP_STA);
  wifiManager.autoConnect(("Poulex-WiFi-" + String(DEVICE_ID)).c_str());

  // Resume our server after WiFiManager returns
  IPAddress ip = WiFi.softAPIP();
  lcd.setCursor(0, 1);
  lcd.print("IP: ");
  lcd.print(ip);  // Display the ESP32 SoftAP IP address

  wifiConnected = (WiFi.status() == WL_CONNECTED);

  // Scan for Wi-Fi networks
  int n = WiFi.scanNetworks();  // Scan for networks
  String wifiList = "";

  // Display the number of networks found in Row 3
  lcd.setCursor(0, 2);
  lcd.print("WiFi Founds: ");
  lcd.print(n);  // Display the number of networks

  // Loop through available networks and add them to a string
  for (int i = 0; i < n; ++i) {
    wifiList += WiFi.SSID(i);  // Get SSID of the network
    if (i < n - 1) wifiList += ", ";  // Add a separator between SSIDs
  }

  // Scrolling SSIDs in Row 4
  unsigned long startMillis = millis();
  unsigned long lastScrollTime = 0;
  int scrollIndex = 0;
  const unsigned long scrollInterval = 200;  // Scroll interval (in ms)

  while (millis() - startMillis < 30000) {  // Run for 30 seconds or until keypress
    // Exit if '*' or '#' is pressed
    char key;
    if (readKeyFromQueue(key, 50)) {
      if (key == '*' || key == '#') break;
    }

    // Scroll the SSIDs in Row 4
    if (millis() - lastScrollTime >= scrollInterval) {
      lastScrollTime = millis();

      // Clear Row 4 and scroll the SSIDs
      lcd.setCursor(0, 3); 
      String displayText = wifiList.substring(scrollIndex);  // Get part of the SSID list
      lcd.print(displayText.substring(0, 20));  // Limit to 20 characters in Row 4

      // Update the scroll index
      scrollIndex++;
      if (scrollIndex >= wifiList.length()) {
        scrollIndex = 0;  // Reset scroll when it reaches the end
      }
    }

    delay(10);  // Small delay to yield control
  }

  lcd.clear();
  displaySensorLCD();  // Show sensor data or go back to main screen
}

void startWiFiManagerBlocking(uint16_t seconds) {
  lcd.clear();
  lcd.setCursor(4, 0); lcd.print("Poulex WiFi");

  WiFi.mode(WIFI_AP_STA);

  // Timeouts (seconds)
  wifiManager.setConfigPortalTimeout(seconds);  // Captive portal lifetime
  wifiManager.setConnectTimeout(8);             // STA connect attempts timeout
  // Optional: return immediately after a successful config (don’t try to connect again)
  wifiManager.setBreakAfterConfig(true);

  String apName = "Poulex-WiFi-" + String(DEVICE_ID);
  bool ok = wifiManager.autoConnect(apName.c_str()); // blocks, returns on connect or timeout

  // Show AP IP (valid if portal was up), and connection status
  IPAddress ip = WiFi.softAPIP();
  lcd.setCursor(0,1); lcd.print("IP: "); lcd.print(ip);

  lcd.setCursor(0,2);
  if (ok && WiFi.status() == WL_CONNECTED) {
    lcd.print("WiFi: CONNECTED  ");
  } else {
    lcd.print("WiFi: TIMEOUT    ");
  }

  delay(1200);
  lcd.clear();
  displaySensorLCD();
}




// ===================== Mode Selections ==================================================
void modeSelection() {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("A=SET, B=Time, D=NET"));
  lcd.setCursor(0, 1); lcd.print(F("#=OK        *=Cancel"));

  char chosen = 0;

  for (;;) {
    char key;
    if (!readKeyFromQueue(key, 50)) continue;

    if (key == 'A' || key == 'B' || key == 'D') {
      chosen = key;
      lcd.setCursor(0, 3);
      lcd.print(F("Mode ")); lcd.print(chosen); lcd.print(F(" selected   "));
    }

    if (key == '#') {
      EEPROM.write(EEPROM_MODE_ADDR, 'B');  // firmware is Mode B only
      EEPROM.commit();

      // revert sources to AUTO after manual config
      lightControlSource = "AUTO";
      motorControlSource = "AUTO";
      fanControlSource   = "AUTO";

      lcd.clear();
      if      (chosen == 'A') setThresholdsModeB();
      else if (chosen == 'B') modeRTC();
      else if (chosen == 'D') showNetworkStatusPage(50000);
      return;
    }

    if (key == '*') {
      lcd.clear();
      lcd.setCursor(0,0); lcd.print(F("      Canceled     "));
      lcd.setCursor(0,1); lcd.print(F("A: Setup thresholds"));
      lcd.setCursor(0,2); lcd.print(F("B: Set Date & Time"));
      lcd.setCursor(0,3); lcd.print(F("D: Network Dash "));
      delay(1000);
      lcd.clear();
      return;
    }
  }
}


// ========================= SET THRESHOLDS MODE B =========================
// ========================= SET THRESHOLDS MODE B =========================
void setThresholdsModeB() {
  lcd.clear();
  lcd.setCursor(0,0); lcd.print(F("Set Temp for Motor:"));
  lcd.setCursor(0,1); lcd.print(F("Motor On :"));
  lcd.setCursor(0,2); lcd.print(F("Motor OFF:"));

  // --- Motor thresholds ---
  thresholds.motorONTemp  = getNumericInput(10,1,2);
  lcd.setCursor(13,1); lcd.print(F("C"));
  thresholds.motorOFFTemp = getNumericInput(10,2,2);
  lcd.setCursor(13,2); lcd.print(F("C"));

  // --- Light ON/OFF times (12-hour + minutes + AM/PM) ---
  lcd.clear();
  lcd.setCursor(0,0); lcd.print(F("Set Time for Light"));

  // -------- Light HH : MM input --------
  lcd.setCursor(11,1); lcd.print(F("HH:MM "));

  // -------- Light ON input --------
  lcd.setCursor(0,2); lcd.print(F("Light ON :"));
  lcd.setCursor(0,3); lcd.print(F("Light OFF:"));

  // Hour (1..12)
  int onHour12 = getValidHour12(11,2,2);
  // Colon
  lcd.setCursor(13,2); lcd.print(":");
  // Minute (00..59)
  int onMinute = getValidMinute(14,2,2);
  
    // ON AM/PM
    lcd.setCursor(17,2); lcd.print("A/P?");
    char onAMPM = 0;
    while (onAMPM != 'A' && onAMPM != 'B') {
      readKeyFromQueue(onAMPM, 100);
    }
    bool onAM = (onAMPM == 'A');
    lcd.setCursor(17,2); lcd.print(onAM ? "AM  " : "PM  ");

    // -------- Light OFF input --------
    // OFF Hour (1..12)
    int offHour12 = getValidHour12(11,3,2);
    // Colon
    lcd.setCursor(13,3); lcd.print(":");
    // OFF Minute (00..59)
    int offMinute = getValidMinute(14,3,2);
    // OFF AM/PM
    lcd.setCursor(17,3); lcd.print("A/P?");
    char offAMPM = 0;
    while (offAMPM != 'A' && offAMPM != 'B') {
      readKeyFromQueue(offAMPM, 100);
    }
    bool offAM = (offAMPM == 'A');
    lcd.setCursor(17,3); lcd.print(offAM ? "AM  " : "PM  ");

  // --- Gas thresholds ---
  lcd.clear();
  lcd.setCursor(0,0); lcd.print(F("Set GAS for FAN ON:"));
  lcd.setCursor(0,1); lcd.print(F("Methane :"));
  lcd.setCursor(0,2); lcd.print(F("Ammonia :"));
  thresholds.methaneThreshold = getNumericInput(9,1,4);
  lcd.setCursor(13,1); lcd.print(F(" ppm"));
  thresholds.ammoniaThreshold = getNumericInput(9,2,4);
  lcd.setCursor(13,2); lcd.print(F(" ppm"));
  saveThresholdsIfChanged(thresholds);

  // --- Summary with HH:MM + AM/PM ---
  lcd.clear();
  lcd.setCursor(0,0); lcd.print(F("Automatic Light"));
  
  // -------- Light HH : MM input --------
  lcd.setCursor(9,1); lcd.print(F("HH:MM "));

  lcd.setCursor(1,2); lcd.print(F("Light ON : "));
  if (onHour12 < 10) lcd.print('0'); lcd.print(onHour12);
  lcd.print(':'); if (onMinute < 10) lcd.print('0'); lcd.print(onMinute);
  lcd.print(onAM ? "AM" : "PM");

  lcd.setCursor(1,3); lcd.print(F("Light OFF: "));
  if (offHour12 < 10) lcd.print('0'); lcd.print(offHour12);
  lcd.print(':'); if (offMinute < 10) lcd.print('0'); lcd.print(offMinute);
  lcd.print(offAM ? "AM" : "PM");

  // Update RAM copy
  lightSched.onHour12  = onHour12;
  lightSched.onMinute  = onMinute;
  lightSched.onAM      = onAM;
  lightSched.offHour12 = offHour12;
  lightSched.offMinute = offMinute;
  lightSched.offAM     = offAM;

  // Mirror to EEPROM 100–105 only if changed
  saveLightScheduleIfChanged(lightSched);

  
  delay(2000);
  lcd.clear();

  // After config, return control to AUTO for all three
  lightControlSource = "AUTO";
  motorControlSource = "AUTO";
  fanControlSource   = "AUTO";
}


// ========================= SET THRESHOLDS MODE 0 =========================
void modeRTC() {
    lcd.clear();
    lcd.setCursor(0,0); lcd.print(F("Set Time & Date"));
    lcd.setCursor(0,1); lcd.print(F("HH:MM   DD/MM/YYYY"));

    // --- Time Input ---
    int hour = getValidHour12(0,2,2);     // 12-hour input
    lcd.setCursor(2,2); lcd.print(":");
    int minute = getValidMinute(3,2,2);   // minute input
    lcd.setCursor(5,2); lcd.print(" A/P");

    // --- AM/PM Selection ---
    char ampmKey = 0;
    while (ampmKey != 'A' && ampmKey != 'B') {
      readKeyFromQueue(ampmKey, 100); // waits up to 100ms each spin
    }

    bool isAM = (ampmKey == 'A');
    lcd.setCursor(5,2); lcd.print(isAM ? " A" : " P"); lcd.print("   ");

    // --- Date Input ---
    int day = getNumericInput(8,2,2);
    lcd.setCursor(10,2); lcd.print("/");
    int month = getNumericInput(11,2,2);
    lcd.setCursor(13,2); lcd.print("/");
    int year = getNumericInput(14,2,4);

    // --- Convert hour to 24-hour format for RTC ---
    int hour24 = (hour % 12) + (isAM ? 0 : 12);

    // --- Adjust RTC ---
    rtc.adjust(DateTime(year, month, day, hour24, minute, 0));

    // --- Confirmation Display ---
    lcd.clear();
    lcd.setCursor(0,0); lcd.print(F("Date & Time Saved"));
    lcd.setCursor(0,1); lcd.print(F("Time : "));
    lcd.print((hour < 10) ? "0" : ""); lcd.print(hour);
    lcd.print(":"); lcd.print((minute < 10) ? "0" : ""); lcd.print(minute);
    lcd.print(isAM ? " AM" : " PM");

    lcd.setCursor(0,2); lcd.print(F("Date : "));
    lcd.print((day < 10) ? "0" : ""); lcd.print(day); lcd.print("/");
    lcd.print((month < 10) ? "0" : ""); lcd.print(month); lcd.print("/");
    lcd.print(year);

    delay(3000);
    lcd.clear();

    // --- Save RTC to EEPROM ---
    EEPROM.write(EEPROM_TIME_MAGIC_ADDR, EEPROM_TIME_MAGIC_VALUE);
    EEPROM.write(EEPROM_YEAR_ADDR, year & 0xFF);             // low byte
    EEPROM.write(EEPROM_YEAR_ADDR + 1, (year >> 8));         // high byte
    EEPROM.write(EEPROM_MONTH_ADDR, month);
    EEPROM.write(EEPROM_DAY_ADDR, day);
    EEPROM.write(EEPROM_HOUR_ADDR, hour24);                  // 24-hour format for RTC module
    EEPROM.write(EEPROM_MIN_ADDR, minute);
    EEPROM.commit();

}

// ===================== Numeric Inputs ==================================================
int getNumericInput(int column, int row, int maxDigits) {
  String input = "";
  lcd.setCursor(column, row);

  while (true) {
    char key;
    
    if (!readKeyFromQueue(key, 100)) continue;
      if (key == '#' && input.length() > 0) {
        break;
      } else if (key == '*') {
        if (input.length() > 0) {
          input.remove(input.length() - 1);
          lcd.setCursor(column + input.length(), row);
          lcd.print(F(" "));
          lcd.setCursor(column + input.length(), row);
        }
      } else if (isDigit(key) && input.length() < maxDigits) {
        input += key;
        lcd.setCursor(column + input.length() - 1, row);
        lcd.print(key);
      }
  }


  return input.toInt();
}

int getValidHour12(int column, int row, int maxDigits) {
  int hour = 0;
  while (true) {
    hour = getNumericInput(column, row, maxDigits);
    if (hour >= 1 && hour <= 12) return hour;

    // Invalid hour input: reset the field
    lcd.setCursor(column, row);
    lcd.print("  "); // Clear old input
    lcd.setCursor(column, row);
    lcd.print("ER"); // Error marker
    delay(500);
    lcd.setCursor(column, row);
    lcd.print("  ");
    lcd.setCursor(column, row);
  }
}

int getValidMinute(int column, int row, int maxDigits) {
  int minute = 0;
  while (true) {
    minute = getNumericInput(column, row, maxDigits);
    if (minute >= 0 && minute <= 59) return minute;

    lcd.setCursor(column, row);
    lcd.print("  ");
    lcd.setCursor(column, row);
    lcd.print("ER");
    delay(500);
    lcd.setCursor(column, row);
    lcd.print("  ");
    lcd.setCursor(column, row);
  }
}

// ===================== GSM SIM800L Helper & APN ==================================================
// -------- AT+SAPBR HTTP POST (fallback-of-fallback) --------
bool sim800HttpPostJson_AT(const String& url, const String& jsonBody, String& outBody, int& httpCode) {
  // Bearer setup
  sendATCommand("AT+SAPBR=3,1,\"Contype\",\"GPRS\"",1000);
  sendATCommand("AT+SAPBR=3,1,\"APN\",\"" + simAPN.apn + "\"",1000);
  if (simAPN.user.length()) sendATCommand("AT+SAPBR=3,1,\"USER\",\"" + simAPN.user + "\"",1000);
  if (simAPN.pass.length()) sendATCommand("AT+SAPBR=3,1,\"PWD\",\""  + simAPN.pass + "\"",1000);
  String rb = sendATCommand("AT+SAPBR=1,1",7000);
  if (rb.indexOf("OK") == -1) { DBG("[AT] SAPBR open failed\n"); return false; }

  // HTTP init
  sendATCommand("AT+HTTPTERM", 1000); // best-effort reset
  if (sendATCommand("AT+HTTPINIT", 3000).indexOf("OK") == -1) { DBG("[AT] HTTPINIT failed\n"); return false; }
  if (sendATCommand("AT+HTTPPARA=\"CID\",1", 1000).indexOf("OK") == -1) { DBG("[AT] HTTPPARA CID failed\n"); sendATCommand("AT+HTTPTERM",1000); return false; }
  if (sendATCommand("AT+HTTPPARA=\"URL\",\"" + url + "\"", 2000).indexOf("OK") == -1) { DBG("[AT] HTTPPARA URL failed\n"); sendATCommand("AT+HTTPTERM",1000); return false; }
  if (sendATCommand("AT+HTTPPARA=\"CONTENT\",\"application/json\"", 1000).indexOf("OK") == -1) { DBG("[AT] HTTPPARA CONTENT failed\n"); sendATCommand("AT+HTTPTERM",1000); return false; }

  // Load body
  char cmd[32];
  snprintf(cmd, sizeof(cmd), "AT+HTTPDATA=%u,7000", (unsigned)jsonBody.length());
  if (sendATCommand(String(cmd), 1500).indexOf("DOWNLOAD") == -1) { DBG("[AT] HTTPDATA no DOWNLOAD\n"); sendATCommand("AT+HTTPTERM",1000); return false; }
  SIMSerial.write((const uint8_t*)jsonBody.c_str(), jsonBody.length());
  delay(20);
  if (sendATCommand("", 1000).indexOf("OK") == -1) { DBG("[AT] HTTPDATA push failed\n"); sendATCommand("AT+HTTPTERM",1000); return false; }

  // POST
  sendATCommand("AT+HTTPACTION=1", 12000);
  unsigned long t0 = millis();
  String line; httpCode = -1; int bodyLen = -1;
  while (millis() - t0 < 15000) {
    while (SIMSerial.available()) {
      char c = (char)SIMSerial.read();
      if (c == '\r') continue;
      if (c == '\n') {
        if (line.indexOf("+HTTPACTION:") >= 0) {
          int c1 = line.indexOf(','), c2 = line.indexOf(',', c1 + 1);
          if (c1 > 0 && c2 > c1) { httpCode = line.substring(c1 + 1, c2).toInt(); bodyLen = line.substring(c2 + 1).toInt(); }
          break;
        }
        line = "";
      } else line += c;
    }
    if (httpCode != -1) break;
  }
  if (httpCode < 0) { DBG("[AT] HTTPACTION code not received\n"); sendATCommand("AT+HTTPTERM",1000); return false; }
  DBG("[AT] HTTPACTION code=%d len=%d\n", httpCode, bodyLen);

  outBody = "";
  if (httpCode >= 200 && httpCode < 300 && bodyLen > 0) {
    sendATCommand("AT+HTTPREAD", 300);
    unsigned long t1 = millis();
    String raw;
    while (millis() - t1 < 5000) { while (SIMSerial.available()) raw += (char)SIMSerial.read(); }
    int nl = raw.indexOf('\n'); String body = (nl >= 0) ? raw.substring(nl + 1) : raw;
    int ok = body.lastIndexOf("OK"); if (ok > 0) body = body.substring(0, ok);
    outBody = body;
  }
  sendATCommand("AT+HTTPTERM", 2000);
  return (httpCode >= 200 && httpCode < 300 && outBody.length() > 0);
}

// -------- HTTP POST over GSM (JSON) using ArduinoHttpClient --------

// -------- GSM bringup (network + GPRS) ----------
bool gsmEnsureAttached(uint32_t attachTimeoutMs) {
  static bool inited = false;
  if (!inited) {
    DBG("[GSM] Modem restart...");
    if (!modem.restart()) {
      DBG("[GSM] restart() failed, trying init()");
      modem.init();
    }
    inited = true;
  }

  uint32_t t0 = millis();
  while (!modem.isNetworkConnected()) {
    modem.waitForNetwork();
    if (millis() - t0 > attachTimeoutMs) {
      DBG("[GSM] Network attach timeout");
      return false;
    }
  }
  DBG("[GSM] Network attached");

  if (!modem.isGprsConnected()) {
    Serial.print(F("[GSM] GPRS connect APN: ")); Serial.println(simAPN.apn);
    if (!modem.gprsConnect(simAPN.apn.c_str(), simAPN.user.c_str(), simAPN.pass.c_str())) {
      DBG("[GSM] gprsConnect failed");
      return false;
    }
  }
  DBG("[GSM] GPRS connected");
  return true;
}


String sendATCommand(String cmd,unsigned long timeout){
  SIMSerial.println(cmd);
  String response="";
  unsigned long t0 = millis();
  while(millis()-t0<timeout){
    while(SIMSerial.available()){
      char c = SIMSerial.read();
      response += c;
    }
  }
  return response;
}

String detectSIMOperator(){
  String res = sendATCommand("AT+COPS?",3000);
  int q1 = res.indexOf("\"");
  int q2 = res.indexOf("\"", q1+1);
  if(q1!=-1 && q2!=-1){
    return res.substring(q1+1,q2);
  }
  return "";
}

APNConfig mapOperatorToAPN(String opName){
  APNConfig cfg;
  opName.toUpperCase();
  if(opName.indexOf("GRAMEENPHONE")!=-1) cfg = {"internet","gp","gp"};
  else if(opName.indexOf("ROBI")!=-1) cfg = {"internet","robi","robi"};
  else if(opName.indexOf("BANGLALINK")!=-1) cfg = {"bb","bb","bb"};
  else if(opName.indexOf("TELETALK")!=-1) cfg = {"internet","",""};
  else cfg = {"internet","",""};
  return cfg;
}

void saveAPNToEEPROM(APNConfig cfg){
  for(int i=0;i<50;i++){
    EEPROM.write(EEPROM_APN_ADDR+i,i<cfg.apn.length()?cfg.apn[i]:0);
    EEPROM.write(EEPROM_USER_ADDR+i,i<cfg.user.length()?cfg.user[i]:0);
    EEPROM.write(EEPROM_PASS_ADDR+i,i<cfg.pass.length()?cfg.pass[i]:0);
  }
  EEPROM.commit();
}

APNConfig loadAPNFromEEPROM() {
  APNConfig cfg;
  auto readField = [](int base) -> String {
    char buf[51];
    bool allFF = true;
    for (int i = 0; i < 50; i++) {
      uint8_t b = EEPROM.read(base + i);
      if (b != 0xFF) allFF = false;
      buf[i] = (b == 0xFF) ? '\0' : (char)b;  // sanitize 0xFF
    }
    buf[50] = '\0';
    if (allFF) return String("");
    // If the first non-0 byte appears later, String(buf) still works because we inserted \0’s.
    return String(buf);
  };

  cfg.apn  = readField(EEPROM_APN_ADDR);
  cfg.user = readField(EEPROM_USER_ADDR);
  cfg.pass = readField(EEPROM_PASS_ADDR);
  return cfg;
}


void setupGPRS(APNConfig cfg){
  sendATCommand("AT+SAPBR=3,1,\"Contype\",\"GPRS\"",1000);
  sendATCommand("AT+SAPBR=3,1,\"APN\",\""+cfg.apn+"\"",1000);
  if(cfg.user.length()>0) sendATCommand("AT+SAPBR=3,1,\"USER\",\""+cfg.user+"\"",1000);
  if(cfg.pass.length()>0) sendATCommand("AT+SAPBR=3,1,\"PWD\",\""+cfg.pass+"\"",1000);
  sendATCommand("AT+SAPBR=1,1",3000);
}

int getSIM800Signal(){
  String res = sendATCommand("AT+CSQ",1000);
  int c1 = res.indexOf(":");
  int c2 = res.indexOf(",");
  if(c1!=-1 && c2!=-1){
    int rssi = res.substring(c1+1,c2).toInt();
    if(rssi==99) return 0;
    return map(rssi,0,31,0,100);
  }
  return 0;
}

// ===================== Server Communication ============================================================
// ---------- helper: collapse CR/LF/TAB into a single line ----------
static String oneLine(String s) {
  s.replace("\r", " ");
  s.replace("\n", " ");
  s.replace("\t", " ");
  while (s.indexOf("  ") >= 0) s.replace("  ", " ");
  return s;
}

// ===================== Server Communication (Wi-Fi only, hardcoded URL) ============================
void sendSensorToServer() {
  // -------- Build outbound JSON --------
  StaticJsonDocument<512> doc;
  doc["temperature"]    = temperature;
  doc["humidity"]       = humidity;
  doc["methen_count"]   = methane;
  doc["ammonia_count"]  = ammonia;
  doc["smoke_count"]    = smoke;
  doc["device_id"]      = DEVICE_ID;
  doc["token"]          = TOKEN;

  String payload;
  serializeJson(doc, payload);

  // [DEG] 1) Payload (single line)
  Serial.printf("[DEG] Payload  : %s\n", oneLine(payload).c_str());

  String responseBody;
  int    httpCode    = 0;
  bool   gotResponse = false;

  if (WiFi.status() == WL_CONNECTED) {
    WiFiClientSecure client;
    client.setInsecure(); // TODO: set CA cert in production
    HTTPClient http;

    if (http.begin(client, WIFI_URL_DEFAULT)) {
      http.setTimeout(15000);
      http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
      http.addHeader("Content-Type", "application/json");

      httpCode     = http.POST((uint8_t*)payload.c_str(), payload.length());
      responseBody = (httpCode > 0) ? http.getString() : String();

      // [DEG] 2) HTTP Response (single line)
      Serial.printf("[DEG] HTTP RES: (%uB, code=%d): %s\n",   (unsigned)responseBody.length(), httpCode, oneLine(responseBody).c_str());

      // Track sizes & code (your globals)
      lastPostedViaWiFi = true;
      lastRequestSize   = payload.length();
      lastResponseSize  = responseBody.length();
      lastServerCode    = httpCode;

      // [DEG] 3) Sizes line
      Serial.printf("[DEG] Sizes: req=%u resp=%u, code=%d\n",  (unsigned)lastRequestSize, (unsigned)lastResponseSize, lastServerCode);

      gotResponse = (httpCode > 0 && responseBody.length() > 0);
      http.end();
    } else {
      // begin() failed — still keep sizes/code consistent with "no request performed"
      lastPostedViaWiFi = true;
      lastRequestSize   = payload.length();
      lastResponseSize  = 0;
      lastServerCode    = 0;
      Serial.println("[DEG] HTTP RES: (0B, code=0): ");
      Serial.printf("[DEG] Sizes: req=%u resp=0, code=0\n", (unsigned)lastRequestSize);
    }
  } else {
    // Not connected — still emit the two expected lines with empty body/code=0
    lastPostedViaWiFi = false;
    lastRequestSize   = payload.length();
    lastResponseSize  = 0;
    lastServerCode    = 0;
    Serial.println("[DEG] HTTP RES: (0B, code=0): ");
    Serial.printf("[DEG] Sizes: req=%u resp=0, code=0\n", (unsigned)lastRequestSize);
  }

  // -------- Parse server response only if we actually got one --------
  // --- GSM fallback starts HERE ---
  if (!gotResponse) {
    // Bring up radio & PDP via TinyGSM (only attaches; HTTP goes via AT)
    if (gsmEnsureAttached(20000)) {
      int code = -1; 
      String body;
      bool ok = sim800HttpPostJson_AT(String(GSM_URL_DEFAULT), payload, body, code);

      lastPostedViaWiFi = false;
      lastRequestSize   = payload.length();
      lastResponseSize  = body.length();
      lastServerCode    = ok ? code : 0;

      Serial.printf("[DEG] GSM RES: (%uB, code=%d): %s\n",    (unsigned)body.length(), code, oneLine(body).c_str());
      Serial.printf("[DEG] Sizes: req=%u resp=%u, code=%d\n", (unsigned)lastRequestSize, (unsigned)lastResponseSize, lastServerCode);

      responseBody = body;
      httpCode     = code;
      gotResponse  = ok && body.length() > 0;
    } else {
      Serial.println("[DEG] GSM attach/connect failed");
    }
  }


  StaticJsonDocument<1024> resDoc;
  DeserializationError err = deserializeJson(resDoc, responseBody);
  if (err) return;

  // Use const views so ternaries don't mix types
  JsonVariantConst root = resDoc.as<JsonVariantConst>();
  JsonVariantConst data = resDoc.containsKey("data")   ? resDoc["data"].as<JsonVariantConst>() : root;

  // device_id may be at top-level or inside "data"
  const char* respDid =
      (data["device_id"].isNull() ? root["device_id"] : data["device_id"]).as<const char*>();

  if (!respDid) return;

  // [DEG] 4) Show which device_id was received
  Serial.printf("Received device_id: %s\n", respDid);

  // Gate everything by exact device match
  if (strcmp(respDid, DEVICE_ID) != 0) return;

  // ---------- STATUS: ON / OFF / AUTO ----------
  if (!data["light_status"].isNull()) {
    String s = String(data["light_status"].as<const char*>()); s.toUpperCase();
    if (s == "AUTO") lightControlSource = "AUTO";
    else if (s == "ON")  { lightControlSource = "ON";  controlLight(true);  }
    else if (s == "OFF") { lightControlSource = "OFF"; controlLight(false); }
  }

  if (!data["motor_status"].isNull()) {
    String s = String(data["motor_status"].as<const char*>()); s.toUpperCase();
    if (s == "AUTO") motorControlSource = "AUTO";
    else if (s == "ON")  { motorControlSource = "ON";  controlMotor(true);  }
    else if (s == "OFF") { motorControlSource = "OFF"; controlMotor(false); }
  }

  if (!data["fan_status"].isNull()) {
    String s = String(data["fan_status"].as<const char*>()); s.toUpperCase();
    if (s == "AUTO") fanControlSource = "AUTO";
    else if (s == "ON")  { fanControlSource = "ON";  controlFan(true);  }
    else if (s == "OFF") { fanControlSource = "OFF"; controlFan(false); }
  }

  // ---------- THRESHOLDS ----------
    bool        thresholdsChanged = false;
    Thresholds  currentThresholds;
    EEPROM.get(EEPROM_THRESHOLD_ADDR, currentThresholds);

    if (!data["motor_on"].isNull()) {
      uint8_t v = data["motor_on"].as<uint8_t>();
      if (v != currentThresholds.motorONTemp) { currentThresholds.motorONTemp = v; thresholdsChanged = true; }
    }
    if (!data["motor_off"].isNull()) {
      uint8_t v = data["motor_off"].as<uint8_t>();
      if (v != currentThresholds.motorOFFTemp) { currentThresholds.motorOFFTemp = v; thresholdsChanged = true; }
    }
    if (!data["methane_threshold"].isNull()) {
      uint16_t v = data["methane_threshold"].as<uint16_t>();
      if (v != currentThresholds.methaneThreshold) { currentThresholds.methaneThreshold = v; thresholdsChanged = true; }
    }
    if (!data["ammonia_threshold"].isNull()) {
      uint16_t v = data["ammonia_threshold"].as<uint16_t>();
      if (v != currentThresholds.ammoniaThreshold) { currentThresholds.ammoniaThreshold = v; thresholdsChanged = true; }
    }
    if (thresholdsChanged) {
    EEPROM.put(EEPROM_THRESHOLD_ADDR, currentThresholds);
    EEPROM.commit();
    thresholds = currentThresholds;        // <-- make the new thresholds active NOW
    Serial.println("[CFG] thresholds applied live from server");
  }

  // ---------- LIGHT SCHEDULE (24h ints like 1900 / 0600) ----------
  // LIGHT SCHEDULE (24h ints like 1900 / 0600)
  bool lsChanged = false;

  if (!data["light_on"].isNull()) {
    int value = data["light_on"].as<int>(); // e.g. 1900
    uint8_t hh = value / 100, mm = value % 100;
    lightSched.onHour12 = (hh % 12); if (!lightSched.onHour12) lightSched.onHour12 = 12;
    lightSched.onAM     = (hh < 12);
    lightSched.onMinute = mm;
    lsChanged = true;
  }
  if (!data["light_off"].isNull()) {
    int value = data["light_off"].as<int>(); // e.g. 0600
    uint8_t hh = value / 100, mm = value % 100;
    lightSched.offHour12 = (hh % 12); if (!lightSched.offHour12) lightSched.offHour12 = 12;
    lightSched.offAM     = (hh < 12);
    lightSched.offMinute = mm;
    lsChanged = true;
  }
  if (lsChanged) saveLightScheduleIfChanged(lightSched);

  // mark success time for UI
  lastResponseTime = millis();
  netBusy = false;   // keep this right before each return

}


void applyControlLogic() {
  // --------- LIGHT ---------
  if (lightControlSource == "ON") {
    if (!lightState) controlLight(true);
  } else if (lightControlSource == "OFF") {
    if (lightState) controlLight(false);
  } else { // AUTO (Mode B only)
    bool desired = isLightOnByTime();
    if (desired != lightState) controlLight(desired);
  }

  // --------- MOTOR (Mode B hysteresis) ---------
  if (motorControlSource == "ON") {
    if (!motorState) controlMotor(true);
  } else if (motorControlSource == "OFF") {
    if (motorState) controlMotor(false);
  } else { // AUTO (hysteresis)
    bool currentMotor = motorState;
    // Optional safety: if OFF < ON, treat as simple threshold to avoid latch-up
    if (thresholds.motorOFFTemp > thresholds.motorONTemp) {
      controlMotor(temperature >= thresholds.motorONTemp);
    } else {
      if      (temperature >= thresholds.motorONTemp)  controlMotor(true);
      else if (temperature <= thresholds.motorOFFTemp) controlMotor(false);
      else                                             controlMotor(currentMotor); // hold band
    }
  }

  // --------- GAS / FAN ---------
  if (fanControlSource == "ON") {
    if (!fanState) controlFan(true);
  } else if (fanControlSource == "OFF") {
    if (fanState) controlFan(false);
  } else { // AUTO (with hysteresis band)
    if (ammonia > thresholds.ammoniaThreshold + gasHysteresis ||
        methane > thresholds.methaneThreshold + gasHysteresis) {
      controlFan(true);
    } else if (ammonia < thresholds.ammoniaThreshold ||
               methane < thresholds.methaneThreshold) {
      controlFan(false);
    }
    // else keep last fanState (hysteresis hold)
  }
}


// ===================== Web Server Handlers ============================================================
// Root page (Poulex Sense Dashboard)
// handleRoot_removed removed (custom web UI stripped)

// AJAX data for dashboard
// handleData_removed removed (custom web UI stripped)

// SIM800L Configuration Page
// handleSIM800Config_removed removed (custom web UI stripped)

// Save APN from portal
// handleSaveAPN_removed removed (custom web UI stripped)

// Signal Strength AJAX endpoint
// handleSIM800Data_removed removed (custom web UI stripped)

// ===================== RTC & API Handlers ============================================================
/*// ---- Safe API storage (1 slot per URL) ----
#define API_SLOT_SIZE 96   // enough for long URLs; fits 5 slots in your EEPROM plan

void saveApiSlot(uint8_t idx, const String& s){
  if(idx >= MAX_API) return;
  int base = EEPROM_API_ADDR + idx * API_SLOT_SIZE;
  for (int i = 0; i < API_SLOT_SIZE; i++) {
    char c = (i < s.length()) ? s[i] : 0;
    EEPROM.write(base + i, c);
  }
}

String loadApiSlot(uint8_t idx){
  if(idx >= MAX_API) return String("");
  char buf[API_SLOT_SIZE];
  int base = EEPROM_API_ADDR + idx * API_SLOT_SIZE;
  for (int i = 0; i < API_SLOT_SIZE - 1; i++) buf[i] = EEPROM.read(base + i);
  buf[API_SLOT_SIZE - 1] = 0;
  return String(buf);
}
*/

// RTC Configuration Page
// handleRTCConfig_removed removed (custom web UI stripped)

// Save RTC time/date from portal
// handleSaveRTC_removed removed (custom web UI stripped)

// API Configuration Page
// handleAPIConfig_removed removed (custom web UI stripped)

// Save API from portal
// handleSaveAPI_removed removed (custom web UI stripped)

// ===================== EEPROM & SIM Operator Detection Integration ============================================================
// Load thresholds, APN, and APIs from EEPROM
/* void loadConfigurations(){
  // Thresholds
  EEPROM.get(EEPROM_THRESHOLD_ADDR, thresholds);
  if(thresholds.motorONTemp==0xFF) thresholds = {99, 99, 65535, 65535};

  
  // APN
  simAPN = loadAPNFromEEPROM();
  if(simAPN.apn=="") simAPN = defaultAPN;

  // APIs
  // APIs: slot[0] Wi-Fi URL, slot[1] GSM URL
  for (int i = 0; i < MAX_API; i++) apiURLs[i] = loadApiSlot(i);
  if (apiURLs[0].length() == 0) { apiURLs[0] = WIFI_URL_DEFAULT; saveApiSlot(0, apiURLs[0]); }
  if (apiURLs[1].length() == 0) { apiURLs[1] = GSM_URL_DEFAULT;  saveApiSlot(1, apiURLs[1]); }
  
  EEPROM.commit();
}
*/

// Detect SIM operator and auto-fill APN if empty
void detectAndSetupSIM(){
  String op = detectSIMOperator();
  simAPN = mapOperatorToAPN(op);   // always override from operator
  saveAPNToEEPROM(simAPN);         // optional: persist
  setupGPRS(simAPN);
}


// ===================== Threshold Update from Server Response ===============================
void handleThresholdUpdateFromServer() {
    // Example: thresholds come from server JSON response
    StaticJsonDocument<256> res; // assume this is populated after server response

    // Parse thresholds if available
    if(!res["motor_on"].isNull()) thresholds.motorONTemp               = res["motor_on"];
    if(!res["motor_off"].isNull()) thresholds.motorOFFTemp             = res["motor_off"];

    if(!res["methane_threshold"].isNull()) thresholds.methaneThreshold = res["methane_threshold"];
    if(!res["ammonia_threshold"].isNull()) thresholds.ammoniaThreshold = res["ammonia_threshold"];

    // Save updated thresholds to EEPROM
    EEPROM.put(EEPROM_THRESHOLD_ADDR, thresholds);
    EEPROM.commit();
}

// ===================== SETUP ============================================================
void setup() {
    // -------------------- Hardware Initialization --------------------

    // -------------------- Initialize keypad (already globally declared) --------------------
    // No special pin setup needed; rowPins & colPins already defined
      pinMode(32, INPUT_PULLUP);        //Internal Pullups
      pinMode(33, INPUT_PULLUP);        //Internal Pullups
      // in setup(), near the top (after pinModes are fine)
      keypad.setDebounceTime(12);   // 8–15 ms is snappy
      keypad.setHoldTime(250);

        keyQueue = xQueueCreate(8, sizeof(char));
        xTaskCreatePinnedToCore(
          [](void*){
            for(;;){
              char k = keypad.getKey();   // fast poll
              if (k) xQueueSend(keyQueue, &k, 0);
              vTaskDelay(pdMS_TO_TICKS(5)); // ~200 Hz scan
            }
          },
          "KeyTask", 2048, nullptr, 2, nullptr, 1
        );

        stateMutex = xSemaphoreCreateMutex();
        netKick    = xSemaphoreCreateBinary();

        // RS485 + LCD + control logic (UI) -> core 1
        xTaskCreatePinnedToCore(
          [](void*) {
            const TickType_t uiTick = pdMS_TO_TICKS(20); // ~50 Hz UI loop
            for(;;) {
              // =========== RS485 NON-BLOCKING READ ===========
              static String rsData;
              while (RS485Serial.available()) {
                char c = (char)RS485Serial.read();
                if (c != '\r' && c != '\n' && (c < 32 || c > 126)) continue;
                if (rsData.length() < 512) rsData += c; else if (c == '\n') rsData = "";
                if (c == '\n') {
                  rsData.replace("\r", "");
                  parseRS485Data(rsData);   // updates globals; we’ll mirror to gState below
                  rsData = "";

                  // mirror shaped readings into gState atomically
                  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    gState.temperature = temperature;
                    gState.humidity    = humidity;
                    gState.methane     = methane;
                    gState.ammonia     = ammonia;
                    gState.smoke       = smoke;
                    gState.fireValue   = fireValue;
                    gState.motorState  = motorState;
                    gState.lightState  = lightState;
                    gState.fanState    = fanState;
                    xSemaphoreGive(stateMutex);
                  }

                  haveFreshData = true;
                }
              }

              // =========== UI (LCD) ===========
              static unsigned long lastLCD = 0;
              if (millis() - lastLCD >= 120) {  // ~8 Hz
                displaySensorLCD();
                lastLCD = millis();
              }

              // =========== Control logic ===========
              autoRevertIfCloudStale();
              applyControlLogic();

              vTaskDelay(uiTick);
            }
          },
          "UITask", 6144, nullptr, 2, nullptr, 1  // prio 2, core 1
        );

        // Networking -> core 0
        xTaskCreatePinnedToCore(
          [](void*) {
            uint32_t lastSentAt = 0;
            const uint32_t periodMs = SEND_PERIOD_MS;
            for(;;) {
              // wait for kick, but also wake periodically to handle backoff
              if (xSemaphoreTake(netKick, pdMS_TO_TICKS(2000)) == pdFALSE) {
                // timeout wake; continue
              }

              if (!haveFreshData) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
              if (millis() - lastSentAt < periodMs) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }

              netBusy = true;

              // snapshot state under mutex so payload is consistent
              SensorState snap;
              if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                snap = gState;
                xSemaphoreGive(stateMutex);
              }

              // prepare your globals from snapshot (optional), or adjust sendSensorToServer() to read snap
              // simplest: keep sendSensorToServer() as-is since it uses the same globals already updated

              sendSensorToServer();  // blocking is OK here — we're on core 0

              netBusy = false;
              lastSentAt = millis();
              haveFreshData = false;

              vTaskDelay(pdMS_TO_TICKS(1));
            }
          },
          "NetTask", 8192, nullptr, 1, nullptr, 0  // prio 1, core 0
        );



    // -------------------- MAX485 Initialization ----------------------
    pinMode(MAX485_DE, OUTPUT);
    pinMode(MAX485_RE, OUTPUT);
    digitalWrite(MAX485_DE, LOW);
    digitalWrite(MAX485_RE, LOW);
    RS485Serial.begin(9600, SERIAL_8N1, MAX485_RX, MAX485_TX);       // RS485 hardware serial

    Serial.begin(115200);          // Debug serial
    EEPROM.begin(EEPROM_SIZE);
    SIMSerial.begin(9600, SERIAL_8N1, SIM800_RX, SIM800_TX);

    Serial.println("Poulex 2025 OCT v6");
    delay(200);

    // Initialize I²C first so the LCD driver has a valid I²C driver + semaphores
    Wire.begin(I2C_SDA, I2C_SCL, 400000);   // 400kHz OK; use 100000 if your wiring is long
    lcd.init();
    lcd.backlight();

    pinMode(GAS_RELAY_PIN, OUTPUT);
    pinMode(LIGHT_RELAY_PIN, OUTPUT);
    pinMode(MOTOR_RELAY_PIN, OUTPUT);
    digitalWrite(GAS_RELAY_PIN, LOW);
    digitalWrite(LIGHT_RELAY_PIN, LOW);
    digitalWrite(MOTOR_RELAY_PIN, LOW);

    // -------------------- RTC Initialization --------------------
    if (!rtc.begin()) {
        lcd.clear();
        lcd.setCursor(4,1); lcd.print(F("::_Error_::"));
        lcd.setCursor(4,2); lcd.print(F("RTC Not Found!"));
        while(1); // Halt if RTC missing
    }

    // Restore RTC from EEPROM or use compile time
    if (rtc.lostPower()) {
        if (EEPROM.read(EEPROM_TIME_MAGIC_ADDR) == EEPROM_TIME_MAGIC_VALUE) {
            uint16_t yr = EEPROM.read(EEPROM_YEAR_ADDR) | (EEPROM.read(EEPROM_YEAR_ADDR + 1) << 8);
            uint8_t mon = EEPROM.read(EEPROM_MONTH_ADDR);
            uint8_t day = EEPROM.read(EEPROM_DAY_ADDR);
            uint8_t hr  = EEPROM.read(EEPROM_HOUR_ADDR);
            uint8_t min = EEPROM.read(EEPROM_MIN_ADDR);
            rtc.adjust(DateTime(yr, mon, day, hr, min, 0));
            lcd.clear(); 
            lcd.setCursor(4,1); lcd.print(F("::_Message_::"));
            lcd.setCursor(4,2); lcd.print(F("RTC Restored EEPROM"));
            delay(1500);
        } else {
            rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
            lcd.clear(); 
            lcd.setCursor(4,1); lcd.print(F("RTC Set from Compile"));
            delay(1500);
        }
    }

    // -------------------- Welcome Display --------------------
    lcd.setCursor(4,1); lcd.print(F("USS : Poulex"));
    lcd.setCursor(4,2); lcd.print(F("Poulex..2025"));
    delay(2000);
    lcd.clear();

    // -------------------- Show startup info --------------------
    showStartupPages();     bool rtcAvailable = true; // since you show time/date from RTC above
  
  // displays time/date, mode
    if (!rtcAvailable) {
        lcd.setCursor(4,1); lcd.print(F("::_Error_::"));
        lcd.setCursor(4,2); lcd.print(F("Problem RTC!!"));
        delay(2000);
    }

    // -------------------- Load thresholds from EEPROM --------------------
    if (EEPROM.read(EEPROM_MAGIC_ADDR) == EEPROM_MAGIC_VALUE &&
        EEPROM.read(EEPROM_VERSION_ADDR) == EEPROM_VERSION_VALUE) {
      EEPROM.get(EEPROM_THRESHOLD_ADDR, thresholds);
    } else {
      thresholds = {99, 99, 65535, 65535}; // your defaults at the top
      EEPROM.put(EEPROM_THRESHOLD_ADDR, thresholds);
      EEPROM.write(EEPROM_MAGIC_ADDR, EEPROM_MAGIC_VALUE);
      EEPROM.write(EEPROM_VERSION_ADDR, EEPROM_VERSION_VALUE);
      EEPROM.commit();
    }

    // -------------------- Load Light Schedule from EEPROM --------------------
    // If EEPROM is empty, set defaults
    if (EEPROM.read(EEPROM_LIGHT_ON_HOUR_ADDR) == 0xFF) {
        EEPROM.write(EEPROM_LIGHT_ON_HOUR_ADDR, 12);
        EEPROM.write(EEPROM_LIGHT_ON_AMPM_ADDR, 0);
        EEPROM.write(EEPROM_LIGHT_ON_MINUTE_ADDR, 0);
        EEPROM.write(EEPROM_LIGHT_OFF_HOUR_ADDR, 12);
        EEPROM.write(EEPROM_LIGHT_OFF_AMPM_ADDR, 1);
        EEPROM.write(EEPROM_LIGHT_OFF_MINUTE_ADDR, 0);
        EEPROM.commit();
    }

        mode = 'B';                 // firmware is Mode B only now
        EEPROM.write(EEPROM_MODE_ADDR, 'B'); // optional, keeps EEPROM consistent
        EEPROM.commit();

    //// -------------------- Load Light ON OFF from EEPROM --------------------
    loadLightScheduleFromEEPROM();

    // -------------------- Load SIM800L APN from EEPROM --------------------
    simAPN = loadAPNFromEEPROM();
    if(simAPN.apn == "") simAPN = defaultAPN;

    // -------------------- Detect SIM operator and setup GPRS --------------------
    detectAndSetupSIM();

    // -------------------- Load API URLs --------------------

    // Run WiFi setup for 20s max, then continue boot regardless
    startWiFiManagerBlocking(20);

    // -------------------- ESP32 IoT Initialization Done --------------------
    Serial.println("Setup Complete - ESP32 Ready");



}

// ===================== LOOP =========================================
void loop() {
  // Handle keypad quickly (already pinned on core 1 via your KeyTask)
  char k;
  while (xQueueReceive(keyQueue, &k, 0) == pdTRUE) {
    if (k == 'C') modeSelection();
    else if (k == 'D') { if (!netBusy) startWiFiManager(); displaySensorLCD(); }
  }

  // Trigger network send without blocking UI
  static unsigned long lastKick = 0;
  if (haveFreshData && !netBusy && (millis() - lastKick) >= SEND_PERIOD_MS) {
    lastKick = millis();
    xSemaphoreGive(netKick);
  }

  vTaskDelay(pdMS_TO_TICKS(5));  // yield
}


