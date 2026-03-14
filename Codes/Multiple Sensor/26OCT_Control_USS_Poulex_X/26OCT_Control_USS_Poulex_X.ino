// ==================== Code of Control Box  ====================
#include <ArduinoJson.h>
#include <ArduinoHttpClient.h>
#include <algorithm>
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


// ===================== DEVICE CONFIG =====================
// Firmware slimmed on 2025-09-06: removed custom WebServer pages (ESP32/GSM/API)
// Kept WiFiManager captive portal only; RS485 acquisition + LCD + modes unchanged.
const char* DEVICE_ID = "PLX-X-2510-007";
const char* TOKEN     = "dXNzYmQubmV0";

// ===================== POLLING (Multi Sensors) ==== =====================
        static const char* kSensors[] = {"SB1","SB2"};   // add more IDs here if needed
        static const uint8_t kNum = sizeof(kSensors)/sizeof(kSensors[0]);
        static uint8_t sel = 0;                          // round-robin index
        static uint8_t miss[kNum] = {0};                 // consecutive misses per sensor
        static const uint8_t MAX_MISS = 5;               // after 5 misses, mark bus DOWN

QueueHandle_t keyQueue;

// ========= Add these ===========
#define TINY_GSM_MODEM_SIM800
#include <TinyGsmClient.h>
#include <WiFi.h>
#include <esp_wifi.h>  // <- ESP32: read saved STA config (SSID/PASS) from NVS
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

// ===================== API URLs (Defaults) =====================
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

volatile bool netBusy = false;
const unsigned long SEND_PERIOD_MS = 5000;   // adjust as you like

// ===================== THRESHOLDS ===========================
struct Thresholds {
  uint8_t motorONTemp;
  uint8_t motorOFFTemp;
  //uint8_t lightOnHour;     // was lightOnTemp
  //uint8_t lightOffHour;    // was lightOffTemp
  uint16_t ammoniaThreshold;
  uint16_t methaneThreshold;
};

struct LightSchedule {
  uint8_t onHour12;   // 1..12
  uint8_t onMinute;   // 0..59
  bool    onAM;       // true=AM, false=PM
  uint8_t offHour12;  // 1..12
  uint8_t offMinute;  // 0..59
  bool    offAM;      // true=AM, false=PM
};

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

// ===================== RS485 health state =====================
static unsigned long lastRs485ByteAt     = 0;         // last time any byte arrived
static unsigned long lastGoodFrameAt     = 0;        // last time a full valid line parsed
static uint8_t       badFrameStreak      = 0;       // consecutive broken frames
const  uint16_t      RS485_SILENCE_MS    = 5000;   // reinit after 5s silence
const  uint8_t       MAX_BAD_FRAMES      = 5;     // reinit after 5 bad frames

// --- RS485 Health & Last Good Data ---
static unsigned long rs485LastUpAt = 0;
static unsigned long rs485LastDownAt = 0;
static bool rs485Up = false;
static unsigned long rs485Packets = 0;
static const uint32_t RS485_DOWN_TIMEOUT_MS = 120000; // 120s

// Last known good values (persisted)
struct LastGood {
  float temperature, humidity, ammonia, methane, smoke;
};
LastGood lastGood;

// ===================== RS485 self-heal =========================================
TaskHandle_t netTaskHandle = nullptr;   // <— ADD THIS
TaskHandle_t uiTaskHandle  = nullptr;   // <— NEW: capture handle to suspend/resume UI task


// ============= Reinitialize Transceiver + UART2 ================================
void rs485Reinit() {
  // 0) Drain any junk
  while (RS485Serial.available()) RS485Serial.read();

  // 1) Briefly disable the transceiver driver, then return to RX
  pinMode(MAX485_DE, OUTPUT);
  pinMode(MAX485_RE, OUTPUT);
  digitalWrite(MAX485_DE, HIGH);  // TX disable / driver off
  digitalWrite(MAX485_RE, HIGH);  // RX disable
  delay(2);
  digitalWrite(MAX485_DE, LOW);   // back to receive
  digitalWrite(MAX485_RE, LOW);

  // 2) Restart UART2 cleanly
  RS485Serial.end();
  delay(2);
  RS485Serial.begin(9600, SERIAL_8N1, MAX485_RX, MAX485_TX);

  // 3) Drain again (some chips echo a byte at power/enable edges)
  while (RS485Serial.available()) RS485Serial.read();

  Serial.println("[RS485] Reinitialized transceiver + UART2.");
}

// ===================== Keypad HOLD-only event callback =====================
void keypadEvent(KeypadEvent k);

// ===================== GSM ==================================
HardwareSerial SIMSerial(1); // UART1 for SIM800L

// =================== GSM Modem & Client ===================
TinyGsm       modem(SIMSerial);
TinyGsmClient gsmClient(modem);

// ===================== WiFi Manager =========================
WiFiManager wifiManager;

// =====================  WiFi Monitoring Global Variables ============
unsigned long wifiConnectedSinceMs = 0;   // millis when WiFi connected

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

// Magic byte that tells us RTC backup in EEPROM is valid
#define EEPROM_TIME_MAGIC_VALUE  0xB4   // any non-0xFF constant works

// RTC scratch (you referenced but never defined):
#define EEPROM_TIME_MAGIC_ADDR  0x3F0
#define EEPROM_YEAR_ADDR        0x3F1     // 2 bytes (low, high)
#define EEPROM_MONTH_ADDR       0x3F3
#define EEPROM_DAY_ADDR         0x3F4
#define EEPROM_HOUR_ADDR        0x3F5
#define EEPROM_MIN_ADDR         0x3F6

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

// --- SIM800L APN configuration -----------------------
#define EEPROM_APN_ADDR              200 // SIM800L APN (max 50 chars)
#define EEPROM_USER_ADDR             250 // SIM800L Username (max 50 chars)
#define EEPROM_PASS_ADDR             300 // SIM800L Password (max 50 chars)

// ===================== RS485 ADDRESSES =====================
#define EEPROM_LAST_VALID_ADDR  0x350   // store last valid sensor snapshot

// ===================== THRESHOLDS ===========================
Thresholds thresholds = {99,99,65535,65535};  // <-- Add this line here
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

// ===================== TIMERS ================================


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

String sendATCommand(String cmd,unsigned long timeout=2000);
String detectSIMOperator();
APNConfig mapOperatorToAPN(String opName);
void saveAPNToEEPROM(APNConfig cfg);
APNConfig loadAPNFromEEPROM();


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

static String oneLine(String s);

// ===================== UTILITY FUNCTIONS ==========================================
// replace your typedef with this:
// ===================== Poultry Shed Gas Profile =====================
SemaphoreHandle_t lcdMutex;          // protects all lcd.* calls
volatile bool uiSuspended = false;   // when true, background LCD refresh is paused

TaskHandle_t keyTaskHandle = nullptr;

bool readKeyFromQueue(char &out, uint32_t waitMs=0) {
  if (!keyQueue) return false;              // <-- guard
  return xQueueReceive(keyQueue, &out, pdMS_TO_TICKS(waitMs)) == pdTRUE;
}

void keypadEvent(KeypadEvent k) {
  switch (keypad.getState()) {
    case HOLD: {
      // Only accept HOLD events
      if (keyQueue) {
        // Non-blocking send; discard if queue full (keeps UI snappy)
        xQueueSend(keyQueue, &k, 0);
      }
      // Optional debug:
      Serial.printf("HOLD key '%c'\n", k);
      break;
    }
    default:
      // Ignore PRESSED and RELEASED entirely
      break;
  }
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

// add near your other helpers (replaces/extends parseHttpUrl):
static bool parseUrl(const String& url, String& scheme, String& host, uint16_t& port, String& path) {
  scheme = "http"; host = ""; path = "/"; port = 80;
  String s = url; s.trim();

  if (s.startsWith("http://"))  { scheme = "http";  s.remove(0, 7); port = 80;  }
  else if (s.startsWith("https://")) { scheme = "https"; s.remove(0, 8); port = 443; }

  int slash = s.indexOf('/');
  String hp = (slash >= 0) ? s.substring(0, slash) : s;
  path = (slash >= 0) ? s.substring(slash) : "/";

  int colon = hp.indexOf(':');
  if (colon >= 0) {
    host = hp.substring(0, colon);
    uint16_t p = (uint16_t)hp.substring(colon + 1).toInt();
    if (p) port = p;
  } else {
    host = hp;
  }
  return host.length() > 0;
}

// ===================== RS485 Helper Functions ==================================================
// ---- RS485 bus direction on Control Box (ESP32) ----
static inline void rs485RxMode() {
  pinMode(MAX485_DE, OUTPUT);
  pinMode(MAX485_RE, OUTPUT);
  digitalWrite(MAX485_DE, LOW);  // driver off
  digitalWrite(MAX485_RE, LOW);  // receiver on
}

static inline void rs485TxMode() {
  pinMode(MAX485_DE, OUTPUT);
  pinMode(MAX485_RE, OUTPUT);
  digitalWrite(MAX485_RE, HIGH); // receiver off
  digitalWrite(MAX485_DE, HIGH); // driver on
}

static inline void rs485FlushAndRx() {
  RS485Serial.flush();           // ensure all bytes left UART
  digitalWrite(MAX485_DE, LOW);
  digitalWrite(MAX485_RE, LOW);
}

// ---- Master poll one sensor and read one reply line ----
bool pollSensor(const char* sensorId, String &outLine, uint32_t rxTimeoutMs = 150) {
  // 1) Send poll
  String cmd = String("POLL:") + sensorId + "\n";

  // small guard time to avoid cutting a slave's tail (if any)
  vTaskDelay(pdMS_TO_TICKS(2));

  rs485TxMode();
  RS485Serial.print(cmd);
  rs485FlushAndRx();  // immediately release bus to RX

  // 2) Read reply line with small timeout
  unsigned long t0 = millis();
  String line;
  while (millis() - t0 < rxTimeoutMs) {
    while (RS485Serial.available()) {
      char c = (char)RS485Serial.read();
      if (c == '\r') continue;
      if (c == '\n') {
        outLine = line;
        return true;                  // got one complete frame
      }
      // accept only printable + comma/colon/space
      if (c >= 32 && c <= 126) {
        if (line.length() < 256) line += c;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  return false; // timeout
}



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
        vTaskDelay(pdMS_TO_TICKS(1)); // <— IMPORTANT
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

// ===================== RS485Portal ==================================================
void showRS485Portal(unsigned long durationMs = 120000) {
  lcd.clear();
  unsigned long started = millis();
  unsigned long lastUpdate = 0;

  for (;;) {
    if (millis() - started >= durationMs) break; // auto close
    char key;
    if (readKeyFromQueue(key, 0) && key == '*') break;

    if (millis() - lastUpdate >= 500) {
      lastUpdate = millis();

      lcd.setCursor(4, 0); lcd.print("Sensor Status");
      lcd.setCursor(0, 1);
      { char buf[21]; snprintf(buf, sizeof(buf), "Status: %s", rs485Up ? "UP  " : "DOWN"); lcd.print(buf); }

      unsigned long delta = millis() - (rs485Up ? rs485LastUpAt : rs485LastDownAt);
      unsigned long s = delta / 1000, d = s / 86400; s %= 86400;
      unsigned long h = s / 3600;    s %= 3600;
      unsigned long m = s / 60;      s %= 60;

      lcd.setCursor(0, 2);
      if (d > 0)       { char b[21]; snprintf(b, sizeof(b), "Timer : %luD %luh %lum", d, h, m); lcd.print(b); }
      else if (h > 0)  { char b[21]; snprintf(b, sizeof(b), "Timer : %luh %lum %lus", h, m, s); lcd.print(b); }
      else if (m > 0)  { char b[21]; snprintf(b, sizeof(b), "Timer : %lum %lus ago", m, s);     lcd.print(b); }
      else             { char b[21]; snprintf(b, sizeof(b), "Timer : %lus ago     ", s);        lcd.print(b); }

      lcd.setCursor(0, 3);
      { char buf[21]; snprintf(buf, sizeof(buf), "Packets: %lu", rs485Packets); lcd.print(buf); }

    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }

  lcd.clear();
  displaySensorLCD();
}

// Save the last known good values in EEPROM
void saveLastGoodData() {
  LastGood lastGoodData;
  lastGoodData.temperature = temperature;
  lastGoodData.humidity = humidity;
  lastGoodData.ammonia = ammonia;
  lastGoodData.methane = methane;
  lastGoodData.smoke = smoke;
  EEPROM.put(EEPROM_LAST_VALID_ADDR, lastGoodData);
  EEPROM.commit();
}

// Save the last good sensor values to EEPROM
void saveLastGoodToEEPROM() {
  LastGood lastGoodData;
  lastGoodData.temperature = temperature;
  lastGoodData.humidity    = humidity;
  lastGoodData.ammonia     = ammonia;
  lastGoodData.methane     = methane;
  lastGoodData.smoke       = smoke;
  EEPROM.put(EEPROM_LAST_VALID_ADDR, lastGoodData);
  EEPROM.commit();
}


// ===================== Display Functions ==================================================
void displaySensorLCD() { 
    static bool firstRun = true;
    static int scrollIndex = 0;
    static unsigned long lastScrollTime = 0;

        // If RS485 is down, use last good values from EEPROM
      if (!rs485Up) {
          LastGood eepGood;
          EEPROM.get(EEPROM_LAST_VALID_ADDR, eepGood);
          temperature = eepGood.temperature;
          humidity = eepGood.humidity;
          ammonia = eepGood.ammonia;
          methane = eepGood.methane;
          smoke = eepGood.smoke;
      }

    // Convert lastResponseTime (millis) to HH:MM for display
    // Use RTC time for last server response timestamp
    DateTime now = rtc.now();
    int hour12 = now.hour() % 12;
    if (hour12 == 0) hour12 = 12;
    bool isAM = now.hour() < 12;

    char timeBuffer[9];
    sprintf(timeBuffer, "%02d:%02d %s", hour12, now.minute(), isAM ? "AM" : "PM");


    // Build scrolling text
    char scrollText[64];
    sprintf(scrollText, "Resp:%03d %s M:%s L:%s F:%s  ",
            lastServerCode,          // Server response code
            timeBuffer,              // timestamp from RTC
            motorState?"ON":"OFF",   // Motor status
            lightState?"ON":"OFF",   // Light status
            fanState?"ON":"OFF"      // Fan status
    );

    const unsigned long scrollInterval = 400;       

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

    // Row 3 --------- Scrolling text ---------
    if (millis() - lastScrollTime > scrollInterval) {
        lastScrollTime = millis();
        scrollIndex++;
        if (scrollIndex >= strlen(scrollText)) scrollIndex = 0;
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
// Helper: read saved STA SSID from NVS (works even before association)
static String getSavedStaSsid() {
  wifi_config_t conf;
  if (esp_wifi_get_config(WIFI_IF_STA, &conf) == ESP_OK) {
    // conf.sta.ssid is a zero-terminated byte array
    return String(reinterpret_cast<const char*>(conf.sta.ssid));
  }
  return String("");
}

// ===================== Wi-Fi Manager ==================================================

void startWiFiManager() {
  // Flush any leftover HOLD keys
  char _drain; while (readKeyFromQueue(_drain, 0)) {}

  // Per-block timeout (120s)
  const uint32_t BLOCK_TIMEOUT_MS = 120000;

  auto padTo = [](String s, int n) {
    if ((int)s.length() > n) s = s.substring(0, n);
    while ((int)s.length() < n) s += ' ';
    return s;
  };

  auto nowMs = [](){ return millis(); };

  // ------------------ BLOCK 1: Already Connected Panel ------------------
  auto connectedPanel = [&](bool enterFresh) -> bool {
    uint32_t blockStart = nowMs();  // timer reset on entering block
    String ssid = WiFi.SSID();
    unsigned long since = wifiConnectedSinceMs ? (nowMs() - wifiConnectedSinceMs) : 0;

    // UI
    lcd.clear();
    lcd.setCursor(0,0); lcd.print("Name: "); lcd.print(padTo(ssid, 14));

    auto printAgo = [&](unsigned long ms) {
      unsigned long s = ms / 1000UL;
      unsigned long d = s / 86400UL;  s %= 86400UL;
      unsigned long h = s / 3600UL;   s %= 3600UL;
      unsigned long m = s / 60UL;     s %= 60UL;
      lcd.setCursor(0, 1);
      String timeStr = "Time: ";
      if (d > 0) { timeStr += String(d) + "D "; if (h>0) timeStr += String(h) + "H "; if (m>0) timeStr += String(m) + "m "; }
      else if (h > 0) { timeStr += String(h) + "H "; if (m>0) timeStr += String(m) + "m "; if (s>0) timeStr += String(s) + "s "; }
      else if (m > 0) { timeStr += String(m) + "m "; if (s>0) timeStr += String(s) + "s "; }
      else { timeStr += String(s) + "s "; }
      timeStr += "ago";
      timeStr = padTo(timeStr, 20);
      lcd.print(timeStr);
    };
    printAgo(since);

    lcd.setCursor(0,2); lcd.print("WiFi: CONNECTED     ");
    lcd.setCursor(0,3);  lcd.print("0:Disconnect");
    lcd.setCursor(14,3); lcd.print("*:Exit");

    for (;;) {
      // Block auto-close
      if (nowMs() - blockStart >= BLOCK_TIMEOUT_MS) { 
        lcd.clear(); displaySensorLCD(); 
        return true; // flow finished
      }

      // Refresh "Time: ... ago"
      static unsigned long lastUpd = 0;
      if (nowMs() - lastUpd >= 500) {
        lastUpd = nowMs();
        unsigned long nowSince = wifiConnectedSinceMs ? (nowMs() - wifiConnectedSinceMs) : 0;
        printAgo(nowSince);
      }

      // Keys
      char k;
      if (readKeyFromQueue(k, 100)) {
        if (k == '*') { // immediate exit
          lcd.clear(); displaySensorLCD(); 
          return true; // flow finished
        }
        if (k == '0') { // disconnect and go to portal block
          WiFi.disconnect(true);
          WiFi.mode(WIFI_AP_STA);
          return false; // continue flow to next block
        }
      }
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  };

  // If already connected, enter connected panel block first
  if (WiFi.status() == WL_CONNECTED) {
    bool done = connectedPanel(true);
    if (done) return; // flow ended by timeout or *
    // else fall-through to portal block
  }

  // ------------------ BLOCK 2: Try Saved WiFi (NVS) non-blocking ------------------
  auto trySavedWiFi = [&]() -> bool {
    uint32_t blockStart = nowMs(); // timer reset for this block

    WiFi.mode(WIFI_STA);
    WiFi.begin(); // use credentials saved by WiFiManager/NVS

    const uint32_t SAVED_CONNECT_MS = 12000; // local attempt window
    lcd.clear();
    lcd.setCursor(0,0); lcd.print("Connecting Saved AP");
    lcd.setCursor(0,1); lcd.print("Name: ");
    {
      String s = WiFi.SSID();
      if (s.length() == 0) s = getSavedStaSsid();
      if (s.length() == 0) s = String("<unknown>");
      if (s.length() > 14) s = s.substring(0,14);
      while (s.length() < 14) s += ' ';
      lcd.print(s);
    }
    lcd.setCursor(0,2); lcd.print("Hold * to Cancel   ");
    lcd.setCursor(0,3); lcd.print("Trying...          ");

    const char spinner[4] = {'|','/','-','\\'};
    uint8_t sp = 0;
    unsigned long t0c = nowMs();

    for (;;) {
      // Block auto-close
      if (nowMs() - blockStart >= BLOCK_TIMEOUT_MS) {
        lcd.clear(); displaySensorLCD();
        return true; // flow ended (timeout)
      }

      if (WiFi.status() == WL_CONNECTED) {
        wifiConnectedSinceMs = nowMs();
        // Jump to connected panel as a new block (timer reset happens inside)
        bool done = connectedPanel(false);
        return done; // either ended or continue to next block
      }

      // Keep spinner
      lcd.setCursor(18,3); lcd.print(spinner[sp++ & 3]);

      // Cancel?
      char k;
      if (readKeyFromQueue(k, 0) && k == '*') {
        WiFi.disconnect(true);
        // immediate exit of whole flow
        lcd.clear(); displaySensorLCD();
        return true;
      }

      // Saved connect sub-window expired? go to Portal block
      if (nowMs() - t0c >= SAVED_CONNECT_MS) {
        break;
      }

      vTaskDelay(pdMS_TO_TICKS(80));
    }
    // Move to next block (Portal)
    return false;
  };

  // Try saved WiFi first; if it ends flow, quit; else proceed
  {
    bool ended = trySavedWiFi();
    if (ended) return;
  }

  // ------------------ BLOCK 3: WiFiManager Captive Portal (non-blocking) ------------------
  uint32_t blockStart = nowMs(); // timer reset for portal block

  WiFi.mode(WIFI_AP_STA); // AP+STA for portal
  WiFiManager wm;
  wm.setConnectTimeout(15);
  wm.setConfigPortalTimeout(120);
  wm.setBreakAfterConfig(true);
  wm.setConfigPortalBlocking(false);  // we will drive it

  String apName = String(DEVICE_ID);
  (void)wm.startConfigPortal(apName.c_str()); // returns immediately

  lcd.clear();
  // Row 0
  lcd.setCursor(4, 0); lcd.print("Poulex WiFi");
  // Row 1
  lcd.setCursor(0, 1); lcd.print("AP: ");
  {
    String s = apName; if (s.length() > 15) s = s.substring(0,15);
    while (s.length() < 15) s += ' ';
    lcd.print(s);
  }
  // Row 2
  lcd.setCursor(0, 2); lcd.print("IP:     ");
  IPAddress lastIp(0,0,0,0);

  auto drawBottom = [&](int secLeft){
    char buf[8]; snprintf(buf, sizeof(buf), "%3ds", secLeft);
    lcd.setCursor(0, 3);  lcd.print(buf);
    lcd.setCursor(14, 3); lcd.print("*:Exit");
  };

  for (;;) {
    // Block auto-close
    if (nowMs() - blockStart >= BLOCK_TIMEOUT_MS) {
      wm.stopConfigPortal();
      lcd.clear(); displaySensorLCD();
      return; // flow ended
    }

    // Update AP IP if new
    IPAddress ip = WiFi.softAPIP();
    if (ip != lastIp) {
      lastIp = ip;
      lcd.setCursor(4, 2); lcd.print("               ");
      lcd.setCursor(4, 2); lcd.print(ip);
    }

    // Countdown (remaining seconds in this block)
    int secLeft = (int)((BLOCK_TIMEOUT_MS - (nowMs() - blockStart)) / 1000UL);
    if (secLeft < 0) secLeft = 0;
    drawBottom(secLeft);

    // Drive portal
    wm.process();

    // Portal closed itself (success/timeout)?
    if (!wm.getConfigPortalActive()) {
      // If connected, show connected panel as a new block (with its own 120s)
      if (WiFi.status() == WL_CONNECTED) {
        wifiConnectedSinceMs = nowMs();
        bool done = connectedPanel(false);
        (void)done; // even if the user disconnects here, we just return to dashboard after block finish/exit
      }
      lcd.clear(); displaySensorLCD();
      return;
    }

    // Immediate exit on HOLD '*'
    char k;
    if (readKeyFromQueue(k, 0) && k == '*') {
      wm.stopConfigPortal();
      lcd.clear(); displaySensorLCD();
      return;
    }

    vTaskDelay(pdMS_TO_TICKS(80));
  }
}

// ===================== Mode Selections ==================================================
void modeSelection() {
    // Drain any leftover keys from previous screens
  char _k;
  while (readKeyFromQueue(_k, 0)) {}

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
  // 0) Flush any prior keys so prompts start clean
  { char _k; while (readKeyFromQueue(_k, 0)) {} }

  lcd.clear();
  lcd.setCursor(0,0); lcd.print(F("Set Temp for Motor:"));
  lcd.setCursor(0,1); lcd.print(F("Motor On :"));
  lcd.setCursor(0,2); lcd.print(F("Motor OFF:"));

  // --- Motor thresholds ---
  thresholds.motorONTemp  = getNumericInput(10,1,2);
  lcd.setCursor(13,1); lcd.print(F("C"));
  thresholds.motorOFFTemp = getNumericInput(10,2,2);
  lcd.setCursor(13,2); lcd.print(F("C"));

  // --- Light schedule ---
  lcd.clear();
  lcd.setCursor(0,0); lcd.print(F("Set Time for Light"));
  lcd.setCursor(11,1); lcd.print(F("HH:MM "));

  // ON
  lcd.setCursor(0,2); lcd.print(F("Light ON :"));
  lcd.setCursor(0,3); lcd.print(F("Light OFF:"));

  int onHour12 = getValidHour12(11,2,2);
  lcd.setCursor(13,2); lcd.print(":");
  int onMinute = getValidMinute(14,2,2);

  // AM/PM prompt and robust read
  lcd.setCursor(17,2); lcd.print("A/P");
  char onAMPM = 0;
  for (;;) {
    if (readKeyFromQueue(onAMPM, 50)) {
      if (onAMPM == 'A' || onAMPM == 'a' || onAMPM == 'B' || onAMPM == 'b') break;
    }
  }
  bool onAM = (onAMPM == 'A' || onAMPM == 'a');
  lcd.setCursor(17,2); lcd.print(onAM ? "AM  " : "PM  ");

  // OFF
  int offHour12 = getValidHour12(11,3,2);
  lcd.setCursor(13,3); lcd.print(":");
  int offMinute = getValidMinute(14,3,2);

  lcd.setCursor(17,3); lcd.print("A/P");
  char offAMPM = 0;
  for (;;) {
    if (readKeyFromQueue(offAMPM, 50)) {
      if (offAMPM == 'A' || offAMPM == 'a' || offAMPM == 'B' || offAMPM == 'b') break;
    }
  }
  bool offAM = (offAMPM == 'A' || offAMPM == 'a');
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

  // --- Summary ---
  lcd.clear();
  lcd.setCursor(0,0); lcd.print(F("Automatic Light"));
  lcd.setCursor(12,1); lcd.print(F("HH:MM "));

  lcd.setCursor(1,2); lcd.print(F("Light ON : "));
  if (onHour12 < 10) lcd.print('0'); lcd.print(onHour12);
  lcd.print(':'); if (onMinute < 10) lcd.print('0'); lcd.print(onMinute);
  lcd.print(onAM ? "AM" : "PM");

  lcd.setCursor(1,3); lcd.print(F("Light OFF: "));
  if (offHour12 < 10) lcd.print('0'); lcd.print(offHour12);
  lcd.print(':'); if (offMinute < 10) lcd.print('0'); lcd.print(offMinute);
  lcd.print(offAM ? "AM" : "PM");

  // Apply to RAM and persist if changed
  lightSched.onHour12  = onHour12;
  lightSched.onMinute  = onMinute;
  lightSched.onAM      = onAM;
  lightSched.offHour12 = offHour12;
  lightSched.offMinute = offMinute;
  lightSched.offAM     = offAM;

  saveLightScheduleIfChanged(lightSched);

  delay(2000);
  lcd.clear();

  // Return to AUTO
  lightControlSource = "AUTO";
  motorControlSource = "AUTO";
  fanControlSource   = "AUTO";
}


// ========================= SET THRESHOLDS MODE 0 =========================
// Helper: leap-year + date validation
static bool isLeap(int y){ return (y%4==0 && y%100!=0) || (y%400==0); }
static bool validDate(int y,int m,int d){
  if (y < 2000 || y > 2099) return false;
  if (m < 1 || m > 12) return false;
  static const uint8_t mdays[12] = {31,28,31,30,31,30,31,31,30,31,30,31};
  uint8_t dm = mdays[m-1] + (m==2 && isLeap(y) ? 1 : 0);
  return d>=1 && d<=dm;
}

void modeRTC() {
  // 0) Flush any prior keys so prompts start clean
  { char _k; while (readKeyFromQueue(_k, 0)) {} }

  lcd.clear();
  lcd.setCursor(0,0); lcd.print(F("Set Time & Date"));
  lcd.setCursor(0,1); lcd.print(F("HH:MM   DD/MM/YYYY"));

  // --- Time Input (12h) ---
  int hour = getValidHour12(0,2,2);
  lcd.setCursor(2,2); lcd.print(":");
  int minute = getValidMinute(3,2,2);
  lcd.setCursor(5,2); lcd.print(" A/P");

  // --- AM/PM Selection (robust) ---
  char ampmKey = 0;
  for (;;) {
    if (readKeyFromQueue(ampmKey, 50)) {
      if (ampmKey=='A'||ampmKey=='a'||ampmKey=='B'||ampmKey=='b') break;
    }
  }
  bool isAM = (ampmKey=='A'||ampmKey=='a');
  lcd.setCursor(5,2); lcd.print(isAM ? " A" : " P"); lcd.print("   ");

  // --- Date Input with validation loop ---
  int day, month, year;
  for (;;) {
    // clear date area each loop to avoid leftovers
    lcd.setCursor(8,2);  lcd.print("  /  /    ");

    day = getNumericInput(8,2,2);
    lcd.setCursor(10,2); lcd.print("/");
    month = getNumericInput(11,2,2);
    lcd.setCursor(13,2); lcd.print("/");
    year = getNumericInput(14,2,4);

    if (validDate(year, month, day)) break;

    // show error briefly and re-prompt
    lcd.setCursor(8,2); lcd.print("ER/ER/ER  ");
    vTaskDelay(pdMS_TO_TICKS(600));
  }

  // --- Convert to 24h for RTC ---
  int hour24 = (hour % 12) + (isAM ? 0 : 12);

  // --- Adjust RTC ---
  rtc.adjust(DateTime(year, month, day, hour24, minute, 0));

  // --- Confirmation ---
  lcd.clear();
  lcd.setCursor(0,0); lcd.print(F("Date & Time Saved"));

  lcd.setCursor(0,1); lcd.print(F("Time : "));
  if (hour   < 10) lcd.print('0'); lcd.print(hour);
  lcd.print(':');
  if (minute < 10) lcd.print('0'); lcd.print(minute);
  lcd.print(isAM ? " AM" : " PM");

  lcd.setCursor(0,2); lcd.print(F("Date : "));
  if (day   < 10) lcd.print('0'); lcd.print(day);   lcd.print('/');
  if (month < 10) lcd.print('0'); lcd.print(month); lcd.print('/');
  lcd.print(year);

  vTaskDelay(pdMS_TO_TICKS(1500));
  lcd.clear();

  // --- Persist RTC snapshot to EEPROM for recovery ---
  EEPROM.write(EEPROM_TIME_MAGIC_ADDR, EEPROM_TIME_MAGIC_VALUE);
  EEPROM.write(EEPROM_YEAR_ADDR, year & 0xFF);
  EEPROM.write(EEPROM_YEAR_ADDR + 1, (year >> 8));
  EEPROM.write(EEPROM_MONTH_ADDR, month);
  EEPROM.write(EEPROM_DAY_ADDR, day);
  EEPROM.write(EEPROM_HOUR_ADDR, hour24);
  EEPROM.write(EEPROM_MIN_ADDR, minute);
  EEPROM.commit();
}



// ===================== Numeric Inputs ==================================================
static inline void drainKeys() {
  char k; while (readKeyFromQueue(k, 0)) {}
}

static inline void flashErrorAt(int col, int row, const char* twoChars = "ER") {
  lcd.setCursor(col, row); lcd.print(twoChars);
  vTaskDelay(pdMS_TO_TICKS(450));
  lcd.setCursor(col, row); lcd.print("  ");
}

int getNumericInput(int column, int row, int maxDigits) {
  drainKeys();                           // start clean

  String input;                          // keep your String to minimize changes
  lcd.setCursor(column, row);
  // draw an empty fixed-width slot (helps cover leftovers)
  for (int i = 0; i < maxDigits; ++i) lcd.print(' ');
  lcd.setCursor(column, row);

  for (;;) {
    char key;
    if (!readKeyFromQueue(key, 25)) {    // short wait -> responsive
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }

    if (key == '#') {
      if (input.length() > 0) break;     // confirm only when non-empty
      flashErrorAt(column, row);         // show ER and keep waiting
      lcd.setCursor(column + input.length(), row);
      continue;
    }

    if (key == '*') {                     // backspace
      if (input.length() > 0) {
        input.remove(input.length() - 1);
        // always overwrite the vacated position with a space
        lcd.setCursor(column + input.length(), row);
        lcd.print(' ');
        lcd.setCursor(column + input.length(), row);
      }
      continue;
    }

    if (isDigit(key)) {
      if ((int)input.length() < maxDigits) {
        input += key;
        lcd.setCursor(column + input.length() - 1, row);
        lcd.print(key);
        // auto-confirm if user filled all digits (nice QoL)
        if ((int)input.length() == maxDigits) break;
      }
      continue;
    }

    // ignore everything else (A/B/C/D etc.)
  }

  return input.toInt();
}

int getValidHour12(int column, int row, int maxDigits) {
  for (;;) {
    // clear field each attempt
    lcd.setCursor(column, row); lcd.print("  ");
    lcd.setCursor(column, row);
    int hour = getNumericInput(column, row, maxDigits);
    if (hour >= 1 && hour <= 12) return hour;

    flashErrorAt(column, row);
    // re-prompt
  }
}

int getValidMinute(int column, int row, int maxDigits) {
  for (;;) {
    lcd.setCursor(column, row); lcd.print("  ");
    lcd.setCursor(column, row);
    int minute = getNumericInput(column, row, maxDigits);
    if (minute >= 0 && minute <= 59) return minute;

    flashErrorAt(column, row);
  }
}

// ===================== GSM SIM800L Helper & APN ==================================================


// Very small "http://host:port/path" parser (no https here)
static bool parseHttpUrl(const String& url, String& host, uint16_t& port, String& path) {
  host = ""; path = "/"; port = 80;
  String s = url;
  s.trim();
  if (s.startsWith("http://")) s.remove(0, 7);
  int slash = s.indexOf('/');
  String hp = (slash >= 0) ? s.substring(0, slash) : s;
  path = (slash >= 0) ? s.substring(slash) : "/";

  int colon = hp.indexOf(':');
  if (colon >= 0) {
    host = hp.substring(0, colon);
    port = (uint16_t) hp.substring(colon + 1).toInt();
    if (!port) port = 80;
  } else {
    host = hp;
    port = 80;
  }
  return host.length() > 0;
}

static bool gsmHttpPost_tinyGsm(const String& url, const String& json, int& code, String& resp) {
  String host, path; uint16_t port;
  if (!parseHttpUrl(url, host, port, path)) return false;

  // make sure radio+PDP are up (you already do APN with modem.gprsConnect)
  if (!gsmEnsureAttached(20000)) return false;

  HttpClient http(gsmClient, host.c_str(), port);
  http.beginRequest();
  http.post(path.c_str());
  http.sendHeader("Content-Type", "application/json");
  http.sendHeader("Connection", "close");
  http.sendHeader("Content-Length", (int)json.length());
  http.beginBody();
  http.print(json);
  http.endRequest();

  code = http.responseStatusCode();
  resp = http.responseBody();
  return (code >= 200 && code < 300 && resp.length() > 0);
}

// -------- AT+SAPBR HTTP POST (fallback-of-fallback) --------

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
      vTaskDelay(pdMS_TO_TICKS(1)); // <— IMPORTANT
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
  if(opName.indexOf("GRAMEENPHONE")!=-1) cfg      = {"gpinternet","",""};
  else if(opName.indexOf("GrameenPhone")!=-1) cfg = {"gpinternet","",""};
  else if(opName.indexOf("ROBI")!=-1) cfg         = {"internet","",""};
  else if(opName.indexOf("BANGLALINK")!=-1) cfg   = {"blweb","",""};
  else if(opName.indexOf("TELETALK")!=-1) cfg     = {"internet","",""};
  else cfg                                        = {"gpinternet","",""};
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
    // Take a consistent snapshot of current readings
    SensorState snap;
    if (stateMutex && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      snap = gState;
      xSemaphoreGive(stateMutex);
    } else {
      // fallback to globals
      snap.temperature = temperature;
      snap.humidity    = humidity;
      snap.methane     = methane;
      snap.ammonia     = ammonia;
      snap.smoke       = smoke;
      snap.fireValue   = fireValue;
    }

    // Decide source based on RS485 link state
    bool rs485UpCopy = rs485Up;  // simple snap; fine for this purpose

    // If DOWN, read the persisted snapshot from EEPROM (your “last good”)
    LastGood eepGood;
    if (!rs485UpCopy) {
      EEPROM.get(EEPROM_LAST_VALID_ADDR, eepGood);
      // Basic sanity in case EEPROM is blank or corrupt
      if (isnan(eepGood.temperature) || eepGood.temperature == 0) {
        eepGood = lastGood; // fall back to the RAM copy you maintain
      }
    }
    
  StaticJsonDocument<512> doc;
  if (rs485UpCopy) {
    // LIVE (RS485 UP)
    doc["temperature"]   = snap.temperature;
    doc["humidity"]      = snap.humidity;
    doc["methen_count"]  = snap.methane;
    doc["ammonia_count"] = snap.ammonia;
    doc["smoke_count"]   = snap.smoke;

  } else {
    // EEPROM FALLBACK (RS485 DOWN)
    doc["temperature"]   = eepGood.temperature;
    doc["humidity"]      = eepGood.humidity;
    doc["methen_count"]  = eepGood.methane;
    doc["ammonia_count"] = eepGood.ammonia;
    doc["smoke_count"]   = eepGood.smoke;

  }
  doc["device_id"]      = DEVICE_ID;
  doc["token"]          = TOKEN;


  String payload;
  serializeJson(doc, payload);

  // [DEG] 1) Payload (single line)
  Serial.printf("[DEG] Payload  : %s\n", oneLine(payload).c_str());

  String responseBody;
  int    httpCode    = 0;
  bool   gotResponse = false;

      // --- WiFi path in sendSensorToServer() — REPLACE the whole ESP32 HTTPClient block ---
      if (WiFi.status() == WL_CONNECTED) {
        String scheme, host, path; uint16_t port;
        if (parseUrl(String(WIFI_URL_DEFAULT), scheme, host, port, path) && scheme == "https") {
          WiFiClientSecure wsc;
          wsc.setInsecure();                   // (or setCACert(...) in production)
          HttpClient http(wsc, host.c_str(), port);
          http.setHttpResponseTimeout(15000);  // similar to your Wi-Fi timeout

          http.beginRequest();
          http.post(path.c_str());
          http.sendHeader("Content-Type", "application/json");
          http.sendHeader("Connection", "close");
          http.sendHeader("Content-Length", (int)payload.length());
          http.beginBody();
          http.print(payload);
          http.endRequest();

          httpCode     = http.responseStatusCode();
          responseBody = http.responseBody();

          Serial.printf("[DEG] HTTP RES(sock): (%uB, code=%d): %s\n",
                        (unsigned)responseBody.length(), httpCode, oneLine(responseBody).c_str());

          lastPostedViaWiFi = true;
          lastRequestSize   = payload.length();
          lastResponseSize  = responseBody.length();
          lastServerCode    = httpCode;

          Serial.printf("[DEG] Sizes: req=%u resp=%u, code=%d\n",
                        (unsigned)lastRequestSize, (unsigned)lastResponseSize, lastServerCode);

          gotResponse = (httpCode > 0 && responseBody.length() > 0);
        } else {
          // Wrong/missing scheme; treat as not handled by Wi-Fi block
          lastPostedViaWiFi = true;
          lastRequestSize   = payload.length();
          lastResponseSize  = 0;
          lastServerCode    = 0;
          Serial.println("[DEG] HTTP RES(sock): (0B, code=0): ");
          Serial.printf("[DEG] Sizes: req=%u resp=0, code=0\n", (unsigned)lastRequestSize);
        }
      } else {
        lastPostedViaWiFi = false;
        lastRequestSize   = payload.length();
        lastResponseSize  = 0;
        lastServerCode    = 0;
        Serial.println("[DEG] HTTP RES(sock): (0B, code=0): ");
        Serial.printf("[DEG] Sizes: req=%u resp=0, code=0\n", (unsigned)lastRequestSize);
      }


  // -------- Parse server response only if we actually got one --------
  // --- GSM fallback starts HERE ---
    // --- GSM fallback starts HERE (no SAPBR, no AT HTTP) ---
    if (!gotResponse) {
      int code = -1;
      String body;
      bool ok = gsmHttpPost_tinyGsm(String(GSM_URL_DEFAULT), payload, code, body);

      lastPostedViaWiFi = false;
      lastRequestSize   = payload.length();
      lastResponseSize  = body.length();
      lastServerCode    = ok ? code : 0;

      Serial.printf("[DEG] GSM RES(sock): (%uB, code=%d): %s\n",
                    (unsigned)body.length(), code, oneLine(body).c_str());
      Serial.printf("[DEG] Sizes: req=%u resp=%u, code=%d\n",
                    (unsigned)lastRequestSize, (unsigned)lastResponseSize, lastServerCode);

      responseBody = body;
      httpCode     = code;
      gotResponse  = ok && body.length() > 0;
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


// Detect SIM operator and auto-fill APN if empty
void detectAndSetupSIM(){
  String op = detectSIMOperator();
  simAPN = mapOperatorToAPN(op);   // always override from operator
  saveAPNToEEPROM(simAPN);         // optional: persist
}


// ===================== Threshold Update from Server Response ===============================


// ===================== SETUP ============================================================
void setup() {
  // --------- basic pin + keypad config (no tasks yet) ----------
  pinMode(32, INPUT_PULLUP);
  pinMode(33, INPUT_PULLUP);

  // Keypad timing tuned for noisy/long wires.
  // Debounce a bit more; HOLD = 600 ms (change if you want longer/shorter).
  keypad.setDebounceTime(30);
  keypad.setHoldTime(600);
  keypad.addEventListener(keypadEvent);

  // --------- serial + non-volatile ----------
  Serial.begin(115200);
  while (!Serial && millis() < 2000) { /* wait a moment for USB */ }
  EEPROM.begin(EEPROM_SIZE);

  // --------- buses / peripherals ----------
  // RS485 first, so prints from early parsing won't crash
  RS485Serial.begin(9600, SERIAL_8N1, MAX485_RX, MAX485_TX);
  rs485RxMode();


  // seed RS485 health timers
  lastRs485ByteAt = millis();
  lastGoodFrameAt = millis();
  badFrameStreak  = 0;

  // I2C + LCD
  Wire.begin(I2C_SDA, I2C_SCL, 400000);  // 100k if long wires
  lcd.init();
  lcd.backlight();

  // SIM800 UART
  SIMSerial.begin(9600, SERIAL_8N1, SIM800_RX, SIM800_TX);

  // Relays
  pinMode(GAS_RELAY_PIN,   OUTPUT);
  pinMode(LIGHT_RELAY_PIN, OUTPUT);
  pinMode(MOTOR_RELAY_PIN, OUTPUT);
  digitalWrite(GAS_RELAY_PIN,   LOW);
  digitalWrite(LIGHT_RELAY_PIN, LOW);
  digitalWrite(MOTOR_RELAY_PIN, LOW);

  Serial.println("Poulex 2025 OCT v6");

  // --------- RTC ----------
  if (!rtc.begin()) {
    lcd.clear();
    lcd.setCursor(4,1); lcd.print(F("::_Error_::"));
    lcd.setCursor(4,2); lcd.print(F("RTC Not Found!"));
    while (1) { vTaskDelay(pdMS_TO_TICKS(100)); }
  }

  if (rtc.lostPower()) {
    if (EEPROM.read(EEPROM_TIME_MAGIC_ADDR) == EEPROM_TIME_MAGIC_VALUE) {
      uint16_t yr = EEPROM.read(EEPROM_YEAR_ADDR) | (EEPROM.read(EEPROM_YEAR_ADDR + 1) << 8);
      uint8_t  mo = EEPROM.read(EEPROM_MONTH_ADDR);
      uint8_t  dy = EEPROM.read(EEPROM_DAY_ADDR);
      uint8_t  hr = EEPROM.read(EEPROM_HOUR_ADDR);
      uint8_t  mn = EEPROM.read(EEPROM_MIN_ADDR);
      rtc.adjust(DateTime(yr, mo, dy, hr, mn, 0));
      lcd.clear();
      lcd.setCursor(2,1); lcd.print(F("RTC Restored EEPROM"));
      vTaskDelay(pdMS_TO_TICKS(1200));
    } else {
      rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
      lcd.clear();
      lcd.setCursor(1,1); lcd.print(F("RTC Set from Compile"));
      vTaskDelay(pdMS_TO_TICKS(1200));
    }
  }

  // --------- welcome / splash ----------
  lcd.clear();
  lcd.setCursor(4,1); lcd.print(F("USS : Poulex"));
  lcd.setCursor(4,2); lcd.print(F("Poulex..2025"));
  vTaskDelay(pdMS_TO_TICKS(1200));
  lcd.clear();
  showStartupPages();

  // --------- load persisted config ----------
  if (EEPROM.read(EEPROM_MAGIC_ADDR) == EEPROM_MAGIC_VALUE &&
      EEPROM.read(EEPROM_VERSION_ADDR) == EEPROM_VERSION_VALUE) {
    EEPROM.get(EEPROM_THRESHOLD_ADDR, thresholds);
  } else {
    thresholds = {99, 99, 65535, 65535};
    EEPROM.put(EEPROM_THRESHOLD_ADDR, thresholds);
    EEPROM.write(EEPROM_MAGIC_ADDR,    EEPROM_MAGIC_VALUE);
    EEPROM.write(EEPROM_VERSION_ADDR,  EEPROM_VERSION_VALUE);
    EEPROM.commit();
  }

  if (EEPROM.read(EEPROM_LIGHT_ON_HOUR_ADDR) == 0xFF) {
    EEPROM.write(EEPROM_LIGHT_ON_HOUR_ADDR,   12);
    EEPROM.write(EEPROM_LIGHT_ON_AMPM_ADDR,    0);
    EEPROM.write(EEPROM_LIGHT_ON_MINUTE_ADDR,  0);
    EEPROM.write(EEPROM_LIGHT_OFF_HOUR_ADDR,  12);
    EEPROM.write(EEPROM_LIGHT_OFF_AMPM_ADDR,   1);
    EEPROM.write(EEPROM_LIGHT_OFF_MINUTE_ADDR, 0);
    EEPROM.commit();
  }

  EEPROM.get(0x350, lastGood); // pick unused address region
  if (isnan(lastGood.temperature) || lastGood.temperature == 0) {
    lastGood = {25.0, 60.0, 10.0, 2.0, 0.5}; // defaults
  }

  
  EEPROM.write(EEPROM_MODE_ADDR, 'B');
  EEPROM.commit();

  loadLightScheduleFromEEPROM();

  // --------- SIM/APN bring-up (non-blocking enough) ----------
  simAPN = loadAPNFromEEPROM();
  if (simAPN.apn == "") simAPN = defaultAPN;
  detectAndSetupSIM();

  // --------- init globals/flags before tasks ----------
  netBusy          = false;
  haveFreshData    = false;
  lastResponseTime = 0;
  lastServerCode   = 0;

  // --------- queues + semaphores (now that HW is ready) ----------
  keyQueue   = xQueueCreate(8, sizeof(char));
  stateMutex = xSemaphoreCreateMutex();
  netKick    = xSemaphoreCreateBinary();
  lcdMutex   = xSemaphoreCreateMutex();

  // --------- tasks (pin UI to core 1, net to core 0) ----------
  // Key scan task – core 1
  xTaskCreatePinnedToCore(
    [](void*) {
      for (;;) {
        char k = keypad.getKey();
        (void)keypad.getKey();          // drive state machine (triggers keypadEvent on HOLD)
        vTaskDelay(pdMS_TO_TICKS(5));  // ~200 Hz scan
      }
    },
    "KeyTask", 2048, nullptr, 2, nullptr, 1
  );

  // --------- WiFi captive portal (bounded) ----------
  startWiFiManager();

  // UI task (RS485 + LCD + control) – core 1
  xTaskCreatePinnedToCore(
    [](void*) {
      const TickType_t uiTick = pdMS_TO_TICKS(20); // ~50Hz loop
      for (;;) {
        String reply;
        bool ok = pollSensor(kSensors[sel], reply, 180); // 150–200 ms works well

        if (ok) {
          // sanity check — does it look like a sensor line?
          bool looksValid =
              (reply.indexOf("Temperature:") >= 0) &&
              (reply.indexOf("Humidity:")    >= 0) &&
              (reply.indexOf("Ammonia:")     >= 0) &&
              (reply.indexOf("Methane:")     >= 0);

          if (looksValid) {
            // update health
            miss[sel] = 0;
            lastGoodFrameAt = millis();
            if (!rs485Up) { rs485Up = true; rs485LastUpAt = lastGoodFrameAt; }
            rs485Packets++;

            // parse & push to pipeline (parseRS485Data tolerates the ID:SBx, prefix)
            parseRS485Data(reply + "\n");

            // snapshot to gState (same as before)
            if (stateMutex && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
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

          } else {
            // bad frame → count as a miss for this sensor
            miss[sel] = std::min<uint8_t>(255, uint8_t(miss[sel] + 1));
          }

        } else {
          // timeout waiting for reply from this sensor
          miss[sel] = std::min<uint8_t>(255, uint8_t(miss[sel] + 1));
        }

        // Decide overall bus health: if every sensor has too many misses, mark DOWN
        bool allBad = true;
        for (uint8_t i = 0; i < kNum; ++i) if (miss[i] < MAX_MISS) { allBad = false; break; }
        if (allBad && rs485Up) { rs485Up = false; rs485LastDownAt = millis(); }

        // While DOWN, keep showing a shaped EEPROM baseline (same as your old block)
        if (!rs485Up) {
          EEPROM.get(EEPROM_LAST_VALID_ADDR, lastGood);
          DateTime now = rtc.now();
          ShapedGas sg = shapeGasForPoultry(
              lastGood.temperature, lastGood.humidity,
              now.hour(), now.minute(),
              lastGood.ammonia, lastGood.methane, lastGood.smoke);

          temperature = lastGood.temperature;
          humidity    = lastGood.humidity;
          ammonia     = sg.nh3Int;
          methane     = sg.ch4;
          smoke       = sg.smoke;

          histNh3.push(ammonia);
          histCh4.push(methane);
          histSmk.push(smoke);
          haveFreshData = true;
        }

        // Next sensor next cycle + a small idle
        sel = (sel + 1) % kNum;
        vTaskDelay(pdMS_TO_TICKS(10));   // ~10 ms gap between polls

        // ---- LCD refresh, control logic, EEPROM periodic save ----
        static unsigned long lastLCD = 0;
        if (!uiSuspended && (millis() - lastLCD) >= 200) {
          if (lcdMutex && xSemaphoreTake(lcdMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            displaySensorLCD();
            xSemaphoreGive(lcdMutex);
          }
          lastLCD = millis();
        }
        autoRevertIfCloudStale();
        applyControlLogic();

        // Persist a fresh snapshot every ~30s if UP (same as before)
        static unsigned long lastEepSave = 0;
        if (rs485Up && millis() - lastEepSave > 30000) {
          LastGood lg{temperature, humidity, (float)ammonia, methane, smoke};
          EEPROM.put(EEPROM_LAST_VALID_ADDR, lg);
          EEPROM.commit();
          lastEepSave = millis();
        }


        vTaskDelay(uiTick);
      }
    },
    "UITask", 6144, nullptr, 2, &netTaskHandle, 0
  );

  // Networking task – core 0  (NOW CAPTURING THE HANDLE)
  xTaskCreatePinnedToCore(
    [](void*) {
      uint32_t lastSentAt = 0;
      const uint32_t periodMs = SEND_PERIOD_MS;
      for (;;) {
        // wait to be kicked or wake every 15s
        if (!(netKick && xSemaphoreTake(netKick, pdMS_TO_TICKS(15000)))) {
          // timeout wake; continue
        }

        if (!haveFreshData) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
        if (millis() - lastSentAt < periodMs) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }

        netBusy = true;

        // (optional) snapshot under mutex if you later change sendSensorToServer() to use 'snap'
        if (stateMutex && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
          // SensorState snap = gState; // unused currently
          xSemaphoreGive(stateMutex);
        }

        sendSensorToServer();  // blocking is OK on net core

        netBusy       = false;
        lastSentAt    = millis();
        haveFreshData = false;

        vTaskDelay(pdMS_TO_TICKS(1));
      }
    },
    "NetTask", 8192, nullptr, 1, &netTaskHandle, 1   // <— handle captured here
  );

  Serial.println("Setup Complete - ESP32 Ready");
}



// ===================== LOOP =========================================
void loop() {
  char k;
  while (readKeyFromQueue(k, 0)) {
    if (k == 'C') {
      // Enter modal: stop background LCD and lock it
      uiSuspended = true;
      if (lcdMutex && xSemaphoreTake(lcdMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        modeSelection();                 // draws freely, waits for keys, etc.
        xSemaphoreGive(lcdMutex);
      }
      uiSuspended = false;               // resume dashboard
    }
    else if (k == 'D') {
      uiSuspended = true;
      if (lcdMutex && xSemaphoreTake(lcdMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        // before startWiFiManager();
          if (netTaskHandle) vTaskSuspend(netTaskHandle);
          netBusy = true;

          startWiFiManager();                 // this draws a lot

          netBusy = false;
          if (netTaskHandle) vTaskResume(netTaskHandle);
        displaySensorLCD();                // restore dashboard when leaving
        xSemaphoreGive(lcdMutex);
      }
      uiSuspended = false;
    }
    else if (k == 'A') {
      uiSuspended = true;
      if (lcdMutex && xSemaphoreTake(lcdMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        // before startWiFiManager();
          if (netTaskHandle) vTaskSuspend(netTaskHandle);
          netBusy = true;
        showRS485Portal(120000);
        xSemaphoreGive(lcdMutex);

          netBusy = false;
          if (netTaskHandle) vTaskResume(netTaskHandle);
        displaySensorLCD();                // restore dashboard when leaving
      }
      uiSuspended = false;
    }
  }

  // Kick network send unchanged...
  static unsigned long lastKick = 0;
  if (haveFreshData && !netBusy && (millis() - lastKick) >= SEND_PERIOD_MS) {
    lastKick = millis();
    xSemaphoreGive(netKick);
  }

  vTaskDelay(pdMS_TO_TICKS(5));
}



