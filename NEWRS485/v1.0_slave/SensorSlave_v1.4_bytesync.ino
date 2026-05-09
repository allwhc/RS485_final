// ============================================================
//  SenseFlow Water Level Sensor - RS485 Slave
//  Device   : Sensor Only (no valve)
//  Version  : 1.0.0
//  Code     : SF-SNS-2026-01
//
//  -- Sensor type config --------------------------------------
//  ONLY change USE_ULTRASONIC at top:
//    0 = DIP float switches (1-6)
//    1 = Ultrasonic HC-SR04
//
//  -- DIP mode ------------------------------------------------
//  SENSOR_COUNT 1-6, fixed GPIO order: 32,33,14,27,34,35
//  Hardcoded percent table per count
//  2000ms debounce, physics validation, sensor error detection
//
//  -- Ultrasonic mode -----------------------------------------
//  TRIG=GPIO25, ECHO=GPIO34
//  Tank height configurable from UI, saved to NVS
//  MAD filtering (15 samples), calibration, hysteresis
//  Read every 5 seconds (non-blocking timer)
//  Sensor offline detection (10 consecutive fails)
//  Raw distance + percent reported
//
//  -- Common --------------------------------------------------
//  Addressable LED GPIO15: Red(0%) → Orange → Yellow → Green(100%)
//  RS485 UART2 GPIO16=RX GPIO17=TX 9600 baud
//  Same protocol as valve slaves
//  No valve commands — returns ERROR for VALVE_OPEN/CLOSE
//
//  -- Protocol ------------------------------------------------
//  PONG: [class=SENSOR][sensorType][sensorCount][featureFlags]
//  STATUS_RESP: [0][sensorBits][confirmedPct][flags]
//    flags: bit0=sensorError  bit5=sensorOffline
//  confirmedPct = 0xFF when sensor offline
//
//  -- RS485 Slave ---------------------------------------------
//  UART2, GPIO16=RX, GPIO17=TX, 9600 baud
// ============================================================

#include <WiFi.h>
#include <Preferences.h>
#include <MvsConnect.h>
#include <mvsota_esp32.h>
#include <FastLED_min.h>

// ============================================================
//  ── SENSOR TYPE CONFIG — CHANGE THIS LINE ONLY ────────────
// ============================================================
#define USE_ULTRASONIC  0   // ← CHANGE: 0=DIP sensors  1=Ultrasonic

// ── Device config ─────────────────────────────────────────────
#define MY_ADDRESS_DEFAULT  2
#define DEVICE_NAME         "SenseFlow-Sensor"
#define FIRMWARE_VERSION    "1.0.0"
#define FIRMWARE_CODE       "SF-SNS-2026-01"
#define AP_SUFFIX           "_mvstech"
#define AP_PASSWORD         "mvstech9867"

// ── Config button ─────────────────────────────────────────────
#define CONFIG_BTN_PIN     2      // Hold 3s to enter config mode
#define CONFIG_HOLD_MS     3000UL
#define CONFIG_TIMEOUT_MS  60000UL  // Config mode lasts 60 seconds

// ── Addressable LED ───────────────────────────────────────────
#define LED_DATA_PIN  15

// ── RS485 pins ────────────────────────────────────────────────
#define RS485_RX_PIN  16
#define RS485_TX_PIN  17
#define RS485_BAUD    9600

// ── Timing ────────────────────────────────────────────────────
#define BLINK_INTERVAL_MS   500UL
#define RS485_RESPONSE_DELAY_MS  2
#define RS485_POST_TX_DELAY_MS   5   // Let auto-direction module release bus after TX

// ============================================================
//  DIP SENSOR CONFIG (used only when USE_ULTRASONIC == 0)
// ============================================================
#if USE_ULTRASONIC == 0

#define SENSOR_COUNT  4   // ← CHANGE: 1 to 6
#define DEBOUNCE_LEVEL_MS  2000UL

// Fixed GPIO order — bottom probe to top probe
const uint8_t LEVEL_PINS[6] = {32, 33, 14, 27, 34, 35};

// Percent table — hardcoded clean values per sensor count
const uint8_t LEVEL_PCT[7][6] = {
  {  0,   0,   0,   0,   0,   0},  // 0 — unused
  {100,   0,   0,   0,   0,   0},  // 1 sensor
  { 50, 100,   0,   0,   0,   0},  // 2 sensors
  { 33,  67, 100,   0,   0,   0},  // 3 sensors
  { 25,  50,  75, 100,   0,   0},  // 4 sensors
  { 20,  40,  60,  80, 100,   0},  // 5 sensors
  { 17,  33,  50,  67,  83, 100},  // 6 sensors
};

#endif // DIP

// ============================================================
//  ULTRASONIC CONFIG (used only when USE_ULTRASONIC == 1)
// ============================================================
#if USE_ULTRASONIC == 1

#define US_TRIG_PIN              25
#define US_ECHO_PIN              34
#define US_SAMPLE_COUNT          15
#define US_MIN_VALID_SAMPLES     10
#define US_READING_DELAY_MS      50
#define US_MAD_MULTIPLIER        2.5
#define US_READ_INTERVAL_MS      5000UL
#define US_SENSOR_FAIL_THRESHOLD 10
#define US_BLIND_ZONE_CM         21
#define US_MAX_RANGE_CM          450
#define US_DEFAULT_TANK_HEIGHT   200
#define US_TOLERANCE             10.0
#define US_COUNTER_THRESHOLD     3

#endif // ULTRASONIC

// ── Protocol constants ────────────────────────────────────────
#define MASTER_HEADER  0xAA
#define SLAVE_HEADER   0xBB

#define CMD_PING          0x01
#define CMD_GET_STATUS    0x10
#define CMD_VALVE_OPEN    0x20
#define CMD_VALVE_CLOSE   0x21
#define CMD_SET_MIN_LEVEL 0x40
#define CMD_SET_MAX_LEVEL 0x41
#define CMD_SET_AUTO_MODE 0x42
#define CMD_GET_CONFIG    0x43

#define CMD_PONG        0x02
#define CMD_STATUS_RESP 0x11
#define CMD_ACK         0x30
#define CMD_CONFIG_RESP 0x44
#define CMD_ERROR       0xFF

#define ACK_EXECUTED    0x00

#define ERR_BAD_CHECKSUM 0x01
#define ERR_UNKNOWN_CMD  0x02
#define ERR_BAD_PAYLEN   0x03
#define ERR_INVALID_VAL  0x04
#define ERR_NOT_SUPPORTED 0x05

// Capability descriptor
#define CAP_CLASS_SENSOR     0x02
#define CAP_SENSOR_DIP       0x01
#define CAP_SENSOR_US        0x02
#define CAP_FLAG_NONE        0x00

// STATUS flags
#define FLAG_SENSOR_ERROR    (1 << 0)
#define FLAG_SENSOR_OFFLINE  (1 << 5)

// ── mvsConnect ────────────────────────────────────────────────
MvsConnect device(DEVICE_NAME, FIRMWARE_VERSION);
MvsOTA mvsota;
Preferences prefs;

// ── Runtime config ────────────────────────────────────────────
uint8_t myAddress = MY_ADDRESS_DEFAULT;

// ── Deferred flags ────────────────────────────────────────────
volatile bool    pendingSave       = false;
volatile bool    pendingReboot     = false;
volatile uint8_t pendingNewAddress = 0;

// ── Config mode ───────────────────────────────────────────────
bool          configMode       = false;
bool          configWiFiStarted = false;
unsigned long configStartMs    = 0;
unsigned long configBtnStart   = 0;
bool          configBtnHeld    = false;

// ── RS485 ─────────────────────────────────────────────────────
HardwareSerial rs485(2);

// ── Sensor output (common to both types) ──────────────────────
uint8_t  confirmedPct   = 0;     // 0-100, or 0xFF when offline
bool     sensorError    = false; // DIP: non-consecutive sensors
bool     sensorOffline  = false; // US: consecutive failures
float    rawDistanceCm  = 0.0;   // US only, for UI display

// ── Addressable LED ───────────────────────────────────────────
CRGB rgbLeds[1];

// ── RS485 stats ───────────────────────────────────────────────
unsigned long rs485MsgReceived  = 0;
unsigned long rs485MsgIgnored   = 0;
unsigned long rs485BadChecksum  = 0;
unsigned long rs485ResponseSent = 0;

// ============================================================
//  DIP SENSOR GLOBALS
// ============================================================
#if USE_ULTRASONIC == 0

struct Debounce {
  bool          lastRaw;
  bool          stableValue;
  unsigned long stableStart;
};

Debounce dbLevel[6] = {
  {false,false,0},{false,false,0},{false,false,0},
  {false,false,0},{false,false,0},{false,false,0}
};
bool levelActive[6] = {false,false,false,false,false,false};

bool updateDebounce(Debounce &db, bool raw, unsigned long ms) {
  if (raw != db.lastRaw) { db.lastRaw = raw; db.stableStart = millis(); }
  else if ((millis() - db.stableStart) >= ms) db.stableValue = raw;
  return db.stableValue;
}

void readDIPSensors() {
  for (int i = 0; i < SENSOR_COUNT; i++)
    levelActive[i] = updateDebounce(dbLevel[i], digitalRead(LEVEL_PINS[i]), DEBOUNCE_LEVEL_MS);
}

void validateDIPSensors() {
  int confirmedIdx = -1;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (levelActive[i]) confirmedIdx = i;
    else break;
  }
  confirmedPct  = (confirmedIdx >= 0) ? LEVEL_PCT[SENSOR_COUNT][confirmedIdx] : 0;
  sensorError   = false;
  for (int i = confirmedIdx + 1; i < SENSOR_COUNT; i++) {
    if (levelActive[i]) { sensorError = true; break; }
  }
  sensorOffline = false;  // DIP sensors never go offline
}

bool isValidPct(uint8_t pct) {
  if (pct == 0) return true;
  for (int i = 0; i < SENSOR_COUNT; i++)
    if (LEVEL_PCT[SENSOR_COUNT][i] == pct) return true;
  return false;
}

void initSensor() {
  for (int i = 0; i < SENSOR_COUNT; i++)
    pinMode(LEVEL_PINS[i], INPUT_PULLDOWN);
  Serial.printf("  Sensors : DIP x%d\n", SENSOR_COUNT);
}

uint8_t getSensorBits() {
  uint8_t b = 0;
  for (int i = 0; i < SENSOR_COUNT && i < 6; i++)
    if (levelActive[i]) b |= (1 << i);
  return b;
}

uint8_t getSensorCount() { return SENSOR_COUNT; }
uint8_t getSensorType()  { return CAP_SENSOR_DIP; }

#endif // DIP

// ============================================================
//  ULTRASONIC SENSOR GLOBALS + FUNCTIONS
// ============================================================
#if USE_ULTRASONIC == 1

uint16_t tankHeight         = US_DEFAULT_TANK_HEIGHT;
int      usFailCount        = 0;
unsigned long lastUSReadMs  = 0;
unsigned long lastValidUSMs = 0;

// Hysteresis state
bool  firstReadingReceived = false;
float lastGoodValue        = 0.0;
float dynamicRangeMin      = 0.0;
float dynamicRangeMax      = 0.0;
int   outOfRangeCounter    = 0;

void sortFloatArray(float arr[], int n) {
  for (int i = 0; i < n - 1; i++)
    for (int j = 0; j < n - i - 1; j++)
      if (arr[j] > arr[j+1]) { float t=arr[j]; arr[j]=arr[j+1]; arr[j+1]=t; }
}

float applyCalibration(float raw) {
  if (raw > 21 && raw < 400) return -0.456079 + (1.0165 * raw);
  return raw;
}

float applyHysteresis(float val) {
  if (!firstReadingReceived) {
    lastGoodValue = val;
    dynamicRangeMin = val - US_TOLERANCE;
    dynamicRangeMax = val + US_TOLERANCE;
    outOfRangeCounter = 0;
    firstReadingReceived = true;
    return val;
  }
  if (val >= dynamicRangeMin && val <= dynamicRangeMax) {
    outOfRangeCounter = 0;
    lastGoodValue = val;
    dynamicRangeMin = val - US_TOLERANCE;
    dynamicRangeMax = val + US_TOLERANCE;
    return val;
  }
  outOfRangeCounter++;
  if (outOfRangeCounter >= US_COUNTER_THRESHOLD) {
    lastGoodValue = val;
    dynamicRangeMin = val - US_TOLERANCE;
    dynamicRangeMax = val + US_TOLERANCE;
    outOfRangeCounter = 0;
    return val;
  }
  return lastGoodValue;
}

float readSinglePulse() {
  digitalWrite(US_TRIG_PIN, LOW);  delayMicroseconds(5);
  digitalWrite(US_TRIG_PIN, HIGH); delayMicroseconds(15);
  digitalWrite(US_TRIG_PIN, LOW);
  long dur = pulseIn(US_ECHO_PIN, HIGH, 60000);
  return dur * 0.0343 / 2.0;
}

// Returns calibrated distance cm or -1.0 on failure
float readUltrasonic() {
  float readings[US_SAMPLE_COUNT];
  int validCount = 0;
  for (int i = 0; i < US_SAMPLE_COUNT; i++) {
    float d = readSinglePulse();
    if (d > US_BLIND_ZONE_CM && d <= US_MAX_RANGE_CM)
      readings[validCount++] = d;
    delay(US_READING_DELAY_MS);
  }
  if (validCount < US_MIN_VALID_SAMPLES) return -1.0;

  // Step 1: median
  sortFloatArray(readings, validCount);
  float median = (validCount % 2 == 1) ?
    readings[validCount/2] :
    (readings[validCount/2-1] + readings[validCount/2]) / 2.0;

  // Step 2: MAD
  float devs[US_SAMPLE_COUNT];
  for (int i = 0; i < validCount; i++) devs[i] = fabs(readings[i] - median);
  sortFloatArray(devs, validCount);
  float mad = (validCount % 2 == 1) ?
    devs[validCount/2] :
    (devs[validCount/2-1] + devs[validCount/2]) / 2.0;

  // Step 3: filter outliers
  float clean[US_SAMPLE_COUNT];
  int cleanCount = 0;
  float thresh = US_MAD_MULTIPLIER * mad;
  if (thresh < 1.0) thresh = 15.0;
  for (int i = 0; i < validCount; i++)
    if (fabs(readings[i] - median) <= thresh) clean[cleanCount++] = readings[i];

  // Step 4: final median from clean data
  if (cleanCount >= (US_MIN_VALID_SAMPLES / 2)) {
    sortFloatArray(clean, cleanCount);
    median = (cleanCount % 2 == 1) ?
      clean[cleanCount/2] :
      (clean[cleanCount/2-1] + clean[cleanCount/2]) / 2.0;
  }

  if (median <= US_BLIND_ZONE_CM || median > US_MAX_RANGE_CM) return -1.0;

  float calibrated = applyCalibration(median);
  float filtered   = applyHysteresis(calibrated);
  return filtered;
}

void distanceToPercent(float distCm) {
  rawDistanceCm = distCm;
  if (distCm > tankHeight) distCm = tankHeight;
  if (distCm < US_BLIND_ZONE_CM) distCm = US_BLIND_ZONE_CM;
  float usable = tankHeight - US_BLIND_ZONE_CM;
  float pct = 0.0;
  if (usable > 0) pct = ((tankHeight - distCm) / usable) * 100.0;
  if (pct < 0)   pct = 0;
  if (pct > 100) pct = 100;
  confirmedPct = (uint8_t)pct;
}

void readUSSensor() {
  if (millis() - lastUSReadMs < US_READ_INTERVAL_MS) return;
  lastUSReadMs = millis();

  float dist = readUltrasonic();
  if (dist >= 0) {
    usFailCount   = 0;
    lastValidUSMs = millis();
    sensorOffline = false;
    sensorError   = false;
    distanceToPercent(dist);
    Serial.printf("[US] %.1fcm → %d%%\n", dist, confirmedPct);
  } else {
    usFailCount++;
    Serial.printf("[US] FAIL %d/%d\n", usFailCount, US_SENSOR_FAIL_THRESHOLD);
    if (usFailCount >= US_SENSOR_FAIL_THRESHOLD) {
      sensorOffline = true;
      confirmedPct  = 0xFF;
      Serial.println("[US] SENSOR OFFLINE");
    }
  }
  // Also mark offline if no valid reading for 60 seconds
  if (!sensorOffline && lastValidUSMs > 0 &&
      (millis() - lastValidUSMs) > 60000UL) {
    sensorOffline = true;
    confirmedPct  = 0xFF;
    Serial.println("[US] SENSOR TIMEOUT - OFFLINE");
  }
}

bool isValidPct(uint8_t pct) {
  return (pct <= 100);  // US: any 0-100 is valid
}

void initSensor() {
  pinMode(US_TRIG_PIN, OUTPUT);
  pinMode(US_ECHO_PIN, INPUT);
  digitalWrite(US_TRIG_PIN, LOW);
  // Load tank height from NVS
  prefs.begin("senseflow", true);
  tankHeight = prefs.getUShort("tankh", US_DEFAULT_TANK_HEIGHT);
  prefs.end();
  if (tankHeight < (US_BLIND_ZONE_CM + 10) || tankHeight > US_MAX_RANGE_CM)
    tankHeight = US_DEFAULT_TANK_HEIGHT;
  Serial.printf("  Sensor  : Ultrasonic  TankH=%dcm\n", tankHeight);
}

uint8_t getSensorBits()  { return 0; }
uint8_t getSensorCount() { return 1; }
uint8_t getSensorType()  { return CAP_SENSOR_US; }

#endif // ULTRASONIC

// ============================================================
//  ADDRESSABLE LED — water level colour
// ============================================================
void updateAddressableLED() {
  if (sensorOffline) {
    // Fast white blink — sensor offline
    bool fb = (millis() / BLINK_INTERVAL_MS) % 2;
    rgbLeds[0] = fb ? CRGB(255,255,255) : CRGB::Black;
  } else {
    int lvl = (confirmedPct == 0xFF) ? 0 : confirmedPct;
    uint8_t r, g;
    if (lvl >= 50) { r = (uint8_t)((100-lvl)*255/50); g = 200; }
    else           { r = 255; g = (uint8_t)(lvl*200/50); }
    rgbLeds[0] = CRGB(r, g, 0);
  }
  FastLED_min<LED_DATA_PIN>.show();
}

// ============================================================
//  PREFERENCES
// ============================================================
void loadPreferences() {
  prefs.begin("senseflow", true);
  myAddress = prefs.getUChar("devid", MY_ADDRESS_DEFAULT);
  prefs.end();
  if (myAddress < 1 || myAddress > 20) myAddress = MY_ADDRESS_DEFAULT;
}

void savePreferences() {
  prefs.begin("senseflow", false);
  prefs.putUChar("devid", myAddress);
#if USE_ULTRASONIC == 1
  prefs.putUShort("tankh", tankHeight);
#endif
  prefs.end();
}

// ============================================================
//  RS485
// ============================================================
uint8_t computeChecksum(uint8_t id, uint8_t cmd, uint8_t len, uint8_t *pay) {
  uint8_t x = id ^ cmd ^ len;
  for (uint8_t i = 0; i < len; i++) x ^= pay[i];
  return x;
}

void rs485Send(uint8_t cmd, uint8_t *payload, uint8_t payLen) {
  delay(RS485_RESPONSE_DELAY_MS);
  uint8_t chk = computeChecksum(myAddress, cmd, payLen, payload);
  rs485.write(SLAVE_HEADER);
  rs485.write((uint8_t)myAddress);
  rs485.write(cmd);
  rs485.write(payLen);
  for (uint8_t i = 0; i < payLen; i++) rs485.write(payload[i]);
  rs485.write(chk);
  rs485.flush();
  delay(RS485_POST_TX_DELAY_MS);  // Let auto-direction module release bus
  rs485ResponseSent++;
}

void rs485SendError(uint8_t errCode) {
  uint8_t p[1] = {errCode};
  rs485Send(CMD_ERROR, p, 1);
}

void rs485ProcessIncoming() {
  // Byte-sync: skip any bytes that aren't the master header
  while (rs485.available() > 0 && rs485.peek() != MASTER_HEADER) {
    rs485.read();  // discard non-header bytes (other slave responses, noise)
  }

  if (rs485.available() < 5) return;

  uint8_t header = rs485.read();
  if (header != MASTER_HEADER) return;  // shouldn't happen after peek, but safe

  // Wait briefly for address byte if not yet available
  unsigned long addrWait = millis();
  while (rs485.available() < 1 && millis() - addrWait < 10);
  if (rs485.available() < 1) return;

  uint8_t deviceId = rs485.read();
  if (deviceId != myAddress) {
    // Not for us — wait for frame to pass, don't flush aggressively
    delay(5);  // Let the rest of the frame pass on the bus
    while (rs485.available()) rs485.read();  // Clear buffer
    rs485MsgIgnored++;
    return;
  }

  unsigned long wait = millis();
  while (rs485.available() < 2 && millis() - wait < 20);
  if (rs485.available() < 2) { while (rs485.available()) rs485.read(); return; }

  uint8_t cmd    = rs485.read();
  uint8_t payLen = rs485.read();
  if (payLen > 8) { while (rs485.available()) rs485.read(); rs485SendError(ERR_BAD_PAYLEN); return; }

  wait = millis();
  while ((uint8_t)rs485.available() < payLen+1 && millis()-wait < 30);
  if ((uint8_t)rs485.available() < payLen+1) { while (rs485.available()) rs485.read(); return; }

  uint8_t payload[8] = {0};
  for (uint8_t i = 0; i < payLen; i++) payload[i] = rs485.read();
  uint8_t rxChk = rs485.read();
  while (rs485.available()) rs485.read();

  if (rxChk != computeChecksum(deviceId, cmd, payLen, payload)) {
    rs485BadChecksum++;
    rs485SendError(ERR_BAD_CHECKSUM);
    return;
  }

  rs485MsgReceived++;

  switch (cmd) {

    case CMD_PING: {
      uint8_t resp[4] = { CAP_CLASS_SENSOR, getSensorType(), getSensorCount(), CAP_FLAG_NONE };
      rs485Send(CMD_PONG, resp, 4);
      break;
    }

    case CMD_GET_STATUS: {
      uint8_t flags = 0;
      if (sensorError)   flags |= FLAG_SENSOR_ERROR;
      if (sensorOffline) flags |= FLAG_SENSOR_OFFLINE;
      uint8_t pct = sensorOffline ? 0xFF : confirmedPct;
      uint8_t resp[4] = { 0, getSensorBits(), pct, flags };
      rs485Send(CMD_STATUS_RESP, resp, 4);
      break;
    }

    // Valve commands not supported — return error
    case CMD_VALVE_OPEN:
    case CMD_VALVE_CLOSE: {
      rs485SendError(ERR_NOT_SUPPORTED);
      break;
    }

    default: {
      rs485SendError(ERR_UNKNOWN_CMD);
      break;
    }
  }
}

// ============================================================
//  RS485 FreeRTOS TASK — runs independently, never blocked by WiFi
// ============================================================
void rs485Task(void *pvParameters) {
  for (;;) {
    if (rs485.available() >= 5) {
      rs485ProcessIncoming();
    }
    vTaskDelay(1);  // 1 tick (~1ms) — fast enough for RS485 at 9600 baud
  }
}

// ============================================================
//  SERIAL
// ============================================================
void handleSerial() {
  while (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == '\n' || cmd == '\r') continue;
    if (cmd == 'S' || cmd == 's') {
      Serial.println("-----------------------------");
      Serial.printf("  Address : %d\n", myAddress);
#if USE_ULTRASONIC == 0
      Serial.printf("  Type    : DIP x%d\n", SENSOR_COUNT);
      for (int i = 0; i < SENSOR_COUNT; i++) {
        Serial.printf("  %3d%%     : %s", LEVEL_PCT[SENSOR_COUNT][i],
          levelActive[i] ? "WET" : "DRY");
        if (levelActive[i] && confirmedPct < LEVEL_PCT[SENSOR_COUNT][i])
          Serial.print(" <-- ERROR");
        Serial.println();
      }
#else
      Serial.printf("  Type    : Ultrasonic  TankH=%dcm\n", tankHeight);
      Serial.printf("  Distance: %.1f cm\n", rawDistanceCm);
      Serial.printf("  Offline : %s\n", sensorOffline ? "YES" : "NO");
      Serial.printf("  Fails   : %d\n", usFailCount);
#endif
      Serial.printf("  Level   : %d%%\n", confirmedPct == 0xFF ? -1 : confirmedPct);
      Serial.printf("  Error   : %s\n", sensorError ? "YES" : "NO");
      Serial.println("  -- RS485 --");
      Serial.printf("  Recv    : %lu\n", rs485MsgReceived);
      Serial.printf("  Ignored : %lu\n", rs485MsgIgnored);
      Serial.printf("  BadChk  : %lu\n", rs485BadChecksum);
      Serial.printf("  Sent    : %lu\n", rs485ResponseSent);
      Serial.println("-----------------------------");
    }
  }
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);

  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  loadPreferences();
  initSensor();

  // Addressable LED
  FASTLED_MIN_SETUP(LED_DATA_PIN, rgbLeds, 1);
  FastLED_min<LED_DATA_PIN>.setBrightness(80);
  rgbLeds[0] = CRGB::Red;
  FastLED_min<LED_DATA_PIN>.show();

  Serial.println("============================================");
  Serial.println("  SenseFlow Water Level Sensor");
  Serial.printf ("  Address : %d\n", myAddress);
  Serial.println("  Version : " FIRMWARE_VERSION);
  Serial.println("  Code    : " FIRMWARE_CODE);
#if USE_ULTRASONIC == 0
  Serial.printf ("  Type    : DIP x%d\n", SENSOR_COUNT);
#else
  Serial.printf ("  Type    : Ultrasonic  TankH=%dcm\n", tankHeight);
#endif
  Serial.println("  S=status  |  Hold GPIO2 3s = config mode");
  Serial.println("============================================");

  // Config button
  pinMode(CONFIG_BTN_PIN, INPUT_PULLUP);

  // Start WiFi briefly to initialize MvsConnect, then turn off
  WiFi.mode(WIFI_AP);
  WiFi.softAP("_init_", AP_PASSWORD);

  // ── mvsConnect UI ─────────────────────────────────────────
  device.setCustomHTML([]() {
    int lvl = (confirmedPct == 0xFF) ? 0 : (int)confirmedPct;

    String barColor;
    if      (lvl >= 75) barColor = "#27ae60";
    else if (lvl >= 50) barColor = "#f39c12";
    else if (lvl >= 25) barColor = "#e67e22";
    else                barColor = "#e74c3c";

    String html = "";

    // Live update JS
    html += "<script>";
    html += "function sfUpdate(){";
    html += "  fetch('/sstatus')";
    html += "  .then(function(r){return r.json();})";
    html += "  .then(function(d){";
    html += "    var lv=document.getElementById('sf-level-val');";
    html += "    var lb=document.getElementById('sf-level-bar');";
    html += "    var lc=document.getElementById('sf-level-color');";
    html += "    var so=document.getElementById('sf-offline');";
    html += "    var se=document.getElementById('sf-sensor-err');";
#if USE_ULTRASONIC == 1
    html += "    var dc=document.getElementById('sf-dist');";
#endif
    html += "    var lvl=d.offline?0:d.level;";
    html += "    var bc=lvl>=75?'#27ae60':lvl>=50?'#f39c12':lvl>=25?'#e67e22':'#e74c3c';";
    html += "    if(lv) lv.textContent=d.offline?'--':d.level+'%';";
    html += "    if(lb) lb.style.width=lvl+'%';";
    html += "    if(lb) lb.style.background=bc;";
    html += "    if(so) so.style.display=d.offline?'block':'none';";
    html += "    if(se) se.style.display=d.sensorErr?'block':'none';";
#if USE_ULTRASONIC == 1
    html += "    if(dc) dc.textContent=d.offline?'--':d.distCm.toFixed(1)+'cm';";
#endif
#if USE_ULTRASONIC == 0
    html += "    if(d.sensors){for(var i=0;i<d.sensors.length;i++){";
    html += "      var dot=document.getElementById('sf-d'+i);";
    html += "      if(dot) dot.style.background=d.sensors[i]?'#27ae60':'#ddd';";
    html += "    }}";
#endif
    html += "  }).catch(function(){});";
    html += "}";
    html += "setInterval(sfUpdate,3000); sfUpdate();";
    html += "</script>";

    html += "<div style='font-family:sans-serif;max-width:340px;margin:0 auto;'>";

    // Water level card
    html += "<div style='background:#fff;border-radius:12px;padding:20px;"
            "margin-bottom:12px;box-shadow:0 2px 8px rgba(0,0,0,0.1);text-align:center;'>";
    html += "<div style='font-size:12px;color:#888;margin-bottom:4px;'>WATER LEVEL &bull; ID: ";
    html += String(myAddress);
#if USE_ULTRASONIC == 0
    html += " &bull; DIP x" + String(SENSOR_COUNT);
#else
    html += " &bull; Ultrasonic";
#endif
    html += "</div>";

    // Offline warning
    html += "<div id='sf-offline' style='display:" + String(sensorOffline?"block":"none") + ";"
            "padding:6px 10px;background:#fdf0f0;border-radius:8px;"
            "border-left:3px solid #e74c3c;font-size:12px;color:#e74c3c;"
            "font-weight:bold;margin-bottom:8px;'>&#9888; SENSOR OFFLINE</div>";

    // Big level display
    html += "<div id='sf-level-color' style='font-size:36px;font-weight:bold;color:" + barColor + ";'>";
    html += "<span id='sf-level-val'>";
    html += sensorOffline ? "--" : String(lvl) + "%";
    html += "</span></div>";

#if USE_ULTRASONIC == 1
    html += "<div style='font-size:12px;color:#888;margin-top:4px;'>"
            "Distance: <span id='sf-dist'>";
    html += sensorOffline ? "--" : String(rawDistanceCm, 1) + "cm";
    html += "</span> &bull; Tank: " + String(tankHeight) + "cm</div>";
#endif

    // Progress bar
    html += "<div style='background:#ecf0f1;border-radius:8px;height:16px;"
            "margin:12px 0 8px;overflow:hidden;'>";
    html += "<div id='sf-level-bar' style='background:" + barColor + ";width:" + String(lvl) + "%;"
            "height:16px;border-radius:8px;'></div></div>";

#if USE_ULTRASONIC == 0
    // Sensor dots
    html += "<div style='display:flex;justify-content:space-between;font-size:11px;color:#aaa;'>";
    for (int i = 0; i < SENSOR_COUNT; i++)
      html += "<span>" + String(LEVEL_PCT[SENSOR_COUNT][i]) + "%</span>";
    html += "</div>";
    html += "<div style='display:flex;justify-content:space-between;margin-top:4px;'>";
    for (int i = 0; i < SENSOR_COUNT; i++) {
      html += "<span id='sf-d" + String(i) + "' style='width:18px;height:18px;"
              "border-radius:50%;display:inline-block;background:";
      html += (levelActive[i] ? "#27ae60" : "#ddd");
      html += ";'></span>";
    }
    html += "</div>";
#endif

    // Sensor error
    html += "<div id='sf-sensor-err' style='display:" + String(sensorError?"block":"none") + ";"
            "margin-top:8px;padding:6px 10px;background:#fff3e0;"
            "border-radius:8px;border-left:3px solid #e67e22;font-size:12px;'>";
    html += "<span style='color:#e67e22;font-weight:bold;'>&#9888; SENSOR ERROR</span></div>";

    html += "</div>"; // level card

#if USE_ULTRASONIC == 1
    // Tank height settings card
    html += "<div style='background:#fff;border-radius:12px;padding:16px;"
            "margin-top:12px;box-shadow:0 2px 8px rgba(0,0,0,0.1);'>";
    html += "<div style='font-size:12px;color:#888;margin-bottom:10px;font-weight:bold;'>TANK SETTINGS</div>";
    html += "<form method='POST' action='/sset'>";
    html += "<div style='font-size:11px;color:#888;margin-bottom:4px;'>Tank Height (cm)</div>";
    html += "<input name='tankh' type='number' min='31' max='450' value='" + String(tankHeight) + "'"
            " style='width:100%;padding:8px;border-radius:8px;border:1px solid #ddd;"
            "font-size:14px;margin-bottom:8px;'>";
    html += "<div style='font-size:10px;color:#888;margin-bottom:8px;'>"
            "Measure from sensor face to tank bottom (31-450 cm)</div>";
    html += "<button type='submit' style='width:100%;padding:8px;border-radius:8px;"
            "border:none;background:#2980b9;color:#fff;font-size:13px;cursor:pointer;"
            "font-weight:bold;'>Save Tank Height</button>";
    html += "</form></div>";
#endif

    // Device settings card
    html += "<div style='background:#fff;border-radius:12px;padding:16px;"
            "margin-top:12px;box-shadow:0 2px 8px rgba(0,0,0,0.1);'>";
    html += "<div style='font-size:12px;color:#888;margin-bottom:10px;font-weight:bold;'>DEVICE SETTINGS</div>";
    html += "<form method='POST' action='/sset'>";
    html += "<div style='font-size:11px;color:#888;margin-bottom:4px;'>Device ID</div>";
    html += "<select name='devid' style='width:100%;padding:6px;border-radius:8px;"
            "border:1px solid #ddd;font-size:13px;margin-bottom:8px;'>";
    for (int i = 1; i <= 20; i++) {
      html += "<option value='" + String(i) + "'";
      if (i == myAddress) html += " selected";
      html += ">ID " + String(i) + (i == myAddress ? " (current)" : "") + "</option>";
    }
    html += "</select>";
    html += "<div style='font-size:10px;color:#e67e22;margin-bottom:8px;'>"
            "&#9888; Device will reboot after saving.</div>";
    html += "<button type='submit' style='width:100%;padding:8px;border-radius:8px;"
            "border:none;background:#e74c3c;color:#fff;font-size:13px;"
            "cursor:pointer;font-weight:bold;'>Save &amp; Reboot</button>";
    html += "</form></div>";

    // Footer
    html += "<div style='text-align:center;font-size:10px;color:#bbb;margin-top:10px;'>";
    html += FIRMWARE_CODE " v" FIRMWARE_VERSION " &bull; live 3s";
    html += "</div></div>";
    return html;
  });

  device.begin();  // Start web server (no WiFi yet — unreachable until config mode)

  // /sstatus — JSON for live DOM update
  device.addEndpoint("/sstatus", [&]() {
    WebServer* server = device.getServer();
    String json = "{";
    json += "\"level\":" + String(confirmedPct == 0xFF ? 0 : confirmedPct) + ",";
    json += "\"offline\":" + String(sensorOffline ? "true" : "false") + ",";
    json += "\"sensorErr\":" + String(sensorError ? "true" : "false") + ",";
#if USE_ULTRASONIC == 1
    json += "\"distCm\":" + String(rawDistanceCm, 1) + ",";
    json += "\"tankH\":" + String(tankHeight) + ",";
#endif
#if USE_ULTRASONIC == 0
    json += "\"sensors\":[";
    for (int i = 0; i < SENSOR_COUNT; i++) {
      json += levelActive[i] ? "true" : "false";
      if (i < SENSOR_COUNT-1) json += ",";
    }
    json += "],\"sensorCount\":" + String(SENSOR_COUNT) + ",";
#endif
    json += "\"addr\":" + String(myAddress);
    json += "}";
    server->send(200, "application/json", json);
  });

  // /sset — UI form handler
  device.addEndpoint("/sset", [&]() {
    WebServer* server = device.getServer();

#if USE_ULTRASONIC == 1
    if (server->hasArg("tankh")) {
      int val = server->arg("tankh").toInt();
      if (val >= (US_BLIND_ZONE_CM + 10) && val <= US_MAX_RANGE_CM) {
        tankHeight = (uint16_t)val;
        pendingSave = true;
        // Reset hysteresis on tank height change
        firstReadingReceived = false;
        Serial.printf("[UI] tankHeight = %d cm\n", tankHeight);
      }
    }
#endif

    if (server->hasArg("devid")) {
      int val = server->arg("devid").toInt();
      if (val >= 1 && val <= 20 && val != (int)myAddress) {
        pendingNewAddress = (uint8_t)val;
        pendingReboot     = true;
        String newAP = String(DEVICE_NAME) + "-" + String(pendingNewAddress) + AP_SUFFIX;
        String pg = "<!DOCTYPE html><html><head>"
                    "<meta charset='utf-8'>"
                    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
                    "<title>Rebooting</title>"
                    "<style>body{font-family:sans-serif;background:#1a252f;color:#fff;"
                    "text-align:center;padding-top:60px;}</style></head><body>"
                    "<h2>&#x1F504; Rebooting</h2>"
                    "<p>New ID: <b>" + String(pendingNewAddress) + "</b></p>"
                    "<p>Reconnect to: <b>" + newAP + "</b></p>"
                    "<p style='color:#7f8c8d;font-size:12px;'>Password: " AP_PASSWORD "</p>"
                    "</body></html>";
        server->send(200, "text/html", pg);
        return;
      }
    }

    server->send(200, "text/html",
      "<html><head><meta http-equiv='refresh' content='1;url=/'></head>"
      "<body style='background:#1a252f;color:#fff;font-family:sans-serif;"
      "text-align:center;padding-top:40px;'>"
      "<p>Saved. Returning...</p></body></html>");
  });

  // Turn WiFi off — RS485 only until config button pressed
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  Serial.println("WiFi OFF — hold GPIO2 3s for config mode");
  Serial.println("============================================");
}

// ============================================================
//  CONFIG MODE — start/stop WiFi + MvsConnect
// ============================================================
void startConfigMode() {
  if (configMode) return;
  configMode = true;
  configStartMs = millis();

  Serial.println("\n[CONFIG] Entering config mode (60s)...");

  WiFi.mode(WIFI_AP_STA);
  String apName = String(DEVICE_NAME) + "-" + String(myAddress) + AP_SUFFIX;
  WiFi.softAP(apName.c_str(), AP_PASSWORD);
  Serial.println("[CONFIG] AP: " + apName);

  if (!configWiFiStarted) {
    mvsota.begin(DEVICE_NAME, FIRMWARE_VERSION, FIRMWARE_CODE);
    configWiFiStarted = true;
  }

  Serial.println("[CONFIG] Connect to AP, open http://" + WiFi.softAPIP().toString() +
                 ":" + String(device.getPort()));
}

void stopConfigMode() {
  if (!configMode) return;
  configMode = false;
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  Serial.println("[CONFIG] Config mode ended — WiFi OFF, RS485 only");
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  // RS485 — always first, every loop cycle
  if (rs485.available() >= 5) rs485ProcessIncoming();

  // Config button — hold 3 seconds to enter config mode
  bool btnPressed = (digitalRead(CONFIG_BTN_PIN) == LOW);
  if (btnPressed && !configBtnHeld) {
    configBtnHeld = true;
    configBtnStart = millis();
  } else if (!btnPressed) {
    configBtnHeld = false;
  }
  if (configBtnHeld && !configMode && (millis() - configBtnStart >= CONFIG_HOLD_MS)) {
    startConfigMode();
    configBtnHeld = false;
  }

  // Config mode — run WiFi/MvsConnect, auto-stop after timeout
  if (configMode) {
    device.handle();
    if (!mvsota.isUpdating()) mvsota.handle();
    if (millis() - configStartMs >= CONFIG_TIMEOUT_MS) {
      stopConfigMode();
    }
  }

  // Deferred NVS save
  if (pendingSave && !pendingReboot) {
    pendingSave = false;
    savePreferences();
    Serial.println("[PREFS] saved");
  }

  // Deferred reboot
  if (pendingReboot) {
    myAddress = pendingNewAddress;
    savePreferences();
    Serial.printf("[PREFS] ID saved, rebooting as %d\n", myAddress);
    delay(500);
    ESP.restart();
  }

  handleSerial();

#if USE_ULTRASONIC == 0
  readDIPSensors();
  validateDIPSensors();
#else
  readUSSensor();
#endif

  updateAddressableLED();
}
