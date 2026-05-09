// ============================================================
//  SenseFlow Unified RS485 Slave
//  Version  : 1.0.0
//  Code     : SF-RS485-SLAVE-2026-01
//
//  Runtime-configurable universal slave:
//    - Valve: none / 230V AC / 24V DC
//    - Sensor: none / DIP (1-6) / Ultrasonic HC-SR04
//    - All config stored in NVS, changeable via MvsConnect UI
//      or Serial commands
//
//  Config via Serial:
//    id <1-50>         Set device ID
//    sensor dip <1-6>  Set DIP sensor with count
//    sensor us         Set ultrasonic sensor
//    sensor off        Disable sensor
//    valve 230         Set 230V valve
//    valve 24          Set 24V valve
//    valve off         Disable valve
//    tankh <31-450>    Set tank height cm (ultrasonic)
//    type              Show current config
//    status            Show full device status
//    open / close      Manual valve command
//    reset             Reset fault state
//    reboot            Restart device
//
//  GPIO Map:
//    4  = RELAY_FORWARD       (valve)
//    5  = RELAY_REVERSE       (valve)
//    13 = LED_CLOSE (Red)     (valve)
//    15 = Addressable LED WS2812B
//    16 = RS485 RX (UART2)
//    17 = RS485 TX (UART2)
//    18 = FB_FORWARD open LS  (valve)
//    19 = FB_REVERSE close LS (valve)
//    21 = BTN_FORWARD         (valve)
//    22 = BTN_REVERSE         (valve)
//    23 = LED_OPEN (Green)    (valve)
//    25 = US_TRIG             (ultrasonic)
//    32 = DIP sensor 1
//    33 = DIP sensor 2
//    14 = DIP sensor 3
//    27 = DIP sensor 4
//    34 = DIP sensor 5 / US_ECHO
//    35 = DIP sensor 6
//
//  RS485 Protocol:
//    Master->Slave: [0xAA][ID][CMD][LEN][PAYLOAD...][XOR]
//    Slave->Master: [0xBB][ID][CMD][LEN][PAYLOAD...][XOR]
//    XOR = id ^ cmd ^ len ^ payload[0..n]
//
//  Partition: Minimal SPIFFS
// ============================================================

#include <nvs_flash.h>
#include <WiFi.h>
#include <Preferences.h>
#include <MvsConnect.h>
#include <mvsota_esp32.h>
#include <FastLED_min.h>

// ── Identity ─────────────────────────────────────────────────
#define DEVICE_NAME       "SenseFlow-Slave"
#define FIRMWARE_VERSION  "1.0.0"
#define FIRMWARE_CODE     "SF-RS485-SLAVE-2026-01"
#define AP_PASSWORD       "mvstech9867"

// ── GPIO — Valve ─────────────────────────────────────────────
#define BTN_FORWARD    21
#define BTN_REVERSE    22
#define RELAY_FORWARD   4
#define RELAY_REVERSE   5
#define FB_FORWARD     18    // Limit switch OPEN
#define FB_REVERSE     19    // Limit switch CLOSE
#define LED_OPEN       23    // Green LED
#define LED_CLOSE      13    // Red LED

// ── GPIO — DIP sensors ──────────────────────────────────────
const uint8_t DIP_PINS[6] = {32, 33, 14, 27, 34, 35};

// ── GPIO — Ultrasonic ────────────────────────────────────────
#define US_TRIG_PIN    25
#define US_ECHO_PIN    34

// ── GPIO — Addressable LED ───────────────────────────────────
#define LED_DATA_PIN   15

// ── RS485 ────────────────────────────────────────────────────
#define RS485_RX_PIN   16
#define RS485_TX_PIN   17
#define RS485_BAUD     9600

// ── Timing ───────────────────────────────────────────────────
#define BLINK_INTERVAL_MS       500UL
#define BLINK_INTERVAL_SLOW_MS  1500UL
#define DEBOUNCE_MS             1000UL
#define DEBOUNCE_BTN_MS         50UL
#define DIP_DEBOUNCE_MS         2000UL
#define BOTH_BTN_HOLD_MS        3000UL
#define FAULT_TIMEOUT_MS        (3UL * 60UL * 1000UL)
#define FAULT_RETRY_INTERVAL_MS (5UL * 60UL * 1000UL)
#define RS485_RESPONSE_DELAY_MS 2

// ── Ultrasonic config ────────────────────────────────────────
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

// ── Protocol constants ───────────────────────────────────────
#define MASTER_HEADER  0xAA
#define SLAVE_HEADER   0xBB

#define CMD_PING          0x01
#define CMD_PONG          0x02
#define CMD_GET_STATUS    0x10
#define CMD_STATUS_RESP   0x11
#define CMD_VALVE_OPEN    0x20
#define CMD_VALVE_CLOSE   0x21
#define CMD_ACK           0x30
#define CMD_SET_MIN_LEVEL 0x40
#define CMD_SET_MAX_LEVEL 0x41
#define CMD_SET_AUTO_MODE 0x42
#define CMD_GET_CONFIG    0x43
#define CMD_CONFIG_RESP   0x44
#define CMD_ERROR         0xFF

#define ACK_EXECUTED    0x00
#define ACK_ALREADY     0x01
#define ACK_FAULT       0x02
#define ACK_LS_ERROR    0x03
#define ACK_RECOVERY    0x04

#define ERR_BAD_CHECKSUM  0x01
#define ERR_UNKNOWN_CMD   0x02
#define ERR_BAD_PAYLEN    0x03
#define ERR_INVALID_VAL   0x04
#define ERR_NOT_SUPPORTED 0x05

// ── Device classes ───────────────────────────────────────────
#define CLS_VALVE   0x01
#define CLS_SENSOR  0x02

// ── Sensor types ─────────────────────────────────────────────
#define SNSR_NONE   0x00
#define SNSR_DIP    0x01
#define SNSR_US     0x02

// ── Feature flags ────────────────────────────────────────────
#define CAP_FLAG_NONE       0x00
#define CAP_FLAG_HAS_VALVE  0x01
#define CAP_FLAG_HAS_RELAY  0x02
#define CAP_FLAG_HAS_FAULT  0x04

// ── DIP percent table ────────────────────────────────────────
const uint8_t DIP_PCT_1[] = {100};
const uint8_t DIP_PCT_2[] = {50, 100};
const uint8_t DIP_PCT_3[] = {33, 67, 100};
const uint8_t DIP_PCT_4[] = {25, 50, 75, 100};
const uint8_t DIP_PCT_5[] = {20, 40, 60, 80, 100};
const uint8_t DIP_PCT_6[] = {17, 33, 50, 67, 83, 100};
const uint8_t* DIP_PCT_TABLE[] = {
  NULL, DIP_PCT_1, DIP_PCT_2, DIP_PCT_3, DIP_PCT_4, DIP_PCT_5, DIP_PCT_6
};

// ══════════════════════════════════════════════════════════════
//  RUNTIME CONFIG (stored in NVS)
// ══════════════════════════════════════════════════════════════
uint8_t  cfgDeviceId    = 1;     // 1-50
uint8_t  cfgSensorType  = SNSR_NONE;  // 0=none, 1=DIP, 2=US
uint8_t  cfgSensorCount = 0;     // 0-6 for DIP, 1 for US
bool     cfgHasValve    = false;
uint16_t cfgValveType   = 230;   // 230 or 24
uint16_t cfgTankHeight  = US_DEFAULT_TANK_HEIGHT;

// Auto mode config
bool     autoMode    = false;
uint8_t  minPercent  = 25;
uint8_t  maxPercent  = 75;

// ══════════════════════════════════════════════════════════════
//  GLOBALS
// ══════════════════════════════════════════════════════════════
Preferences prefs;
MvsConnect  device(DEVICE_NAME, FIRMWARE_VERSION);
MvsOTA      mvsota;
HardwareSerial rs485(2);

// ── Valve state ──────────────────────────────────────────────
enum ValveState {
  STATE_RECOVERY,   // 0
  STATE_OPENING,    // 1
  STATE_OPEN,       // 2
  STATE_CLOSING,    // 3
  STATE_CLOSED,     // 4
  STATE_FAULT,      // 5
  STATE_LS_ERROR    // 6
};

ValveState valveState = STATE_CLOSED;

bool currentRelayFwd = false;
bool currentRelayRev = false;

// Fault timer
unsigned long faultTimerStart  = 0;
bool          faultTimerActive = false;

// Fault retry
unsigned long faultRetryTimerStart   = 0;
bool          faultRetrying          = false;
unsigned long faultRetryAttemptStart = 0;
int           faultRetryCount        = 0;
char          faultDirection         = 'O';

// Both-button hold
unsigned long bothBtnHoldStart = 0;
bool          bothBtnHolding   = false;

// ── Debounce ─────────────────────────────────────────────────
struct Debounce {
  bool          lastRaw;
  bool          stableValue;
  unsigned long stableStart;
};

Debounce dbOpen   = {false, false, 0};
Debounce dbClose  = {false, false, 0};
Debounce dbBtnFwd = {true, true, 0};
Debounce dbBtnRev = {true, true, 0};
Debounce dbLevel[6] = {{false,false,0},{false,false,0},{false,false,0},
                        {false,false,0},{false,false,0},{false,false,0}};
bool lastBtnFwd = true;
bool lastBtnRev = true;

// ── Sensor state ─────────────────────────────────────────────
bool     levelActive[6] = {false};
bool     sensorError    = false;
bool     sensorOffline  = false;
uint8_t  sensorBits     = 0;
uint8_t  confirmedPct   = 0;
float    rawDistanceCm  = 0.0;    // US only

// ── Ultrasonic state ─────────────────────────────────────────
int      usFailCount        = 0;
unsigned long lastUSReadMs  = 0;
unsigned long lastValidUSMs = 0;
bool     firstReadingReceived = false;
float    lastGoodValue        = 0.0;
float    dynamicRangeMin      = 0.0;
float    dynamicRangeMax      = 0.0;
int      outOfRangeCounter    = 0;

// ── Addressable LED ──────────────────────────────────────────
CRGB rgbLeds[1];

// ── RS485 stats ──────────────────────────────────────────────
unsigned long rs485MsgReceived  = 0;
unsigned long rs485MsgIgnored   = 0;
unsigned long rs485BadChecksum  = 0;
unsigned long rs485ResponseSent = 0;

// ── Deferred actions ─────────────────────────────────────────
volatile bool    pendingSave   = false;
volatile bool    pendingReboot = false;

// ══════════════════════════════════════════════════════════════
//  DEBOUNCE
// ══════════════════════════════════════════════════════════════
bool updateDebounce(Debounce &db, bool rawReading, unsigned long debounceMs) {
  if (rawReading != db.lastRaw) {
    db.lastRaw     = rawReading;
    db.stableStart = millis();
  } else {
    if ((millis() - db.stableStart) >= debounceMs)
      db.stableValue = rawReading;
  }
  return db.stableValue;
}

// ══════════════════════════════════════════════════════════════
//  NVS — LOAD / SAVE CONFIG
// ══════════════════════════════════════════════════════════════
void loadConfig() {
  prefs.begin("sfSlave", true);
  cfgDeviceId    = prefs.getUChar("devid",   1);
  cfgSensorType  = prefs.getUChar("snstype", SNSR_NONE);
  cfgSensorCount = prefs.getUChar("snscnt",  0);
  cfgHasValve    = prefs.getBool("hasvalve",  false);
  cfgValveType   = prefs.getUShort("valvtype", 230);
  cfgTankHeight  = prefs.getUShort("tankh",   US_DEFAULT_TANK_HEIGHT);
  autoMode       = prefs.getBool("automode",  false);
  minPercent     = prefs.getUChar("minpct",   25);
  maxPercent     = prefs.getUChar("maxpct",   75);
  prefs.end();

  // Sanity checks
  if (cfgDeviceId < 1 || cfgDeviceId > 50) cfgDeviceId = 1;
  if (cfgSensorType > SNSR_US) cfgSensorType = SNSR_NONE;
  if (cfgSensorType == SNSR_DIP) {
    if (cfgSensorCount < 1 || cfgSensorCount > 6) cfgSensorCount = 4;
  } else if (cfgSensorType == SNSR_US) {
    cfgSensorCount = 1;
  } else {
    cfgSensorCount = 0;
  }
  if (cfgValveType != 24 && cfgValveType != 230) cfgValveType = 230;
  if (cfgTankHeight < (US_BLIND_ZONE_CM + 10) || cfgTankHeight > US_MAX_RANGE_CM)
    cfgTankHeight = US_DEFAULT_TANK_HEIGHT;
  if (minPercent >= maxPercent) { minPercent = 25; maxPercent = 75; }
}

void saveConfig() {
  prefs.begin("sfSlave", false);
  prefs.putUChar("devid",    cfgDeviceId);
  prefs.putUChar("snstype",  cfgSensorType);
  prefs.putUChar("snscnt",   cfgSensorCount);
  prefs.putBool("hasvalve",  cfgHasValve);
  prefs.putUShort("valvtype", cfgValveType);
  prefs.putUShort("tankh",   cfgTankHeight);
  prefs.putBool("automode",  autoMode);
  prefs.putUChar("minpct",   minPercent);
  prefs.putUChar("maxpct",   maxPercent);
  prefs.end();
  Serial.println("[NVS] Config saved");
}

// ══════════════════════════════════════════════════════════════
//  RELAY CONTROL (with safety interlock)
// ══════════════════════════════════════════════════════════════
void setRelays(bool fwd, bool rev) {
  if (!cfgHasValve) return;
  if (fwd && rev) {
    if (currentRelayFwd || currentRelayRev) {
      digitalWrite(RELAY_FORWARD, LOW);
      digitalWrite(RELAY_REVERSE, LOW);
      currentRelayFwd = false;
      currentRelayRev = false;
      Serial.println("[ERROR] Both relays requested - blocking");
    }
    return;
  }
  if (fwd != currentRelayFwd || rev != currentRelayRev) {
    if ((fwd && currentRelayRev) || (rev && currentRelayFwd)) {
      digitalWrite(RELAY_FORWARD, LOW);
      digitalWrite(RELAY_REVERSE, LOW);
      currentRelayFwd = false;
      currentRelayRev = false;
      delay(100);
    }
    digitalWrite(RELAY_FORWARD, fwd ? HIGH : LOW);
    digitalWrite(RELAY_REVERSE, rev ? HIGH : LOW);
    currentRelayFwd = fwd;
    currentRelayRev = rev;
  }
}

// ══════════════════════════════════════════════════════════════
//  VALVE COMMAND
// ══════════════════════════════════════════════════════════════
String stateName(ValveState s) {
  switch (s) {
    case STATE_RECOVERY: return "RECOVERY";
    case STATE_OPENING:  return "OPENING";
    case STATE_OPEN:     return "OPEN";
    case STATE_CLOSING:  return "CLOSING";
    case STATE_CLOSED:   return "CLOSED";
    case STATE_FAULT:    return "FAULT";
    case STATE_LS_ERROR: return "LS_ERROR";
    default:             return "UNKNOWN";
  }
}

uint8_t executeValveCommand(char cmd) {
  if (!cfgHasValve) return ERR_NOT_SUPPORTED;

  if (cmd == 'O' || cmd == 'o') {
    if      (valveState == STATE_FAULT)    return ACK_FAULT;
    else if (valveState == STATE_LS_ERROR) return ACK_LS_ERROR;
    else if (valveState == STATE_RECOVERY) return ACK_RECOVERY;
    else if (valveState == STATE_OPEN || valveState == STATE_OPENING)
                                           return ACK_ALREADY;
    else {
      if (cfgValveType == 24) {
        setRelays(true, false);
        delay(100);
        if (digitalRead(FB_FORWARD)) {
          setRelays(false, false);
          valveState = STATE_OPEN;
          return ACK_ALREADY;
        }
      }
      valveState = STATE_OPENING;
      setRelays(true, false);
      faultTimerActive = false;
      faultTimerStart = 0;
      return ACK_EXECUTED;
    }
  }
  if (cmd == 'C' || cmd == 'c') {
    if      (valveState == STATE_FAULT)    return ACK_FAULT;
    else if (valveState == STATE_LS_ERROR) return ACK_LS_ERROR;
    else if (valveState == STATE_RECOVERY) return ACK_RECOVERY;
    else if (valveState == STATE_CLOSED || valveState == STATE_CLOSING)
                                           return ACK_ALREADY;
    else {
      if (cfgValveType == 24) {
        setRelays(false, true);
        delay(100);
        if (digitalRead(FB_REVERSE)) {
          setRelays(false, false);
          valveState = STATE_CLOSED;
          return ACK_ALREADY;
        }
      }
      valveState = STATE_CLOSING;
      setRelays(false, true);
      faultTimerActive = false;
      faultTimerStart = 0;
      return ACK_EXECUTED;
    }
  }
  return ACK_EXECUTED;
}

// ══════════════════════════════════════════════════════════════
//  FAULT HANDLING
// ══════════════════════════════════════════════════════════════
void updateFaultTimer(bool openLS, bool closeLS) {
  if (openLS || closeLS) {
    faultTimerActive = false;
    faultTimerStart  = 0;
  } else {
    if (!faultTimerActive) {
      faultTimerStart  = millis();
      faultTimerActive = true;
    }
  }
}

bool faultTimerExpired() {
  return faultTimerActive &&
         ((millis() - faultTimerStart) >= FAULT_TIMEOUT_MS);
}

void handleFaultState(bool openLS, bool closeLS) {
  if (faultDirection == 'O' && openLS) {
    Serial.println("[FAULT] Open LS confirmed - STATE_OPEN");
    setRelays(false, false);
    faultRetrying = false; faultRetryCount = 0; faultTimerActive = false;
    valveState = STATE_OPEN;
    return;
  }
  if (faultDirection == 'C' && closeLS) {
    Serial.println("[FAULT] Close LS confirmed - STATE_CLOSED");
    setRelays(false, false);
    faultRetrying = false; faultRetryCount = 0; faultTimerActive = false;
    valveState = STATE_CLOSED;
    return;
  }
  if (!faultRetrying) {
    if ((millis() - faultRetryTimerStart) >= FAULT_RETRY_INTERVAL_MS) {
      faultRetryCount++;
      faultRetrying = true;
      faultRetryAttemptStart = millis();
      faultTimerActive = false;
      faultTimerStart  = 0;
      Serial.printf("[FAULT] Retry #%d direction=%c\n", faultRetryCount, faultDirection);
      if (faultDirection == 'C') setRelays(false, true);
      else setRelays(true, false);
    }
  } else {
    if (faultDirection == 'C') setRelays(false, true);
    else setRelays(true, false);
    if ((millis() - faultRetryAttemptStart) >= FAULT_TIMEOUT_MS) {
      Serial.printf("[FAULT] Retry #%d failed\n", faultRetryCount);
      setRelays(false, false);
      faultRetrying        = false;
      faultRetryTimerStart = millis();
    }
  }
}

// ══════════════════════════════════════════════════════════════
//  DIP SENSOR LOGIC
// ══════════════════════════════════════════════════════════════
int countConsecutive(uint8_t bits, int count) {
  int consecutive = 0;
  for (int i = 0; i < count; i++) {
    if (bits & (1 << i)) consecutive++;
    else break;
  }
  return consecutive;
}

bool checkSensorError(uint8_t bits, int count) {
  int totalOn = 0;
  for (int i = 0; i < count; i++) {
    if (bits & (1 << i)) totalOn++;
  }
  return (totalOn != countConsecutive(bits, count));
}

uint8_t bitsToPercent(uint8_t bits, int count) {
  int consecutive = countConsecutive(bits, count);
  if (consecutive == 0) return 0;
  if (count >= 1 && count <= 6) return DIP_PCT_TABLE[count][consecutive - 1];
  return 0;
}

void readDIPSensors() {
  if (cfgSensorType != SNSR_DIP) return;
  for (int i = 0; i < cfgSensorCount; i++) {
    levelActive[i] = updateDebounce(dbLevel[i], digitalRead(DIP_PINS[i]), DIP_DEBOUNCE_MS);
  }
}

void validateDIPSensors() {
  if (cfgSensorType != SNSR_DIP) return;
  sensorBits = 0;
  for (int i = 0; i < cfgSensorCount; i++) {
    if (levelActive[i]) sensorBits |= (1 << i);
  }
  sensorError = checkSensorError(sensorBits, cfgSensorCount);
  confirmedPct = bitsToPercent(sensorBits, cfgSensorCount);
  sensorOffline = false;
}

bool isValidPercent(uint8_t pct) {
  if (cfgSensorType == SNSR_DIP) {
    if (pct == 0) return true;
    for (int i = 0; i < cfgSensorCount; i++) {
      if (DIP_PCT_TABLE[cfgSensorCount][i] == pct) return true;
    }
    return false;
  }
  return (pct <= 100);
}

// ══════════════════════════════════════════════════════════════
//  ULTRASONIC SENSOR LOGIC
// ══════════════════════════════════════════════════════════════
void sortFloatArray(float arr[], int n) {
  for (int i = 0; i < n - 1; i++)
    for (int j = 0; j < n - i - 1; j++)
      if (arr[j] > arr[j+1]) { float t = arr[j]; arr[j] = arr[j+1]; arr[j+1] = t; }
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

  sortFloatArray(readings, validCount);
  float median = (validCount % 2 == 1) ?
    readings[validCount/2] :
    (readings[validCount/2-1] + readings[validCount/2]) / 2.0;

  float devs[US_SAMPLE_COUNT];
  for (int i = 0; i < validCount; i++) devs[i] = fabs(readings[i] - median);
  sortFloatArray(devs, validCount);
  float mad = (validCount % 2 == 1) ?
    devs[validCount/2] :
    (devs[validCount/2-1] + devs[validCount/2]) / 2.0;

  float clean[US_SAMPLE_COUNT];
  int cleanCount = 0;
  float thresh = US_MAD_MULTIPLIER * mad;
  if (thresh < 1.0) thresh = 15.0;
  for (int i = 0; i < validCount; i++)
    if (fabs(readings[i] - median) <= thresh) clean[cleanCount++] = readings[i];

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
  float h = cfgTankHeight;
  if (distCm > h) distCm = h;
  if (distCm < US_BLIND_ZONE_CM) distCm = US_BLIND_ZONE_CM;
  float usable = h - US_BLIND_ZONE_CM;
  float pct = 0.0;
  if (usable > 0) pct = ((h - distCm) / usable) * 100.0;
  if (pct < 0)   pct = 0;
  if (pct > 100) pct = 100;
  confirmedPct = (uint8_t)pct;
}

void readUSSensor() {
  if (cfgSensorType != SNSR_US) return;
  if (millis() - lastUSReadMs < US_READ_INTERVAL_MS) return;
  lastUSReadMs = millis();

  float dist = readUltrasonic();
  if (dist >= 0) {
    usFailCount   = 0;
    lastValidUSMs = millis();
    sensorOffline = false;
    sensorError   = false;
    distanceToPercent(dist);
    Serial.printf("[US] %.1fcm -> %d%%\n", dist, confirmedPct);
  } else {
    usFailCount++;
    Serial.printf("[US] FAIL %d/%d\n", usFailCount, US_SENSOR_FAIL_THRESHOLD);
    if (usFailCount >= US_SENSOR_FAIL_THRESHOLD) {
      sensorOffline = true;
      confirmedPct  = 0xFF;
      Serial.println("[US] SENSOR OFFLINE");
    }
  }
  if (!sensorOffline && lastValidUSMs > 0 &&
      (millis() - lastValidUSMs) > 60000UL) {
    sensorOffline = true;
    confirmedPct  = 0xFF;
    Serial.println("[US] SENSOR TIMEOUT - OFFLINE");
  }
}

// ══════════════════════════════════════════════════════════════
//  AUTO MODE EVALUATOR
// ══════════════════════════════════════════════════════════════
void evaluateAutoMode() {
  if (!cfgHasValve || !autoMode) return;
  if (cfgSensorType == SNSR_NONE) return;
  if (sensorError || sensorOffline) return;
  if (valveState != STATE_OPEN && valveState != STATE_CLOSED) return;

  if (valveState == STATE_CLOSED && confirmedPct <= minPercent) {
    Serial.printf("[AUTO] %d%% <= min %d%% - opening\n", confirmedPct, minPercent);
    executeValveCommand('O');
  }
  else if (valveState == STATE_OPEN && confirmedPct >= maxPercent) {
    Serial.printf("[AUTO] %d%% >= max %d%% - closing\n", confirmedPct, maxPercent);
    executeValveCommand('C');
  }
}

// ══════════════════════════════════════════════════════════════
//  VALVE LEDs (green/red)
// ══════════════════════════════════════════════════════════════
void updateValveLEDs() {
  if (!cfgHasValve) return;
  bool fastBlink = (millis() / BLINK_INTERVAL_MS) % 2;
  bool slowBlink = (millis() / BLINK_INTERVAL_SLOW_MS) % 2;

  switch (valveState) {
    case STATE_OPEN:
      digitalWrite(LED_OPEN, HIGH); digitalWrite(LED_CLOSE, LOW); break;
    case STATE_CLOSED:
      digitalWrite(LED_OPEN, LOW); digitalWrite(LED_CLOSE, HIGH); break;
    case STATE_OPENING:
    case STATE_RECOVERY:
      digitalWrite(LED_OPEN, fastBlink); digitalWrite(LED_CLOSE, LOW); break;
    case STATE_CLOSING:
      digitalWrite(LED_OPEN, LOW); digitalWrite(LED_CLOSE, fastBlink); break;
    case STATE_FAULT:
      if (faultRetrying) {
        digitalWrite(LED_OPEN, slowBlink); digitalWrite(LED_CLOSE, HIGH);
      } else {
        digitalWrite(LED_OPEN, fastBlink); digitalWrite(LED_CLOSE, fastBlink);
      }
      break;
    case STATE_LS_ERROR:
      digitalWrite(LED_OPEN, slowBlink); digitalWrite(LED_CLOSE, slowBlink); break;
  }
}

// ══════════════════════════════════════════════════════════════
//  ADDRESSABLE LED — water level colour / status
// ══════════════════════════════════════════════════════════════
void setLED(uint8_t r, uint8_t g, uint8_t b) {
  rgbLeds[0] = CRGB(r, g, b);
  FastLED_min<LED_DATA_PIN>.show();
}

void setLevelColor(uint8_t pct) {
  if (pct == 0)       setLED(255, 0, 0);
  else if (pct <= 25) setLED(255, 80, 0);
  else if (pct <= 50) setLED(255, 200, 0);
  else if (pct <= 75) setLED(0, 229, 255);
  else                setLED(0, 200, 0);
}

void handleAddressableLED() {
  if (sensorOffline) {
    bool fb = (millis() / BLINK_INTERVAL_MS) % 2;
    if (fb) setLED(255, 255, 255); else setLED(0, 0, 0);
    return;
  }
  if (cfgSensorType != SNSR_NONE) {
    if (sensorError) {
      setLED(148, 51, 234);  // Purple = sensor error
    } else {
      setLevelColor(confirmedPct);
    }
  } else if (cfgHasValve) {
    if (valveState == STATE_OPEN) setLED(0, 200, 0);
    else if (valveState == STATE_CLOSED) setLED(255, 0, 0);
    else if (valveState == STATE_FAULT || valveState == STATE_LS_ERROR) setLED(148, 51, 234);
    else setLED(0, 0, 255);
  } else {
    setLED(0, 0, 50);  // Dim blue = idle, no sensor, no valve
  }
}

// ══════════════════════════════════════════════════════════════
//  BOTH-BUTTON AUTO EXIT FLASH
// ══════════════════════════════════════════════════════════════
void flashAutoExitConfirm() {
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_OPEN, HIGH); digitalWrite(LED_CLOSE, LOW);  delay(120);
    digitalWrite(LED_OPEN, LOW);  digitalWrite(LED_CLOSE, HIGH); delay(120);
  }
  digitalWrite(LED_OPEN, LOW);
  digitalWrite(LED_CLOSE, LOW);
}

// ══════════════════════════════════════════════════════════════
//  RS485 PROTOCOL
// ══════════════════════════════════════════════════════════════
uint8_t computeChecksum(uint8_t id, uint8_t cmd, uint8_t len, uint8_t *pay) {
  uint8_t x = id ^ cmd ^ len;
  for (uint8_t i = 0; i < len; i++) x ^= pay[i];
  return x;
}

void rs485Send(uint8_t cmd, uint8_t *payload, uint8_t payLen) {
  delay(RS485_RESPONSE_DELAY_MS);
  uint8_t chk = computeChecksum(cfgDeviceId, cmd, payLen, payload);
  rs485.write(SLAVE_HEADER);
  rs485.write(cfgDeviceId);
  rs485.write(cmd);
  rs485.write(payLen);
  for (uint8_t i = 0; i < payLen; i++) rs485.write(payload[i]);
  rs485.write(chk);
  rs485.flush();
  rs485ResponseSent++;
}

void rs485SendError(uint8_t errCode) {
  uint8_t p[1] = {errCode};
  rs485Send(CMD_ERROR, p, 1);
}

uint8_t buildFlags() {
  uint8_t f = 0;
  if (sensorError)     f |= (1 << 0);  // bit0
  if (faultRetrying)   f |= (1 << 1);  // bit1
  if (currentRelayFwd) f |= (1 << 2);  // bit2
  if (currentRelayRev) f |= (1 << 3);  // bit3
  if (autoMode)        f |= (1 << 4);  // bit4
  if (sensorOffline)   f |= (1 << 5);  // bit5
  return f;
}

void rs485ProcessIncoming() {
  if (rs485.available() < 5) return;

  uint8_t header = rs485.read();
  if (header != MASTER_HEADER) { while (rs485.available()) rs485.read(); return; }

  uint8_t deviceId = rs485.read();
  if (deviceId != cfgDeviceId) {
    while (rs485.available()) rs485.read();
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
  while ((uint8_t)rs485.available() < payLen + 1 && millis() - wait < 30);
  if ((uint8_t)rs485.available() < payLen + 1) { while (rs485.available()) rs485.read(); return; }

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
      uint8_t cls = cfgHasValve ? CLS_VALVE : CLS_SENSOR;
      uint8_t flags = CAP_FLAG_NONE;
      if (cfgHasValve) flags = CAP_FLAG_HAS_VALVE | CAP_FLAG_HAS_RELAY | CAP_FLAG_HAS_FAULT;
      uint8_t resp[4] = { cls, cfgSensorType, cfgSensorCount, flags };
      rs485Send(CMD_PONG, resp, 4);
      Serial.println("[RS485] PING -> PONG");
      break;
    }

    case CMD_GET_STATUS: {
      uint8_t vState = cfgHasValve ? (uint8_t)valveState : 0;
      uint8_t sBits  = sensorBits;
      uint8_t pct    = (sensorOffline) ? 0xFF : confirmedPct;
      uint8_t f      = buildFlags();
      uint8_t resp[4] = { vState, sBits, pct, f };
      rs485Send(CMD_STATUS_RESP, resp, 4);
      break;
    }

    case CMD_VALVE_OPEN: {
      if (!cfgHasValve) { rs485SendError(ERR_NOT_SUPPORTED); break; }
      uint8_t result = executeValveCommand('O');
      uint8_t resp[1] = { result };
      rs485Send(CMD_ACK, resp, 1);
      Serial.printf("[RS485] VALVE_OPEN -> 0x%02X\n", result);
      break;
    }

    case CMD_VALVE_CLOSE: {
      if (!cfgHasValve) { rs485SendError(ERR_NOT_SUPPORTED); break; }
      uint8_t result = executeValveCommand('C');
      uint8_t resp[1] = { result };
      rs485Send(CMD_ACK, resp, 1);
      Serial.printf("[RS485] VALVE_CLOSE -> 0x%02X\n", result);
      break;
    }

    case CMD_SET_MIN_LEVEL: {
      if (payLen < 1) { rs485SendError(ERR_BAD_PAYLEN); break; }
      uint8_t val = payload[0];
      if (!isValidPercent(val) || val >= maxPercent) {
        rs485SendError(ERR_INVALID_VAL); break;
      }
      minPercent = val;
      pendingSave = true;
      uint8_t resp[1] = { ACK_EXECUTED };
      rs485Send(CMD_ACK, resp, 1);
      Serial.printf("[RS485] SET_MIN_LEVEL %d%%\n", val);
      break;
    }

    case CMD_SET_MAX_LEVEL: {
      if (payLen < 1) { rs485SendError(ERR_BAD_PAYLEN); break; }
      uint8_t val = payload[0];
      if (!isValidPercent(val) || val <= minPercent) {
        rs485SendError(ERR_INVALID_VAL); break;
      }
      maxPercent = val;
      pendingSave = true;
      uint8_t resp[1] = { ACK_EXECUTED };
      rs485Send(CMD_ACK, resp, 1);
      Serial.printf("[RS485] SET_MAX_LEVEL %d%%\n", val);
      break;
    }

    case CMD_SET_AUTO_MODE: {
      if (payLen < 1) { rs485SendError(ERR_BAD_PAYLEN); break; }
      autoMode = (payload[0] != 0);
      pendingSave = true;
      uint8_t resp[1] = { ACK_EXECUTED };
      rs485Send(CMD_ACK, resp, 1);
      Serial.printf("[RS485] SET_AUTO %s\n", autoMode ? "ON" : "OFF");
      break;
    }

    case CMD_GET_CONFIG: {
      uint8_t resp[3] = { minPercent, maxPercent, autoMode ? (uint8_t)1 : (uint8_t)0 };
      rs485Send(CMD_CONFIG_RESP, resp, 3);
      break;
    }

    default: {
      rs485SendError(ERR_UNKNOWN_CMD);
      break;
    }
  }
}

// ══════════════════════════════════════════════════════════════
//  SERIAL COMMANDS
// ══════════════════════════════════════════════════════════════
void printConfig() {
  Serial.println("\n========================================");
  Serial.println("  SENSEFLOW RS485 SLAVE CONFIG");
  Serial.println("========================================");
  Serial.printf("  Device ID    : %d\n", cfgDeviceId);
  Serial.printf("  Sensor Type  : %s\n",
    cfgSensorType == SNSR_DIP ? "DIP" :
    cfgSensorType == SNSR_US  ? "Ultrasonic" : "None");
  if (cfgSensorType == SNSR_DIP)
    Serial.printf("  Sensor Count : %d\n", cfgSensorCount);
  if (cfgSensorType == SNSR_US)
    Serial.printf("  Tank Height  : %d cm\n", cfgTankHeight);
  Serial.printf("  Valve        : %s\n", cfgHasValve ? (cfgValveType == 24 ? "24V DC" : "230V AC") : "None");
  Serial.printf("  Auto Mode    : %s\n", autoMode ? "ON" : "OFF");
  Serial.printf("  Min/Max      : %d%% / %d%%\n", minPercent, maxPercent);
  Serial.printf("  Firmware     : %s\n", FIRMWARE_VERSION);
  Serial.println("========================================\n");
}

void printStatus() {
  Serial.println("\n--- Device Status ---");
  Serial.printf("  ID          : %d\n", cfgDeviceId);
  if (cfgHasValve)
    Serial.printf("  Valve       : %s\n", stateName(valveState).c_str());
  if (cfgSensorType != SNSR_NONE) {
    Serial.printf("  Level       : %d%%\n", confirmedPct == 0xFF ? -1 : confirmedPct);
    Serial.printf("  Sensor Bits : 0x%02X\n", sensorBits);
    Serial.printf("  Error       : %s\n", sensorError ? "YES" : "No");
    Serial.printf("  Offline     : %s\n", sensorOffline ? "YES" : "No");
    if (cfgSensorType == SNSR_US)
      Serial.printf("  Distance    : %.1f cm\n", rawDistanceCm);
  }
  Serial.printf("  Auto Mode   : %s  min=%d%% max=%d%%\n", autoMode ? "ON" : "OFF", minPercent, maxPercent);
  if (cfgHasValve)
    Serial.printf("  Relays      : fwd=%s rev=%s\n", currentRelayFwd ? "ON" : "OFF", currentRelayRev ? "ON" : "OFF");
  Serial.printf("  RS485       : recv=%lu ign=%lu badchk=%lu sent=%lu\n",
    rs485MsgReceived, rs485MsgIgnored, rs485BadChecksum, rs485ResponseSent);
  Serial.printf("  Uptime      : %lus\n", millis() / 1000);
  Serial.println("---------------------\n");
}

void handleSerial() {
  if (!Serial.available()) return;

  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  String upper = line;
  upper.toLowerCase();

  // id <n>
  if (upper.startsWith("id ")) {
    int val = line.substring(3).toInt();
    if (val >= 1 && val <= 50) {
      cfgDeviceId = (uint8_t)val;
      saveConfig();
      Serial.printf("[CONFIG] Device ID set to %d — rebooting\n", val);
      delay(500);
      ESP.restart();
    } else {
      Serial.println("Usage: id <1-50>");
    }
    return;
  }

  // sensor dip <1-6> / sensor us / sensor off
  if (upper.startsWith("sensor ")) {
    String arg = upper.substring(7);
    arg.trim();
    if (arg.startsWith("dip")) {
      String countStr = arg.substring(3);
      countStr.trim();
      int cnt = countStr.toInt();
      if (cnt < 1 || cnt > 6) cnt = 4;
      cfgSensorType  = SNSR_DIP;
      cfgSensorCount = cnt;
      saveConfig();
      Serial.printf("[CONFIG] Sensor = DIP x%d — rebooting\n", cnt);
      delay(500);
      ESP.restart();
    } else if (arg == "us") {
      cfgSensorType  = SNSR_US;
      cfgSensorCount = 1;
      saveConfig();
      Serial.println("[CONFIG] Sensor = Ultrasonic — rebooting");
      delay(500);
      ESP.restart();
    } else if (arg == "off") {
      cfgSensorType  = SNSR_NONE;
      cfgSensorCount = 0;
      saveConfig();
      Serial.println("[CONFIG] Sensor = None — rebooting");
      delay(500);
      ESP.restart();
    } else {
      Serial.println("Usage: sensor dip <1-6> / sensor us / sensor off");
    }
    return;
  }

  // valve 230 / valve 24 / valve off
  if (upper.startsWith("valve ")) {
    String arg = upper.substring(6);
    arg.trim();
    if (arg == "230") {
      cfgHasValve  = true;
      cfgValveType = 230;
      saveConfig();
      Serial.println("[CONFIG] Valve = 230V AC — rebooting");
      delay(500);
      ESP.restart();
    } else if (arg == "24") {
      cfgHasValve  = true;
      cfgValveType = 24;
      saveConfig();
      Serial.println("[CONFIG] Valve = 24V DC — rebooting");
      delay(500);
      ESP.restart();
    } else if (arg == "off") {
      cfgHasValve = false;
      saveConfig();
      Serial.println("[CONFIG] Valve = None — rebooting");
      delay(500);
      ESP.restart();
    } else {
      Serial.println("Usage: valve 230 / valve 24 / valve off");
    }
    return;
  }

  // tankh <31-450>
  if (upper.startsWith("tankh ")) {
    int val = line.substring(6).toInt();
    if (val >= (US_BLIND_ZONE_CM + 10) && val <= US_MAX_RANGE_CM) {
      cfgTankHeight = (uint16_t)val;
      firstReadingReceived = false;  // Reset hysteresis
      saveConfig();
      Serial.printf("[CONFIG] Tank height = %d cm\n", val);
    } else {
      Serial.println("Usage: tankh <31-450>");
    }
    return;
  }

  // auto on / auto off
  if (upper == "auto on") {
    autoMode = true; pendingSave = true;
    Serial.println("Auto mode ON");
    return;
  }
  if (upper == "auto off") {
    autoMode = false; pendingSave = true;
    Serial.println("Auto mode OFF");
    return;
  }

  // min <pct> / max <pct>
  if (upper.startsWith("min ")) {
    int val = line.substring(4).toInt();
    if (val >= 0 && val < maxPercent) {
      minPercent = (uint8_t)val; pendingSave = true;
      Serial.printf("Min threshold = %d%%\n", val);
    }
    return;
  }
  if (upper.startsWith("max ")) {
    int val = line.substring(4).toInt();
    if (val > minPercent && val <= 100) {
      maxPercent = (uint8_t)val; pendingSave = true;
      Serial.printf("Max threshold = %d%%\n", val);
    }
    return;
  }

  if (upper == "type")   { printConfig(); return; }
  if (upper == "status") { printStatus(); return; }
  if (upper == "reboot") { Serial.println("Rebooting..."); delay(500); ESP.restart(); return; }

  if (upper == "open") {
    if (cfgHasValve) { executeValveCommand('O'); Serial.println("Opening..."); }
    else Serial.println("No valve configured");
    return;
  }
  if (upper == "close") {
    if (cfgHasValve) { executeValveCommand('C'); Serial.println("Closing..."); }
    else Serial.println("No valve configured");
    return;
  }

  if (upper == "reset") {
    if (cfgHasValve && (valveState == STATE_FAULT || valveState == STATE_LS_ERROR)) {
      faultRetrying = false; faultRetryCount = 0; faultTimerActive = false;
      valveState = STATE_RECOVERY;
      setRelays(true, false);
      Serial.println("Fault reset - recovery mode");
    } else {
      Serial.println("No fault to reset");
    }
    return;
  }

  Serial.println("Commands: id, sensor, valve, tankh, auto, min, max, type, status, open, close, reset, reboot");
}

// ══════════════════════════════════════════════════════════════
//  MVSCONNECT UI
// ══════════════════════════════════════════════════════════════
String buildCustomHTML() {
  String html = R"rawliteral(
<!DOCTYPE html><html><head>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>SenseFlow Slave</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:system-ui;background:#1a1a2e;color:#eee;padding:12px}
.card{background:#16213e;border-radius:12px;padding:14px;margin-bottom:10px}
h2{font-size:13px;font-weight:600;color:#94a3b8;margin-bottom:8px}
.row{display:flex;justify-content:space-between;padding:5px 0;font-size:12px;border-bottom:1px solid #1e3a5f}
.row:last-child{border:none}
.label{color:#64748b}
.val{color:#e2e8f0;font-weight:600}
.badge{display:inline-block;padding:2px 8px;border-radius:10px;font-size:10px;font-weight:600}
.btn{display:inline-block;padding:8px 16px;border:none;border-radius:8px;font-size:12px;font-weight:600;cursor:pointer;margin:3px}
.btn-blue{background:#2563eb;color:#fff}
.btn-red{background:#dc2626;color:#fff}
.btn-green{background:#16a34a;color:#fff}
select,input[type=number]{width:100%;padding:8px;background:#1e293b;color:#e2e8f0;border:1px solid #334155;border-radius:6px;font-size:13px;margin-bottom:8px}
</style></head><body>
)rawliteral";

  // Header
  html += "<div class='card'>";
  html += "<div style='font-size:18px;color:#0ea5e9;font-weight:700'>SenseFlow Slave</div>";
  html += "<div style='font-size:12px;color:#64748b;margin-top:2px'>ID: " + String(cfgDeviceId) + " &bull; " FIRMWARE_VERSION "</div>";
  html += "<div style='margin-top:6px'>";
  // Valve badge
  if (cfgHasValve) {
    html += "<span class='badge' style='background:" + String(cfgValveType == 24 ? "#7c3aed" : "#0ea5e9") + ";color:#fff'>";
    html += String(cfgValveType == 24 ? "24V DC" : "230V AC") + "</span> ";
  } else {
    html += "<span class='badge' style='background:#334155;color:#94a3b8'>No Valve</span> ";
  }
  // Sensor badge
  if (cfgSensorType == SNSR_DIP) {
    html += "<span class='badge' style='background:#16a34a;color:#fff'>DIP x" + String(cfgSensorCount) + "</span> ";
  } else if (cfgSensorType == SNSR_US) {
    html += "<span class='badge' style='background:#f59e0b;color:#fff'>Ultrasonic</span> ";
  } else {
    html += "<span class='badge' style='background:#334155;color:#94a3b8'>No Sensor</span> ";
  }
  // Auto badge
  if (cfgHasValve) {
    html += "<span class='badge' style='background:" + String(autoMode ? "#16a34a" : "#64748b") + ";color:#fff'>";
    html += String(autoMode ? "AUTO" : "MANUAL") + "</span>";
  }
  html += "</div></div>";

  // Valve state (if valve)
  if (cfgHasValve) {
    String stColor = "#3498db";
    if (valveState == STATE_OPEN) stColor = "#27ae60";
    else if (valveState == STATE_CLOSED) stColor = "#e74c3c";
    else if (valveState == STATE_FAULT) stColor = "#e67e22";
    else if (valveState == STATE_LS_ERROR) stColor = "#8e44ad";

    html += "<div class='card' style='text-align:center'>";
    html += "<h2>VALVE STATE</h2>";
    html += "<div style='font-size:32px;font-weight:bold;color:" + stColor + "'>" + stateName(valveState) + "</div>";
    html += "<div style='margin-top:8px'>";
    html += "<a href='/sfcmd?cmd=open'><button class='btn btn-green'>OPEN</button></a>";
    html += "<a href='/sfcmd?cmd=close'><button class='btn btn-red'>CLOSE</button></a>";
    html += "</div></div>";
  }

  // Water level (if sensor)
  if (cfgSensorType != SNSR_NONE) {
    html += "<div class='card' style='text-align:center'>";
    html += "<h2>WATER LEVEL</h2>";
    int lvl = (sensorOffline || confirmedPct == 0xFF) ? -1 : confirmedPct;
    html += "<div style='font-size:28px;font-weight:bold;margin:6px 0'>" + String(lvl >= 0 ? String(lvl) + "%" : "--") + "</div>";

    if (cfgSensorType == SNSR_DIP) {
      html += "<div style='display:flex;gap:6px;justify-content:center;margin:6px 0'>";
      for (int i = 0; i < cfgSensorCount; i++) {
        bool on = levelActive[i];
        html += "<div style='width:20px;height:20px;border-radius:50%;background:" +
                String(on ? "#3b82f6" : "#334155") + ";border:2px solid " +
                String(on ? "#60a5fa" : "#475569") + "'></div>";
      }
      html += "</div>";
    }
    if (cfgSensorType == SNSR_US && !sensorOffline) {
      html += "<div style='font-size:11px;color:#64748b'>Distance: " + String(rawDistanceCm, 1) + " cm &bull; Tank: " + String(cfgTankHeight) + " cm</div>";
    }
    if (sensorError) html += "<div style='color:#a855f7;font-size:12px;font-weight:600'>SENSOR ERROR</div>";
    if (sensorOffline) html += "<div style='color:#ef4444;font-size:12px;font-weight:600'>SENSOR OFFLINE</div>";
    html += "</div>";
  }

  // Config card
  html += "<div class='card'>";
  html += "<h2>DEVICE CONFIGURATION</h2>";
  html += "<form method='GET' action='/sfset'>";

  // Device ID
  html += "<div style='font-size:11px;color:#64748b;margin-bottom:2px'>Device ID</div>";
  html += "<select name='devid'>";
  for (int i = 1; i <= 50; i++) {
    html += "<option value='" + String(i) + "'" + (i == cfgDeviceId ? " selected" : "") + ">ID " + String(i) + "</option>";
  }
  html += "</select>";

  // Sensor type
  html += "<div style='font-size:11px;color:#64748b;margin-bottom:2px'>Sensor Type</div>";
  html += "<select name='snstype' onchange='document.getElementById(\"dipcnt\").style.display=this.value==\"1\"?\"block\":\"none\";document.getElementById(\"tankh\").style.display=this.value==\"2\"?\"block\":\"none\"'>";
  html += "<option value='0'" + String(cfgSensorType == SNSR_NONE ? " selected" : "") + ">None</option>";
  html += "<option value='1'" + String(cfgSensorType == SNSR_DIP ? " selected" : "") + ">DIP Float Switches</option>";
  html += "<option value='2'" + String(cfgSensorType == SNSR_US ? " selected" : "") + ">Ultrasonic HC-SR04</option>";
  html += "</select>";

  // DIP count (shown if DIP)
  html += "<div id='dipcnt' style='display:" + String(cfgSensorType == SNSR_DIP ? "block" : "none") + "'>";
  html += "<div style='font-size:11px;color:#64748b;margin-bottom:2px'>DIP Sensor Count</div>";
  html += "<select name='snscnt'>";
  for (int i = 1; i <= 6; i++) {
    html += "<option value='" + String(i) + "'" + (i == cfgSensorCount ? " selected" : "") + ">" + String(i) + " sensors</option>";
  }
  html += "</select></div>";

  // Tank height (shown if US)
  html += "<div id='tankh' style='display:" + String(cfgSensorType == SNSR_US ? "block" : "none") + "'>";
  html += "<div style='font-size:11px;color:#64748b;margin-bottom:2px'>Tank Height (cm)</div>";
  html += "<input type='number' name='tankh' min='31' max='450' value='" + String(cfgTankHeight) + "'>";
  html += "</div>";

  // Valve config
  html += "<div style='font-size:11px;color:#64748b;margin-bottom:2px'>Valve</div>";
  html += "<select name='valve'>";
  html += "<option value='0'" + String(!cfgHasValve ? " selected" : "") + ">None</option>";
  html += "<option value='230'" + String(cfgHasValve && cfgValveType == 230 ? " selected" : "") + ">230V AC</option>";
  html += "<option value='24'" + String(cfgHasValve && cfgValveType == 24 ? " selected" : "") + ">24V DC</option>";
  html += "</select>";

  html += "<div style='font-size:10px;color:#e67e22;margin:8px 0 4px'>Device will reboot after saving.</div>";
  html += "<button type='submit' class='btn btn-blue' style='width:100%'>Save &amp; Reboot</button>";
  html += "</form></div>";

  // Status card
  html += "<div class='card'>";
  html += "<h2>STATUS</h2>";
  html += "<div class='row'><span class='label'>Uptime</span><span class='val'>" + String(millis() / 1000) + "s</span></div>";
  html += "<div class='row'><span class='label'>RS485 Recv</span><span class='val'>" + String(rs485MsgReceived) + "</span></div>";
  html += "<div class='row'><span class='label'>RS485 Sent</span><span class='val'>" + String(rs485ResponseSent) + "</span></div>";
  html += "</div>";

  // Restart button
  html += "<div class='card'>";
  html += "<a href='/sfreboot'><button class='btn btn-red' style='width:100%'>Restart Device</button></a>";
  html += "</div>";

  html += "<script>setInterval(()=>{if(!document.activeElement||document.activeElement.tagName==='BODY')location.reload()},5000)</script>";
  html += "</body></html>";
  return html;
}

// ══════════════════════════════════════════════════════════════
//  GPIO INIT (based on runtime config)
// ══════════════════════════════════════════════════════════════
void initGPIO() {
  // Valve pins — always init to safe state even if no valve,
  // to avoid floating pins driving relays
  pinMode(RELAY_FORWARD, OUTPUT);
  pinMode(RELAY_REVERSE, OUTPUT);
  digitalWrite(RELAY_FORWARD, LOW);
  digitalWrite(RELAY_REVERSE, LOW);

  if (cfgHasValve) {
    pinMode(BTN_FORWARD,   INPUT_PULLUP);
    pinMode(BTN_REVERSE,   INPUT_PULLUP);
    pinMode(FB_FORWARD,    INPUT_PULLDOWN);
    pinMode(FB_REVERSE,    INPUT_PULLDOWN);
    pinMode(LED_OPEN,      OUTPUT);
    pinMode(LED_CLOSE,     OUTPUT);
    digitalWrite(LED_OPEN,  LOW);
    digitalWrite(LED_CLOSE, LOW);
  }

  // DIP sensor pins
  if (cfgSensorType == SNSR_DIP) {
    for (int i = 0; i < cfgSensorCount; i++) {
      pinMode(DIP_PINS[i], INPUT_PULLDOWN);
    }
  }

  // Ultrasonic pins
  if (cfgSensorType == SNSR_US) {
    pinMode(US_TRIG_PIN, OUTPUT);
    pinMode(US_ECHO_PIN, INPUT);
    digitalWrite(US_TRIG_PIN, LOW);
  }
}

// ══════════════════════════════════════════════════════════════
//  VALVE STATE MACHINE
// ══════════════════════════════════════════════════════════════
void runValveStateMachine(bool openLS, bool closeLS) {
  if (!cfgHasValve) return;

  if (cfgValveType == 230) {
    // ── 230V valve ──────────────────────────────
    // Both LS HIGH = wiring fault
    if (openLS && closeLS) {
      if (valveState != STATE_LS_ERROR) {
        Serial.println("[ERROR] Both LS HIGH - wiring fault");
        valveState = STATE_LS_ERROR;
        setRelays(false, false);
      }
      updateValveLEDs();
      return;
    }
    if (valveState == STATE_LS_ERROR) {
      Serial.println("[RECOVERY] LS error cleared");
      valveState = STATE_RECOVERY;
      setRelays(true, false);
    }
    if (valveState == STATE_FAULT) {
      handleFaultState(openLS, closeLS);
      updateValveLEDs();
      return;
    }
    // Fault timer
    if (valveState == STATE_OPENING || valveState == STATE_RECOVERY) {
      updateFaultTimer(openLS, false);
    } else if (valveState == STATE_CLOSING) {
      updateFaultTimer(false, closeLS);
    } else {
      updateFaultTimer(openLS, closeLS);
    }
    if (faultTimerExpired()) {
      faultDirection = (valveState == STATE_CLOSING) ? 'C' : 'O';
      Serial.printf("[FAULT] No LS 3min - direction=%c\n", faultDirection);
      valveState = STATE_FAULT;
      faultRetrying = false; faultRetryCount = 0;
      faultRetryTimerStart = millis();
      setRelays(false, false);
      updateValveLEDs();
      return;
    }
    if (valveState == STATE_RECOVERY) {
      if (openLS) { setRelays(false, false); valveState = STATE_OPEN; Serial.println("[RECOVERY] OPEN"); }
      else setRelays(true, false);
      updateValveLEDs(); return;
    }
    if (valveState == STATE_OPENING) {
      if (openLS) { setRelays(false, false); valveState = STATE_OPEN; Serial.println("[OPENING] OPEN"); }
      else setRelays(true, false);
      updateValveLEDs(); return;
    }
    if (valveState == STATE_CLOSING) {
      if (closeLS) { setRelays(false, false); valveState = STATE_CLOSED; Serial.println("[CLOSING] CLOSED"); }
      else setRelays(false, true);
      updateValveLEDs(); return;
    }
  } else {
    // ── 24V valve ───────────────────────────────
    if (valveState == STATE_FAULT) {
      handleFaultState(openLS, closeLS);
      updateValveLEDs();
      return;
    }
    if (faultTimerExpired()) {
      faultDirection = (valveState == STATE_CLOSING) ? 'C' : 'O';
      Serial.printf("[FAULT] No LS confirm - direction=%c\n", faultDirection);
      valveState = STATE_FAULT;
      faultRetrying = false; faultRetryCount = 0;
      faultRetryTimerStart = millis();
      setRelays(false, false);
      updateValveLEDs();
      return;
    }
    if (valveState == STATE_RECOVERY || valveState == STATE_OPENING) {
      setRelays(true, false);
      updateFaultTimer(openLS, false);
      if (openLS) {
        setRelays(false, false);
        valveState = STATE_OPEN;
        faultTimerActive = false;
        Serial.println("[24V] OPEN");
      }
      updateValveLEDs(); return;
    }
    if (valveState == STATE_CLOSING) {
      setRelays(false, true);
      updateFaultTimer(false, closeLS);
      if (closeLS) {
        setRelays(false, false);
        valveState = STATE_CLOSED;
        faultTimerActive = false;
        Serial.println("[24V] CLOSED");
      }
      updateValveLEDs(); return;
    }
  }

  // IDLE state
  updateValveLEDs();
}

// ══════════════════════════════════════════════════════════════
//  BOOT VALVE STATE DETECTION
// ══════════════════════════════════════════════════════════════
void initValveState() {
  if (!cfgHasValve) {
    valveState = STATE_CLOSED;
    return;
  }

  // Seed debouncers
  bool openLS  = digitalRead(FB_FORWARD);
  bool closeLS = digitalRead(FB_REVERSE);
  dbOpen.lastRaw  = openLS;  dbOpen.stableValue  = openLS;  dbOpen.stableStart  = millis();
  dbClose.lastRaw = closeLS; dbClose.stableValue = closeLS; dbClose.stableStart = millis();

  if (cfgValveType == 230) {
    if (openLS && closeLS) {
      Serial.println("[BOOT] Both LS HIGH - wiring fault");
      valveState = STATE_LS_ERROR;
    } else if (openLS) {
      valveState = STATE_OPEN;
      Serial.println("[BOOT] Open LS - STATE_OPEN");
    } else if (closeLS) {
      valveState = STATE_CLOSED;
      Serial.println("[BOOT] Close LS - STATE_CLOSED");
    } else {
      valveState = STATE_RECOVERY;
      Serial.println("[BOOT] No LS - driving OPEN");
      setRelays(true, false);
    }
    updateFaultTimer(openLS, closeLS);
  } else {
    // 24V: LS not readable at idle
    valveState = STATE_RECOVERY;
    Serial.println("[BOOT] 24V - driving OPEN for position");
    setRelays(true, false);
  }
}

// ══════════════════════════════════════════════════════════════
//  SETUP
// ══════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(500);

  // Initialize NVS
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }

  // Load config from NVS
  loadConfig();

  // Init GPIO based on config
  initGPIO();

  // RS485
  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  // Addressable LED
  FastLED_min<LED_DATA_PIN>.addLeds(rgbLeds, 1);
  FastLED_min<LED_DATA_PIN>.setBrightness(80);
  setLED(255, 100, 0);  // Orange on boot

  // Print config
  printConfig();

  // Boot valve state
  initValveState();

  // Seed DIP debouncers
  for (int i = 0; i < 6; i++) {
    dbLevel[i].lastRaw = false; dbLevel[i].stableValue = false; dbLevel[i].stableStart = millis();
  }

  // WiFi AP
  WiFi.mode(WIFI_AP_STA);
  String apName = String(DEVICE_NAME) + "-" + String(cfgDeviceId) + "_mvstech";
  WiFi.softAP(apName.c_str(), AP_PASSWORD);
  Serial.println("AP: " + apName);

  // MvsConnect
  device.setCustomHTML([]() { return buildCustomHTML(); });
  device.begin();

  // Endpoints
  device.addEndpoint("/sfcmd", [&]() {
    WebServer* srv = device.getServer();
    String cmd = srv->arg("cmd");
    if (cmd == "open" && cfgHasValve) executeValveCommand('O');
    else if (cmd == "close" && cfgHasValve) executeValveCommand('C');
    srv->sendHeader("Location", "/"); srv->send(302);
  });

  device.addEndpoint("/sfset", [&]() {
    WebServer* srv = device.getServer();
    bool needReboot = false;

    if (srv->hasArg("devid")) {
      int val = srv->arg("devid").toInt();
      if (val >= 1 && val <= 50 && val != (int)cfgDeviceId) {
        cfgDeviceId = (uint8_t)val;
        needReboot = true;
      }
    }
    if (srv->hasArg("snstype")) {
      uint8_t val = (uint8_t)srv->arg("snstype").toInt();
      if (val != cfgSensorType) {
        cfgSensorType = val;
        if (val == SNSR_US) cfgSensorCount = 1;
        else if (val == SNSR_NONE) cfgSensorCount = 0;
        needReboot = true;
      }
    }
    if (srv->hasArg("snscnt") && cfgSensorType == SNSR_DIP) {
      uint8_t val = (uint8_t)srv->arg("snscnt").toInt();
      if (val >= 1 && val <= 6 && val != cfgSensorCount) {
        cfgSensorCount = val;
        needReboot = true;
      }
    }
    if (srv->hasArg("tankh") && cfgSensorType == SNSR_US) {
      int val = srv->arg("tankh").toInt();
      if (val >= 31 && val <= 450) {
        cfgTankHeight = (uint16_t)val;
        needReboot = true;
      }
    }
    if (srv->hasArg("valve")) {
      int val = srv->arg("valve").toInt();
      if (val == 0) {
        if (cfgHasValve) { cfgHasValve = false; needReboot = true; }
      } else if (val == 230 || val == 24) {
        if (!cfgHasValve || cfgValveType != (uint16_t)val) {
          cfgHasValve = true; cfgValveType = (uint16_t)val; needReboot = true;
        }
      }
    }

    if (needReboot) {
      saveConfig();
      String pg = "<!DOCTYPE html><html><head><meta charset='utf-8'>"
                  "<meta name='viewport' content='width=device-width,initial-scale=1'>"
                  "<style>body{font-family:system-ui;background:#1a1a2e;color:#fff;"
                  "text-align:center;padding-top:60px;}</style></head><body>"
                  "<h2>Rebooting...</h2>"
                  "<p>New config saved. Reconnect to AP.</p>"
                  "</body></html>";
      srv->send(200, "text/html", pg);
      delay(1000);
      ESP.restart();
    } else {
      srv->sendHeader("Location", "/"); srv->send(302);
    }
  });

  device.addEndpoint("/sfreboot", [&]() {
    WebServer* srv = device.getServer();
    srv->send(200, "text/html",
      "<html><body style='background:#1a1a2e;color:#fff;text-align:center;padding-top:40px'>"
      "<h2>Restarting...</h2></body></html>");
    delay(1000);
    ESP.restart();
  });

  device.addEndpoint("/sfstatus", [&]() {
    WebServer* srv = device.getServer();
    uint8_t f = buildFlags();
    String json = "{";
    json += "\"id\":" + String(cfgDeviceId);
    json += ",\"snstype\":" + String(cfgSensorType);
    json += ",\"snscnt\":" + String(cfgSensorCount);
    json += ",\"hasvalve\":" + String(cfgHasValve ? "true" : "false");
    json += ",\"valvtype\":" + String(cfgValveType);
    if (cfgHasValve) json += ",\"valve\":\"" + stateName(valveState) + "\"";
    json += ",\"pct\":" + String(confirmedPct == 0xFF ? -1 : confirmedPct);
    json += ",\"bits\":" + String(sensorBits);
    json += ",\"flags\":" + String(f);
    json += ",\"auto\":" + String(autoMode ? "true" : "false");
    json += ",\"min\":" + String(minPercent);
    json += ",\"max\":" + String(maxPercent);
    if (cfgSensorType == SNSR_US) json += ",\"distCm\":" + String(rawDistanceCm, 1);
    json += "}";
    srv->send(200, "application/json", json);
  });

  // Try saved WiFi
  if (device.connectToSavedWiFi(10000))
    Serial.println("WiFi: " + WiFi.localIP().toString());
  else
    Serial.println("AP only");

  // MvsOTA
  mvsota.begin(DEVICE_NAME, FIRMWARE_VERSION, FIRMWARE_CODE);
  mvsota.onStart([]() {
    Serial.println("[OTA] Starting");
    if (cfgHasValve) setRelays(false, false);
  });

  setLED(0, 200, 0);  // Green = boot complete
  Serial.println("Ready. Type 'type' for config, 'status' for status.\n");
}

// ══════════════════════════════════════════════════════════════
//  LOOP
// ══════════════════════════════════════════════════════════════
void loop() {
  // MvsConnect + OTA
  device.handle();
  if (!mvsota.isUpdating()) mvsota.handle();

  // Deferred NVS save
  if (pendingSave && !pendingReboot) {
    pendingSave = false;
    saveConfig();
  }
  if (pendingReboot) {
    saveConfig();
    delay(500);
    ESP.restart();
  }

  // RS485
  if (rs485.available() >= 5) rs485ProcessIncoming();

  // Valve debounce + state machine
  if (cfgHasValve) {
    bool openLS  = updateDebounce(dbOpen,  digitalRead(FB_FORWARD), DEBOUNCE_MS);
    bool closeLS = updateDebounce(dbClose, digitalRead(FB_REVERSE), DEBOUNCE_MS);
    bool btnFwd  = updateDebounce(dbBtnFwd, digitalRead(BTN_FORWARD), DEBOUNCE_BTN_MS);
    bool btnRev  = updateDebounce(dbBtnRev, digitalRead(BTN_REVERSE), DEBOUNCE_BTN_MS);

    // Button edge detection
    bool fwdJustPressed = (btnFwd == LOW && lastBtnFwd == HIGH);
    bool revJustPressed = (btnRev == LOW && lastBtnRev == HIGH);
    lastBtnFwd = btnFwd;
    lastBtnRev = btnRev;

    // Both-button hold: exit auto mode
    bool bothPressed = (btnFwd == LOW && btnRev == LOW);
    if (bothPressed) {
      if (!bothBtnHolding) { bothBtnHolding = true; bothBtnHoldStart = millis(); }
      bool fb = (millis() / BLINK_INTERVAL_MS) % 2;
      digitalWrite(LED_OPEN, fb); digitalWrite(LED_CLOSE, fb);
      if (autoMode && (millis() - bothBtnHoldStart) >= BOTH_BTN_HOLD_MS) {
        autoMode = false;
        pendingSave = true;
        bothBtnHolding = false;
        Serial.println("[BTN] Both held 3s - AUTO MODE OFF");
        flashAutoExitConfirm();
      }
    } else {
      bothBtnHolding = false;

      // Valve state machine
      runValveStateMachine(openLS, closeLS);

      // Single button: ignored in auto mode
      if (!autoMode) {
        if (fwdJustPressed && valveState != STATE_OPEN && valveState != STATE_OPENING) {
          Serial.println("[BTN] OPENING");
          executeValveCommand('O');
        }
        if (revJustPressed && valveState != STATE_CLOSED && valveState != STATE_CLOSING) {
          Serial.println("[BTN] CLOSING");
          executeValveCommand('C');
        }
      }
    }
  }

  // Sensors
  readDIPSensors();
  validateDIPSensors();
  readUSSensor();

  // Auto mode
  evaluateAutoMode();

  // Addressable LED
  handleAddressableLED();

  // Serial commands
  handleSerial();
}