// ============================================================
//  SenseFlow Motorized Valve Controller - RS485 Slave
//  Device   : 24V DC Valve Controller
//  Device ID: stored in Preferences (default MY_ADDRESS_DEFAULT)
//  Version  : 2.0.0
//  Code     : SF-MVC24-2026-02
//
//  -- 24V Valve wiring ----------------------------------------
//  Black  = GND (common)
//  Red    = 24V → clockwise  (OPEN direction)
//  Green  = 24V → anticlockwise (CLOSE direction)
//  White  = Limit switch common
//  Blue   = Open  LS — continuity with White ONLY when:
//             relay FWD ON + motor reached open end
//  Yellow = Close LS — continuity with White ONLY when:
//             relay REV ON + motor reached close end
//
//  -- Position logic ------------------------------------------
//  1.  Relay ON → motor travels → LS HIGH when end reached
//  2.  LS debounced 300ms continuous HIGH = position confirmed
//  3.  On confirm → relay OFF, save position to NVS, STATE_OPEN/CLOSED
//  4.  At idle relay is OFF — LS not readable, position from NVS
//  5.  Boot: load last position from NVS
//  6.  Boot always drives OPEN → waits LS confirm → STATE_OPEN
//      No NVS position tracking needed
//  7.  Pulse verify on command when RAM says already in that state
//      100ms pulse → check LS → if not confirmed → drive properly
//  7.  Fault: LS not confirmed within FAULT_TIMEOUT_MS → STATE_FAULT
//  8.  Fault retry: same timeline as v15 slave
//  9.  LS_ERROR removed — not applicable (LS inactive at idle)
//
//  -- DIP sensors ---------------------------------------------
//  10. Configurable 1-6 sensors via SENSOR_COUNT define
//  11. Fixed GPIO order: 32,33,14,27,34,35 (first N used)
//  12. Hardcoded percent table per sensor count
//  13. 2000ms debounce, physics validation, sensor error detection
//  14. Addressable LED (GPIO 15) shows water level colour
//
//  -- Auto mode -----------------------------------------------
//  13. Same as v15 — threshold-based open/close
//  14. minPercent / maxPercent saved in NVS
//
//  -- Both-button hold ----------------------------------------
//  15. Hold both buttons 3s → exit auto mode (emergency override)
//  16. Single button ignored in auto mode
//
//  -- RS485 Slave ---------------------------------------------
//  17. UART2, GPIO16=RX, GPIO17=TX, 9600 baud
//  18. Same protocol as v15
//
//  -- Protocol ------------------------------------------------
//  Frame: [0xAA][DEVICE_ID][CMD][PAYLOAD_LEN][PAYLOAD...][XOR]
//
//  Master -> Slave commands:
//    CMD 0x01 PING           no payload
//    CMD 0x10 GET_STATUS     no payload
//    CMD 0x20 VALVE_OPEN     no payload
//    CMD 0x21 VALVE_CLOSE    no payload
//    CMD 0x40 SET_MIN_LEVEL  1 byte: percent
//    CMD 0x41 SET_MAX_LEVEL  1 byte: percent
//    CMD 0x42 SET_AUTO_MODE  1 byte: 0=manual 1=auto
//    CMD 0x43 GET_CONFIG     no payload
//
//  Slave -> Master responses:
//    CMD 0x02 PONG        4 bytes: [class][sensorType][sensorCount][featureFlags]
//    CMD 0x11 STATUS_RESP 4 bytes: [valveState][sensorBits][confirmedPct][flags]
//                         flags: bit0=sensorError bit1=faultRetrying
//                                bit2=relayFwd    bit3=relayRev
//                                bit4=autoMode
//    CMD 0x30 ACK         1 byte:  [result code]
//    CMD 0x44 CONFIG_RESP 3 bytes: [minPercent][maxPercent][autoMode]
//    CMD 0xFF ERROR        1 byte:  [error code]
//
//  ACK result codes:
//    0x00 = executed
//    0x01 = already in that state
//    0x02 = rejected - FAULT state
//    0x03 = rejected - RECOVERY state (was LS_ERROR, reused)
//    0x04 = rejected - RECOVERY state
// ============================================================

#include <WiFi.h>
#include <Preferences.h>
#include <MvsConnect.h>
#include <mvsota_esp32.h>
#include <FastLED_min.h>

// -- Device config defaults ------------------------------------
#define MY_ADDRESS_DEFAULT  3
#define DEVICE_NAME         "SenseFlow-Valve24"
#define FIRMWARE_VERSION    "2.0.0"
#define FIRMWARE_CODE       "SF-MVC24-2026-02"
#define AP_SUFFIX           "_mvstech"
#define AP_PASSWORD         "mvstech9867"

// ── Valve pins ────────────────────────────────────────────────
#define BTN_FORWARD    21
#define BTN_REVERSE    22
#define RELAY_FORWARD   4    // Red wire — clockwise / OPEN
#define RELAY_REVERSE   5    // Green wire — anticlockwise / CLOSE
#define LS_OPEN        18    // White-Blue continuity — open position
#define LS_CLOSE       19    // White-Yellow continuity — close position
#define LED_OPEN       23    // Green LED
#define LED_CLOSE      13    // Red LED

// ── Config button ────────────────────────────────────────────
#define CONFIG_BTN_PIN     2      // Hold 3s to enter config mode
#define CONFIG_HOLD_MS     3000UL
#define CONFIG_TIMEOUT_MS  60000UL

// ── DIP water level sensor config ────────────────────────────
//  ONLY change SENSOR_COUNT (1-6). GPIO order is fixed.
//  First SENSOR_COUNT pins from LEVEL_PINS[] are used.
//  GPIO 34,35 are input-only — external 10K pulldown required.
#define SENSOR_COUNT  4   // ← CHANGE THIS: 1 to 6
#define LED_DATA_PIN  15  // WS2812B addressable LED data pin

// Fixed GPIO order — bottom probe to top probe
const uint8_t LEVEL_PINS[6] = {32, 33, 14, 27, 34, 35};

// Percent table — hardcoded clean values per sensor count
const uint8_t LEVEL_PCT[7][6] = {
  {  0,   0,   0,   0,   0,   0},  // 0 — unused
  {100,   0,   0,   0,   0,   0},  // 1 sensor
  { 50, 100,   0,   0,   0,   0},  // 2 sensors
  { 33,  67, 100,   0,   0,   0},  // 3 sensors
  { 25,  50,  75, 100,   0,   0},  // 4 sensors (default)
  { 20,  40,  60,  80, 100,   0},  // 5 sensors
  { 17,  33,  50,  67,  83, 100},  // 6 sensors
};

// ── RS485 pins ────────────────────────────────────────────────
#define RS485_RX_PIN   16
#define RS485_TX_PIN   17
#define RS485_BAUD     9600

// ── Timing ────────────────────────────────────────────────────
#define FAULT_TIMEOUT_MS        (30UL * 1000UL)    // 30s no LS = fault
#define FAULT_RETRY_INTERVAL_MS (5UL * 60UL * 1000UL)
#define BLINK_INTERVAL_MS       500UL
#define BLINK_INTERVAL_SLOW_MS  1500UL
#define DEBOUNCE_BTN_MS         50UL
#define DEBOUNCE_LEVEL_MS       2000UL
#define LS_CONFIRM_MS           300UL   // LS must stay HIGH this long to confirm position
#define RS485_RESPONSE_DELAY_MS 2
#define RS485_POST_TX_DELAY_MS  5   // Let auto-direction module release bus after TX
#define BOTH_BTN_HOLD_MS        3000UL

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
#define ACK_ALREADY     0x01
#define ACK_FAULT       0x02
#define ACK_LS_ERROR    0x03   // reused as generic rejection
#define ACK_RECOVERY    0x04

#define ERR_BAD_CHECKSUM 0x01
#define ERR_UNKNOWN_CMD  0x02
#define ERR_BAD_PAYLEN   0x03
#define ERR_INVALID_VAL  0x04

#define CAP_CLASS_VALVE      0x01
#define CAP_SENSOR_DIP       0x01
#define CAP_FLAG_HAS_VALVE   0x01
#define CAP_FLAG_HAS_RELAY   0x02
#define CAP_FLAG_HAS_FAULT   0x04

// ── mvsConnect ────────────────────────────────────────────────
MvsConnect device(DEVICE_NAME, FIRMWARE_VERSION);
MvsOTA mvsota;

// ── Preferences ───────────────────────────────────────────────
Preferences prefs;

// ── Runtime config ────────────────────────────────────────────
uint8_t  myAddress  = MY_ADDRESS_DEFAULT;
bool     autoMode   = false;
uint8_t  minPercent = 25;
uint8_t  maxPercent = 75;

// ── Deferred flags ────────────────────────────────────────────
volatile bool    pendingSave       = false;
volatile bool    pendingReboot     = false;
volatile uint8_t pendingNewAddress = 0;

// ── Config mode ───────────────────────────────────────────────
bool          configMode        = false;
bool          configWiFiStarted = false;
unsigned long configStartMs     = 0;
unsigned long configBtnStart    = 0;
bool          configBtnHeld     = false;

// ── RS485 serial ──────────────────────────────────────────────
HardwareSerial rs485(2);

// ── Valve state ───────────────────────────────────────────────
enum ValveState {
  STATE_RECOVERY,   // 0 — unknown position, driving to OPEN to re-home
  STATE_OPENING,    // 1 — relay FWD ON, travelling to open
  STATE_OPEN,       // 2 — confirmed open (from NVS), relay OFF
  STATE_CLOSING,    // 3 — relay REV ON, travelling to close
  STATE_CLOSED,     // 4 — confirmed closed (from NVS), relay OFF
  STATE_FAULT,      // 5 — LS not confirmed within timeout
  STATE_LS_ERROR    // 6 — unused but kept for protocol compatibility
};

ValveState valveState = STATE_RECOVERY;

// ── Saved position (NVS-backed) ───────────────────────────────
// 0=UNKNOWN 1=OPEN 2=CLOSED
// No NVS position tracking — boot always drives OPEN
// RAM valveState is the only position source

// ── LS confirmation debounce (during travel only) ─────────────
bool          lsConfirming      = false;  // currently debouncing LS
bool          lsConfirmIsOpen   = false;  // which LS we are confirming
unsigned long lsConfirmStart    = 0;      // when LS first went HIGH

// ── Fault timer ───────────────────────────────────────────────
unsigned long faultTimerStart  = 0;
bool          faultTimerActive = false;

// ── Fault retry ───────────────────────────────────────────────
unsigned long faultRetryTimerStart   = 0;
bool          faultRetrying          = false;
unsigned long faultRetryAttemptStart = 0;
int           faultRetryCount        = 0;

// ── Relay state tracking ──────────────────────────────────────
bool currentRelayFwd = false;
bool currentRelayRev = false;

// ── Button debounce ───────────────────────────────────────────
struct Debounce {
  bool          lastRaw;
  bool          stableValue;
  unsigned long stableStart;
};

Debounce dbBtnFwd  = {true,  true,  0};
Debounce dbBtnRev  = {true,  true,  0};
Debounce dbLevel[6] = {
  {false, false, 0},
  {false, false, 0},
  {false, false, 0},
  {false, false, 0},
  {false, false, 0},
  {false, false, 0},
};

bool lastBtnFwd = true;
bool lastBtnRev = true;

// ── Both-button hold ──────────────────────────────────────────
unsigned long bothBtnHoldStart = 0;
bool          bothBtnHolding   = false;

// ── DIP sensor values (array) ────────────────────────────────
bool levelActive[6] = {false, false, false, false, false, false};
bool sensorError    = false;
int  confirmedLevel = 0;

// ── Addressable LED ───────────────────────────────────────────
CRGB rgbLeds[1];

// ── RS485 stats ───────────────────────────────────────────────
unsigned long rs485MsgReceived  = 0;
unsigned long rs485MsgIgnored   = 0;
unsigned long rs485BadChecksum  = 0;
unsigned long rs485ResponseSent = 0;

// ============================================================
//  NON-BLOCKING DEBOUNCE
// ============================================================
bool updateDebounce(Debounce &db, bool rawReading, unsigned long debounceMs) {
  if (rawReading != db.lastRaw) {
    db.lastRaw     = rawReading;
    db.stableStart = millis();
  } else {
    if ((millis() - db.stableStart) >= debounceMs) {
      db.stableValue = rawReading;
    }
  }
  return db.stableValue;
}

// ============================================================
//  WATER LEVEL
// ============================================================
int getWaterLevelPercent() {
  return confirmedLevel;
}

void validateSensors() {
  int confirmedIdx = -1;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (levelActive[i]) confirmedIdx = i;
    else break;
  }
  confirmedLevel = (confirmedIdx >= 0) ? LEVEL_PCT[SENSOR_COUNT][confirmedIdx] : 0;
  sensorError = false;
  for (int i = confirmedIdx + 1; i < SENSOR_COUNT; i++) {
    if (levelActive[i]) { sensorError = true; break; }
  }
}

// ============================================================
//  PREFERENCES
// ============================================================
void loadPreferences() {
  prefs.begin("senseflow", true);
  myAddress   = prefs.getUChar("devid",    MY_ADDRESS_DEFAULT);
  autoMode    = prefs.getBool ("automode", false);
  minPercent  = prefs.getUChar("minpct",   25);
  maxPercent  = prefs.getUChar("maxpct",   75);
  prefs.end();

  if (myAddress < 1 || myAddress > 20) myAddress = MY_ADDRESS_DEFAULT;
  uint8_t defaultMin = LEVEL_PCT[SENSOR_COUNT][0];
  uint8_t defaultMax = LEVEL_PCT[SENSOR_COUNT][SENSOR_COUNT - 1];
  if (!isValidPercent(minPercent)) minPercent = defaultMin;
  if (!isValidPercent(maxPercent)) maxPercent = defaultMax;
  if (minPercent >= maxPercent) { minPercent = defaultMin; maxPercent = defaultMax; }
}

void savePreferences() {
  prefs.begin("senseflow", false);
  prefs.putUChar("devid",    myAddress);
  prefs.putBool ("automode", autoMode);
  prefs.putUChar("minpct",   minPercent);
  prefs.putUChar("maxpct",   maxPercent);
  prefs.end();
}


// ============================================================
//  VALIDATE PERCENT — checks against LEVEL_PCT table
// ============================================================
bool isValidPercent(uint8_t pct) {
  if (pct == 0) return true;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (LEVEL_PCT[SENSOR_COUNT][i] == pct) return true;
  }
  return false;
}

// ============================================================
//  AUTO MODE EVALUATOR
// ============================================================
void evaluateAutoMode() {
  if (!autoMode) return;
  if (sensorError) return;
  if (valveState != STATE_OPEN && valveState != STATE_CLOSED) return;

  if (valveState == STATE_CLOSED && confirmedLevel <= minPercent) {
    Serial.printf("[AUTO] Level %d%% <= min %d%% - opening\n", confirmedLevel, minPercent);
    executeValveCommand('O');
    return;
  }
  if (valveState == STATE_OPEN && confirmedLevel >= maxPercent) {
    Serial.printf("[AUTO] Level %d%% >= max %d%% - closing\n", confirmedLevel, maxPercent);
    executeValveCommand('C');
    return;
  }
}

// ============================================================
//  ADDRESSABLE LED — water level colour ONLY
//  Red (0%) → Orange → Yellow → Green (100%)
// ============================================================
void updateAddressableLED() {
  int lvl = confirmedLevel;
  uint8_t r, g;
  if (lvl >= 50) {
    r = (uint8_t)((100 - lvl) * 255 / 50);
    g = 200;
  } else {
    r = 255;
    g = (uint8_t)(lvl * 200 / 50);
  }
  rgbLeds[0] = CRGB(r, g, 0);
  FastLED_min<LED_DATA_PIN>.show();
}

// ============================================================
//  STATE NAME
// ============================================================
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

// ============================================================
//  LED HELPER
// ============================================================
void updateLEDs() {
  bool fastBlink = (millis() / BLINK_INTERVAL_MS) % 2;
  bool slowBlink = (millis() / BLINK_INTERVAL_SLOW_MS) % 2;

  switch (valveState) {
    case STATE_OPEN:
      digitalWrite(LED_OPEN,  HIGH);
      digitalWrite(LED_CLOSE, LOW);
      break;
    case STATE_CLOSED:
      digitalWrite(LED_OPEN,  LOW);
      digitalWrite(LED_CLOSE, HIGH);
      break;
    case STATE_OPENING:
    case STATE_RECOVERY:
      digitalWrite(LED_OPEN,  fastBlink);
      digitalWrite(LED_CLOSE, LOW);
      break;
    case STATE_CLOSING:
      digitalWrite(LED_OPEN,  LOW);
      digitalWrite(LED_CLOSE, fastBlink);
      break;
    case STATE_FAULT:
      if (faultRetrying) {
        digitalWrite(LED_OPEN,  slowBlink);
        digitalWrite(LED_CLOSE, HIGH);
      } else {
        digitalWrite(LED_OPEN,  fastBlink);
        digitalWrite(LED_CLOSE, fastBlink);
      }
      break;
    case STATE_LS_ERROR:
      digitalWrite(LED_OPEN,  slowBlink);
      digitalWrite(LED_CLOSE, slowBlink);
      break;
  }
}

// ============================================================
//  RELAY HELPER
// ============================================================
void setRelays(bool fwd, bool rev) {
  if (fwd && rev) {
    digitalWrite(RELAY_FORWARD, LOW);
    digitalWrite(RELAY_REVERSE, LOW);
    currentRelayFwd = false;
    currentRelayRev = false;
    Serial.println("[ERROR] Both relays requested - blocking both");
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

// ============================================================
//  START TRAVEL — sets relay, saves moving flag, resets LS debounce
// ============================================================
void startTravel(bool opening) {
  // No NVS position tracking — RAM only
  // Boot always drives OPEN so position is always known after boot
  lsConfirming    = false;
  lsConfirmIsOpen = opening;
  lsConfirmStart  = 0;
  faultTimerStart  = millis();
  faultTimerActive = true;
  if (opening) {
    setRelays(true, false);
    Serial.println("[VALVE] Starting OPEN travel");
  } else {
    setRelays(false, true);
    Serial.println("[VALVE] Starting CLOSE travel");
  }
}

// ============================================================
//  VALVE COMMAND — shared by serial, buttons, RS485
// ============================================================
uint8_t executeValveCommand(char cmd) {
  if (cmd == 'O' || cmd == 'o') {
    if      (valveState == STATE_FAULT)    return ACK_FAULT;
    else if (valveState == STATE_RECOVERY) return ACK_RECOVERY;
    else if (valveState == STATE_OPENING) return ACK_ALREADY;
    else if (valveState == STATE_OPEN) {
      // RAM says OPEN — pulse verify before accepting
      if (pulseVerify(true)) return ACK_ALREADY;
      // Mismatch — valve not actually open — drive it
      Serial.println("[VERIFY] RAM=OPEN but LS disagrees — driving OPEN");
      valveState = STATE_OPENING;
      startTravel(true);
      updateLEDs();
      return ACK_EXECUTED;
    } else {
      valveState = STATE_OPENING;
      startTravel(true);
      updateLEDs();
      return ACK_EXECUTED;
    }
  }
  if (cmd == 'C' || cmd == 'c') {
    if      (valveState == STATE_FAULT)    return ACK_FAULT;
    else if (valveState == STATE_RECOVERY) return ACK_RECOVERY;
    else if (valveState == STATE_CLOSING)  return ACK_ALREADY;
    else if (valveState == STATE_CLOSED) {
      // RAM says CLOSED — pulse verify before accepting
      if (pulseVerify(false)) return ACK_ALREADY;
      // Mismatch — valve not actually closed — drive it
      Serial.println("[VERIFY] RAM=CLOSED but LS disagrees — driving CLOSE");
      valveState = STATE_CLOSING;
      startTravel(false);
      updateLEDs();
      return ACK_EXECUTED;
    } else {
      valveState = STATE_CLOSING;
      startTravel(false);
      updateLEDs();
      return ACK_EXECUTED;
    }
  }
  return ACK_EXECUTED;
}

// ============================================================
//  CONFIRM POSITION — called when LS debounce completes
// ============================================================
// ============================================================
//  PULSE VERIFY — short 100ms relay pulse to check LS
//  Used when valve command received but RAM says already there
//  Returns true if LS confirms position, false if mismatch
//  Safe: if valve IS at position, optocoupler blocks motor
//        internal relay just activates → LS reads immediately
// ============================================================
bool pulseVerify(bool checkOpen) {
  // Apply relay briefly
  if (checkOpen) setRelays(true, false);
  else           setRelays(false, true);

  // Poll LS for up to 100ms
  unsigned long t = millis();
  bool confirmed = false;
  while (millis() - t < 100) {
    bool ls = checkOpen ? digitalRead(LS_OPEN) : digitalRead(LS_CLOSE);
    if (ls) { confirmed = true; break; }
    delay(5);
  }

  setRelays(false, false);  // always release relay after pulse
  Serial.printf("[PULSE] Check %s → %s\n",
    checkOpen ? "OPEN" : "CLOSE",
    confirmed ? "CONFIRMED" : "MISMATCH");
  return confirmed;
}

void confirmPosition(bool isOpen) {
  setRelays(false, false);           // relay OFF — motor stopped by optocoupler
  // Position confirmed — update RAM only, no NVS needed
  faultTimerActive = false;
  lsConfirming     = false;
  faultRetrying    = false;
  faultRetryCount  = 0;
  valveState = isOpen ? STATE_OPEN : STATE_CLOSED;
  Serial.printf("[VALVE] Position CONFIRMED: %s\n", isOpen ? "OPEN" : "CLOSED");
}

// ============================================================
//  TRAVEL MONITOR — called every loop() tick during OPENING/CLOSING
//  Reads LS, debounces, confirms position or triggers fault
// ============================================================
void monitorTravel(bool opening) {
  // Read the relevant LS pin (only meaningful while relay is ON)
  bool lsReading = opening ? digitalRead(LS_OPEN) : digitalRead(LS_CLOSE);

  if (lsReading) {
    // LS is HIGH — start or continue debounce
    if (!lsConfirming) {
      lsConfirming   = true;
      lsConfirmStart = millis();
      Serial.println("[LS] Signal HIGH — debouncing...");
    } else {
      if ((millis() - lsConfirmStart) >= LS_CONFIRM_MS) {
        // 300ms continuous HIGH — position confirmed
        confirmPosition(opening);
        return;
      }
    }
  } else {
    // LS went LOW — false trigger or noise, reset debounce
    if (lsConfirming) {
      Serial.println("[LS] Signal dropped — debounce reset");
      lsConfirming = false;
    }
  }

  // Check fault timeout — LS not confirmed within FAULT_TIMEOUT_MS
  if (faultTimerActive && (millis() - faultTimerStart) >= FAULT_TIMEOUT_MS) {
    Serial.println("[FAULT] LS not confirmed within timeout");
    setRelays(false, false);
    faultTimerActive     = false;
    lsConfirming         = false;
    faultRetrying        = false;
    faultRetryCount      = 0;
    faultRetryTimerStart = millis();
    valveState           = STATE_FAULT;
  }
}

// ============================================================
//  FAULT STATE HANDLER
// ============================================================
void handleFaultState(bool opening) {
  if (!faultRetrying) {
    if ((millis() - faultRetryTimerStart) >= FAULT_RETRY_INTERVAL_MS) {
      faultRetryCount++;
      faultRetrying        = true;
      faultRetryAttemptStart = millis();
      Serial.printf("[FAULT] Retry #%d\n", faultRetryCount);
      // Retry in same direction as last command
      startTravel(opening);
      valveState = opening ? STATE_OPENING : STATE_CLOSING;
    }
  }
}

// ============================================================
//  AUTO EXIT CONFIRMATION FLASH
// ============================================================
void flashAutoExitConfirm() {
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_OPEN,  HIGH); digitalWrite(LED_CLOSE, LOW);  delay(120);
    digitalWrite(LED_OPEN,  LOW);  digitalWrite(LED_CLOSE, HIGH); delay(120);
  }
  digitalWrite(LED_OPEN,  LOW);
  digitalWrite(LED_CLOSE, LOW);
}

// ============================================================
//  RS485 CHECKSUM
// ============================================================
uint8_t computeChecksum(uint8_t deviceId, uint8_t cmd,
                        uint8_t payLen, uint8_t *payload) {
  uint8_t xor_ = deviceId ^ cmd ^ payLen;
  for (uint8_t i = 0; i < payLen; i++) xor_ ^= payload[i];
  return xor_;
}

// ============================================================
//  RS485 SEND
// ============================================================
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
  uint8_t payload[1] = { errCode };
  rs485Send(CMD_ERROR, payload, 1);
}

// ============================================================
//  RS485 PROCESS INCOMING
// ============================================================
void rs485ProcessIncoming() {
  // Byte-sync: skip any bytes that aren't the master header
  while (rs485.available() > 0 && rs485.peek() != MASTER_HEADER) {
    rs485.read();  // discard non-header bytes (other slave responses, noise)
  }

  if (rs485.available() < 5) return;

  uint8_t header = rs485.read();
  if (header != MASTER_HEADER) return;

  unsigned long addrWait = millis();
  while (rs485.available() < 1 && millis() - addrWait < 10);
  if (rs485.available() < 1) return;

  uint8_t deviceId = rs485.read();
  if (deviceId != myAddress) {
    delay(5);  // Let the rest of the frame pass on the bus
    while (rs485.available()) rs485.read();
    rs485MsgIgnored++;
    return;
  }

  unsigned long wait = millis();
  while (rs485.available() < 2 && millis() - wait < 20);
  if (rs485.available() < 2) { while (rs485.available()) rs485.read(); return; }

  uint8_t cmd    = rs485.read();
  uint8_t payLen = rs485.read();

  if (payLen > 8) {
    while (rs485.available()) rs485.read();
    rs485SendError(ERR_BAD_PAYLEN);
    return;
  }

  uint8_t totalRemaining = payLen + 1;
  wait = millis();
  while ((uint8_t)rs485.available() < totalRemaining && millis() - wait < 30);
  if ((uint8_t)rs485.available() < totalRemaining) {
    while (rs485.available()) rs485.read();
    return;
  }

  uint8_t payload[8] = {0};
  for (uint8_t i = 0; i < payLen; i++) payload[i] = rs485.read();
  uint8_t receivedChk = rs485.read();
  while (rs485.available()) rs485.read();

  uint8_t expectedChk = computeChecksum(deviceId, cmd, payLen, payload);
  if (receivedChk != expectedChk) {
    rs485BadChecksum++;
    rs485SendError(ERR_BAD_CHECKSUM);
    return;
  }

  rs485MsgReceived++;
  Serial.printf("[RS485] CMD 0x%02X (#%lu)\n", cmd, rs485MsgReceived);

  switch (cmd) {

    case CMD_PING: {
      uint8_t resp[4] = {
        CAP_CLASS_VALVE,
        CAP_SENSOR_DIP,
        SENSOR_COUNT,
        CAP_FLAG_HAS_VALVE | CAP_FLAG_HAS_RELAY | CAP_FLAG_HAS_FAULT
      };
      rs485Send(CMD_PONG, resp, 4);
      break;
    }

    case CMD_GET_STATUS: {
      uint8_t vState = (uint8_t)valveState;
      uint8_t sBits  = 0;
      for (int i = 0; i < SENSOR_COUNT && i < 6; i++) {
        if (levelActive[i]) sBits |= (1 << i);
      }
      uint8_t flags = 0;
      if (sensorError)     flags |= (1 << 0);
      if (faultRetrying)   flags |= (1 << 1);
      if (currentRelayFwd) flags |= (1 << 2);
      if (currentRelayRev) flags |= (1 << 3);
      if (autoMode)        flags |= (1 << 4);
      uint8_t resp[4] = { vState, sBits, (uint8_t)confirmedLevel, flags };
      rs485Send(CMD_STATUS_RESP, resp, 4);
      break;
    }

    case CMD_VALVE_OPEN: {
      uint8_t result = executeValveCommand('O');
      uint8_t resp[1] = { result };
      rs485Send(CMD_ACK, resp, 1);
      break;
    }

    case CMD_VALVE_CLOSE: {
      uint8_t result = executeValveCommand('C');
      uint8_t resp[1] = { result };
      rs485Send(CMD_ACK, resp, 1);
      break;
    }

    case CMD_SET_MIN_LEVEL: {
      if (payLen < 1) { rs485SendError(ERR_BAD_PAYLEN); break; }
      uint8_t val = payload[0];
      if (!isValidPercent(val) || val >= maxPercent) {
        rs485SendError(ERR_INVALID_VAL); break;
      }
      minPercent  = val;
      pendingSave = true;
      uint8_t resp[1] = { ACK_EXECUTED };
      rs485Send(CMD_ACK, resp, 1);
      break;
    }

    case CMD_SET_MAX_LEVEL: {
      if (payLen < 1) { rs485SendError(ERR_BAD_PAYLEN); break; }
      uint8_t val = payload[0];
      if (!isValidPercent(val) || val <= minPercent) {
        rs485SendError(ERR_INVALID_VAL); break;
      }
      maxPercent  = val;
      pendingSave = true;
      uint8_t resp[1] = { ACK_EXECUTED };
      rs485Send(CMD_ACK, resp, 1);
      break;
    }

    case CMD_SET_AUTO_MODE: {
      if (payLen < 1) { rs485SendError(ERR_BAD_PAYLEN); break; }
      autoMode    = (payload[0] != 0);
      pendingSave = true;
      uint8_t resp[1] = { ACK_EXECUTED };
      rs485Send(CMD_ACK, resp, 1);
      break;
    }

    case CMD_GET_CONFIG: {
      uint8_t resp[3] = { minPercent, maxPercent, autoMode ? 1u : 0u };
      rs485Send(CMD_CONFIG_RESP, resp, 3);
      break;
    }

    default: {
      rs485SendError(ERR_UNKNOWN_CMD);
      break;
    }
  }
}

// ============================================================
//  SERIAL COMMAND HANDLER
// ============================================================
void handleCommand(char cmd) {
  switch (cmd) {
    case 'O': case 'o': {
      uint8_t r = executeValveCommand('O');
      if      (r == ACK_EXECUTED) Serial.println("[CMD] Opening...");
      else if (r == ACK_ALREADY)  Serial.println("[CMD] Already OPEN/OPENING");
      else if (r == ACK_FAULT)    Serial.println("[CMD] FAULT - R to reset");
      else if (r == ACK_RECOVERY) Serial.println("[CMD] RECOVERY - wait");
      break;
    }
    case 'C': case 'c': {
      uint8_t r = executeValveCommand('C');
      if      (r == ACK_EXECUTED) Serial.println("[CMD] Closing...");
      else if (r == ACK_ALREADY)  Serial.println("[CMD] Already CLOSED/CLOSING");
      else if (r == ACK_FAULT)    Serial.println("[CMD] FAULT - R to reset");
      else if (r == ACK_RECOVERY) Serial.println("[CMD] RECOVERY - wait");
      break;
    }
    case 'S': case 's':
      Serial.println("-----------------------------");
      Serial.print  ("  Address     : "); Serial.println(myAddress);
      Serial.print  ("  State       : "); Serial.println(stateName(valveState));
      Serial.print  ("  Relay FWD   : "); Serial.println(currentRelayFwd ? "ON" : "OFF");
      Serial.print  ("  Relay REV   : "); Serial.println(currentRelayRev ? "ON" : "OFF");
      Serial.print  ("  LS Open pin : "); Serial.println(digitalRead(LS_OPEN)  ? "HIGH" : "LOW");
      Serial.print  ("  LS Close pin: "); Serial.println(digitalRead(LS_CLOSE) ? "HIGH" : "LOW");
      Serial.print  ("  LS confirming: "); Serial.println(lsConfirming ? "YES" : "NO");
      for (int i = 0; i < SENSOR_COUNT; i++) {
        uint8_t pct = LEVEL_PCT[SENSOR_COUNT][i];
        Serial.printf("  %3d%% sensor  : ", pct);
        Serial.print(levelActive[i] ? "WET" : "DRY");
        if (levelActive[i] && confirmedLevel < pct) Serial.print(" <-- SENSOR ERROR");
        Serial.println();
      }
      Serial.print  ("  Water level : "); Serial.print(confirmedLevel);
      Serial.println(sensorError ? "% (SENSOR ERROR)" : "% (valid)");
      Serial.println("  -- Auto mode --");
      Serial.print  ("  Auto Mode   : "); Serial.println(autoMode ? "ON" : "OFF");
      Serial.print  ("  Min         : "); Serial.print(minPercent); Serial.println("%");
      Serial.print  ("  Max         : "); Serial.print(maxPercent); Serial.println("%");
      Serial.println("  -- RS485 --");
      Serial.print  ("  Received    : "); Serial.println(rs485MsgReceived);
      Serial.print  ("  Ignored     : "); Serial.println(rs485MsgIgnored);
      Serial.print  ("  Bad chksum  : "); Serial.println(rs485BadChecksum);
      Serial.print  ("  Sent        : "); Serial.println(rs485ResponseSent);
      Serial.println("-----------------------------");
      break;
    case 'R': case 'r':
      if (valveState == STATE_FAULT) {
        Serial.println("[CMD] Reset fault - driving OPEN");
        faultRetrying = false; faultRetryCount = 0; faultTimerActive = false;
        valveState = STATE_RECOVERY;
        startTravel(true);
      } else {
        Serial.println("[CMD] Not in fault state");
      }
      break;
    default:
      Serial.println("[CMD] O=open C=close S=status R=reset");
      break;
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
    vTaskDelay(1);  // 1 tick (~1ms)
  }
}

void handleSerial() {
  while (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == '\n' || cmd == '\r') continue;
    Serial.print("[SERIAL] "); Serial.println(cmd);
    handleCommand(cmd);
  }
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);

  pinMode(BTN_FORWARD,   INPUT_PULLUP);
  pinMode(BTN_REVERSE,   INPUT_PULLUP);
  pinMode(RELAY_FORWARD, OUTPUT);
  pinMode(RELAY_REVERSE, OUTPUT);
  pinMode(LS_OPEN,       INPUT_PULLDOWN);
  pinMode(LS_CLOSE,      INPUT_PULLDOWN);
  pinMode(LED_OPEN,      OUTPUT);
  pinMode(LED_CLOSE,     OUTPUT);
  for (int i = 0; i < SENSOR_COUNT; i++) {
    pinMode(LEVEL_PINS[i], INPUT_PULLDOWN);
  }
  FASTLED_MIN_SETUP(LED_DATA_PIN, rgbLeds, 1);
  FastLED_min<LED_DATA_PIN>.setBrightness(80);
  rgbLeds[0] = CRGB::Red;
  FastLED_min<LED_DATA_PIN>.show();

  digitalWrite(RELAY_FORWARD, LOW);
  digitalWrite(RELAY_REVERSE, LOW);
  currentRelayFwd = false;
  currentRelayRev = false;
  digitalWrite(LED_OPEN,  LOW);
  digitalWrite(LED_CLOSE, LOW);

  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  loadPreferences();

  Serial.println("============================================");
  Serial.println("  SenseFlow 24V Valve Controller");
  Serial.printf ("  Address : %d\n", myAddress);
  Serial.println("  Version : " FIRMWARE_VERSION);
  Serial.println("  Code    : " FIRMWARE_CODE);
  Serial.printf ("  AutoMode: %s\n", autoMode ? "ON" : "OFF");
  Serial.printf ("  Min/Max : %d%% / %d%%\n", minPercent, maxPercent);
  Serial.println("  O=open  C=close  S=status  R=reset");
  Serial.println("  Hold GPIO2 3s = config mode");
  Serial.println("============================================");

  // Config button
  pinMode(CONFIG_BTN_PIN, INPUT_PULLUP);

  // Start WiFi briefly to initialize MvsConnect, then turn off
  WiFi.mode(WIFI_AP);
  WiFi.softAP("_init_", AP_PASSWORD);

  // ── Determine boot state from NVS ─────────────────────────
  valveState = STATE_RECOVERY;
  Serial.println("[BOOT] Driving OPEN to establish position");
  startTravel(true);

  // ── mvsConnect ────────────────────────────────────────────
  device.setCustomHTML([]() {
    int level = getWaterLevelPercent();

    String color;
    if      (valveState == STATE_OPEN)     color = "#27ae60";
    else if (valveState == STATE_CLOSED)   color = "#e74c3c";
    else if (valveState == STATE_FAULT)    color = "#e67e22";
    else                                   color = "#3498db";

    String barColor;
    if      (level >= 75) barColor = "#27ae60";
    else if (level >= 50) barColor = "#f39c12";
    else if (level >= 25) barColor = "#e67e22";
    else                  barColor = "#e74c3c";

    String html = "";

    // Fetch-based live update
    html += "<script>";
    html += "function sfUpdate(){";
    html += "  fetch('/sstatus')";
    html += "  .then(function(r){return r.json();})";
    html += "  .then(function(d){";
    html += "    var vs=document.getElementById('sf-valve-state');";
    html += "    var vc=document.getElementById('sf-valve-color');";
    html += "    var lv=document.getElementById('sf-level-val');";
    html += "    var lb=document.getElementById('sf-level-bar');";
    // sensor dots updated via d.sensors array
    html += "    var se=document.getElementById('sf-sensor-err');";
    html += "    var am=document.getElementById('sf-auto-badge');";
    html += "    var ab=document.getElementById('sf-auto-btn');";
    html += "    var ton=document.getElementById('sf-thresh-on');";
    html += "    var tof=document.getElementById('sf-thresh-off');";
    html += "    if(vs) vs.textContent=d.state;";
    html += "    if(vc) vc.style.color=d.stateColor;";
    html += "    if(lv) lv.textContent=d.level+'%';";
    html += "    if(lb) lb.style.width=d.level+'%';";
    html += "    if(d.sensors){for(var i=0;i<d.sensors.length;i++){";
    html += "      var dot=document.getElementById('sf-d'+i);";
    html += "      if(dot) dot.style.background=d.sensors[i]?'#27ae60':'#ddd';";
    html += "    }}";
    html += "    if(se) se.style.display=d.sensorErr?'block':'none';";
    html += "    if(am) { am.textContent=d.autoMode?'AUTO ON':'AUTO OFF'; am.style.background=d.autoMode?'#27ae60':'#aaa'; }";
    html += "    if(ab){ ab.textContent=d.autoMode?'ON':'OFF'; ab.style.background=d.autoMode?'#27ae60':'#ccc'; }";
    html += "    if(ton) ton.style.display=d.autoMode?'block':'none';";
    html += "    if(tof) tof.style.display=d.autoMode?'none':'block';";
    html += "  })";
    html += "  .catch(function(){});";
    html += "}";
    html += "setInterval(sfUpdate,3000); sfUpdate();";
    html += "</script>";

    html += "<div style='font-family:sans-serif;max-width:340px;margin:0 auto;'>";

    // Valve state card
    html += "<div style='background:#fff;border-radius:12px;padding:20px;"
            "margin-bottom:12px;box-shadow:0 2px 8px rgba(0,0,0,0.1);text-align:center;'>";
    html += "<div style='font-size:12px;color:#888;margin-bottom:4px;'>VALVE 24V &bull; ID: ";
    html += String(myAddress) + "</div>";
    html += "<div id='sf-valve-color' style='font-size:36px;font-weight:bold;color:" + color + ";'>";
    html += "<span id='sf-valve-state'>" + stateName(valveState) + "</span></div>";
    if (valveState == STATE_FAULT) {
      html += "<div style='font-size:12px;color:#e67e22;margin-top:6px;'>";
      if (faultRetrying) {
        html += "Retrying #" + String(faultRetryCount);
      } else {
        unsigned long waitRem = (FAULT_RETRY_INTERVAL_MS -
                                 (millis() - faultRetryTimerStart)) / 1000;
        html += "Next retry in " + String(waitRem) + "s";
      }
      html += "</div>";
    }
    html += "</div>";

    // Water level card
    html += "<div style='background:#fff;border-radius:12px;padding:20px;"
            "box-shadow:0 2px 8px rgba(0,0,0,0.1);text-align:center;'>";
    html += "<div style='font-size:12px;color:#888;margin-bottom:4px;'>WATER LEVEL</div>";
    html += "<div style='font-size:36px;font-weight:bold;color:" + barColor + ";'>";
    html += "<span id='sf-level-val'>" + String(level) + "%</span></div>";
    html += "<div style='background:#ecf0f1;border-radius:8px;height:16px;"
            "margin:12px 0 8px;overflow:hidden;'>";
    html += "<div id='sf-level-bar' style='background:" + barColor + ";width:" + String(level) + "%;"
            "height:16px;border-radius:8px;'></div></div>";
    html += "<div style='display:flex;justify-content:space-between;font-size:11px;color:#aaa;'>";
    for (int i = 0; i < SENSOR_COUNT; i++) {
      html += "<span>" + String(LEVEL_PCT[SENSOR_COUNT][i]) + "%</span>";
    }
    html += "</div>";
    html += "<div style='display:flex;justify-content:space-between;margin-top:4px;'>";
    for (int i = 0; i < SENSOR_COUNT; i++) {
      html += "<span id='sf-d" + String(i) + "' style='width:18px;height:18px;border-radius:50%;";
      html += "display:inline-block;background:";
      html += (levelActive[i] ? "#27ae60" : "#ddd");
      html += ";'></span>";
    }
    html += "</div>";
    html += "<div id='sf-sensor-err' style='margin-top:10px;padding:7px 10px;background:#fff3e0;"
            "border-radius:8px;border-left:3px solid #e67e22;text-align:left;display:";
    html += sensorError ? "block" : "none";
    html += ";'>";
    html += "<span style='color:#e67e22;font-size:12px;font-weight:bold;'>&#9888; SENSOR ERROR</span>";
    html += "<span style='color:#888;font-size:11px;'> &mdash; confirmed: " + String(confirmedLevel) + "%</span></div>";
    html += "</div>";

    // Auto mode card
    html += "<div style='background:#fff;border-radius:12px;padding:16px;"
            "margin-top:12px;box-shadow:0 2px 8px rgba(0,0,0,0.1);'>";
    html += "<div style='font-size:12px;color:#888;margin-bottom:10px;font-weight:bold;'>AUTO CONTROL</div>";
    html += "<div style='display:flex;justify-content:space-between;align-items:center;margin-bottom:12px;'>";
    html += "<span style='font-size:14px;color:#333;'>Auto Mode</span>";
    html += "<form method='POST' action='/sset' style='margin:0;'>";
    html += "<input type='hidden' name='automode' value='" + String(autoMode ? "0" : "1") + "'>";
    html += "<button id='sf-auto-btn' type='submit' style='padding:6px 18px;border-radius:20px;border:none;cursor:pointer;font-size:13px;font-weight:bold;background:";
    html += autoMode ? "#27ae60" : "#ccc";
    html += ";color:#fff;'>" + String(autoMode ? "ON" : "OFF") + "</button>";
    html += "</form></div>";

    String dispOn  = autoMode ? "block" : "none";
    String dispOff = autoMode ? "none"  : "block";

    html += "<div id='sf-thresh-on' style='display:" + dispOn + ";'>";
    html += "<div style='display:flex;gap:10px;'>";
    html += "<form method='POST' action='/sset' style='flex:1;'>";
    html += "<div style='font-size:11px;color:#888;margin-bottom:4px;'>Open below</div>";
    html += "<select name='minpct' id='sel-min' onchange='sfHilite(this,\"btn-min\")'";
    html += " style='width:100%;padding:6px;border-radius:8px;border:1px solid #ddd;font-size:13px;'>";
    for (int i = 0; i < SENSOR_COUNT; i++) {
      uint8_t pv = LEVEL_PCT[SENSOR_COUNT][i];
      html += "<option value='" + String(pv) + "'";
      if (pv == minPercent) html += " selected";
      html += ">" + String(pv) + "%</option>";
    }
    html += "</select>";
    html += "<button id='btn-min' type='submit' style='width:100%;margin-top:6px;padding:6px;border-radius:8px;border:none;"
            "background:#3498db;color:#fff;font-size:12px;cursor:pointer;transition:background 0.2s;'>Set Min</button>";
    html += "</form>";
    html += "<form method='POST' action='/sset' style='flex:1;'>";
    html += "<div style='font-size:11px;color:#888;margin-bottom:4px;'>Close above</div>";
    html += "<select name='maxpct' id='sel-max' onchange='sfHilite(this,\"btn-max\")'";
    html += " style='width:100%;padding:6px;border-radius:8px;border:1px solid #ddd;font-size:13px;'>";
    for (int i = 0; i < SENSOR_COUNT; i++) {
      uint8_t pv = LEVEL_PCT[SENSOR_COUNT][i];
      html += "<option value='" + String(pv) + "'";
      if (pv == maxPercent) html += " selected";
      html += ">" + String(pv) + "%</option>";
    }
    html += "</select>";
    html += "<button id='btn-max' type='submit' style='width:100%;margin-top:6px;padding:6px;border-radius:8px;border:none;"
            "background:#3498db;color:#fff;font-size:12px;cursor:pointer;transition:background 0.2s;'>Set Max</button>";
    html += "</form>";
    html += "<script>function sfHilite(sel,btnId){"
            "var btn=document.getElementById(btnId);"
            "if(btn){btn.style.background='#e67e22';btn.textContent='Save!';}}"
            "</script>";
    html += "</div></div>";

    html += "<div id='sf-thresh-off' style='display:" + dispOff + ";font-size:12px;color:#aaa;'>";
    html += "Open below: <b>" + String(minPercent) + "%</b>"
            " &nbsp; Close above: <b>" + String(maxPercent) + "%</b>";
    html += "</div>";
    html += "</div>";

    // Device settings card
    html += "<div style='background:#fff;border-radius:12px;padding:16px;"
            "margin-top:12px;box-shadow:0 2px 8px rgba(0,0,0,0.1);'>";
    html += "<div style='font-size:12px;color:#888;margin-bottom:10px;font-weight:bold;'>DEVICE SETTINGS</div>";
    html += "<form method='POST' action='/sset'>";
    html += "<div style='font-size:11px;color:#888;margin-bottom:4px;'>Device ID</div>";
    html += "<select name='devid' style='width:100%;padding:6px;border-radius:8px;border:1px solid #ddd;font-size:13px;margin-bottom:8px;'>";
    for (int i = 1; i <= 20; i++) {
      html += "<option value='" + String(i) + "'";
      if (i == myAddress) html += " selected";
      html += ">ID " + String(i) + (i == myAddress ? " (current)" : "") + "</option>";
    }
    html += "</select>";
    html += "<div style='font-size:10px;color:#e67e22;margin-bottom:8px;'>"
            "&#9888; Device will reboot after saving.</div>";
    html += "<button type='submit' style='width:100%;padding:8px;border-radius:8px;"
            "border:none;background:#e74c3c;color:#fff;font-size:13px;cursor:pointer;font-weight:bold;'>"
            "Save &amp; Reboot</button>";
    html += "</form></div>";

    // Footer
    html += "<div style='text-align:center;font-size:10px;color:#bbb;margin-top:10px;'>";
    html += "<span id='sf-auto-badge' style='display:inline-block;padding:2px 8px;border-radius:10px;margin-bottom:4px;font-size:10px;font-weight:bold;color:#fff;background:";
    html += autoMode ? "#27ae60" : "#aaa";
    html += ";'>" + String(autoMode ? "AUTO ON" : "AUTO OFF") + "</span><br>";
    html += FIRMWARE_CODE " v" FIRMWARE_VERSION " &bull; live 3s";
    html += "</div></div>";
    return html;
  });

  device.begin();

  // /sstatus — JSON for live DOM update
  device.addEndpoint("/sstatus", [&]() {
    WebServer* server = device.getServer();
    String stateColor;
    if      (valveState == STATE_OPEN)     stateColor = "#27ae60";
    else if (valveState == STATE_CLOSED)   stateColor = "#e74c3c";
    else if (valveState == STATE_FAULT)    stateColor = "#e67e22";
    else                                   stateColor = "#3498db";
    String json = "{";
    json += "\"state\":\"" + stateName(valveState) + "\",";
    json += "\"stateColor\":\"" + stateColor + "\",";
    json += "\"level\":" + String(confirmedLevel) + ",";
    json += "\"sensors\":[";
    for (int i = 0; i < SENSOR_COUNT; i++) {
      json += levelActive[i] ? "true" : "false";
      if (i < SENSOR_COUNT - 1) json += ",";
    }
    json += "],";
    json += "\"sensorCount\":" + String(SENSOR_COUNT) + ",";
    json += "\"sensorErr\":" + String(sensorError ? "true" : "false") + ",";
    json += "\"autoMode\":" + String(autoMode ? "true" : "false");
    json += "}";
    server->send(200, "application/json", json);
  });

  // /sset — UI form handler
  device.addEndpoint("/sset", [&]() {
    WebServer* server = device.getServer();

    if (server->hasArg("automode")) {
      autoMode    = (server->arg("automode").toInt() != 0);
      pendingSave = true;
      Serial.printf("[UI] autoMode = %s\n", autoMode ? "ON" : "OFF");
    }
    if (server->hasArg("minpct")) {
      int val = server->arg("minpct").toInt();
      if (!isValidPercent((uint8_t)val)) {
        server->send(200, "text/html",
          "<html><head><meta http-equiv='refresh' content='2;url=/'></head>"
          "<body style='background:#1a252f;color:#e74c3c;font-family:sans-serif;"
          "text-align:center;padding-top:40px;'>"
          "<p>&#9888; Invalid value.</p></body></html>");
        return;
      }
      if ((uint8_t)val >= maxPercent) {
        server->send(200, "text/html",
          "<html><head><meta http-equiv='refresh' content='2;url=/'></head>"
          "<body style='background:#1a252f;color:#e74c3c;font-family:sans-serif;"
          "text-align:center;padding-top:40px;'>"
          "<p>&#9888; Open below must be less than Close above (" + String(maxPercent) + "%).</p></body></html>");
        return;
      }
      minPercent  = (uint8_t)val;
      pendingSave = true;
      Serial.printf("[UI] minPercent = %d\n", minPercent);
    }
    if (server->hasArg("maxpct")) {
      int val = server->arg("maxpct").toInt();
      if (!isValidPercent((uint8_t)val)) {
        server->send(200, "text/html",
          "<html><head><meta http-equiv='refresh' content='2;url=/'></head>"
          "<body style='background:#1a252f;color:#e74c3c;font-family:sans-serif;"
          "text-align:center;padding-top:40px;'>"
          "<p>&#9888; Invalid value.</p></body></html>");
        return;
      }
      if ((uint8_t)val <= minPercent) {
        server->send(200, "text/html",
          "<html><head><meta http-equiv='refresh' content='2;url=/'></head>"
          "<body style='background:#1a252f;color:#e74c3c;font-family:sans-serif;"
          "text-align:center;padding-top:40px;'>"
          "<p>&#9888; Close above must be greater than Open below (" + String(minPercent) + "%).</p></body></html>");
        return;
      }
      maxPercent  = (uint8_t)val;
      pendingSave = true;
      Serial.printf("[UI] maxPercent = %d\n", maxPercent);
    }
    if (server->hasArg("devid")) {
      int val = server->arg("devid").toInt();
      if (val >= 1 && val <= 20 && val != (int)myAddress) {
        pendingNewAddress = (uint8_t)val;
        pendingReboot     = true;
        String newAP = String(DEVICE_NAME) + "-" + String(pendingNewAddress) + AP_SUFFIX;
        String pg =
          "<!DOCTYPE html><html><head>"
          "<meta charset='utf-8'>"
          "<meta name='viewport' content='width=device-width,initial-scale=1'>"
          "<title>Rebooting</title>"
          "<style>"
          "body{font-family:sans-serif;background:#1a252f;color:#fff;"
          "display:flex;align-items:center;justify-content:center;"
          "min-height:100vh;margin:0;text-align:center;padding:20px;}"
          ".box{max-width:320px;}"
          ".icon{font-size:48px;margin-bottom:16px;}"
          ".title{font-size:22px;font-weight:700;margin-bottom:8px;}"
          ".sub{font-size:13px;color:#95a5a6;margin-bottom:20px;line-height:1.5;}"
          ".ap{background:#27ae60;border-radius:10px;padding:14px 16px;"
          "font-size:15px;font-weight:700;margin-bottom:12px;word-break:break-all;}"
          ".hint{font-size:11px;color:#7f8c8d;}"
          "</style></head><body>"
          "<div class='box'>"
          "<div class='icon'>&#x1F504;</div>"
          "<div class='title'>Device Rebooting</div>"
          "<div class='sub'>ID changed to <b>" + String(pendingNewAddress) + "</b>.<br>"
          "Reconnect to the new WiFi network below:</div>"
          "<div class='ap'>" + newAP + "</div>"
          "<div class='hint'>Password: " AP_PASSWORD "</div>"
          "</div></body></html>";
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
    mvsota.onStart([]() {
      Serial.println("[OTA] Starting - relays OFF");
      setRelays(false, false);
    });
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
  bool cfgBtnPressed = (digitalRead(CONFIG_BTN_PIN) == LOW);
  if (cfgBtnPressed && !configBtnHeld) {
    configBtnHeld = true;
    configBtnStart = millis();
  } else if (!cfgBtnPressed) {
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

  // Raw readings
  bool rawBtnFwd = digitalRead(BTN_FORWARD);
  bool rawBtnRev = digitalRead(BTN_REVERSE);

  bool btnFwd = updateDebounce(dbBtnFwd, rawBtnFwd, DEBOUNCE_BTN_MS);
  bool btnRev = updateDebounce(dbBtnRev, rawBtnRev, DEBOUNCE_BTN_MS);
  for (int i = 0; i < SENSOR_COUNT; i++) {
    levelActive[i] = updateDebounce(dbLevel[i], digitalRead(LEVEL_PINS[i]), DEBOUNCE_LEVEL_MS);
  }

  validateSensors();
  updateAddressableLED();
  evaluateAutoMode();

  // Button edge detection
  bool fwdJustPressed = (btnFwd == LOW && lastBtnFwd == HIGH);
  bool revJustPressed = (btnRev == LOW && lastBtnRev == HIGH);
  lastBtnFwd = btnFwd;
  lastBtnRev = btnRev;

  handleSerial();

  // ── Both-button hold: exit auto mode (checked before state returns) ──
  bool bothPressed = (btnFwd == LOW && btnRev == LOW);
  if (bothPressed) {
    if (!bothBtnHolding) {
      bothBtnHolding   = true;
      bothBtnHoldStart = millis();
    }
    bool fb = (millis() / BLINK_INTERVAL_MS) % 2;
    digitalWrite(LED_OPEN,  fb);
    digitalWrite(LED_CLOSE, fb);
    if (autoMode && (millis() - bothBtnHoldStart) >= BOTH_BTN_HOLD_MS) {
      autoMode       = false;
      pendingSave    = true;
      bothBtnHolding = false;
      Serial.println("[BTN] Both held 3s - AUTO MODE OFF");
      flashAutoExitConfirm();
    }
    return;
  } else {
    bothBtnHolding = false;
  }

  // ── FAULT state ──────────────────────────────────────────────
  if (valveState == STATE_FAULT) {
    // Retry: default to OPEN (boot default direction)
    handleFaultState(true);
    updateLEDs();
    return;
  }

  // ── RECOVERY — drive to OPEN to establish position ───────────
  if (valveState == STATE_RECOVERY) {
    monitorTravel(true);   // look for open LS during recovery drive
    updateLEDs();
    return;
  }

  // ── OPENING — monitor for open LS confirmation ───────────────
  if (valveState == STATE_OPENING) {
    monitorTravel(true);
    updateLEDs();
    return;
  }

  // ── CLOSING — monitor for close LS confirmation ──────────────
  if (valveState == STATE_CLOSING) {
    monitorTravel(false);
    updateLEDs();
    return;
  }

  // ── IDLE (OPEN or CLOSED) — relay OFF, buttons active ────────
  updateLEDs();

  // Single button ignored in auto mode
  if (autoMode) return;

  if (fwdJustPressed && valveState != STATE_OPEN) {
    Serial.println("[BTN] OPENING");
    valveState = STATE_OPENING;
    startTravel(true);
  }
  if (revJustPressed && valveState != STATE_CLOSED) {
    Serial.println("[BTN] CLOSING");
    valveState = STATE_CLOSING;
    startTravel(false);
  }
}
