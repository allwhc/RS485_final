// ============================================================
//  SenseFlow Sensor-Only RS485 Slave (Clean — No WiFi/OTA)
//  Version  : 1.0.0
//
//  Compile-time config:
//    USE_ULTRASONIC  0=DIP  1=Ultrasonic
//    SENSOR_COUNT    1-6 (DIP only)
//
//  Serial commands:
//    id <1-50>       Set device ID (saved to NVS, reboots)
//    type            Show config
//    status          Show live sensor data
//    reboot          Restart
//
//  RS485 Protocol (same as all SenseFlow slaves):
//    Master->Slave: [0xAA][ID][CMD][LEN][PAYLOAD...][XOR]
//    Slave->Master: [0xBB][ID][CMD][LEN][PAYLOAD...][XOR]
//
//  GPIO:
//    15 = Addressable LED (WS2812B)
//    16 = RS485 RX (UART2)
//    17 = RS485 TX (UART2)
//    32,33,14,27,34,35 = DIP sensors 1-6
//    25 = US TRIG,  34 = US ECHO
// ============================================================

#include <Preferences.h>
#include <HardwareSerial.h>

// ============================================================
//  CONFIG — CHANGE THESE
// ============================================================
#define USE_ULTRASONIC  0     // 0=DIP  1=Ultrasonic
#define SENSOR_COUNT    4     // 1-6 for DIP (ignored if ultrasonic)

// ── Device defaults ──────────────────────────────────────────
#define MY_ADDRESS_DEFAULT  1

// ── Pins ─────────────────────────────────────────────────────
#define LED_DATA_PIN  15
#define RS485_RX_PIN  16
#define RS485_TX_PIN  17
#define RS485_BAUD    9600

// ── DIP sensor pins ──────────────────────────────────────────
const uint8_t LEVEL_PINS[6] = {32, 33, 14, 27, 34, 35};

// ── Ultrasonic pins ──────────────────────────────────────────
#define US_TRIG_PIN   25
#define US_ECHO_PIN   34

// ── Timing ───────────────────────────────────────────────────
#define BLINK_INTERVAL_MS        500UL
#define RS485_RESPONSE_DELAY_MS  2
#define DIP_DEBOUNCE_MS          2000UL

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

// ── Protocol ─────────────────────────────────────────────────
#define MASTER_HEADER  0xAA
#define SLAVE_HEADER   0xBB

#define CMD_PING          0x01
#define CMD_PONG          0x02
#define CMD_GET_STATUS    0x10
#define CMD_STATUS_RESP   0x11
#define CMD_VALVE_OPEN    0x20
#define CMD_VALVE_CLOSE   0x21
#define CMD_ERROR         0xFF

#define ERR_BAD_CHECKSUM  0x01
#define ERR_UNKNOWN_CMD   0x02
#define ERR_BAD_PAYLEN    0x03
#define ERR_NOT_SUPPORTED 0x05

// ── Device class / sensor type ───────────────────────────────
#define CAP_CLASS_SENSOR  0x02
#define CAP_SENSOR_DIP    0x01
#define CAP_SENSOR_US     0x02
#define CAP_FLAG_NONE     0x00

// ── Status flags ─────────────────────────────────────────────
#define FLAG_SENSOR_ERROR   (1 << 0)
#define FLAG_SENSOR_OFFLINE (1 << 5)

// ── DIP percent table ────────────────────────────────────────
#if USE_ULTRASONIC == 0
const uint8_t LEVEL_PCT[7][6] = {
  {  0,   0,   0,   0,   0,   0},
  {100,   0,   0,   0,   0,   0},
  { 50, 100,   0,   0,   0,   0},
  { 33,  67, 100,   0,   0,   0},
  { 25,  50,  75, 100,   0,   0},
  { 20,  40,  60,  80, 100,   0},
  { 17,  33,  50,  67,  83, 100},
};
#endif

// ══════════════════════════════════════════════════════════════
//  GLOBALS
// ══════════════════════════════════════════════════════════════
Preferences prefs;
HardwareSerial rs485(2);

uint8_t myAddress = MY_ADDRESS_DEFAULT;

// Sensor output
uint8_t  confirmedPct   = 0;
bool     sensorError    = false;
bool     sensorOffline  = false;
float    rawDistanceCm  = 0.0;

// RS485 stats
unsigned long rs485MsgReceived  = 0;
unsigned long rs485MsgIgnored   = 0;
unsigned long rs485BadChecksum  = 0;
unsigned long rs485ResponseSent = 0;

// ══════════════════════════════════════════════════════════════
//  DIP SENSOR
// ══════════════════════════════════════════════════════════════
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
    levelActive[i] = updateDebounce(dbLevel[i], digitalRead(LEVEL_PINS[i]), DIP_DEBOUNCE_MS);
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
  sensorOffline = false;
}

uint8_t getSensorBits() {
  uint8_t b = 0;
  for (int i = 0; i < SENSOR_COUNT && i < 6; i++)
    if (levelActive[i]) b |= (1 << i);
  return b;
}

uint8_t getSensorCount() { return SENSOR_COUNT; }
uint8_t getSensorType()  { return CAP_SENSOR_DIP; }

void initSensor() {
  for (int i = 0; i < SENSOR_COUNT; i++)
    pinMode(LEVEL_PINS[i], INPUT_PULLDOWN);
  Serial.printf("  Sensors : DIP x%d\n", SENSOR_COUNT);
}

#endif // DIP

// ══════════════════════════════════════════════════════════════
//  ULTRASONIC SENSOR
// ══════════════════════════════════════════════════════════════
#if USE_ULTRASONIC == 1

uint16_t tankHeight         = US_DEFAULT_TANK_HEIGHT;
int      usFailCount        = 0;
unsigned long lastUSReadMs  = 0;
unsigned long lastValidUSMs = 0;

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
    Serial.printf("[US] %.1fcm -> %d%%\n", dist, confirmedPct);
  } else {
    usFailCount++;
    if (usFailCount >= US_SENSOR_FAIL_THRESHOLD) {
      sensorOffline = true;
      confirmedPct  = 0xFF;
    }
  }
  if (!sensorOffline && lastValidUSMs > 0 && (millis() - lastValidUSMs) > 60000UL) {
    sensorOffline = true;
    confirmedPct  = 0xFF;
  }
}

uint8_t getSensorBits()  { return 0; }
uint8_t getSensorCount() { return 1; }
uint8_t getSensorType()  { return CAP_SENSOR_US; }

void initSensor() {
  pinMode(US_TRIG_PIN, OUTPUT);
  pinMode(US_ECHO_PIN, INPUT);
  digitalWrite(US_TRIG_PIN, LOW);
  prefs.begin("senseflow", true);
  tankHeight = prefs.getUShort("tankh", US_DEFAULT_TANK_HEIGHT);
  prefs.end();
  if (tankHeight < (US_BLIND_ZONE_CM + 10) || tankHeight > US_MAX_RANGE_CM)
    tankHeight = US_DEFAULT_TANK_HEIGHT;
  Serial.printf("  Sensor  : Ultrasonic  TankH=%dcm\n", tankHeight);
}

#endif // ULTRASONIC

// ══════════════════════════════════════════════════════════════
//  PREFERENCES
// ══════════════════════════════════════════════════════════════
void loadPreferences() {
  prefs.begin("senseflow", true);
  myAddress = prefs.getUChar("devid", MY_ADDRESS_DEFAULT);
  prefs.end();
  if (myAddress < 1 || myAddress > 50) myAddress = MY_ADDRESS_DEFAULT;
}

void saveAddress(uint8_t addr) {
  prefs.begin("senseflow", false);
  prefs.putUChar("devid", addr);
  prefs.end();
}

// ══════════════════════════════════════════════════════════════
//  RS485
// ══════════════════════════════════════════════════════════════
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
  rs485ResponseSent++;
}

void rs485SendError(uint8_t errCode) {
  uint8_t p[1] = {errCode};
  rs485Send(CMD_ERROR, p, 1);
}

void rs485ProcessIncoming() {
  if (rs485.available() < 5) return;

  uint8_t header = rs485.read();
  if (header != MASTER_HEADER) { while (rs485.available()) rs485.read(); return; }

  uint8_t deviceId = rs485.read();
  if (deviceId != myAddress) {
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
      uint8_t resp[4] = { CAP_CLASS_SENSOR, getSensorType(), getSensorCount(), CAP_FLAG_NONE };
      rs485Send(CMD_PONG, resp, 4);
      Serial.println("[RS485] PING -> PONG");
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

// ══════════════════════════════════════════════════════════════
//  SERIAL COMMANDS
// ══════════════════════════════════════════════════════════════
void handleSerial() {
  if (!Serial.available()) return;

  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  String lower = line;
  lower.toLowerCase();

  if (lower.startsWith("id ")) {
    int val = line.substring(3).toInt();
    if (val >= 1 && val <= 50) {
      myAddress = (uint8_t)val;
      saveAddress(myAddress);
      Serial.printf("[CONFIG] ID set to %d — rebooting\n", val);
      delay(500);
      ESP.restart();
    } else {
      Serial.println("Usage: id <1-50>");
    }
    return;
  }

#if USE_ULTRASONIC == 1
  if (lower.startsWith("tankh ")) {
    int val = line.substring(6).toInt();
    if (val >= 31 && val <= 450) {
      tankHeight = (uint16_t)val;
      firstReadingReceived = false;
      prefs.begin("senseflow", false);
      prefs.putUShort("tankh", tankHeight);
      prefs.end();
      Serial.printf("[CONFIG] Tank height = %d cm\n", val);
    } else {
      Serial.println("Usage: tankh <31-450>");
    }
    return;
  }
#endif

  if (lower == "type") {
    Serial.println("\n========================================");
    Serial.println("  SENSEFLOW SENSOR SLAVE (Clean)");
    Serial.println("========================================");
    Serial.printf("  ID        : %d\n", myAddress);
#if USE_ULTRASONIC == 0
    Serial.printf("  Sensor    : DIP x%d\n", SENSOR_COUNT);
#else
    Serial.printf("  Sensor    : Ultrasonic  TankH=%dcm\n", tankHeight);
#endif
    Serial.println("  Class     : SENSOR (0x02)");
    Serial.println("  Valve     : None");
    Serial.printf("  Firmware  : 1.0.0\n");
    Serial.println("========================================\n");
    return;
  }

  if (lower == "status") {
    Serial.println("\n--- Sensor Status ---");
    Serial.printf("  ID        : %d\n", myAddress);
#if USE_ULTRASONIC == 0
    Serial.printf("  Type      : DIP x%d\n", SENSOR_COUNT);
    for (int i = 0; i < SENSOR_COUNT; i++) {
      Serial.printf("  %3d%%      : %s\n", LEVEL_PCT[SENSOR_COUNT][i],
        levelActive[i] ? "WET" : "DRY");
    }
#else
    Serial.printf("  Type      : Ultrasonic  TankH=%dcm\n", tankHeight);
    Serial.printf("  Distance  : %.1f cm\n", rawDistanceCm);
    Serial.printf("  Offline   : %s\n", sensorOffline ? "YES" : "NO");
#endif
    Serial.printf("  Level     : %d%%\n", confirmedPct == 0xFF ? -1 : confirmedPct);
    Serial.printf("  Error     : %s\n", sensorError ? "YES" : "NO");
    Serial.printf("  RS485     : recv=%lu ign=%lu bad=%lu sent=%lu\n",
      rs485MsgReceived, rs485MsgIgnored, rs485BadChecksum, rs485ResponseSent);
    Serial.printf("  Uptime    : %lus\n", millis() / 1000);
    Serial.println("---------------------\n");
    return;
  }

  if (lower == "reboot") {
    Serial.println("Rebooting...");
    delay(500);
    ESP.restart();
  }

  Serial.println("Commands: id <1-50>, type, status, reboot");
#if USE_ULTRASONIC == 1
  Serial.println("          tankh <31-450>");
#endif
}

// ══════════════════════════════════════════════════════════════
//  SETUP
// ══════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(500);

  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  loadPreferences();
  initSensor();

  Serial.println("\n========================================");
  Serial.println("  SenseFlow Sensor Slave (Clean)");
  Serial.printf("  ID      : %d\n", myAddress);
#if USE_ULTRASONIC == 0
  Serial.printf("  Sensor  : DIP x%d\n", SENSOR_COUNT);
#else
  Serial.printf("  Sensor  : Ultrasonic  TankH=%dcm\n", tankHeight);
#endif
  Serial.println("  RS485   : 9600 baud");
  Serial.println("  Commands: type, status, id <n>, reboot");
  Serial.println("========================================");
  Serial.println("Ready.\n");
}

// ══════════════════════════════════════════════════════════════
//  LOOP
// ══════════════════════════════════════════════════════════════
void loop() {
  // RS485
  if (rs485.available() >= 5) rs485ProcessIncoming();

  // Sensors
#if USE_ULTRASONIC == 0
  readDIPSensors();
  validateDIPSensors();
#else
  readUSSensor();
#endif

  // Serial
  handleSerial();
}
