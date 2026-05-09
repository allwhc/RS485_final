// ============================================================
//  RS485 DE/RE Test — SENSOR ONLY SLAVE (DIP)
//  No WiFi, no OTA — pure RS485 + DIP sensors
//
//  Change MY_ADDRESS and SENSOR_COUNT before flashing
//
//  Wiring:
//    GPIO17 (TX) → DI
//    GPIO16 (RX) ← RO
//    GPIO25      → DE + RE
//    GPIO32,33,14,27,34,35 = DIP sensors 1-6
//    GPIO15 = Addressable LED
// ============================================================

#include <HardwareSerial.h>
#include <Preferences.h>

// ── CONFIG — CHANGE THESE ────────────────────────────────────
#define MY_ADDRESS_DEFAULT  2
#define SENSOR_COUNT        4     // 1-6

// ── Pins ─────────────────────────────────────────────────────
#define RS485_RX_PIN   16
#define RS485_TX_PIN   17
#define RS485_DIR_PIN  25
#define RS485_BAUD     9600

const uint8_t DIP_PINS[6] = {32, 33, 14, 27, 34, 35};

// ── Protocol ─────────────────────────────────────────────────
#define MASTER_HEADER  0xAA
#define SLAVE_HEADER   0xBB
#define CMD_PING       0x01
#define CMD_PONG       0x02
#define CMD_GET_STATUS 0x10
#define CMD_STATUS_RESP 0x11
#define CMD_VALVE_OPEN  0x20
#define CMD_VALVE_CLOSE 0x21
#define CMD_ERROR      0xFF

#define ERR_NOT_SUPPORTED 0x05
#define ERR_BAD_CHECKSUM  0x01
#define ERR_BAD_PAYLEN    0x03
#define ERR_UNKNOWN_CMD   0x02

#define CAP_CLASS_SENSOR 0x02
#define CAP_SENSOR_DIP   0x01
#define CAP_FLAG_NONE    0x00
#define FLAG_SENSOR_ERROR (1 << 0)

// ── DIP percent table ────────────────────────────────────────
const uint8_t LEVEL_PCT[7][6] = {
  {0,0,0,0,0,0},
  {100,0,0,0,0,0},
  {50,100,0,0,0,0},
  {33,67,100,0,0,0},
  {25,50,75,100,0,0},
  {20,40,60,80,100,0},
  {17,33,50,67,83,100},
};

// ── Debounce ─────────────────────────────────────────────────
#define DIP_DEBOUNCE_MS 2000UL

struct Debounce {
  bool lastRaw;
  bool stableValue;
  unsigned long stableStart;
};

// ── Globals ──────────────────────────────────────────────────
HardwareSerial rs485(2);
Preferences prefs;

uint8_t myAddress = MY_ADDRESS_DEFAULT;
Debounce dbLevel[6] = {{false,false,0},{false,false,0},{false,false,0},
                        {false,false,0},{false,false,0},{false,false,0}};
bool     levelActive[6] = {false};
bool     sensorError = false;
uint8_t  confirmedPct = 0;
uint8_t  sensorBits = 0;

unsigned long rs485MsgReceived = 0;
unsigned long rs485MsgIgnored = 0;
unsigned long rs485ResponseSent = 0;

// ── Debounce function ────────────────────────────────────────
bool updateDebounce(Debounce &db, bool raw, unsigned long ms) {
  if (raw != db.lastRaw) { db.lastRaw = raw; db.stableStart = millis(); }
  else if ((millis() - db.stableStart) >= ms) db.stableValue = raw;
  return db.stableValue;
}

// ── DIP sensor logic ─────────────────────────────────────────
void readDIPSensors() {
  for (int i = 0; i < SENSOR_COUNT; i++)
    levelActive[i] = updateDebounce(dbLevel[i], digitalRead(DIP_PINS[i]), DIP_DEBOUNCE_MS);
}

void validateSensors() {
  sensorBits = 0;
  for (int i = 0; i < SENSOR_COUNT; i++)
    if (levelActive[i]) sensorBits |= (1 << i);

  int confirmedIdx = -1;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (levelActive[i]) confirmedIdx = i;
    else break;
  }
  confirmedPct = (confirmedIdx >= 0) ? LEVEL_PCT[SENSOR_COUNT][confirmedIdx] : 0;

  // Detect DIP gap: any active bit above the first contiguous run is invalid (gravity violation)
  bool gapNow = false;
  for (int i = confirmedIdx + 1; i < SENSOR_COUNT; i++)
    if (levelActive[i]) { gapNow = true; break; }

  // 3-poll debounce — single transient (water sloshing) doesn't latch ERR
  static uint8_t gapStreak = 0, validStreak = 0;
  if (gapNow) { gapStreak++; validStreak = 0; if (gapStreak >= 3) sensorError = true; }
  else        { validStreak++; gapStreak = 0; if (validStreak >= 3) sensorError = false; }

  // When in error state, mark pct sentinel 0xFE so master can render ERR; bits stay raw
  if (sensorError) confirmedPct = 0xFE;
}

// ── RS485 DE/RE control ──────────────────────────────────────
void rs485SetTX() {
  digitalWrite(RS485_DIR_PIN, HIGH);
  delayMicroseconds(50);
}

void rs485SetRX() {
  delayMicroseconds(50);
  digitalWrite(RS485_DIR_PIN, LOW);
}

uint8_t computeChecksum(uint8_t id, uint8_t cmd, uint8_t len, uint8_t *pay) {
  uint8_t x = id ^ cmd ^ len;
  for (uint8_t i = 0; i < len; i++) x ^= pay[i];
  return x;
}

void rs485Send(uint8_t cmd, uint8_t *payload, uint8_t payLen) {
  delay(2);  // Small gap before responding
  uint8_t chk = computeChecksum(myAddress, cmd, payLen, payload);
  rs485SetTX();
  rs485.write(SLAVE_HEADER);
  rs485.write(myAddress);
  rs485.write(cmd);
  rs485.write(payLen);
  for (uint8_t i = 0; i < payLen; i++) rs485.write(payload[i]);
  rs485.write(chk);
  rs485.flush();
  rs485SetRX();
  rs485ResponseSent++;
}

void rs485SendError(uint8_t errCode) {
  uint8_t p[1] = {errCode};
  rs485Send(CMD_ERROR, p, 1);
}

// ── RS485 process incoming ───────────────────────────────────
void rs485ProcessIncoming() {
  // Skip non-header bytes
  while (rs485.available() > 0 && rs485.peek() != MASTER_HEADER)
    rs485.read();

  if (rs485.available() < 5) return;

  uint8_t header = rs485.read();
  if (header != MASTER_HEADER) return;

  unsigned long wait = millis();
  while (rs485.available() < 1 && millis() - wait < 10);
  if (rs485.available() < 1) return;

  uint8_t deviceId = rs485.read();
  if (deviceId != myAddress) {
    delay(5);
    while (rs485.available()) rs485.read();
    rs485MsgIgnored++;
    return;
  }

  wait = millis();
  while (rs485.available() < 2 && millis() - wait < 20);
  if (rs485.available() < 2) { while (rs485.available()) rs485.read(); return; }

  uint8_t cmd = rs485.read();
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
    rs485SendError(ERR_BAD_CHECKSUM);
    return;
  }

  rs485MsgReceived++;

  switch (cmd) {
    case CMD_PING: {
      uint8_t resp[4] = { CAP_CLASS_SENSOR, CAP_SENSOR_DIP, SENSOR_COUNT, CAP_FLAG_NONE };
      rs485Send(CMD_PONG, resp, 4);
      Serial.printf("[RS485] PING -> PONG (#%lu)\n", rs485MsgReceived);
      break;
    }
    case CMD_GET_STATUS: {
      uint8_t flags = 0;
      if (sensorError) flags |= FLAG_SENSOR_ERROR;
      uint8_t resp[4] = { 0, sensorBits, confirmedPct, flags };
      rs485Send(CMD_STATUS_RESP, resp, 4);
      Serial.printf("[RS485] STATUS -> %d%% bits=0x%02X (#%lu)\n", confirmedPct, sensorBits, rs485MsgReceived);
      break;
    }
    case CMD_VALVE_OPEN:
    case CMD_VALVE_CLOSE:
      rs485SendError(ERR_NOT_SUPPORTED);
      break;
    default:
      rs485SendError(ERR_UNKNOWN_CMD);
      break;
  }
}

// ── Serial commands ──────────────────────────────────────────
void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  String lower = line; lower.toLowerCase();

  if (lower.startsWith("id ")) {
    int val = line.substring(3).toInt();
    if (val >= 1 && val <= 50) {
      myAddress = val;
      prefs.begin("sfSlave", false);
      prefs.putUChar("devid", myAddress);
      prefs.end();
      Serial.printf("ID set to %d — rebooting\n", val);
      delay(500);
      ESP.restart();
    } else Serial.println("Usage: id <1-50>");
    return;
  }
  if (lower == "status") {
    Serial.printf("\n  ID: %d  Level: %d%%  Bits: 0x%02X  Error: %s\n",
      myAddress, confirmedPct, sensorBits, sensorError ? "YES" : "NO");
    Serial.printf("  RS485: recv=%lu ign=%lu sent=%lu\n\n",
      rs485MsgReceived, rs485MsgIgnored, rs485ResponseSent);
    return;
  }
  if (lower == "reboot") { delay(500); ESP.restart(); }
  Serial.println("Commands: id <n>, status, reboot");
}

// ── Setup ────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);

  // Load saved ID
  prefs.begin("sfSlave", true);
  myAddress = prefs.getUChar("devid", MY_ADDRESS_DEFAULT);
  prefs.end();
  if (myAddress < 1 || myAddress > 50) myAddress = MY_ADDRESS_DEFAULT;

  // RS485 DE/RE
  pinMode(RS485_DIR_PIN, OUTPUT);
  digitalWrite(RS485_DIR_PIN, LOW);  // RX mode
  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  // DIP sensor pins
  for (int i = 0; i < SENSOR_COUNT; i++)
    pinMode(DIP_PINS[i], INPUT_PULLDOWN);

  Serial.println("\n========================================");
  Serial.println("  RS485 DE/RE Sensor Slave");
  Serial.printf("  ID: %d  Sensors: DIP x%d\n", myAddress, SENSOR_COUNT);
  Serial.println("  DIR: GPIO25  (DE+RE)");
  Serial.println("========================================\n");
}

// ── Loop ─────────────────────────────────────────────────────
void loop() {
  if (rs485.available() >= 5) rs485ProcessIncoming();
  readDIPSensors();
  validateSensors();
  handleSerial();
}
