// ============================================================
//  RS485 DE/RE Test — VALVE + DIP SENSOR SLAVE
//  No WiFi, no OTA — pure RS485 + valve + DIP sensors
//
//  Change MY_ADDRESS and SENSOR_COUNT before flashing
//
//  Wiring:
//    GPIO17 (TX) → DI
//    GPIO16 (RX) ← RO
//    GPIO25      → DE + RE
//    GPIO4  = RELAY_FORWARD (open)
//    GPIO5  = RELAY_REVERSE (close)
//    GPIO18 = LS_OPEN
//    GPIO19 = LS_CLOSE
//    GPIO21 = BTN_FORWARD
//    GPIO22 = BTN_REVERSE
//    GPIO23 = LED_OPEN (green)
//    GPIO13 = LED_CLOSE (red)
//    GPIO15 = Addressable LED
//    GPIO32,33,14,27,34,35 = DIP sensors 1-6
// ============================================================

#include <HardwareSerial.h>
#include <Preferences.h>

// ── CONFIG — CHANGE THESE ────────────────────────────────────
#define MY_ADDRESS_DEFAULT  5
#define SENSOR_COUNT        4     // 1-6

// ── RS485 pins ───────────────────────────────────────────────
#define RS485_RX_PIN   16
#define RS485_TX_PIN   17
#define RS485_DIR_PIN  25
#define RS485_BAUD     9600

// ── Valve pins ───────────────────────────────────────────────
#define BTN_FORWARD    21
#define BTN_REVERSE    22
#define RELAY_FORWARD   4
#define RELAY_REVERSE   5
#define LS_OPEN        18
#define LS_CLOSE       19
#define LED_OPEN       23
#define LED_CLOSE      13

// ── DIP sensor pins ──────────────────────────────────────────
const uint8_t DIP_PINS[6] = {32, 33, 14, 27, 34, 35};

// ── Protocol ─────────────────────────────────────────────────
#define MASTER_HEADER  0xAA
#define SLAVE_HEADER   0xBB
#define CMD_PING        0x01
#define CMD_PONG        0x02
#define CMD_GET_STATUS  0x10
#define CMD_STATUS_RESP 0x11
#define CMD_VALVE_OPEN  0x20
#define CMD_VALVE_CLOSE 0x21
#define CMD_MOTOR_ON    0x22
#define CMD_MOTOR_OFF   0x23
#define CMD_RESET_FAULT 0x24
#define CMD_ACK         0x30
#define CMD_ERROR       0xFF

#define ACK_EXECUTED    0x00
#define ACK_ALREADY     0x01
#define ACK_FAULT       0x02
#define ACK_RECOVERY    0x04

#define ERR_BAD_CHECKSUM  0x01
#define ERR_UNKNOWN_CMD   0x02
#define ERR_BAD_PAYLEN    0x03

#define CAP_CLASS_VALVE  0x01
#define CAP_SENSOR_DIP   0x01
#define CAP_FLAG_HAS_VALVE 0x01
#define CAP_FLAG_HAS_RELAY 0x02
#define CAP_FLAG_HAS_FAULT 0x04

#define FLAG_SENSOR_ERROR  (1 << 0)
#define FLAG_FAULT_RETRY   (1 << 1)
#define FLAG_RELAY_FWD     (1 << 2)
#define FLAG_RELAY_REV     (1 << 3)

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

// ── Timing ───────────────────────────────────────────────────
#define DIP_DEBOUNCE_MS     2000UL
#define LS_DEBOUNCE_MS      300UL
#define BTN_DEBOUNCE_MS     50UL
#define FAULT_TIMEOUT_MS    (3UL * 60UL * 1000UL)
#define BLINK_INTERVAL_MS   500UL

// ── Debounce ─────────────────────────────────────────────────
struct Debounce {
  bool lastRaw;
  bool stableValue;
  unsigned long stableStart;
};

// ── Valve states ─────────────────────────────────────────────
enum ValveState {
  STATE_RECOVERY, STATE_OPENING, STATE_OPEN,
  STATE_CLOSING, STATE_CLOSED, STATE_FAULT
};

// ── Globals ──────────────────────────────────────────────────
HardwareSerial rs485(2);
Preferences prefs;

uint8_t myAddress = MY_ADDRESS_DEFAULT;
ValveState valveState = STATE_CLOSED;
bool currentRelayFwd = false;
bool currentRelayRev = false;

// Fault
unsigned long faultTimerStart = 0;
bool faultTimerActive = false;

// Debounce
Debounce dbOpen = {false,false,0};
Debounce dbClose = {false,false,0};
Debounce dbBtnFwd = {true,true,0};
Debounce dbBtnRev = {true,true,0};
Debounce dbLevel[6] = {{false,false,0},{false,false,0},{false,false,0},
                        {false,false,0},{false,false,0},{false,false,0}};
bool lastBtnFwd = true;
bool lastBtnRev = true;

// Sensor
bool levelActive[6] = {false};
bool sensorError = false;
uint8_t confirmedPct = 0;
uint8_t sensorBits = 0;

// Stats
unsigned long rs485MsgReceived = 0;
unsigned long rs485MsgIgnored = 0;
unsigned long rs485ResponseSent = 0;

// ── Debounce function ────────────────────────────────────────
bool updateDebounce(Debounce &db, bool raw, unsigned long ms) {
  if (raw != db.lastRaw) { db.lastRaw = raw; db.stableStart = millis(); }
  else if ((millis() - db.stableStart) >= ms) db.stableValue = raw;
  return db.stableValue;
}

// ── Valve name ───────────────────────────────────────────────
const char* stateName(ValveState s) {
  switch (s) {
    case STATE_RECOVERY: return "RECOVERY";
    case STATE_OPENING: return "OPENING";
    case STATE_OPEN: return "OPEN";
    case STATE_CLOSING: return "CLOSING";
    case STATE_CLOSED: return "CLOSED";
    case STATE_FAULT: return "FAULT";
    default: return "?";
  }
}

// ── Relay control (safety interlock) ─────────────────────────
void setRelays(bool fwd, bool rev) {
  if (fwd && rev) {
    digitalWrite(RELAY_FORWARD, LOW); digitalWrite(RELAY_REVERSE, LOW);
    currentRelayFwd = false; currentRelayRev = false;
    return;
  }
  if (fwd != currentRelayFwd || rev != currentRelayRev) {
    if ((fwd && currentRelayRev) || (rev && currentRelayFwd)) {
      digitalWrite(RELAY_FORWARD, LOW); digitalWrite(RELAY_REVERSE, LOW);
      currentRelayFwd = false; currentRelayRev = false;
      delay(100);
    }
    digitalWrite(RELAY_FORWARD, fwd ? HIGH : LOW);
    digitalWrite(RELAY_REVERSE, rev ? HIGH : LOW);
    currentRelayFwd = fwd; currentRelayRev = rev;
  }
}

// ── Valve command ────────────────────────────────────────────
uint8_t executeValveCommand(char cmd) {
  if (cmd == 'O') {
    if (valveState == STATE_FAULT) return ACK_FAULT;
    if (valveState == STATE_OPEN || valveState == STATE_OPENING) return ACK_ALREADY;
    valveState = STATE_OPENING;
    setRelays(true, false);
    faultTimerActive = false; faultTimerStart = 0;
    Serial.println("[VALVE] Opening");
    return ACK_EXECUTED;
  }
  if (cmd == 'C') {
    if (valveState == STATE_FAULT) return ACK_FAULT;
    if (valveState == STATE_CLOSED || valveState == STATE_CLOSING) return ACK_ALREADY;
    valveState = STATE_CLOSING;
    setRelays(false, true);
    faultTimerActive = false; faultTimerStart = 0;
    Serial.println("[VALVE] Closing");
    return ACK_EXECUTED;
  }
  return ACK_EXECUTED;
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

  sensorError = false;
  for (int i = confirmedIdx + 1; i < SENSOR_COUNT; i++)
    if (levelActive[i]) { sensorError = true; break; }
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
  delay(2);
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
      uint8_t flags = CAP_FLAG_HAS_VALVE | CAP_FLAG_HAS_RELAY | CAP_FLAG_HAS_FAULT;
      uint8_t resp[4] = { CAP_CLASS_VALVE, CAP_SENSOR_DIP, SENSOR_COUNT, flags };
      rs485Send(CMD_PONG, resp, 4);
      Serial.printf("[RS485] PING -> PONG (#%lu)\n", rs485MsgReceived);
      break;
    }
    case CMD_GET_STATUS: {
      uint8_t f = 0;
      if (sensorError) f |= FLAG_SENSOR_ERROR;
      if (currentRelayFwd) f |= FLAG_RELAY_FWD;
      if (currentRelayRev) f |= FLAG_RELAY_REV;
      uint8_t resp[4] = { (uint8_t)valveState, sensorBits, confirmedPct, f };
      rs485Send(CMD_STATUS_RESP, resp, 4);
      Serial.printf("[RS485] STATUS -> %s %d%% (#%lu)\n", stateName(valveState), confirmedPct, rs485MsgReceived);
      break;
    }
    case CMD_VALVE_OPEN: {
      uint8_t result = executeValveCommand('O');
      uint8_t resp[1] = { result };
      rs485Send(CMD_ACK, resp, 1);
      Serial.printf("[RS485] VALVE_OPEN -> 0x%02X\n", result);
      break;
    }
    case CMD_VALVE_CLOSE: {
      uint8_t result = executeValveCommand('C');
      uint8_t resp[1] = { result };
      rs485Send(CMD_ACK, resp, 1);
      Serial.printf("[RS485] VALVE_CLOSE -> 0x%02X\n", result);
      break;
    }
    case CMD_RESET_FAULT: {
      if (valveState == STATE_FAULT || valveState == STATE_RECOVERY) {
        valveState = STATE_CLOSED;
        setRelays(false, false);
        faultTimerActive = false;
        Serial.println("[RS485] RESET_FAULT -> CLOSED");
      }
      uint8_t resp[1] = { ACK_EXECUTED };
      rs485Send(CMD_ACK, resp, 1);
      break;
    }
    default:
      rs485SendError(ERR_UNKNOWN_CMD);
      break;
  }
}

// ── Valve state machine (24V — LS only readable when relay ON) ─
void runValveStateMachine() {
  // Valve LEDs — always update regardless of state
  bool blink = (millis() / BLINK_INTERVAL_MS) % 2;
  switch (valveState) {
    case STATE_OPEN: digitalWrite(LED_OPEN, HIGH); digitalWrite(LED_CLOSE, LOW); break;
    case STATE_CLOSED: digitalWrite(LED_OPEN, LOW); digitalWrite(LED_CLOSE, HIGH); break;
    case STATE_OPENING: case STATE_RECOVERY: digitalWrite(LED_OPEN, blink); digitalWrite(LED_CLOSE, LOW); break;
    case STATE_CLOSING: digitalWrite(LED_OPEN, LOW); digitalWrite(LED_CLOSE, blink); break;
    case STATE_FAULT: digitalWrite(LED_OPEN, blink); digitalWrite(LED_CLOSE, blink); break;
  }

  bool openLS = updateDebounce(dbOpen, digitalRead(LS_OPEN), LS_DEBOUNCE_MS);
  bool closeLS = updateDebounce(dbClose, digitalRead(LS_CLOSE), LS_DEBOUNCE_MS);

  // Fault timer
  if (valveState == STATE_OPENING || valveState == STATE_RECOVERY) {
    if (openLS) { faultTimerActive = false; }
    else if (!faultTimerActive) { faultTimerStart = millis(); faultTimerActive = true; }
  } else if (valveState == STATE_CLOSING) {
    if (closeLS) { faultTimerActive = false; }
    else if (!faultTimerActive) { faultTimerStart = millis(); faultTimerActive = true; }
  } else {
    faultTimerActive = false;
  }

  if (faultTimerActive && (millis() - faultTimerStart >= FAULT_TIMEOUT_MS)) {
    Serial.println("[FAULT] Timeout");
    valveState = STATE_FAULT;
    setRelays(false, false);
    faultTimerActive = false;
    return;
  }

  if (valveState == STATE_RECOVERY || valveState == STATE_OPENING) {
    setRelays(true, false);
    if (openLS) {
      setRelays(false, false);
      valveState = STATE_OPEN;
      faultTimerActive = false;
      Serial.println("[VALVE] OPEN confirmed");
    }
    return;
  }
  if (valveState == STATE_CLOSING) {
    setRelays(false, true);
    if (closeLS) {
      setRelays(false, false);
      valveState = STATE_CLOSED;
      faultTimerActive = false;
      Serial.println("[VALVE] CLOSED confirmed");
    }
    return;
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
      prefs.begin("sfSlave", false); prefs.putUChar("devid", myAddress); prefs.end();
      Serial.printf("ID set to %d — rebooting\n", val);
      delay(500); ESP.restart();
    } else Serial.println("Usage: id <1-50>");
    return;
  }
  if (lower == "status") {
    Serial.printf("\n  ID: %d  Valve: %s  Level: %d%%  Bits: 0x%02X  Error: %s\n",
      myAddress, stateName(valveState), confirmedPct, sensorBits, sensorError ? "YES" : "NO");
    Serial.printf("  Relays: fwd=%s rev=%s\n", currentRelayFwd ? "ON" : "OFF", currentRelayRev ? "ON" : "OFF");
    Serial.printf("  RS485: recv=%lu ign=%lu sent=%lu\n\n",
      rs485MsgReceived, rs485MsgIgnored, rs485ResponseSent);
    return;
  }
  if (lower == "open") { executeValveCommand('O'); return; }
  if (lower == "close") { executeValveCommand('C'); return; }
  if (lower == "reset") {
    if (valveState == STATE_FAULT) {
      valveState = STATE_CLOSED; setRelays(false, false);
      faultTimerActive = false;
      Serial.println("Fault reset — CLOSED");
    }
    return;
  }
  if (lower == "reboot") { delay(500); ESP.restart(); }
  Serial.println("Commands: id <n>, status, open, close, reset, reboot");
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
  digitalWrite(RS485_DIR_PIN, LOW);
  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  // Valve pins
  pinMode(BTN_FORWARD, INPUT_PULLUP);
  pinMode(BTN_REVERSE, INPUT_PULLUP);
  pinMode(RELAY_FORWARD, OUTPUT);
  pinMode(RELAY_REVERSE, OUTPUT);
  pinMode(LS_OPEN, INPUT_PULLDOWN);
  pinMode(LS_CLOSE, INPUT_PULLDOWN);
  pinMode(LED_OPEN, OUTPUT);
  pinMode(LED_CLOSE, OUTPUT);
  digitalWrite(RELAY_FORWARD, LOW);
  digitalWrite(RELAY_REVERSE, LOW);

  // DIP sensor pins
  for (int i = 0; i < SENSOR_COUNT; i++)
    pinMode(DIP_PINS[i], INPUT_PULLDOWN);

  // Seed LS debouncers
  dbOpen.lastRaw = digitalRead(LS_OPEN); dbOpen.stableValue = dbOpen.lastRaw; dbOpen.stableStart = millis();
  dbClose.lastRaw = digitalRead(LS_CLOSE); dbClose.stableValue = dbClose.lastRaw; dbClose.stableStart = millis();

  // Boot — start CLOSED (no valve hardware connected for testing)
  valveState = STATE_CLOSED;
  setRelays(false, false);

  Serial.println("\n========================================");
  Serial.println("  RS485 DE/RE Valve+Sensor Slave");
  Serial.printf("  ID: %d  Sensors: DIP x%d\n", myAddress, SENSOR_COUNT);
  Serial.println("  DIR: GPIO25  (DE+RE)");
  Serial.println("  Valve: 24V  [RECOVERY → OPEN]");
  Serial.println("========================================\n");
}

// ── Loop ─────────────────────────────────────────────────────
void loop() {
  if (rs485.available() >= 5) rs485ProcessIncoming();

  runValveStateMachine();
  readDIPSensors();
  validateSensors();

  // Buttons (manual control)
  bool btnFwd = updateDebounce(dbBtnFwd, digitalRead(BTN_FORWARD), BTN_DEBOUNCE_MS);
  bool btnRev = updateDebounce(dbBtnRev, digitalRead(BTN_REVERSE), BTN_DEBOUNCE_MS);
  bool fwdPressed = (btnFwd == LOW && lastBtnFwd == HIGH);
  bool revPressed = (btnRev == LOW && lastBtnRev == HIGH);
  lastBtnFwd = btnFwd;
  lastBtnRev = btnRev;
  if (fwdPressed && valveState != STATE_OPEN) executeValveCommand('O');
  if (revPressed && valveState != STATE_CLOSED) executeValveCommand('C');

  handleSerial();
}
