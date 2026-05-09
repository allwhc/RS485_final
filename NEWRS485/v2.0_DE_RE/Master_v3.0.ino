// ============================================================
//  SenseFlow Master v3 — Phase 3
//  RS485 DE/RE + WiFi JSON API + Device Registry + Auto-Poll
//
//  Features:
//    - RS485 DE/RE control (GPIO25)
//    - Auto-scan at boot, auto-poll known devices
//    - Device registry stored in NVS
//    - WiFi AP + JSON REST API for UI
//    - Motor GPIO control (GPIO4)
//    - Serial commands for testing
//
//  API Endpoints:
//    GET /api/devices      — list all known devices + status
//    GET /api/scan         — trigger bus scan
//    GET /api/status?id=X  — get device status
//    GET /api/cmd?id=X&action=open|close|on|off
//    GET /api/motor        — motor status
//    GET /api/remove?id=X  — remove device from registry
//
//  Serial Commands:
//    scan             Scan bus 1-20
//    list             Show known devices
//    ping <id>        Ping device
//    status <id>      Get status
//    open <id>        Valve open
//    close <id>       Valve close
//    on <id>          Motor ON (RS485 device)
//    off <id>         Motor OFF (RS485 device)
//    motor on/off     Local motor GPIO
//    add <id>         Add device to registry
//    remove <id>      Remove device
//    help
//
//  Wiring:
//    GPIO17 (TX) → DI
//    GPIO16 (RX) ← RO
//    GPIO25      → DE + RE
//    GPIO4       → Motor relay output
// ============================================================

#include <WiFi.h>
#include <WebServer.h>
#include <HardwareSerial.h>
#include <Preferences.h>

// ── Identity ─────────────────────────────────────────────────
#define DEVICE_NAME      "SenseFlow-Master"
#define FIRMWARE_VERSION "3.0.0"
#define AP_SSID          "SenseFlow-Master_mvstech"
#define AP_PASSWORD      "mvstech9867"

// ── RS485 DE/RE ──────────────────────────────────────────────
#define RS485_RX_PIN    16
#define RS485_TX_PIN    17
#define RS485_DIR_PIN   25
#define RS485_BAUD      9600

// ── Motor ────────────────────────────────────────────────────
#define MOTOR_PIN       4
#define MOTOR_ACTIVE    HIGH

// ── Timing ───────────────────────────────────────────────────
#define RESPONSE_TIMEOUT_MS  300
#define SCAN_TIMEOUT_MS      300
#define POLL_INTERVAL_MS     5000UL    // Poll one device every 5s
#define OFFLINE_THRESHOLD    3         // 3 consecutive fails = offline
#define SCAN_MAX             20

// ── Protocol ─────────────────────────────────────────────────
#define MHDR  0xAA
#define SHDR  0xBB

#define CMD_PING         0x01
#define CMD_PONG         0x02
#define CMD_GET_STATUS   0x10
#define CMD_STATUS_RESP  0x11
#define CMD_VALVE_OPEN   0x20
#define CMD_VALVE_CLOSE  0x21
#define CMD_MOTOR_ON     0x22
#define CMD_MOTOR_OFF    0x23
#define CMD_ACK          0x30
#define CMD_ERROR        0xFF

// ── Device classes ───────────────────────────────────────────
#define CLS_VALVE   0x01
#define CLS_SENSOR  0x02
#define CLS_MOTOR   0x03

#define SNSR_NONE   0x00
#define SNSR_DIP    0x01
#define SNSR_US     0x02

// ── Valve states ─────────────────────────────────────────────
const char* VALVE_STATES[] = {"RECOVERY","OPENING","OPEN","CLOSING","CLOSED","FAULT","LS_ERROR"};
const char* MOTOR_STATES[] = {"STOPPED","RUNNING"};

// ── Device registry ──────────────────────────────────────────
#define MAX_DEVICES 20

struct Device {
  uint8_t  id;
  bool     active;       // in registry
  bool     online;       // last poll succeeded
  uint8_t  cls;          // CLS_VALVE / CLS_SENSOR / CLS_MOTOR
  uint8_t  snsrType;     // SNSR_NONE / SNSR_DIP / SNSR_US
  uint8_t  snsrCount;
  uint8_t  capFlags;
  // Last status
  uint8_t  stateVal;     // valve state or motor state
  uint8_t  snsrBits;
  uint8_t  confirmedPct;
  uint8_t  statusFlags;
  // Tracking
  int      failCount;
  unsigned long lastPollMs;
  unsigned long lastSeenMs;
  unsigned long totalOk;
  unsigned long totalFail;
};

Device devices[MAX_DEVICES];
int deviceCount = 0;
int pollIndex = 0;
unsigned long lastPollTime = 0;

// ── Motor state ──────────────────────────────────────────────
bool motorRunning = false;

// ── Globals ──────────────────────────────────────────────────
HardwareSerial rs485(2);
WebServer server(80);
Preferences nvsPrefs;
String inputBuf = "";
bool scanRequested = false;

// ══════════════════════════════════════════════════════════════
//  UTILITY
// ══════════════════════════════════════════════════════════════
const char* clsName(uint8_t c) {
  if (c == CLS_VALVE)  return "Valve";
  if (c == CLS_SENSOR) return "Sensor";
  if (c == CLS_MOTOR)  return "Motor";
  return "Unknown";
}

const char* snsrName(uint8_t t) {
  if (t == SNSR_DIP) return "DIP";
  if (t == SNSR_US)  return "Ultrasonic";
  return "None";
}

const char* valveStateName(uint8_t s) {
  return s < 7 ? VALVE_STATES[s] : "?";
}

const char* motorStateName(uint8_t s) {
  return s < 2 ? MOTOR_STATES[s] : "?";
}

int findDevice(uint8_t id) {
  for (int i = 0; i < MAX_DEVICES; i++)
    if (devices[i].active && devices[i].id == id) return i;
  return -1;
}

int freeSlot() {
  for (int i = 0; i < MAX_DEVICES; i++)
    if (!devices[i].active) return i;
  return -1;
}

// ══════════════════════════════════════════════════════════════
//  NVS — SAVE / LOAD DEVICE REGISTRY
// ══════════════════════════════════════════════════════════════
void saveDeviceList() {
  nvsPrefs.begin("sfmaster", false);
  int cnt = 0;
  for (int i = 0; i < MAX_DEVICES; i++) if (devices[i].active) cnt++;
  nvsPrefs.putInt("dcount", cnt);
  int idx = 0;
  for (int i = 0; i < MAX_DEVICES; i++) {
    if (!devices[i].active) continue;
    String pfx = "d" + String(idx);
    nvsPrefs.putUChar((pfx + "id").c_str(),  devices[i].id);
    nvsPrefs.putUChar((pfx + "cls").c_str(), devices[i].cls);
    nvsPrefs.putUChar((pfx + "st").c_str(),  devices[i].snsrType);
    nvsPrefs.putUChar((pfx + "sc").c_str(),  devices[i].snsrCount);
    nvsPrefs.putUChar((pfx + "fl").c_str(),  devices[i].capFlags);
    idx++;
  }
  nvsPrefs.end();
  Serial.printf("[NVS] Saved %d devices\n", cnt);
}

void loadDeviceList() {
  nvsPrefs.begin("sfmaster", true);
  int cnt = nvsPrefs.getInt("dcount", 0);
  deviceCount = 0;
  for (int i = 0; i < cnt && i < MAX_DEVICES; i++) {
    String pfx = "d" + String(i);
    Device &d = devices[i];
    d.id        = nvsPrefs.getUChar((pfx + "id").c_str(), 0);
    d.cls       = nvsPrefs.getUChar((pfx + "cls").c_str(), 0);
    d.snsrType  = nvsPrefs.getUChar((pfx + "st").c_str(), 0);
    d.snsrCount = nvsPrefs.getUChar((pfx + "sc").c_str(), 0);
    d.capFlags  = nvsPrefs.getUChar((pfx + "fl").c_str(), 0);
    d.active    = (d.id > 0);
    d.online    = false;
    d.failCount = 0;
    d.lastPollMs = 0;
    d.lastSeenMs = 0;
    d.totalOk   = 0;
    d.totalFail = 0;
    if (d.active) deviceCount++;
  }
  nvsPrefs.end();
  Serial.printf("[NVS] Loaded %d devices\n", deviceCount);
}

// ══════════════════════════════════════════════════════════════
//  RS485 DE/RE — LOW LEVEL
// ══════════════════════════════════════════════════════════════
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

void sendCmd(uint8_t id, uint8_t cmd) {
  while (rs485.available()) rs485.read();
  uint8_t chk = computeChecksum(id, cmd, 0, NULL);
  rs485SetTX();
  rs485.write(MHDR);
  rs485.write(id);
  rs485.write(cmd);
  rs485.write((uint8_t)0);
  rs485.write(chk);
  rs485.flush();
  rs485SetRX();
  delay(10);
}

void sendCmdWithPayload(uint8_t id, uint8_t cmd, uint8_t *payload, uint8_t payLen) {
  while (rs485.available()) rs485.read();
  uint8_t chk = computeChecksum(id, cmd, payLen, payload);
  rs485SetTX();
  rs485.write(MHDR);
  rs485.write(id);
  rs485.write(cmd);
  rs485.write(payLen);
  for (uint8_t i = 0; i < payLen; i++) rs485.write(payload[i]);
  rs485.write(chk);
  rs485.flush();
  rs485SetRX();
  delay(10);
}

uint8_t readResponse(uint8_t expectedId, uint8_t *respPayload, uint8_t &respPayLen, unsigned long timeout) {
  uint8_t buf[16];
  int count = 0;
  unsigned long start = millis();

  while (millis() - start < timeout) {
    if (rs485.available()) {
      buf[count++] = rs485.read();
      if (count >= 4) break;
    }
  }

  if (count < 4) { while (rs485.available()) rs485.read(); return 0; }
  if (buf[0] != SHDR || buf[1] != expectedId) { while (rs485.available()) rs485.read(); return 0; }

  uint8_t respCmd = buf[2];
  uint8_t pLen = buf[3];
  if (pLen > 8) { while (rs485.available()) rs485.read(); return 0; }

  int remaining = pLen + 1;
  start = millis();
  while (millis() - start < 50) {
    if (rs485.available()) {
      buf[count++] = rs485.read();
      remaining--;
      if (remaining <= 0) break;
    }
  }
  while (rs485.available()) rs485.read();
  if (remaining > 0) return 0;

  for (uint8_t i = 0; i < pLen; i++) respPayload[i] = buf[4 + i];
  respPayLen = pLen;

  uint8_t rxChk = buf[4 + pLen];
  if (rxChk != computeChecksum(expectedId, respCmd, pLen, respPayload)) return 0;

  return respCmd;
}

// ══════════════════════════════════════════════════════════════
//  RS485 — HIGH LEVEL COMMANDS
// ══════════════════════════════════════════════════════════════
bool pingDevice(uint8_t id, unsigned long timeout) {
  sendCmd(id, CMD_PING);
  uint8_t payload[8];
  uint8_t payLen = 0;
  uint8_t resp = readResponse(id, payload, payLen, timeout);

  if (resp == CMD_PONG && payLen >= 4) {
    // Update or add device
    int idx = findDevice(id);
    if (idx < 0) {
      idx = freeSlot();
      if (idx >= 0) {
        memset(&devices[idx], 0, sizeof(Device));
        devices[idx].active = true;
        devices[idx].id = id;
        deviceCount++;
      }
    }
    if (idx >= 0) {
      devices[idx].cls       = payload[0];
      devices[idx].snsrType  = payload[1];
      devices[idx].snsrCount = payload[2];
      devices[idx].capFlags  = payload[3];
      devices[idx].online    = true;
      devices[idx].failCount = 0;
      devices[idx].lastSeenMs = millis();
    }
    return true;
  }
  return false;
}

bool getStatus(uint8_t id) {
  sendCmd(id, CMD_GET_STATUS);
  uint8_t payload[8];
  uint8_t payLen = 0;
  uint8_t resp = readResponse(id, payload, payLen, RESPONSE_TIMEOUT_MS);

  if (resp == CMD_STATUS_RESP && payLen >= 4) {
    int idx = findDevice(id);
    if (idx >= 0) {
      devices[idx].stateVal     = payload[0];
      devices[idx].snsrBits     = payload[1];
      devices[idx].confirmedPct = payload[2];
      devices[idx].statusFlags  = payload[3];
      devices[idx].online       = true;
      devices[idx].failCount    = 0;
      devices[idx].lastSeenMs   = millis();
      devices[idx].totalOk++;
    }
    return true;
  }

  int idx = findDevice(id);
  if (idx >= 0) {
    devices[idx].failCount++;
    devices[idx].totalFail++;
    if (devices[idx].failCount >= OFFLINE_THRESHOLD) {
      if (devices[idx].online) {
        devices[idx].online = false;
        Serial.printf("[OFFLINE] Device %d\n", id);
      }
    }
  }
  return false;
}

bool sendDeviceCmd(uint8_t id, uint8_t cmd) {
  sendCmd(id, cmd);
  uint8_t payload[8];
  uint8_t payLen = 0;
  uint8_t resp = readResponse(id, payload, payLen, RESPONSE_TIMEOUT_MS);
  return (resp == CMD_ACK && payLen >= 1);
}

// ══════════════════════════════════════════════════════════════
//  SCAN
// ══════════════════════════════════════════════════════════════
void scanBus() {
  Serial.println("\n======== RS485 BUS SCAN ========");
  int found = 0;
  for (uint8_t id = 1; id <= SCAN_MAX; id++) {
    Serial.printf("  ID %d... ", id);
    if (pingDevice(id, SCAN_TIMEOUT_MS)) {
      int idx = findDevice(id);
      Serial.printf("ONLINE  cls=%s  sensor=%s(%d)\n",
        clsName(devices[idx].cls), snsrName(devices[idx].snsrType), devices[idx].snsrCount);
      found++;
    } else {
      Serial.println("offline");
    }
    delay(20);
  }
  Serial.printf("======== Found: %d devices ========\n", found);
  saveDeviceList();
}

// ══════════════════════════════════════════════════════════════
//  AUTO-POLL — one device per tick
// ══════════════════════════════════════════════════════════════
void runPoll() {
  if (deviceCount == 0 || scanRequested) return;
  if (millis() - lastPollTime < POLL_INTERVAL_MS) return;
  lastPollTime = millis();

  // Find next active device
  int startIdx = pollIndex;
  do {
    pollIndex = (pollIndex + 1) % MAX_DEVICES;
    if (devices[pollIndex].active) break;
  } while (pollIndex != startIdx);

  if (!devices[pollIndex].active) return;

  Device &d = devices[pollIndex];
  d.lastPollMs = millis();

  if (getStatus(d.id)) {
    // Recovered?
    if (!d.online) {
      d.online = true;
      Serial.printf("[ONLINE] Device %d\n", d.id);
    }
  }
}

// ══════════════════════════════════════════════════════════════
//  MOTOR GPIO
// ══════════════════════════════════════════════════════════════
void setMotor(bool on) {
  motorRunning = on;
  digitalWrite(MOTOR_PIN, on ? MOTOR_ACTIVE : !MOTOR_ACTIVE);
  Serial.printf("[MOTOR] %s\n", on ? "ON" : "OFF");
}

// ══════════════════════════════════════════════════════════════
//  JSON API
// ══════════════════════════════════════════════════════════════
void apiDevices() {
  String json = "{\"devices\":[";
  bool first = true;
  for (int i = 0; i < MAX_DEVICES; i++) {
    if (!devices[i].active) continue;
    Device &d = devices[i];
    if (!first) json += ",";
    first = false;
    json += "{";
    json += "\"id\":" + String(d.id);
    json += ",\"cls\":" + String(d.cls);
    json += ",\"clsName\":\"" + String(clsName(d.cls)) + "\"";
    json += ",\"snsrType\":" + String(d.snsrType);
    json += ",\"snsrCount\":" + String(d.snsrCount);
    json += ",\"online\":" + String(d.online ? "true" : "false");
    json += ",\"stateVal\":" + String(d.stateVal);
    if (d.cls == CLS_VALVE) json += ",\"stateName\":\"" + String(valveStateName(d.stateVal)) + "\"";
    if (d.cls == CLS_MOTOR) json += ",\"stateName\":\"" + String(motorStateName(d.stateVal)) + "\"";
    json += ",\"snsrBits\":" + String(d.snsrBits);
    json += ",\"pct\":" + String(d.confirmedPct == 0xFF ? -1 : (int)d.confirmedPct);
    json += ",\"flags\":" + String(d.statusFlags);
    json += ",\"totalOk\":" + String(d.totalOk);
    json += ",\"totalFail\":" + String(d.totalFail);
    unsigned long ago = d.lastSeenMs > 0 ? (millis() - d.lastSeenMs) / 1000 : 0;
    json += ",\"lastSeenSec\":" + String(ago);
    json += "}";
  }
  json += "],\"motor\":" + String(motorRunning ? "true" : "false");
  json += ",\"deviceCount\":" + String(deviceCount);
  json += ",\"uptime\":" + String(millis() / 1000);
  json += "}";
  server.send(200, "application/json", json);
}

void apiScan() {
  scanRequested = true;
  server.send(200, "application/json", "{\"status\":\"scanning\"}");
}

void apiStatus() {
  if (!server.hasArg("id")) { server.send(400, "application/json", "{\"error\":\"missing id\"}"); return; }
  int id = server.arg("id").toInt();
  if (id < 1 || id > 50) { server.send(400, "application/json", "{\"error\":\"invalid id\"}"); return; }

  if (getStatus(id)) {
    int idx = findDevice(id);
    if (idx >= 0) {
      Device &d = devices[idx];
      String json = "{\"id\":" + String(d.id) + ",\"online\":true";
      json += ",\"stateVal\":" + String(d.stateVal);
      json += ",\"pct\":" + String(d.confirmedPct == 0xFF ? -1 : (int)d.confirmedPct);
      json += ",\"bits\":" + String(d.snsrBits);
      json += ",\"flags\":" + String(d.statusFlags) + "}";
      server.send(200, "application/json", json);
      return;
    }
  }
  server.send(200, "application/json", "{\"id\":" + String(id) + ",\"online\":false}");
}

void apiCmd() {
  if (!server.hasArg("id") || !server.hasArg("action")) {
    server.send(400, "application/json", "{\"error\":\"missing id or action\"}"); return;
  }
  int id = server.arg("id").toInt();
  String action = server.arg("action");
  uint8_t cmd = 0;
  String label = "";

  if (action == "open")  { cmd = CMD_VALVE_OPEN;  label = "VALVE_OPEN"; }
  else if (action == "close") { cmd = CMD_VALVE_CLOSE; label = "VALVE_CLOSE"; }
  else if (action == "on")    { cmd = CMD_MOTOR_ON;    label = "MOTOR_ON"; }
  else if (action == "off")   { cmd = CMD_MOTOR_OFF;   label = "MOTOR_OFF"; }
  else { server.send(400, "application/json", "{\"error\":\"invalid action\"}"); return; }

  bool ok = sendDeviceCmd(id, cmd);
  server.send(200, "application/json",
    "{\"id\":" + String(id) + ",\"action\":\"" + action + "\",\"ok\":" + (ok ? "true" : "false") + "}");
}

void apiMotor() {
  if (server.hasArg("set")) {
    String val = server.arg("set");
    setMotor(val == "on" || val == "1");
  }
  server.send(200, "application/json",
    "{\"motor\":" + String(motorRunning ? "true" : "false") + "}");
}

void apiRemove() {
  if (!server.hasArg("id")) { server.send(400, "application/json", "{\"error\":\"missing id\"}"); return; }
  int id = server.arg("id").toInt();
  int idx = findDevice(id);
  if (idx >= 0) {
    devices[idx].active = false;
    deviceCount--;
    saveDeviceList();
    server.send(200, "application/json", "{\"removed\":" + String(id) + "}");
  } else {
    server.send(404, "application/json", "{\"error\":\"not found\"}");
  }
}

// ══════════════════════════════════════════════════════════════
//  SERIAL COMMANDS
// ══════════════════════════════════════════════════════════════
void processSerial(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  String lower = cmd; lower.toLowerCase();
  Serial.print("\n> "); Serial.println(cmd);

  if (lower == "scan") { scanBus(); return; }
  if (lower == "list") {
    if (deviceCount == 0) { Serial.println("  No devices. Run 'scan'"); return; }
    Serial.println("\n-------- Known Devices --------");
    for (int i = 0; i < MAX_DEVICES; i++) {
      if (!devices[i].active) continue;
      Device &d = devices[i];
      Serial.printf("  ID %2d: %-7s sensor=%-4s(%d) %s",
        d.id, clsName(d.cls), snsrName(d.snsrType), d.snsrCount,
        d.online ? "ONLINE " : "OFFLINE");
      if (d.online) {
        if (d.cls == CLS_VALVE) Serial.printf(" valve=%s", valveStateName(d.stateVal));
        if (d.cls == CLS_MOTOR) Serial.printf(" motor=%s", motorStateName(d.stateVal));
        if (d.snsrType != SNSR_NONE) Serial.printf(" level=%d%%", d.confirmedPct);
      }
      Serial.printf(" ok=%lu fail=%lu\n", d.totalOk, d.totalFail);
    }
    Serial.printf("-------- Total: %d --------\n", deviceCount);
    return;
  }
  if (lower == "motor on")  { setMotor(true); return; }
  if (lower == "motor off") { setMotor(false); return; }
  if (lower == "help") {
    Serial.println("  scan, list, ping <id>, status <id>");
    Serial.println("  open <id>, close <id>, on <id>, off <id>");
    Serial.println("  add <id>, remove <id>, motor on/off");
    return;
  }

  int sp = lower.indexOf(' ');
  if (sp > 0) {
    String verb = lower.substring(0, sp);
    int id = cmd.substring(sp + 1).toInt();

    if (verb == "add" && id >= 1 && id <= 50) {
      if (findDevice(id) >= 0) { Serial.println("  Already in list"); return; }
      if (pingDevice(id, RESPONSE_TIMEOUT_MS)) {
        saveDeviceList();
        Serial.printf("  Device %d added\n", id);
      } else {
        Serial.printf("  Device %d: no response\n", id);
      }
      return;
    }
    if (verb == "remove" && id >= 1 && id <= 50) {
      int idx = findDevice(id);
      if (idx >= 0) {
        devices[idx].active = false;
        deviceCount--;
        saveDeviceList();
        Serial.printf("  Device %d removed\n", id);
      } else {
        Serial.println("  Not in list");
      }
      return;
    }

    if (id < 1 || id > 50) { Serial.println("  Invalid ID"); return; }

    if (verb == "ping") {
      if (pingDevice(id, RESPONSE_TIMEOUT_MS)) {
        int idx = findDevice(id);
        Serial.printf("  Slave %d: ONLINE cls=%s sensor=%s(%d)\n",
          id, clsName(devices[idx].cls), snsrName(devices[idx].snsrType), devices[idx].snsrCount);
      } else {
        Serial.printf("  Slave %d: offline\n", id);
      }
      return;
    }
    if (verb == "status") {
      if (getStatus(id)) {
        int idx = findDevice(id);
        if (idx >= 0) {
          Device &d = devices[idx];
          Serial.printf("  Slave %d STATUS:\n", id);
          if (d.cls == CLS_VALVE) Serial.printf("    Valve : %s\n", valveStateName(d.stateVal));
          if (d.cls == CLS_MOTOR) Serial.printf("    Motor : %s\n", motorStateName(d.stateVal));
          if (d.snsrType != SNSR_NONE) {
            Serial.printf("    Level : %d%%\n", d.confirmedPct == 0xFF ? -1 : d.confirmedPct);
            Serial.printf("    Bits  : 0x%02X\n", d.snsrBits);
          }
          Serial.printf("    Flags : 0x%02X\n", d.statusFlags);
        }
      } else {
        Serial.printf("  Slave %d: no response\n", id);
      }
      return;
    }
    if (verb == "open")  { Serial.printf("  %s\n", sendDeviceCmd(id, CMD_VALVE_OPEN)  ? "OK" : "FAIL"); return; }
    if (verb == "close") { Serial.printf("  %s\n", sendDeviceCmd(id, CMD_VALVE_CLOSE) ? "OK" : "FAIL"); return; }
    if (verb == "on")    { Serial.printf("  %s\n", sendDeviceCmd(id, CMD_MOTOR_ON)    ? "OK" : "FAIL"); return; }
    if (verb == "off")   { Serial.printf("  %s\n", sendDeviceCmd(id, CMD_MOTOR_OFF)   ? "OK" : "FAIL"); return; }
  }

  Serial.println("  Unknown. Type 'help'");
}

// ══════════════════════════════════════════════════════════════
//  SETUP
// ══════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(500);

  // Motor pin
  pinMode(MOTOR_PIN, OUTPUT);
  digitalWrite(MOTOR_PIN, !MOTOR_ACTIVE);

  // RS485 DE/RE
  pinMode(RS485_DIR_PIN, OUTPUT);
  digitalWrite(RS485_DIR_PIN, LOW);
  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  // Load device registry
  loadDeviceList();

  // WiFi AP
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.println("AP: " + String(AP_SSID));
  Serial.println("IP: " + WiFi.softAPIP().toString());

  // JSON API endpoints
  server.on("/api/devices", apiDevices);
  server.on("/api/scan",    apiScan);
  server.on("/api/status",  apiStatus);
  server.on("/api/cmd",     apiCmd);
  server.on("/api/motor",   apiMotor);
  server.on("/api/remove",  apiRemove);

  // Root — simple info
  server.on("/", []() {
    server.send(200, "text/html",
      "<html><body style='font-family:monospace;background:#1a1a2e;color:#eee;padding:20px'>"
      "<h2>SenseFlow Master v3</h2>"
      "<p>API: /api/devices | /api/scan | /api/status?id=X | /api/cmd?id=X&action=open</p>"
      "<p>Motor: /api/motor?set=on | /api/motor?set=off</p>"
      "<p><a href='/api/devices' style='color:#0ea5e9'>View Devices JSON</a></p>"
      "</body></html>");
  });

  server.begin();
  Serial.println("HTTP server on port 80");

  Serial.println("\n========================================");
  Serial.println("  SenseFlow Master v3.0");
  Serial.println("  RS485 DE/RE | WiFi AP | JSON API");
  Serial.println("  Motor GPIO: " + String(MOTOR_PIN));
  Serial.println("  Type 'help' for commands");
  Serial.println("========================================\n");

  // Auto-scan at boot
  scanBus();
}

// ══════════════════════════════════════════════════════════════
//  LOOP
// ══════════════════════════════════════════════════════════════
void loop() {
  // HTTP server
  server.handleClient();

  // Deferred scan (from API)
  if (scanRequested) {
    scanRequested = false;
    scanBus();
  }

  // Auto-poll
  runPoll();

  // Serial commands
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputBuf.length() > 0) { processSerial(inputBuf); inputBuf = ""; }
    } else { inputBuf += c; }
  }
}
