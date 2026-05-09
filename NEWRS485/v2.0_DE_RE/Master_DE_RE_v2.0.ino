// ============================================================
//  RS485 DE/RE Test — MASTER
//  No WiFi, no OTA — pure RS485 test
//
//  Wiring:
//    GPIO17 (TX) → DI
//    GPIO16 (RX) ← RO
//    GPIO25      → DE + RE (tied together)
//    Bus: A↔A, B↔B, GND↔GND
//
//  Serial commands:
//    scan           Scan IDs 1-10
//    ping <id>      Ping single device
//    status <id>    Get sensor status
//    help
// ============================================================

#include <HardwareSerial.h>

#define RS485_RX_PIN    16
#define RS485_TX_PIN    17
#define RS485_DIR_PIN   25    // DE + RE tied together
#define RS485_BAUD      9600

#define RESPONSE_TIMEOUT_MS  300
#define SCAN_TIMEOUT_MS      300
#define BUS_SETTLE_MS        10   // Much shorter with DE/RE — no auto-direction delays

// Protocol
#define MHDR  0xAA
#define SHDR  0xBB
#define CMD_PING        0x01
#define CMD_PONG        0x02
#define CMD_GET_STATUS  0x10
#define CMD_STATUS_RESP 0x11
#define CMD_ERROR       0xFF

#define CLS_VALVE   0x01
#define CLS_SENSOR  0x02
#define SNSR_DIP    0x01
#define SNSR_US     0x02

#define SCAN_MAX  10

HardwareSerial rs485(2);
String inputBuf = "";

const char* clsName(uint8_t c) {
  if (c == CLS_VALVE) return "Valve";
  if (c == CLS_SENSOR) return "Sensor";
  return "Unknown";
}

const char* snsrName(uint8_t t) {
  if (t == SNSR_DIP) return "DIP";
  if (t == SNSR_US) return "Ultrasonic";
  return "None";
}

// ── RS485 with DE/RE control ─────────────────────────────────

void rs485SetTX() {
  digitalWrite(RS485_DIR_PIN, HIGH);  // Enable transmit
  delayMicroseconds(50);             // Let module switch
}

void rs485SetRX() {
  delayMicroseconds(50);             // Let last byte finish
  digitalWrite(RS485_DIR_PIN, LOW);   // Enable receive
}

uint8_t computeChecksum(uint8_t id, uint8_t cmd, uint8_t len, uint8_t *pay) {
  uint8_t x = id ^ cmd ^ len;
  for (uint8_t i = 0; i < len; i++) x ^= pay[i];
  return x;
}

void sendCmd(uint8_t id, uint8_t cmd) {
  while (rs485.available()) rs485.read();  // Flush RX

  uint8_t chk = computeChecksum(id, cmd, 0, NULL);

  rs485SetTX();
  rs485.write(MHDR);
  rs485.write(id);
  rs485.write(cmd);
  rs485.write((uint8_t)0);  // payload length = 0
  rs485.write(chk);
  rs485.flush();   // Wait for all bytes to transmit
  rs485SetRX();

  delay(BUS_SETTLE_MS);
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

  if (count < 4) {
    while (rs485.available()) rs485.read();
    return 0;
  }

  if (buf[0] != SHDR || buf[1] != expectedId) {
    while (rs485.available()) rs485.read();
    return 0;
  }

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
  uint8_t expectedChk = computeChecksum(expectedId, respCmd, pLen, respPayload);
  if (rxChk != expectedChk) return 0;

  return respCmd;
}

// ── Commands ─────────────────────────────────────────────────

bool pingDevice(uint8_t id, unsigned long timeout) {
  sendCmd(id, CMD_PING);
  uint8_t payload[8];
  uint8_t payLen = 0;
  uint8_t resp = readResponse(id, payload, payLen, timeout);

  if (resp == CMD_PONG && payLen >= 4) {
    Serial.printf("  Slave %d: ONLINE  cls=%s  sensor=%s(%d)  flags=0x%02X\n",
      id, clsName(payload[0]), snsrName(payload[1]), payload[2], payload[3]);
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
    uint8_t pct = payload[2];
    uint8_t flags = payload[3];
    Serial.printf("  Slave %d STATUS:\n", id);
    Serial.printf("    Level  : %s\n", pct == 0xFF ? "OFFLINE" : (String(pct) + "%").c_str());
    Serial.printf("    Bits   : 0x%02X\n", payload[1]);
    Serial.printf("    Flags  : 0x%02X", flags);
    if (flags & 0x01) Serial.print(" [snsErr]");
    if (flags & 0x20) Serial.print(" [snsOffline]");
    Serial.println();
    return true;
  }
  Serial.printf("  Slave %d: no response\n", id);
  return false;
}

void scanBus() {
  Serial.println("\n======== RS485 BUS SCAN (DE/RE) ========");
  int found = 0;
  for (uint8_t id = 1; id <= SCAN_MAX; id++) {
    Serial.printf("  ID %d... ", id);
    if (pingDevice(id, SCAN_TIMEOUT_MS)) {
      found++;
    } else {
      Serial.println("offline");
    }
    delay(20);
  }
  Serial.printf("======== Found: %d devices ========\n\n", found);
}

void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  String lower = cmd; lower.toLowerCase();
  Serial.print("\n> "); Serial.println(cmd);

  if (lower == "scan") { scanBus(); return; }
  if (lower == "help") {
    Serial.println("  scan, ping <id>, status <id>");
    return;
  }

  int sp = lower.indexOf(' ');
  if (sp > 0) {
    String verb = lower.substring(0, sp);
    int id = cmd.substring(sp + 1).toInt();
    if (id < 1 || id > 50) { Serial.println("  Invalid ID"); return; }
    if (verb == "ping") { if (!pingDevice(id, RESPONSE_TIMEOUT_MS)) Serial.printf("  Slave %d: offline\n", id); return; }
    if (verb == "status") { getStatus(id); return; }
  }
  Serial.println("  Unknown. Type 'help'");
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(RS485_DIR_PIN, OUTPUT);
  digitalWrite(RS485_DIR_PIN, LOW);  // Start in RX mode

  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  Serial.println("\n========================================");
  Serial.println("  RS485 DE/RE Test Master");
  Serial.println("  DIR pin: GPIO25");
  Serial.println("  Type 'scan' to find slaves");
  Serial.println("========================================\n");

  scanBus();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputBuf.length() > 0) { processCommand(inputBuf); inputBuf = ""; }
    } else { inputBuf += c; }
  }
}
