// ============================================================
//  SenseFlow Basic Master — Extended Protocol
//  Version : 1.0.0
//
//  Speaks the extended RS485 protocol:
//    Master→Slave: [0xAA][ID][CMD][LEN][PAYLOAD...][XOR]
//    Slave→Master: [0xBB][ID][CMD][LEN][PAYLOAD...][XOR]
//    XOR = id ^ cmd ^ len ^ payload[0..n]
//
//  Commands (Serial Monitor):
//    scan           Scan bus IDs 1-50
//    ping <id>      Ping single device
//    status <id>    Get status from device
//    open <id>      Valve open command
//    close <id>     Valve close command
//    list           Show discovered devices
//    help           Show commands
//
//  WIRING:
//    ESP32 GPIO16 (UART2 RX) ←── RS485 Module TXD
//    ESP32 GPIO17 (UART2 TX) ──→ RS485 Module RXD
//    Bus: A↔A  B↔B  GND↔GND
//
//  Serial monitor: 115200 baud
// ============================================================

#include <HardwareSerial.h>

// ── RS485 ─────────────────────────────────────────────────────
#define RS485_RX_PIN    16
#define RS485_TX_PIN    17
#define RS485_BAUD      9600

// ── Timing ────────────────────────────────────────────────────
#define RESPONSE_TIMEOUT_MS  400
#define SCAN_TIMEOUT_MS      400
#define MAX_RETRIES          3
#define RETRY_DELAY_MS       100
#define BUS_SETTLE_MS        50     // Delay after each transaction — let other slaves flush buffers

// ── Protocol ──────────────────────────────────────────────────
#define MHDR  0xAA
#define SHDR  0xBB

#define CMD_PING          0x01
#define CMD_PONG          0x02
#define CMD_GET_STATUS    0x10
#define CMD_STATUS_RESP   0x11
#define CMD_VALVE_OPEN    0x20
#define CMD_VALVE_CLOSE   0x21
#define CMD_ACK           0x30
#define CMD_GET_CONFIG    0x43
#define CMD_CONFIG_RESP   0x44
#define CMD_ERROR         0xFF

// ── Device classes ────────────────────────────────────────────
#define CLS_VALVE   0x01
#define CLS_SENSOR  0x02

// ── Sensor types ──────────────────────────────────────────────
#define SNSR_NONE   0x00
#define SNSR_DIP    0x01
#define SNSR_US     0x02

// ── Scan limits ───────────────────────────────────────────────
#define SCAN_MIN  1
#define SCAN_MAX  10   // keep small for quick scan, increase if needed

// ── Device info ───────────────────────────────────────────────
#define MAX_DEVICES 20

struct DeviceInfo {
  uint8_t id;
  bool    found;
  uint8_t cls;        // CLS_VALVE / CLS_SENSOR
  uint8_t snsrType;   // SNSR_NONE / SNSR_DIP / SNSR_US
  uint8_t snsrCount;
  uint8_t capFlags;
};

DeviceInfo devices[MAX_DEVICES];
int deviceCount = 0;

// ── Globals ───────────────────────────────────────────────────
HardwareSerial rs485(2);
String inputBuf = "";

// ── Valve state names ─────────────────────────────────────────
const char* valveStateName(uint8_t s) {
  switch (s) {
    case 0: return "RECOVERY";
    case 1: return "OPENING";
    case 2: return "OPEN";
    case 3: return "CLOSING";
    case 4: return "CLOSED";
    case 5: return "FAULT";
    case 6: return "LS_ERROR";
    default: return "UNKNOWN";
  }
}

const char* clsName(uint8_t c) {
  if (c == CLS_VALVE)  return "Valve";
  if (c == CLS_SENSOR) return "Sensor";
  return "Unknown";
}

const char* snsrName(uint8_t t) {
  if (t == SNSR_DIP) return "DIP";
  if (t == SNSR_US)  return "Ultrasonic";
  return "None";
}

// ══════════════════════════════════════════════════════════════
//  LOW-LEVEL RS485
// ══════════════════════════════════════════════════════════════

uint8_t computeChecksum(uint8_t id, uint8_t cmd, uint8_t len, uint8_t *pay) {
  uint8_t x = id ^ cmd ^ len;
  for (uint8_t i = 0; i < len; i++) x ^= pay[i];
  return x;
}

void sendFrame(uint8_t id, uint8_t cmd, uint8_t *payload, uint8_t payLen) {
  // Flush RX
  while (rs485.available()) rs485.read();

  uint8_t chk = computeChecksum(id, cmd, payLen, payload);
  rs485.write(MHDR);
  rs485.write(id);
  rs485.write(cmd);
  rs485.write(payLen);
  for (uint8_t i = 0; i < payLen; i++) rs485.write(payload[i]);
  rs485.write(chk);
  rs485.flush();

  delay(30);  // Bus turnaround — auto-direction modules need time to switch to RX
}

// Send command with no payload
void sendCmd(uint8_t id, uint8_t cmd) {
  sendFrame(id, cmd, NULL, 0);
}

// Read response frame
// Returns: response CMD byte, or 0 on failure
// Fills respPayload and respPayLen on success
uint8_t readResponse(uint8_t expectedId, uint8_t *respPayload, uint8_t &respPayLen, unsigned long timeout) {
  uint8_t buf[16];
  int count = 0;
  unsigned long start = millis();

  // Read header + id + cmd + len = 4 bytes minimum
  while (millis() - start < timeout) {
    if (rs485.available()) {
      buf[count++] = rs485.read();
      if (count >= 4) break;
    }
  }

  if (count < 4) {
    while (rs485.available()) rs485.read();
    delay(BUS_SETTLE_MS);
    return 0;  // TIMEOUT
  }

  if (buf[0] != SHDR) {
    while (rs485.available()) rs485.read();
    Serial.printf("  [!] Bad header: 0x%02X\n", buf[0]);
    return 0;
  }

  if (buf[1] != expectedId) {
    while (rs485.available()) rs485.read();
    Serial.printf("  [!] Wrong addr: got %d expected %d\n", buf[1], expectedId);
    return 0;
  }

  uint8_t respCmd = buf[2];
  uint8_t pLen    = buf[3];

  if (pLen > 8) {
    while (rs485.available()) rs485.read();
    Serial.printf("  [!] Payload too long: %d\n", pLen);
    return 0;
  }

  // Read payload + checksum
  int remaining = pLen + 1;  // payload bytes + 1 checksum byte
  start = millis();
  while (millis() - start < 50) {
    if (rs485.available()) {
      buf[count++] = rs485.read();
      remaining--;
      if (remaining <= 0) break;
    }
  }

  // Flush extra
  while (rs485.available()) rs485.read();

  if (remaining > 0) {
    Serial.printf("  [!] Short frame: missing %d bytes\n", remaining);
    return 0;
  }

  // Extract payload
  for (uint8_t i = 0; i < pLen; i++) {
    respPayload[i] = buf[4 + i];
  }
  respPayLen = pLen;

  // Verify checksum
  uint8_t rxChk = buf[4 + pLen];
  uint8_t expectedChk = computeChecksum(expectedId, respCmd, pLen, respPayload);
  if (rxChk != expectedChk) {
    Serial.printf("  [!] Checksum fail: got 0x%02X expected 0x%02X\n", rxChk, expectedChk);
    return 0;
  }

  delay(BUS_SETTLE_MS);  // Let auto-direction modules release the bus
  return respCmd;
}

// ══════════════════════════════════════════════════════════════
//  HIGH-LEVEL COMMANDS
// ══════════════════════════════════════════════════════════════

bool pingDevice(uint8_t id, unsigned long timeout) {
  sendCmd(id, CMD_PING);

  uint8_t payload[8];
  uint8_t payLen = 0;
  uint8_t resp = readResponse(id, payload, payLen, timeout);

  if (resp == CMD_PONG && payLen >= 4) {
    Serial.printf("  Slave %d: ONLINE  cls=%s  sensor=%s(%d)  flags=0x%02X\n",
      id, clsName(payload[0]), snsrName(payload[1]), payload[2], payload[3]);

    // Store in device list
    int idx = -1;
    for (int i = 0; i < deviceCount; i++) {
      if (devices[i].id == id) { idx = i; break; }
    }
    if (idx < 0 && deviceCount < MAX_DEVICES) {
      idx = deviceCount++;
    }
    if (idx >= 0) {
      devices[idx].id        = id;
      devices[idx].found     = true;
      devices[idx].cls       = payload[0];
      devices[idx].snsrType  = payload[1];
      devices[idx].snsrCount = payload[2];
      devices[idx].capFlags  = payload[3];
    }
    return true;
  }

  if (resp == 0) {
    // Timeout — silent for scan
  } else {
    Serial.printf("  Slave %d: unexpected resp CMD=0x%02X\n", id, resp);
  }
  return false;
}

bool getStatus(uint8_t id) {
  sendCmd(id, CMD_GET_STATUS);

  uint8_t payload[8];
  uint8_t payLen = 0;
  uint8_t resp = readResponse(id, payload, payLen, RESPONSE_TIMEOUT_MS);

  if (resp == CMD_STATUS_RESP && payLen >= 4) {
    uint8_t vState = payload[0];
    uint8_t sBits  = payload[1];
    uint8_t pct    = payload[2];
    uint8_t flags  = payload[3];

    Serial.printf("  Slave %d STATUS:\n", id);

    // Find device class
    uint8_t cls = 0;
    for (int i = 0; i < deviceCount; i++) {
      if (devices[i].id == id) { cls = devices[i].cls; break; }
    }

    if (cls == CLS_VALVE) {
      Serial.printf("    Valve   : %s (%d)\n", valveStateName(vState), vState);
    }
    if (pct == 0xFF) {
      Serial.println("    Level   : OFFLINE");
    } else {
      Serial.printf("    Level   : %d%%\n", pct);
    }
    Serial.printf("    Bits    : 0x%02X\n", sBits);
    Serial.printf("    Flags   : 0x%02X", flags);
    if (flags & 0x01) Serial.print(" [snsErr]");
    if (flags & 0x02) Serial.print(" [faultRetry]");
    if (flags & 0x04) Serial.print(" [relayFwd]");
    if (flags & 0x08) Serial.print(" [relayRev]");
    if (flags & 0x10) Serial.print(" [auto]");
    if (flags & 0x20) Serial.print(" [snsOffline]");
    Serial.println();
    return true;
  }

  if (resp == CMD_ERROR && payLen >= 1) {
    Serial.printf("  Slave %d: ERROR 0x%02X\n", id, payload[0]);
  } else {
    Serial.printf("  Slave %d: no response (timeout)\n", id);
  }
  return false;
}

bool sendValveCmd(uint8_t id, uint8_t cmd, const char* label) {
  for (int attempt = 1; attempt <= MAX_RETRIES; attempt++) {
    if (attempt > 1) {
      Serial.printf("  [Retry %d/%d]\n", attempt, MAX_RETRIES);
      delay(RETRY_DELAY_MS);
    }

    sendCmd(id, cmd);

    uint8_t payload[8];
    uint8_t payLen = 0;
    uint8_t resp = readResponse(id, payload, payLen, RESPONSE_TIMEOUT_MS);

    if (resp == CMD_ACK && payLen >= 1) {
      const char* ackNames[] = {"EXECUTED", "ALREADY", "FAULT", "LS_ERROR", "RECOVERY"};
      uint8_t code = payload[0];
      Serial.printf("  Slave %d %s: %s (0x%02X)\n", id, label,
        code <= 4 ? ackNames[code] : "UNKNOWN", code);
      return true;
    }
    if (resp == CMD_ERROR && payLen >= 1) {
      Serial.printf("  Slave %d %s: ERROR 0x%02X\n", id, label, payload[0]);
      return false;
    }
  }
  Serial.printf("  Slave %d %s: FAILED (no response)\n", id, label);
  return false;
}

// ══════════════════════════════════════════════════════════════
//  SCAN
// ══════════════════════════════════════════════════════════════
void scanBus() {
  Serial.println("\n======== RS485 BUS SCAN ========");
  int found = 0;

  for (uint8_t id = SCAN_MIN; id <= SCAN_MAX; id++) {
    Serial.printf("  Scanning ID %d... ", id);
    if (pingDevice(id, SCAN_TIMEOUT_MS)) {
      found++;
    } else {
      Serial.println("offline");
    }
    delay(100);  // Gap between scan pings — auto-direction modules need time
  }

  Serial.printf("======== Found: %d devices ========\n\n", found);
}

void listDevices() {
  if (deviceCount == 0) {
    Serial.println("  No devices discovered. Run 'scan' first.");
    return;
  }
  Serial.println("\n-------- Known Devices --------");
  for (int i = 0; i < deviceCount; i++) {
    DeviceInfo &d = devices[i];
    Serial.printf("  ID %2d: %s  sensor=%s(%d)  flags=0x%02X\n",
      d.id, clsName(d.cls), snsrName(d.snsrType), d.snsrCount, d.capFlags);
  }
  Serial.printf("-------- Total: %d --------\n\n", deviceCount);
}

// ══════════════════════════════════════════════════════════════
//  SERIAL COMMAND HANDLER
// ══════════════════════════════════════════════════════════════
void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  String lower = cmd;
  lower.toLowerCase();

  Serial.print("\n> ");
  Serial.println(cmd);

  if (lower == "scan")   { scanBus(); return; }
  if (lower == "list")   { listDevices(); return; }
  if (lower == "help") {
    Serial.println("Commands:");
    Serial.println("  scan           Scan bus IDs 1-" + String(SCAN_MAX));
    Serial.println("  ping <id>      Ping device");
    Serial.println("  status <id>    Get device status");
    Serial.println("  open <id>      Valve open");
    Serial.println("  close <id>     Valve close");
    Serial.println("  list           Show discovered devices");
    Serial.println("  help           This help");
    return;
  }

  // Commands with ID argument
  int spaceIdx = lower.indexOf(' ');
  if (spaceIdx > 0) {
    String verb = lower.substring(0, spaceIdx);
    int id = cmd.substring(spaceIdx + 1).toInt();

    if (id < 1 || id > 50) {
      Serial.println("  Invalid ID. Use 1-50.");
      return;
    }

    if (verb == "ping") {
      if (!pingDevice((uint8_t)id, RESPONSE_TIMEOUT_MS)) {
        Serial.printf("  Slave %d: offline\n", id);
      }
      return;
    }
    if (verb == "status") {
      getStatus((uint8_t)id);
      return;
    }
    if (verb == "open") {
      sendValveCmd((uint8_t)id, CMD_VALVE_OPEN, "OPEN");
      return;
    }
    if (verb == "close") {
      sendValveCmd((uint8_t)id, CMD_VALVE_CLOSE, "CLOSE");
      return;
    }
  }

  Serial.println("  Unknown command. Type 'help'.");
}

// ══════════════════════════════════════════════════════════════
//  SETUP
// ══════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  delay(1000);

  Serial.println();
  Serial.println("========================================");
  Serial.println("  SenseFlow Basic Master v1.0");
  Serial.println("  Extended Protocol [AA][ID][CMD][LEN][PAY][XOR]");
  Serial.println("========================================");
  Serial.println("  Type 'help' for commands");
  Serial.println("  Type 'scan' to discover devices");
  Serial.println("========================================\n");

  // Auto-scan on boot
  scanBus();
}

// ══════════════════════════════════════════════════════════════
//  LOOP
// ══════════════════════════════════════════════════════════════
void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputBuf.length() > 0) {
        processCommand(inputBuf);
        inputBuf = "";
      }
    } else {
      inputBuf += c;
    }
  }
}
