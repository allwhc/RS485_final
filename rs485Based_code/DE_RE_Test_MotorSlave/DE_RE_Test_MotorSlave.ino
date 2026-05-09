// ============================================================
//  RS485 DE/RE Motor Slave (LED = Motor)
//  Bare ESP32 — onboard LED (GPIO2) acts as motor
//  Master sends MOTOR_ON/OFF, slave controls LED
//
//  Wiring:
//    GPIO17 (TX) → DI
//    GPIO16 (RX) ← RO
//    GPIO25      → DE + RE
//    GPIO2       = Onboard LED (motor output)
// ============================================================

#include <HardwareSerial.h>
#include <Preferences.h>

// ── CONFIG ───────────────────────────────────────────────────
#define MY_ADDRESS_DEFAULT  3
#define MOTOR_PIN           2     // Onboard LED

// ── RS485 ────────────────────────────────────────────────────
#define RS485_RX_PIN   16
#define RS485_TX_PIN   17
#define RS485_DIR_PIN  25
#define RS485_BAUD     9600

// ── Protocol ─────────────────────────────────────────────────
#define MASTER_HEADER  0xAA
#define SLAVE_HEADER   0xBB
#define CMD_PING        0x01
#define CMD_PONG        0x02
#define CMD_GET_STATUS  0x10
#define CMD_STATUS_RESP 0x11
#define CMD_MOTOR_ON    0x22
#define CMD_MOTOR_OFF   0x23
#define CMD_VALVE_OPEN  0x20
#define CMD_VALVE_CLOSE 0x21
#define CMD_ACK         0x30
#define CMD_ERROR       0xFF

#define ACK_EXECUTED    0x00
#define ACK_ALREADY     0x01

#define ERR_NOT_SUPPORTED 0x05
#define ERR_BAD_CHECKSUM  0x01
#define ERR_BAD_PAYLEN    0x03
#define ERR_UNKNOWN_CMD   0x02

// ── Device class ─────────────────────────────────────────────
#define CAP_CLASS_MOTOR  0x03
#define CAP_SENSOR_NONE  0x00
#define CAP_FLAG_NONE    0x00

// ── Motor states ─────────────────────────────────────────────
#define MOTOR_STOPPED  0
#define MOTOR_RUNNING  1

// ── Globals ──────────────────────────────────────────────────
HardwareSerial rs485(2);
Preferences prefs;

uint8_t myAddress = MY_ADDRESS_DEFAULT;
uint8_t motorState = MOTOR_STOPPED;

unsigned long rs485MsgReceived = 0;
unsigned long rs485MsgIgnored = 0;
unsigned long rs485ResponseSent = 0;

// ── RS485 DE/RE ──────────────────────────────────────────────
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

// ── Motor control ────────────────────────────────────────────
uint8_t motorOn() {
  if (motorState == MOTOR_RUNNING) return ACK_ALREADY;
  motorState = MOTOR_RUNNING;
  digitalWrite(MOTOR_PIN, HIGH);
  Serial.println("[MOTOR] ON");
  return ACK_EXECUTED;
}

uint8_t motorOff() {
  if (motorState == MOTOR_STOPPED) return ACK_ALREADY;
  motorState = MOTOR_STOPPED;
  digitalWrite(MOTOR_PIN, LOW);
  Serial.println("[MOTOR] OFF");
  return ACK_EXECUTED;
}

const char* motorStateName() {
  return motorState == MOTOR_RUNNING ? "RUNNING" : "STOPPED";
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
      uint8_t resp[4] = { CAP_CLASS_MOTOR, CAP_SENSOR_NONE, 0, CAP_FLAG_NONE };
      rs485Send(CMD_PONG, resp, 4);
      Serial.printf("[RS485] PING -> PONG (#%lu)\n", rs485MsgReceived);
      break;
    }
    case CMD_GET_STATUS: {
      // [motorState, 0, 0, 0]
      uint8_t resp[4] = { motorState, 0, 0, 0 };
      rs485Send(CMD_STATUS_RESP, resp, 4);
      Serial.printf("[RS485] STATUS -> %s (#%lu)\n", motorStateName(), rs485MsgReceived);
      break;
    }
    case CMD_MOTOR_ON: {
      uint8_t result = motorOn();
      uint8_t resp[1] = { result };
      rs485Send(CMD_ACK, resp, 1);
      Serial.printf("[RS485] MOTOR_ON -> 0x%02X\n", result);
      break;
    }
    case CMD_MOTOR_OFF: {
      uint8_t result = motorOff();
      uint8_t resp[1] = { result };
      rs485Send(CMD_ACK, resp, 1);
      Serial.printf("[RS485] MOTOR_OFF -> 0x%02X\n", result);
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
      prefs.begin("sfSlave", false); prefs.putUChar("devid", myAddress); prefs.end();
      Serial.printf("ID set to %d — rebooting\n", val);
      delay(500); ESP.restart();
    } else Serial.println("Usage: id <1-50>");
    return;
  }
  if (lower == "on")     { motorOn(); return; }
  if (lower == "off")    { motorOff(); return; }
  if (lower == "status") {
    Serial.printf("\n  ID: %d  Motor: %s\n", myAddress, motorStateName());
    Serial.printf("  RS485: recv=%lu ign=%lu sent=%lu\n\n",
      rs485MsgReceived, rs485MsgIgnored, rs485ResponseSent);
    return;
  }
  if (lower == "reboot") { delay(500); ESP.restart(); }
  Serial.println("Commands: id <n>, on, off, status, reboot");
}

// ── Setup ────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);

  // Load ID
  prefs.begin("sfSlave", true);
  myAddress = prefs.getUChar("devid", MY_ADDRESS_DEFAULT);
  prefs.end();
  if (myAddress < 1 || myAddress > 50) myAddress = MY_ADDRESS_DEFAULT;

  // Motor pin (onboard LED)
  pinMode(MOTOR_PIN, OUTPUT);
  digitalWrite(MOTOR_PIN, LOW);

  // RS485 DE/RE
  pinMode(RS485_DIR_PIN, OUTPUT);
  digitalWrite(RS485_DIR_PIN, LOW);
  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  Serial.println("\n========================================");
  Serial.println("  RS485 DE/RE Motor Slave");
  Serial.printf("  ID: %d  Motor: GPIO%d (LED)\n", myAddress, MOTOR_PIN);
  Serial.println("  DIR: GPIO25  (DE+RE)");
  Serial.println("  Commands: on, off, status, id <n>");
  Serial.println("========================================\n");
}

// ── Loop ─────────────────────────────────────────────────────
void loop() {
  if (rs485.available() >= 5) rs485ProcessIncoming();
  handleSerial();
}
