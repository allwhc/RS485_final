// ============================================================
//  RS485 DE/RE Sensor Slave + MvsConnect + MvsOTA
//  Full featured: RS485 + DIP sensors + WiFi AP + UI + OTA
//
//  Wiring:
//    GPIO17 (TX) → DI
//    GPIO16 (RX) ← RO
//    GPIO25      → DE + RE
//    GPIO32,33,14,27,34,35 = DIP sensors 1-6
//    GPIO15 = Addressable LED
// ============================================================

#include <WiFi.h>
#include <HardwareSerial.h>
#include <Preferences.h>
#include <MvsConnect.h>
#include <mvsota_esp32.h>

// ── CONFIG ───────────────────────────────────────────────────
#define MY_ADDRESS_DEFAULT  2
#define SENSOR_COUNT        4
#define DEVICE_NAME         "SenseFlow-Sensor"
#define FIRMWARE_VERSION    "2.0.0"
#define FIRMWARE_CODE       "SF-SNS-DERE-2026"
#define AP_SUFFIX           "_mvstech"
#define AP_PASSWORD         "mvstech9867"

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

#define DIP_DEBOUNCE_MS 2000UL

struct Debounce {
  bool lastRaw;
  bool stableValue;
  unsigned long stableStart;
};

// ── Globals ──────────────────────────────────────────────────
HardwareSerial rs485(2);
Preferences prefs;
MvsConnect device(DEVICE_NAME, FIRMWARE_VERSION);
MvsOTA mvsota;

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

volatile bool    pendingSave = false;
volatile bool    pendingReboot = false;
volatile uint8_t pendingNewAddress = 0;

// ── Debounce ─────────────────────────────────────────────────
bool updateDebounce(Debounce &db, bool raw, unsigned long ms) {
  if (raw != db.lastRaw) { db.lastRaw = raw; db.stableStart = millis(); }
  else if ((millis() - db.stableStart) >= ms) db.stableValue = raw;
  return db.stableValue;
}

// ── DIP sensors ──────────────────────────────────────────────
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

// ── Serial ───────────────────────────────────────────────────
void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  String lower = line; lower.toLowerCase();

  if (lower.startsWith("id ")) {
    int val = line.substring(3).toInt();
    if (val >= 1 && val <= 50) {
      pendingNewAddress = val;
      pendingReboot = true;
      Serial.printf("ID -> %d, rebooting...\n", val);
    }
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

  // Load ID
  prefs.begin("sfSlave", true);
  myAddress = prefs.getUChar("devid", MY_ADDRESS_DEFAULT);
  prefs.end();
  if (myAddress < 1 || myAddress > 50) myAddress = MY_ADDRESS_DEFAULT;

  // RS485 DE/RE
  pinMode(RS485_DIR_PIN, OUTPUT);
  digitalWrite(RS485_DIR_PIN, LOW);
  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  // DIP sensors
  for (int i = 0; i < SENSOR_COUNT; i++)
    pinMode(DIP_PINS[i], INPUT_PULLDOWN);

  // WiFi AP
  WiFi.mode(WIFI_AP_STA);
  String apName = String(DEVICE_NAME) + "-" + String(myAddress) + AP_SUFFIX;
  WiFi.softAP(apName.c_str(), AP_PASSWORD);
  Serial.println("AP: " + apName);

  // MvsConnect UI
  device.setCustomHTML([]() {
    String html = "<div style='font-family:sans-serif;max-width:340px;margin:0 auto'>";
    html += "<div style='background:#fff;border-radius:12px;padding:20px;margin-bottom:12px;"
            "box-shadow:0 2px 8px rgba(0,0,0,0.1);text-align:center'>";
    html += "<div style='font-size:12px;color:#888'>WATER LEVEL &bull; ID: " + String(myAddress) +
            " &bull; DIP x" + String(SENSOR_COUNT) + "</div>";
    int lvl = confirmedPct;
    String barColor = lvl >= 75 ? "#27ae60" : lvl >= 50 ? "#f39c12" : lvl >= 25 ? "#e67e22" : "#e74c3c";
    html += "<div style='font-size:36px;font-weight:bold;color:" + barColor + "'>" + String(lvl) + "%</div>";
    html += "<div style='background:#ecf0f1;border-radius:8px;height:16px;margin:12px 0;overflow:hidden'>";
    html += "<div style='background:" + barColor + ";width:" + String(lvl) + "%;height:16px;border-radius:8px'></div></div>";

    // Sensor dots
    html += "<div style='display:flex;justify-content:space-between;margin-top:8px'>";
    for (int i = 0; i < SENSOR_COUNT; i++) {
      html += "<span style='width:20px;height:20px;border-radius:50%;display:inline-block;background:";
      html += String(levelActive[i] ? "#27ae60" : "#ddd") + "'></span>";
    }
    html += "</div>";
    if (sensorError) html += "<div style='color:#e67e22;font-size:12px;margin-top:8px;font-weight:bold'>SENSOR ERROR</div>";
    html += "</div>";

    // Device ID settings
    html += "<div style='background:#fff;border-radius:12px;padding:16px;margin-top:12px;"
            "box-shadow:0 2px 8px rgba(0,0,0,0.1)'>";
    html += "<div style='font-size:12px;color:#888;font-weight:bold;margin-bottom:10px'>DEVICE SETTINGS</div>";
    html += "<form method='POST' action='/sset'>";
    html += "<div style='font-size:11px;color:#888;margin-bottom:4px'>Device ID</div>";
    html += "<select name='devid' style='width:100%;padding:6px;border-radius:8px;border:1px solid #ddd;font-size:13px;margin-bottom:8px'>";
    for (int i = 1; i <= 20; i++) {
      html += "<option value='" + String(i) + "'";
      if (i == myAddress) html += " selected";
      html += ">ID " + String(i) + (i == myAddress ? " (current)" : "") + "</option>";
    }
    html += "</select>";
    html += "<button type='submit' style='width:100%;padding:8px;border-radius:8px;border:none;"
            "background:#e74c3c;color:#fff;font-size:13px;cursor:pointer;font-weight:bold'>Save &amp; Reboot</button>";
    html += "</form></div>";

    // RS485 stats
    html += "<div style='background:#fff;border-radius:12px;padding:16px;margin-top:12px;"
            "box-shadow:0 2px 8px rgba(0,0,0,0.1);font-size:12px'>";
    html += "<div style='color:#888;font-weight:bold;margin-bottom:8px'>RS485 STATUS</div>";
    html += "Received: " + String(rs485MsgReceived) + "<br>";
    html += "Sent: " + String(rs485ResponseSent) + "<br>";
    html += "Uptime: " + String(millis() / 1000) + "s";
    html += "</div>";

    html += "<div style='text-align:center;font-size:10px;color:#bbb;margin-top:10px'>";
    html += FIRMWARE_CODE " v" FIRMWARE_VERSION "</div></div>";
    return html;
  });

  device.begin();

  // /sset endpoint for ID change
  device.addEndpoint("/sset", [&]() {
    WebServer* server = device.getServer();
    if (server->hasArg("devid")) {
      int val = server->arg("devid").toInt();
      if (val >= 1 && val <= 20 && val != (int)myAddress) {
        pendingNewAddress = (uint8_t)val;
        pendingReboot = true;
        String pg = "<html><body style='background:#1a252f;color:#fff;font-family:sans-serif;"
                    "text-align:center;padding-top:60px'><h2>Rebooting</h2>"
                    "<p>New ID: " + String(val) + "</p></body></html>";
        server->send(200, "text/html", pg);
        return;
      }
    }
    server->sendHeader("Location", "/"); server->send(302);
  });

  // /sstatus JSON endpoint
  device.addEndpoint("/sstatus", [&]() {
    WebServer* server = device.getServer();
    String json = "{\"level\":" + String(confirmedPct) +
                  ",\"bits\":" + String(sensorBits) +
                  ",\"error\":" + String(sensorError ? "true" : "false") +
                  ",\"addr\":" + String(myAddress) +
                  ",\"rs485recv\":" + String(rs485MsgReceived) +
                  ",\"rs485sent\":" + String(rs485ResponseSent) + "}";
    server->send(200, "application/json", json);
  });

  if (device.connectToSavedWiFi(10000))
    Serial.println("WiFi: " + WiFi.localIP().toString());
  else
    Serial.println("AP only");

  mvsota.begin(DEVICE_NAME, FIRMWARE_VERSION, FIRMWARE_CODE);

  Serial.println("\n========================================");
  Serial.println("  RS485 DE/RE Sensor Slave + WiFi");
  Serial.printf("  ID: %d  Sensors: DIP x%d\n", myAddress, SENSOR_COUNT);
  Serial.println("  DIR: GPIO25  MvsConnect + OTA active");
  Serial.println("========================================\n");
}

// ── Loop ─────────────────────────────────────────────────────
void loop() {
  // RS485 always first
  if (rs485.available() >= 5) rs485ProcessIncoming();

  // WiFi/MvsConnect/OTA — safe with DE/RE, no bus conflict
  device.handle();
  if (!mvsota.isUpdating()) mvsota.handle();

  // Deferred save/reboot
  if (pendingSave && !pendingReboot) {
    pendingSave = false;
    prefs.begin("sfSlave", false);
    prefs.putUChar("devid", myAddress);
    prefs.end();
  }
  if (pendingReboot) {
    myAddress = pendingNewAddress;
    prefs.begin("sfSlave", false);
    prefs.putUChar("devid", myAddress);
    prefs.end();
    Serial.printf("ID saved as %d, rebooting\n", myAddress);
    delay(500);
    ESP.restart();
  }

  // Sensors
  readDIPSensors();
  validateSensors();

  // Serial
  handleSerial();
}
