// ============================================================
//  SenseFlow Master v3.1 — MvsConnect + MvsOTA + JSON API
//  RS485 DE/RE + Device Registry + Auto-Poll + Dashboard UI
//
//  Wiring:
//    GPIO17 (TX) → DI
//    GPIO16 (RX) ← RO
//    GPIO25      → DE + RE
//    GPIO4       → Motor relay output
//
//  Partition: min_spiffs (1.9MB APP with OTA)
// ============================================================

#include <WiFi.h>
#include <ESPmDNS.h>
#include <HardwareSerial.h>
#include <Preferences.h>
#include <MvsConnect.h>
#include <mvsota_esp32.h>

// ── Identity ─────────────────────────────────────────────────
#define DEVICE_NAME      "SenseFlow-Master"
#define FIRMWARE_VERSION "3.1.0"
#define FIRMWARE_CODE    "SF-MASTER-DERE-2026"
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
#define POLL_INTERVAL_MS     5000UL
#define OFFLINE_THRESHOLD    3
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
#define CMD_RESET_FAULT  0x24
#define CMD_ACK          0x30
#define CMD_ERROR        0xFF

#define CLS_VALVE   0x01
#define CLS_SENSOR  0x02
#define CLS_MOTOR   0x03
#define SNSR_NONE   0x00
#define SNSR_DIP    0x01
#define SNSR_US     0x02

const char* VALVE_STATES[] = {"RECOVERY","OPENING","OPEN","CLOSING","CLOSED","FAULT","LS_ERROR"};
const char* MOTOR_STATES[] = {"STOPPED","RUNNING"};

// ── Device registry ──────────────────────────────────────────
#define MAX_DEVICES 20

struct Device {
  uint8_t  id;
  bool     active;
  bool     online;
  uint8_t  cls;
  uint8_t  snsrType;
  uint8_t  snsrCount;
  uint8_t  capFlags;
  uint8_t  stateVal;
  uint8_t  snsrBits;
  uint8_t  confirmedPct;
  uint8_t  statusFlags;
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
bool motorRunning = false;
bool scanRequested = false;

// ── Globals ──────────────────────────────────────────────────
HardwareSerial rs485(2);
MvsConnect mvs(DEVICE_NAME, FIRMWARE_VERSION);
MvsOTA mvsota;
Preferences nvsPrefs;
String inputBuf = "";

// ══════════════════════════════════════════════════════════════
//  UTILITY
// ══════════════════════════════════════════════════════════════
const char* clsName(uint8_t c) {
  if (c == CLS_VALVE) return "Valve"; if (c == CLS_SENSOR) return "Sensor";
  if (c == CLS_MOTOR) return "Motor"; return "?";
}
const char* snsrName(uint8_t t) {
  if (t == SNSR_DIP) return "DIP"; if (t == SNSR_US) return "US"; return "-";
}
const char* valveStateName(uint8_t s) { return s < 7 ? VALVE_STATES[s] : "?"; }
const char* motorStateName(uint8_t s) { return s < 2 ? MOTOR_STATES[s] : "?"; }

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
//  NVS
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
}

void loadDeviceList() {
  nvsPrefs.begin("sfmaster", true);
  int cnt = nvsPrefs.getInt("dcount", 0);
  deviceCount = 0;
  for (int i = 0; i < cnt && i < MAX_DEVICES; i++) {
    String pfx = "d" + String(i);
    Device &d = devices[i];
    d.id = nvsPrefs.getUChar((pfx + "id").c_str(), 0);
    d.cls = nvsPrefs.getUChar((pfx + "cls").c_str(), 0);
    d.snsrType = nvsPrefs.getUChar((pfx + "st").c_str(), 0);
    d.snsrCount = nvsPrefs.getUChar((pfx + "sc").c_str(), 0);
    d.capFlags = nvsPrefs.getUChar((pfx + "fl").c_str(), 0);
    d.active = (d.id > 0);
    d.online = false;
    d.failCount = 0;
    d.lastPollMs = 0; d.lastSeenMs = 0;
    d.totalOk = 0; d.totalFail = 0;
    if (d.active) deviceCount++;
  }
  nvsPrefs.end();
  Serial.printf("[NVS] Loaded %d devices\n", deviceCount);
}

// ══════════════════════════════════════════════════════════════
//  RS485 DE/RE
// ══════════════════════════════════════════════════════════════
void rs485SetTX() { digitalWrite(RS485_DIR_PIN, HIGH); delayMicroseconds(50); }
void rs485SetRX() { delayMicroseconds(50); digitalWrite(RS485_DIR_PIN, LOW); }

uint8_t computeChecksum(uint8_t id, uint8_t cmd, uint8_t len, uint8_t *pay) {
  uint8_t x = id ^ cmd ^ len;
  for (uint8_t i = 0; i < len; i++) x ^= pay[i];
  return x;
}

void sendCmd(uint8_t id, uint8_t cmd) {
  while (rs485.available()) rs485.read();
  uint8_t chk = computeChecksum(id, cmd, 0, NULL);
  rs485SetTX();
  rs485.write(MHDR); rs485.write(id); rs485.write(cmd);
  rs485.write((uint8_t)0); rs485.write(chk);
  rs485.flush(); rs485SetRX(); delay(10);
}

uint8_t readResponse(uint8_t expectedId, uint8_t *rp, uint8_t &rpLen, unsigned long timeout) {
  uint8_t buf[16]; int count = 0;
  unsigned long start = millis();
  while (millis() - start < timeout) {
    if (rs485.available()) { buf[count++] = rs485.read(); if (count >= 4) break; }
  }
  if (count < 4) { while (rs485.available()) rs485.read(); return 0; }
  if (buf[0] != SHDR || buf[1] != expectedId) { while (rs485.available()) rs485.read(); return 0; }
  uint8_t respCmd = buf[2], pLen = buf[3];
  if (pLen > 8) { while (rs485.available()) rs485.read(); return 0; }
  int rem = pLen + 1; start = millis();
  while (millis() - start < 50) {
    if (rs485.available()) { buf[count++] = rs485.read(); rem--; if (rem <= 0) break; }
  }
  while (rs485.available()) rs485.read();
  if (rem > 0) return 0;
  for (uint8_t i = 0; i < pLen; i++) rp[i] = buf[4 + i];
  rpLen = pLen;
  if (buf[4 + pLen] != computeChecksum(expectedId, respCmd, pLen, rp)) return 0;
  return respCmd;
}

bool pingDevice(uint8_t id, unsigned long timeout) {
  sendCmd(id, CMD_PING);
  uint8_t p[8]; uint8_t pLen = 0;
  if (readResponse(id, p, pLen, timeout) == CMD_PONG && pLen >= 4) {
    int idx = findDevice(id);
    if (idx < 0) { idx = freeSlot(); if (idx >= 0) { memset(&devices[idx], 0, sizeof(Device)); devices[idx].active = true; devices[idx].id = id; deviceCount++; } }
    if (idx >= 0) {
      devices[idx].cls = p[0]; devices[idx].snsrType = p[1];
      devices[idx].snsrCount = p[2]; devices[idx].capFlags = p[3];
      devices[idx].online = true; devices[idx].failCount = 0;
      devices[idx].lastSeenMs = millis();
    }
    return true;
  }
  return false;
}

bool getStatus(uint8_t id) {
  sendCmd(id, CMD_GET_STATUS);
  uint8_t p[8]; uint8_t pLen = 0;
  if (readResponse(id, p, pLen, RESPONSE_TIMEOUT_MS) == CMD_STATUS_RESP && pLen >= 4) {
    int idx = findDevice(id);
    if (idx >= 0) {
      devices[idx].stateVal = p[0]; devices[idx].snsrBits = p[1];
      devices[idx].confirmedPct = p[2]; devices[idx].statusFlags = p[3];
      devices[idx].online = true; devices[idx].failCount = 0;
      devices[idx].lastSeenMs = millis(); devices[idx].totalOk++;
    }
    return true;
  }
  int idx = findDevice(id);
  if (idx >= 0) {
    devices[idx].failCount++; devices[idx].totalFail++;
    if (devices[idx].failCount >= OFFLINE_THRESHOLD && devices[idx].online) {
      devices[idx].online = false;
      Serial.printf("[OFFLINE] Device %d\n", id);
    }
  }
  return false;
}

bool sendDeviceCmd(uint8_t id, uint8_t cmd) {
  sendCmd(id, cmd);
  uint8_t p[8]; uint8_t pLen = 0;
  return (readResponse(id, p, pLen, RESPONSE_TIMEOUT_MS) == CMD_ACK && pLen >= 1);
}

// ══════════════════════════════════════════════════════════════
//  SCAN + POLL
// ══════════════════════════════════════════════════════════════
void scanBus() {
  Serial.println("\n======== RS485 BUS SCAN ========");
  int found = 0;
  for (uint8_t id = 1; id <= SCAN_MAX; id++) {
    mvs.handle();  // Keep web server alive during scan
    Serial.printf("  ID %d... ", id);
    if (pingDevice(id, SCAN_TIMEOUT_MS)) {
      int idx = findDevice(id);
      Serial.printf("ONLINE cls=%s sensor=%s(%d)\n", clsName(devices[idx].cls), snsrName(devices[idx].snsrType), devices[idx].snsrCount);
      found++;
    } else Serial.println("offline");
    delay(20);
  }
  Serial.printf("======== Found: %d ========\n", found);
  saveDeviceList();
}

void runPoll() {
  if (deviceCount == 0 || scanRequested) return;
  if (millis() - lastPollTime < POLL_INTERVAL_MS) return;
  lastPollTime = millis();
  int startIdx = pollIndex;
  do { pollIndex = (pollIndex + 1) % MAX_DEVICES; if (devices[pollIndex].active) break; } while (pollIndex != startIdx);
  if (!devices[pollIndex].active) return;
  devices[pollIndex].lastPollMs = millis();
  getStatus(devices[pollIndex].id);
}

void setMotor(bool on) {
  motorRunning = on;
  digitalWrite(MOTOR_PIN, on ? MOTOR_ACTIVE : !MOTOR_ACTIVE);
  Serial.printf("[MOTOR] %s\n", on ? "ON" : "OFF");
}

// ══════════════════════════════════════════════════════════════
//  CORS — Allow local HTML file to call ESP32 API
// ══════════════════════════════════════════════════════════════
void sendJSON(WebServer* srv, int code, const String &json) {
  srv->sendHeader("Access-Control-Allow-Origin", "*");
  srv->sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  srv->sendHeader("Access-Control-Allow-Headers", "Content-Type");
  srv->send(code, "application/json", json);
}

// ══════════════════════════════════════════════════════════════
//  DASHBOARD — Static HTML in PROGMEM + JS fetch for live data
//  No heap allocation on page load — WiFi stays stable
// ══════════════════════════════════════════════════════════════
const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>SenseFlow Master</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:system-ui;background:#0f172a;color:#e2e8f0;padding:12px}
.card{background:#1e293b;border-radius:12px;padding:14px;margin-bottom:10px}
h1{font-size:20px;color:#0ea5e9}
.badge{display:inline-block;padding:2px 8px;border-radius:10px;font-size:10px;font-weight:700}
.on{background:#16a34a;color:#fff}.off{background:#dc2626;color:#fff}
.snr{background:#0ea5e9;color:#fff}.vlv{background:#8b5cf6;color:#fff}.mtr{background:#f59e0b;color:#fff}
.dev{background:#1e293b;border-radius:10px;padding:12px;margin-bottom:8px;border:1px solid #334155}
.btn{padding:6px 14px;border:none;border-radius:6px;font-size:11px;font-weight:600;cursor:pointer;margin:2px;color:#fff}
.bg{background:#16a34a}.br{background:#dc2626}.bb{background:#2563eb}
.bar{background:#334155;border-radius:6px;height:12px;overflow:hidden;margin:4px 0}
.fill{height:12px;border-radius:6px;transition:width 0.5s}
.row{display:flex;justify-content:space-between;font-size:12px;padding:2px 0}
.lb{color:#64748b}
#devs{min-height:40px}
</style></head><body>
<div class='card'>
<h1>SenseFlow Master</h1>
<div id='info' style='font-size:11px;color:#64748b;margin-top:4px'>Loading...</div>
<div style='margin-top:8px'>
<button class='btn bb' onclick='doScan()'>Scan Bus</button>
<button class='btn bg' id='mbtn' onclick='doMotor()'>Motor</button>
</div></div>
<div style='font-size:13px;font-weight:600;color:#64748b;margin:12px 0 6px'>DEVICES</div>
<div id='devs'></div>
<div id='ft' style='text-align:center;font-size:10px;color:#475569;margin-top:12px'></div>
<script>
var cls=['?','Valve','Sensor','Motor'];
var vs=['RECOVERY','OPENING','OPEN','CLOSING','CLOSED','FAULT','LS_ERR'];
var ms=['STOPPED','RUNNING'];
var mOn=false;
function doScan(){fetch('/mstatus?action=scan').catch(e=>{})}
function doCmd(id,a){fetch('/mcmd?id='+id+'&action='+a).then(()=>update()).catch(e=>{})}
function doMotor(){fetch('/mmotor?set='+(mOn?'off':'on')).then(()=>update()).catch(e=>{})}
function bc(p){return p>=75?'#16a34a':p>=50?'#f59e0b':p>=25?'#ea580c':'#dc2626'}
function update(){
fetch('/mstatus').then(r=>r.json()).then(d=>{
mOn=d.motor;
document.getElementById('info').textContent='v3.1 | Devices: '+d.count+' | Motor: '+(mOn?'ON':'OFF');
var mb=document.getElementById('mbtn');
mb.textContent=mOn?'Motor OFF':'Motor ON';
mb.className='btn '+(mOn?'br':'bg');
var h='';
if(!d.devices||d.devices.length==0){h='<div class="dev" style="text-align:center;color:#64748b">No devices. Tap Scan.</div>';}
else{d.devices.forEach(function(v){
var cn=cls[v.cls]||'?';
var sn=v.cls==1?'Valve':v.cls==3?'Motor':'Sensor';
h+='<div class="dev">';
h+='<div style="display:flex;justify-content:space-between;align-items:center">';
h+='<div><span style="font-size:16px;font-weight:700">ID '+v.id+'</span> ';
h+='<span class="badge '+(v.cls==1?'vlv':v.cls==3?'mtr':'snr')+'">'+cn+'</span></div>';
h+='<span class="badge '+(v.online?'on':'off')+'">'+(v.online?'ONLINE':'OFFLINE')+'</span></div>';
if(v.online){
if(v.cls==1){var vc=v.state==2?'#16a34a':v.state==4?'#dc2626':'#3b82f6';
h+='<div style="font-size:18px;font-weight:700;color:'+vc+';margin:4px 0">'+(vs[v.state]||'?')+'</div>';
h+='<button class="btn bg" onclick="doCmd('+v.id+',\'open\')">OPEN</button>';
h+='<button class="btn br" onclick="doCmd('+v.id+',\'close\')">CLOSE</button>';}
if(v.cls==3){var mc=v.state==1?'#16a34a':'#64748b';
h+='<div style="font-size:18px;font-weight:700;color:'+mc+';margin:4px 0">'+(ms[v.state]||'?')+'</div>';
h+='<button class="btn bg" onclick="doCmd('+v.id+',\'on\')">ON</button>';
h+='<button class="btn br" onclick="doCmd('+v.id+',\'off\')">OFF</button>';}
if(v.pct>=0){var p=v.pct;var c=bc(p);
h+='<div class="row" style="margin-top:6px"><span class="lb">Level</span><span style="font-weight:700;color:'+c+'">'+p+'%</span></div>';
h+='<div class="bar"><div class="fill" style="width:'+p+'%;background:'+c+'"></div></div>';
if(v.bits!=undefined){h+='<div style="display:flex;gap:3px;margin-top:3px">';
for(var s=0;s<6;s++){if(v.bits!=undefined){var bn=(v.bits>>s)&1;
h+='<div style="width:14px;height:14px;border-radius:50%;background:'+(bn?'#3b82f6':'#334155')+'"></div>';}}
h+='</div>';}}
}h+='</div>';});}
document.getElementById('devs').innerHTML=h;
}).catch(function(){document.getElementById('info').textContent='Connection lost...';});
}
update();setInterval(update,3000);
</script></body></html>
)rawliteral";

String buildDashboard() {
  return String(DASHBOARD_HTML);
}

// ══════════════════════════════════════════════════════════════
//  SERIAL COMMANDS
// ══════════════════════════════════════════════════════════════
void processSerial(String cmd) {
  cmd.trim(); if (cmd.length() == 0) return;
  String lower = cmd; lower.toLowerCase();
  Serial.print("\n> "); Serial.println(cmd);

  if (lower == "scan") { scanBus(); return; }
  if (lower == "list") {
    if (deviceCount == 0) { Serial.println("  No devices"); return; }
    for (int i = 0; i < MAX_DEVICES; i++) {
      if (!devices[i].active) continue;
      Device &d = devices[i];
      Serial.printf("  ID %2d: %-7s snsr=%-3s(%d) %s", d.id, clsName(d.cls), snsrName(d.snsrType), d.snsrCount, d.online ? "ON " : "OFF");
      if (d.online && d.cls == CLS_VALVE) Serial.printf(" v=%s", valveStateName(d.stateVal));
      if (d.online && d.cls == CLS_MOTOR) Serial.printf(" m=%s", motorStateName(d.stateVal));
      if (d.online && d.snsrType != SNSR_NONE) Serial.printf(" %d%%", d.confirmedPct);
      Serial.printf(" ok=%lu fail=%lu\n", d.totalOk, d.totalFail);
    }
    return;
  }
  if (lower == "motor on")  { setMotor(true); return; }
  if (lower == "motor off") { setMotor(false); return; }
  if (lower == "clearwifi") {
    mvs.clearSavedWiFi();
    Serial.println("  WiFi credentials cleared. Reboot to apply.");
    return;
  }
  if (lower == "help") {
    Serial.println("  scan, list, ping <id>, status <id>, open <id>, close <id>");
    Serial.println("  on <id>, off <id>, add <id>, remove <id>, motor on/off, clearwifi");
    return;
  }

  int sp = lower.indexOf(' ');
  if (sp > 0) {
    String verb = lower.substring(0, sp);
    int id = cmd.substring(sp + 1).toInt();
    if (verb == "add" && id >= 1 && id <= 50) {
      if (findDevice(id) >= 0) { Serial.println("  Exists"); return; }
      if (pingDevice(id, RESPONSE_TIMEOUT_MS)) { saveDeviceList(); Serial.printf("  Added %d\n", id); }
      else Serial.printf("  %d offline\n", id);
      return;
    }
    if (verb == "remove" && id >= 1 && id <= 50) {
      int idx = findDevice(id); if (idx >= 0) { devices[idx].active = false; deviceCount--; saveDeviceList(); Serial.printf("  Removed %d\n", id); }
      else Serial.println("  Not found");
      return;
    }
    if (id < 1 || id > 50) { Serial.println("  Bad ID"); return; }
    if (verb == "ping") { Serial.println(pingDevice(id, RESPONSE_TIMEOUT_MS) ? "  ONLINE" : "  offline"); return; }
    if (verb == "status") {
      if (getStatus(id)) { int idx = findDevice(id); if (idx >= 0) { Device &d = devices[idx];
        if (d.cls == CLS_VALVE) Serial.printf("  Valve=%s\n", valveStateName(d.stateVal));
        if (d.cls == CLS_MOTOR) Serial.printf("  Motor=%s\n", motorStateName(d.stateVal));
        if (d.snsrType != SNSR_NONE) Serial.printf("  Level=%d%% Bits=0x%02X\n", d.confirmedPct, d.snsrBits);
        Serial.printf("  Flags=0x%02X\n", d.statusFlags);
      }} else Serial.println("  No response");
      return;
    }
    if (verb == "open")  { Serial.println(sendDeviceCmd(id, CMD_VALVE_OPEN) ? "  OK" : "  FAIL"); return; }
    if (verb == "close") { Serial.println(sendDeviceCmd(id, CMD_VALVE_CLOSE) ? "  OK" : "  FAIL"); return; }
    if (verb == "on")    { Serial.println(sendDeviceCmd(id, CMD_MOTOR_ON) ? "  OK" : "  FAIL"); return; }
    if (verb == "off")   { Serial.println(sendDeviceCmd(id, CMD_MOTOR_OFF) ? "  OK" : "  FAIL"); return; }
  }
  Serial.println("  Type 'help'");
}

// ══════════════════════════════════════════════════════════════
//  SETUP
// ══════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(500);

  // Motor
  pinMode(MOTOR_PIN, OUTPUT);
  digitalWrite(MOTOR_PIN, !MOTOR_ACTIVE);

  // RS485 DE/RE
  pinMode(RS485_DIR_PIN, OUTPUT);
  digitalWrite(RS485_DIR_PIN, LOW);
  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  // NVS
  loadDeviceList();

  // WiFi AP
  WiFi.mode(WIFI_AP_STA);
  String apName = String(DEVICE_NAME) + "_mvstech";
  WiFi.softAP(apName.c_str(), AP_PASSWORD);
  Serial.println("AP: " + apName);

  // MvsConnect dashboard
  mvs.setCustomHTML([]() { return buildDashboard(); });
  mvs.begin();

  // JSON API endpoints
  // Handle CORS preflight for all endpoints
  mvs.addEndpoint("/cors", [&]() {
    WebServer* srv = mvs.getServer();
    sendJSON(srv, 200, "{\"cors\":true}");
  });

  mvs.addEndpoint("/mstatus", [&]() {
    WebServer* srv = mvs.getServer();
    if (srv->hasArg("action") && srv->arg("action") == "scan") {
      scanRequested = true;
      sendJSON(srv, 200, "{\"status\":\"scanning\"}");
      return;
    }
    String json = "{\"devices\":[";
    bool first = true;
    for (int i = 0; i < MAX_DEVICES; i++) {
      if (!devices[i].active) continue;
      Device &d = devices[i];
      if (!first) json += ","; first = false;
      json += "{\"id\":" + String(d.id) + ",\"cls\":" + String(d.cls);
      json += ",\"snsrType\":" + String(d.snsrType);
      json += ",\"snsrCount\":" + String(d.snsrCount);
      json += ",\"online\":" + String(d.online ? "true" : "false");
      json += ",\"state\":" + String(d.stateVal);
      json += ",\"pct\":" + String(d.confirmedPct == 0xFF ? -1 : (int)d.confirmedPct);
      json += ",\"bits\":" + String(d.snsrBits) + ",\"flags\":" + String(d.statusFlags);
      unsigned long ago = d.lastSeenMs > 0 ? (millis() - d.lastSeenMs) / 1000 : 0;
      json += ",\"ago\":" + String(ago);
      json += ",\"ok\":" + String(d.totalOk) + ",\"fail\":" + String(d.totalFail) + "}";
    }
    json += "],\"motor\":" + String(motorRunning ? "true" : "false");
    json += ",\"count\":" + String(deviceCount);
    json += ",\"uptime\":" + String(millis() / 1000) + "}";
    sendJSON(srv, 200, json);
  });

  mvs.addEndpoint("/mcmd", [&]() {
    WebServer* srv = mvs.getServer();
    if (!srv->hasArg("id") || !srv->hasArg("action")) {
      sendJSON(srv, 400, "{\"error\":\"missing id or action\"}");
      return;
    }
    int id = srv->arg("id").toInt();
    String action = srv->arg("action");
    bool ok = false;
    if (action == "open")       ok = sendDeviceCmd(id, CMD_VALVE_OPEN);
    else if (action == "close") ok = sendDeviceCmd(id, CMD_VALVE_CLOSE);
    else if (action == "on")    ok = sendDeviceCmd(id, CMD_MOTOR_ON);
    else if (action == "off")   ok = sendDeviceCmd(id, CMD_MOTOR_OFF);
    else if (action == "reset") ok = sendDeviceCmd(id, CMD_RESET_FAULT);
    // Immediately poll status so UI gets fresh data on next fetch
    if (ok) { delay(50); getStatus(id); }
    sendJSON(srv, 200, "{\"id\":" + String(id) + ",\"action\":\"" + action + "\",\"ok\":" + (ok ? "true" : "false") + "}");
  });

  mvs.addEndpoint("/mmotor", [&]() {
    WebServer* srv = mvs.getServer();
    if (srv->hasArg("set")) setMotor(srv->arg("set") == "on");
    sendJSON(srv, 200, "{\"motor\":" + String(motorRunning ? "true" : "false") + "}");
  });

  // Try saved WiFi — if fails, stays on AP mode
  if (mvs.connectToSavedWiFi(10000)) {
    Serial.println("WiFi: " + WiFi.localIP().toString());
    if (MDNS.begin("senseflow-master")) {
      MDNS.addService("http", "tcp", mvs.getPort());
      Serial.println("mDNS: senseflow-master.local");
    }
  } else {
    Serial.println("AP only — set WiFi from MvsConnect app");
  }

  // MvsOTA
  mvsota.begin(DEVICE_NAME, FIRMWARE_VERSION, FIRMWARE_CODE);

  Serial.println("\n========================================");
  Serial.println("  SenseFlow Master v3.1");
  Serial.println("  RS485 DE/RE | MvsConnect | JSON API");
  Serial.println("  Motor GPIO: " + String(MOTOR_PIN));
  Serial.println("  Type 'help' for commands");
  Serial.println("========================================\n");

  // Auto-scan
  scanBus();
}

// ══════════════════════════════════════════════════════════════
//  LOOP
// ══════════════════════════════════════════════════════════════
void loop() {
  mvs.handle();
  if (!mvsota.isUpdating()) mvsota.handle();

  if (scanRequested) { scanRequested = false; scanBus(); }

  runPoll();

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputBuf.length() > 0) { processSerial(inputBuf); inputBuf = ""; }
    } else inputBuf += c;
  }
}
