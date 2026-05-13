// ============================================================
//  SenseFlow Master v4 — Rule Engine
//  RS485 DE/RE + Rules + Pump Safety + NTP + Schedules
//
//  Modes: MANUAL / AUTO / SCHEDULED
//  Auto: Rules run 24/7 based on thresholds
//  Scheduled: Rules run only in time windows
//  Manual: User controls everything
//
//  Partition: min_spiffs (1.9MB APP with OTA)
// ============================================================

#include <WiFi.h>
#include <ESPmDNS.h>
#include <HardwareSerial.h>
#include <Preferences.h>
#include <MvsConnect.h>
#include <mvsota_esp32.h>
#include <time.h>

// ── Identity ─────────────────────────────────────────────────
#define DEVICE_NAME      "SenseFlow-Master"
#define FIRMWARE_VERSION "4.0.0"
#define FIRMWARE_CODE    "SF-MASTER-V4-2026"
#define AP_PASSWORD      "mvstech9867"

// ── RS485 DE/RE ──────────────────────────────────────────────
#define RS485_RX_PIN    16
#define RS485_TX_PIN    17
#define RS485_DIR_PIN   25
#define RS485_BAUD      9600

// ── Motor GPIO ───────────────────────────────────────────────
#define MOTOR_PIN       4
#define MOTOR_ACTIVE    HIGH

// ── Timing ───────────────────────────────────────────────────
#define RESPONSE_TIMEOUT_MS  300
#define SCAN_TIMEOUT_MS      300
#define POLL_INTERVAL_MS     3000UL
#define OFFLINE_THRESHOLD    3
#define SCAN_MAX             20
#define PUMP_STOP_WAIT_MS    5000UL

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

// Phase A — JOIN mode / discovery
#define BCAST_ID         0xFE  // reserved broadcast address
#define CMD_DISCOVER     0x40  // master → broadcast, JOIN-mode slaves reply
#define CMD_DISCOVER_RESP 0x44 // slave → master in JOIN mode (MAC + caps)
#define CMD_ASSIGN_ID    0x41  // master → specific MAC (for A3)
#define CMD_IDENTIFY     0x42  // master → assigned slave to blink (for A4)
#define CMD_RELEASE      0x43  // master → assigned slave, return to JOIN (for A4)
#define MAX_PENDING      8     // max simultaneous JOIN-mode devices observable in one window

#define CLS_VALVE   0x01
#define CLS_SENSOR  0x02
#define CLS_MOTOR   0x03
#define SNSR_NONE   0x00
#define SNSR_DIP    0x01
#define SNSR_US     0x02

// ── System mode ──────────────────────────────────────────────
#define MODE_MANUAL    0
#define MODE_AUTO      1
#define MODE_SCHEDULED 2

// ── Schedule states ──────────────────────────────────────────
#define SCHED_IDLE       0
#define SCHED_PRIMING    1
#define SCHED_DETECTING  2
#define SCHED_RUNNING    3
#define SCHED_RETRYING   4
#define SCHED_SAFE_MODE  5

// ── Fault reasons ────────────────────────────────────────────
#define FAULT_NONE       0
#define FAULT_SENSOR     1
#define FAULT_VALVE      2
#define FAULT_PUMP       3
#define FAULT_OFFLINE    4
#define FAULT_DRY_RUN    5
#define FAULT_DIP_GAP    6   // sensor reported gap in DIP stack (gravity violation)
#define FLAG_SENSOR_ERR  0x01 // slave statusFlags bit 0

// ── Limits ───────────────────────────────────────────────────
#define MAX_DEVICES    20
#define MAX_PUMPS       4
#define MAX_TANKS     20
#define MAX_SCHEDULES   4

// ══════════════════════════════════════════════════════════════
//  DATA STRUCTURES
// ══════════════════════════════════════════════════════════════

struct Device {
  uint8_t  id;
  bool     active, online;
  uint8_t  cls, snsrType, snsrCount, capFlags;
  uint8_t  stateVal, snsrBits, confirmedPct, statusFlags;
  int      failCount;
  unsigned long lastPollMs, lastSeenMs, totalOk, totalFail;
  char     name[17];  // friendly name (NVS key: dev<id>n), empty = use ID label
};

// Phase A — JOIN-mode discovery: in-RAM list of devices that replied to CMD_DISCOVER but
// don't yet have an assigned ID. Cleared on each new discovery sweep.
struct PendingDevice {
  uint8_t mac[6];
  uint8_t cls, snsrType, snsrCount, capFlags;
  unsigned long lastSeenMs;
};

struct PumpConfig {
  uint8_t  pumpId;            // RS485 motor ID (255=local GPIO)
  uint8_t  groundSensorId;    // ground tank sensor (0=none)
  uint8_t  groundMinLevel;    // below = dry run
  uint8_t  minValvesForPump;  // pump starts when this many open
  uint8_t  closeBeforePump;   // close last N valves before pump stop
  uint16_t maxRunMin;         // max run time (0=no limit)
  uint8_t  cooldownMin;       // cooldown after max run
  bool     enabled;
  char     name[17];          // friendly name (NVS key p<i>n), empty = "Pump <i>"
  // Runtime
  bool     running;
  bool     coolingDown;
  bool     dryRun;
  unsigned long runStartMs;
  unsigned long cooldownStartMs;
  uint8_t  openConfirmCount;  // consecutive polls confirming valves OPEN before pump starts
};

// chain operator values: links this tank to next tank in chain on same pump or same valve
#define LOGIC_END   0  // last in chain (default)
#define LOGIC_AND   1  // AND with next group
#define LOGIC_OR    2  // OR with next group

struct Tank {
  uint8_t sensorId;     // tank's level sensor (0 = unused)
  uint8_t valveId;      // tank's inflow valve (0 = no valve)
  uint8_t pumpIdx;      // pump that fills this tank (255=none)
  uint8_t lowThresh;
  uint8_t highThresh;
  bool    enabled;
  uint8_t nextOpPump;   // chain operator for pump-decision (with next tank sharing pump)
  uint8_t nextOpValve;  // chain operator for valve-decision (with next tank sharing valve)
  char    name[17];     // friendly name (NVS key t<i>n), empty = "Tank <i>"
  // Runtime
  bool    faulted;
  uint8_t faultReason;
  bool    wantsOpen;
  bool    wantsClose;
  bool    needsPump;    // hysteresis-tracked "wants pump"
  uint8_t clearStreak;  // consecutive polls where fault condition has cleared
};

struct PumpSchedule {
  uint8_t pumpIdx;
  uint8_t startHour, startMin;
  uint8_t endHour, endMin;
  uint8_t daysOfWeek;       // bitmask
  uint8_t primingSec;
  uint8_t debounceSec;
  uint8_t retryCount;
  uint8_t retryDelayMin;
  uint8_t waterMinLevel;
  bool    enabled;
  // Runtime
  uint8_t state;
  uint8_t attempt;
  unsigned long phaseStartMs;
  unsigned long waterPresentMs;
};

// ══════════════════════════════════════════════════════════════
//  GLOBALS
// ══════════════════════════════════════════════════════════════
HardwareSerial rs485(2);
MvsConnect mvs(DEVICE_NAME, FIRMWARE_VERSION);
MvsOTA mvsota;
Preferences nvsPrefs;
String inputBuf = "";

Device       devices[MAX_DEVICES];
PumpConfig   pumps[MAX_PUMPS];
Tank    tanks[MAX_TANKS];
PumpSchedule schedules[MAX_SCHEDULES];
PendingDevice pending[MAX_PENDING];
int      pendingCount = 0;
bool     discoverRequested = false;

int      deviceCount = 0;
int      pollIndex = 0;
unsigned long lastPollTime = 0;
uint8_t  systemMode = MODE_MANUAL;
bool     motorRunning = false;  // local GPIO motor
bool     scanRequested = false;
bool     ntpSynced = false;

// ══════════════════════════════════════════════════════════════
//  UTILITY
// ══════════════════════════════════════════════════════════════
const char* clsName(uint8_t c) {
  if (c==CLS_VALVE) return "Valve"; if (c==CLS_SENSOR) return "Sensor";
  if (c==CLS_MOTOR) return "Motor"; return "?";
}
const char* snsrName(uint8_t t) {
  if (t==SNSR_DIP) return "DIP"; if (t==SNSR_US) return "US"; return "-";
}
const char* modeName(uint8_t m) {
  if (m==MODE_AUTO) return "AUTO"; if (m==MODE_SCHEDULED) return "SCHEDULED"; return "MANUAL";
}

// Sanitize incoming name: strip control chars, trim, max 16 chars + null
void sanitizeName(const String &in, char *out) {
  int n = 0;
  for (size_t i = 0; i < in.length() && n < 16; i++) {
    char c = in[i];
    if ((uint8_t)c < 32 || (uint8_t)c == 127) continue;  // skip control chars
    out[n++] = c;
  }
  out[n] = '\0';
}

// Escape a name string for JSON output ("\"" and "\\")
String jsonEscape(const char *s) {
  String r = "";
  for (const char *p = s; *p; p++) {
    if (*p == '"' || *p == '\\') r += '\\';
    r += *p;
  }
  return r;
}

int findDevice(uint8_t id) {
  for (int i=0; i<MAX_DEVICES; i++) if (devices[i].active && devices[i].id==id) return i;
  return -1;
}
int freeDevSlot() {
  for (int i=0; i<MAX_DEVICES; i++) if (!devices[i].active) return i;
  return -1;
}

uint8_t getDeviceLevel(uint8_t id) {
  int idx = findDevice(id);
  if (idx<0 || !devices[idx].online) return 0xFF;
  return devices[idx].confirmedPct;
}

uint8_t getDeviceState(uint8_t id) {
  int idx = findDevice(id);
  if (idx<0 || !devices[idx].online) return 0xFF;
  return devices[idx].stateVal;
}

bool isDeviceOnline(uint8_t id) {
  int idx = findDevice(id);
  return (idx>=0 && devices[idx].online);
}

bool isDeviceFaulted(uint8_t id) {
  int idx = findDevice(id);
  if (idx<0) return true;
  return (devices[idx].stateVal == 5); // FAULT state
}

bool hasSensorError(uint8_t id) {
  int idx = findDevice(id);
  if (idx<0 || !devices[idx].online) return false;
  return (devices[idx].statusFlags & FLAG_SENSOR_ERR) || (devices[idx].confirmedPct == 0xFE);
}

// Count valves in fully OPEN state (not OPENING)
int countOpenValves(uint8_t pumpIdx) {
  int count = 0;
  for (int i=0; i<MAX_TANKS; i++) {
    if (!tanks[i].sensorId || tanks[i].pumpIdx != pumpIdx) continue;
    if (!tanks[i].valveId) continue;
    uint8_t st = getDeviceState(tanks[i].valveId);
    if (st == 2) count++; // OPEN only — must be fully open
  }
  return count;
}

// Count valves that are open OR transitioning open (for closing logic)
int countAnyOpenValves(uint8_t pumpIdx) {
  int count = 0;
  for (int i=0; i<MAX_TANKS; i++) {
    if (!tanks[i].sensorId || tanks[i].pumpIdx != pumpIdx) continue;
    if (!tanks[i].valveId) continue;
    uint8_t st = getDeviceState(tanks[i].valveId);
    if (st == 1 || st == 2) count++; // OPENING or OPEN
  }
  return count;
}

// ══════════════════════════════════════════════════════════════
//  NVS — SAVE / LOAD
// ══════════════════════════════════════════════════════════════
void saveDeviceList() {
  nvsPrefs.begin("sfm", false);
  int cnt=0;
  for (int i=0; i<MAX_DEVICES; i++) if (devices[i].active) cnt++;
  nvsPrefs.putInt("dcnt", cnt);
  int idx=0;
  for (int i=0; i<MAX_DEVICES; i++) {
    if (!devices[i].active) continue;
    String p="d"+String(idx);
    nvsPrefs.putUChar((p+"i").c_str(), devices[i].id);
    nvsPrefs.putUChar((p+"c").c_str(), devices[i].cls);
    nvsPrefs.putUChar((p+"t").c_str(), devices[i].snsrType);
    nvsPrefs.putUChar((p+"n").c_str(), devices[i].snsrCount);
    nvsPrefs.putUChar((p+"f").c_str(), devices[i].capFlags);
    idx++;
  }
  nvsPrefs.end();
}

void loadDeviceList() {
  nvsPrefs.begin("sfm", true);
  int cnt = nvsPrefs.getInt("dcnt", 0);
  deviceCount=0;
  for (int i=0; i<cnt && i<MAX_DEVICES; i++) {
    String p="d"+String(i);
    Device &d=devices[i];
    d.id=nvsPrefs.getUChar((p+"i").c_str(),0);
    d.cls=nvsPrefs.getUChar((p+"c").c_str(),0);
    d.snsrType=nvsPrefs.getUChar((p+"t").c_str(),0);
    d.snsrCount=nvsPrefs.getUChar((p+"n").c_str(),0);
    d.capFlags=nvsPrefs.getUChar((p+"f").c_str(),0);
    d.name[0]='\0';
    if (d.id > 0) {
      String n = nvsPrefs.getString((String("dev")+String(d.id)+"nm").c_str(), "");
      sanitizeName(n, d.name);
    }
    d.active=(d.id>0); d.online=false; d.failCount=0;
    if (d.active) deviceCount++;
  }
  nvsPrefs.end();
}

// Save just one device's name keyed by ID (separate from saveDeviceList; called from /msetdevname)
void saveDeviceName(uint8_t id, const char *name) {
  nvsPrefs.begin("sfm", false);
  nvsPrefs.putString((String("dev")+String(id)+"nm").c_str(), name);
  nvsPrefs.end();
}

void saveRulesConfig() {
  nvsPrefs.begin("sfr", false);
  nvsPrefs.putUChar("mode", systemMode);
  // Pumps
  for (int i=0; i<MAX_PUMPS; i++) {
    String p="p"+String(i);
    nvsPrefs.putUChar((p+"id").c_str(), pumps[i].pumpId);
    nvsPrefs.putUChar((p+"gs").c_str(), pumps[i].groundSensorId);
    nvsPrefs.putUChar((p+"gl").c_str(), pumps[i].groundMinLevel);
    nvsPrefs.putUChar((p+"mv").c_str(), pumps[i].minValvesForPump);
    nvsPrefs.putUChar((p+"cb").c_str(), pumps[i].closeBeforePump);
    nvsPrefs.putUShort((p+"mr").c_str(), pumps[i].maxRunMin);
    nvsPrefs.putUChar((p+"cd").c_str(), pumps[i].cooldownMin);
    nvsPrefs.putBool((p+"en").c_str(), pumps[i].enabled);
    nvsPrefs.putString((p+"n").c_str(), pumps[i].name);
  }
  // Groups
  for (int i=0; i<MAX_TANKS; i++) {
    String p="t"+String(i);
    nvsPrefs.putUChar((p+"s").c_str(), tanks[i].sensorId);
    nvsPrefs.putUChar((p+"v").c_str(), tanks[i].valveId);
    nvsPrefs.putUChar((p+"p").c_str(), tanks[i].pumpIdx);
    nvsPrefs.putUChar((p+"l").c_str(), tanks[i].lowThresh);
    nvsPrefs.putUChar((p+"h").c_str(), tanks[i].highThresh);
    nvsPrefs.putBool((p+"e").c_str(), tanks[i].enabled);
    nvsPrefs.putUChar((p+"op").c_str(), tanks[i].nextOpPump);
    nvsPrefs.putUChar((p+"ov").c_str(), tanks[i].nextOpValve);
    nvsPrefs.putString((p+"n").c_str(), tanks[i].name);
  }
  // Schedules
  for (int i=0; i<MAX_SCHEDULES; i++) {
    String p="s"+String(i);
    nvsPrefs.putUChar((p+"p").c_str(), schedules[i].pumpIdx);
    nvsPrefs.putUChar((p+"sh").c_str(), schedules[i].startHour);
    nvsPrefs.putUChar((p+"sm").c_str(), schedules[i].startMin);
    nvsPrefs.putUChar((p+"eh").c_str(), schedules[i].endHour);
    nvsPrefs.putUChar((p+"em").c_str(), schedules[i].endMin);
    nvsPrefs.putUChar((p+"dw").c_str(), schedules[i].daysOfWeek);
    nvsPrefs.putUChar((p+"pr").c_str(), schedules[i].primingSec);
    nvsPrefs.putUChar((p+"db").c_str(), schedules[i].debounceSec);
    nvsPrefs.putUChar((p+"rc").c_str(), schedules[i].retryCount);
    nvsPrefs.putUChar((p+"rd").c_str(), schedules[i].retryDelayMin);
    nvsPrefs.putUChar((p+"wl").c_str(), schedules[i].waterMinLevel);
    nvsPrefs.putBool((p+"en").c_str(), schedules[i].enabled);
  }
  nvsPrefs.end();
  Serial.println("[NVS] Rules saved");
}

void loadRulesConfig() {
  nvsPrefs.begin("sfr", true);
  systemMode = nvsPrefs.getUChar("mode", MODE_MANUAL);
  for (int i=0; i<MAX_PUMPS; i++) {
    String p="p"+String(i);
    pumps[i].pumpId=nvsPrefs.getUChar((p+"id").c_str(),0);
    pumps[i].groundSensorId=nvsPrefs.getUChar((p+"gs").c_str(),0);
    pumps[i].groundMinLevel=nvsPrefs.getUChar((p+"gl").c_str(),20);
    pumps[i].minValvesForPump=nvsPrefs.getUChar((p+"mv").c_str(),1);
    pumps[i].closeBeforePump=nvsPrefs.getUChar((p+"cb").c_str(),1);
    pumps[i].maxRunMin=nvsPrefs.getUShort((p+"mr").c_str(),0);
    pumps[i].cooldownMin=nvsPrefs.getUChar((p+"cd").c_str(),0);
    pumps[i].enabled=nvsPrefs.getBool((p+"en").c_str(),false);
    {
      String n = nvsPrefs.getString((p+"n").c_str(), "");
      sanitizeName(n, pumps[i].name);
    }
    pumps[i].running=false; pumps[i].coolingDown=false; pumps[i].dryRun=false;
  }
  for (int i=0; i<MAX_TANKS; i++) {
    String p="t"+String(i);
    tanks[i].sensorId=nvsPrefs.getUChar((p+"s").c_str(),0);
    tanks[i].valveId=nvsPrefs.getUChar((p+"v").c_str(),0);
    tanks[i].pumpIdx=nvsPrefs.getUChar((p+"p").c_str(),255);
    tanks[i].lowThresh=nvsPrefs.getUChar((p+"l").c_str(),25);
    tanks[i].highThresh=nvsPrefs.getUChar((p+"h").c_str(),75);
    tanks[i].enabled=nvsPrefs.getBool((p+"e").c_str(),false);
    tanks[i].nextOpPump=nvsPrefs.getUChar((p+"op").c_str(),LOGIC_OR);   // default OR
    tanks[i].nextOpValve=nvsPrefs.getUChar((p+"ov").c_str(),LOGIC_OR);  // default OR
    {
      String n = nvsPrefs.getString((p+"n").c_str(), "");
      sanitizeName(n, tanks[i].name);
    }
    tanks[i].faulted=false; tanks[i].faultReason=FAULT_NONE;
    tanks[i].needsPump=false;
    tanks[i].clearStreak=0;
  }
  for (int i=0; i<MAX_SCHEDULES; i++) {
    String p="s"+String(i);
    schedules[i].pumpIdx=nvsPrefs.getUChar((p+"p").c_str(),255);
    schedules[i].startHour=nvsPrefs.getUChar((p+"sh").c_str(),0);
    schedules[i].startMin=nvsPrefs.getUChar((p+"sm").c_str(),0);
    schedules[i].endHour=nvsPrefs.getUChar((p+"eh").c_str(),0);
    schedules[i].endMin=nvsPrefs.getUChar((p+"em").c_str(),0);
    schedules[i].daysOfWeek=nvsPrefs.getUChar((p+"dw").c_str(),0x7F);
    schedules[i].primingSec=nvsPrefs.getUChar((p+"pr").c_str(),30);
    schedules[i].debounceSec=nvsPrefs.getUChar((p+"db").c_str(),10);
    schedules[i].retryCount=nvsPrefs.getUChar((p+"rc").c_str(),3);
    schedules[i].retryDelayMin=nvsPrefs.getUChar((p+"rd").c_str(),5);
    schedules[i].waterMinLevel=nvsPrefs.getUChar((p+"wl").c_str(),20);
    schedules[i].enabled=nvsPrefs.getBool((p+"en").c_str(),false);
    schedules[i].state=SCHED_IDLE; schedules[i].attempt=0;
  }
  nvsPrefs.end();
  Serial.printf("[NVS] Rules loaded. Mode=%s\n", modeName(systemMode));
}

// ══════════════════════════════════════════════════════════════
//  RS485 DE/RE
// ══════════════════════════════════════════════════════════════
void rs485SetTX() { digitalWrite(RS485_DIR_PIN, HIGH); delayMicroseconds(50); }
void rs485SetRX() { delayMicroseconds(50); digitalWrite(RS485_DIR_PIN, LOW); }

uint8_t computeChecksum(uint8_t id, uint8_t cmd, uint8_t len, uint8_t *pay) {
  uint8_t x=id^cmd^len;
  for (uint8_t i=0;i<len;i++) x^=pay[i];
  return x;
}

void sendCmd(uint8_t id, uint8_t cmd) {
  while (rs485.available()) rs485.read();
  uint8_t chk=computeChecksum(id,cmd,0,NULL);
  rs485SetTX();
  rs485.write(MHDR); rs485.write(id); rs485.write(cmd);
  rs485.write((uint8_t)0); rs485.write(chk);
  rs485.flush(); rs485SetRX(); delay(10);
}

uint8_t readResponse(uint8_t eid, uint8_t *rp, uint8_t &rpLen, unsigned long timeout) {
  uint8_t buf[16]; int cnt=0;
  unsigned long st=millis();
  while(millis()-st<timeout) { if(rs485.available()) { buf[cnt++]=rs485.read(); if(cnt>=4) break; } }
  if(cnt<4){while(rs485.available())rs485.read();return 0;}
  if(buf[0]!=SHDR||buf[1]!=eid){while(rs485.available())rs485.read();return 0;}
  uint8_t rc=buf[2],pl=buf[3];
  if(pl>8){while(rs485.available())rs485.read();return 0;}
  int rem=pl+1; st=millis();
  while(millis()-st<50){if(rs485.available()){buf[cnt++]=rs485.read();rem--;if(rem<=0)break;}}
  while(rs485.available())rs485.read();
  if(rem>0)return 0;
  for(uint8_t i=0;i<pl;i++)rp[i]=buf[4+i];
  rpLen=pl;
  if(buf[4+pl]!=computeChecksum(eid,rc,pl,rp))return 0;
  return rc;
}

bool pingDevice(uint8_t id, unsigned long timeout) {
  sendCmd(id, CMD_PING);
  uint8_t p[8]; uint8_t pLen=0;
  if(readResponse(id,p,pLen,timeout)==CMD_PONG && pLen>=4) {
    int idx=findDevice(id);
    if(idx<0){idx=freeDevSlot();if(idx>=0){memset(&devices[idx],0,sizeof(Device));devices[idx].active=true;devices[idx].id=id;deviceCount++;
      // Restore saved name if user had previously named this ID
      nvsPrefs.begin("sfm", true);
      String n = nvsPrefs.getString((String("dev")+String(id)+"nm").c_str(), "");
      nvsPrefs.end();
      sanitizeName(n, devices[idx].name);
    }}
    if(idx>=0){devices[idx].cls=p[0];devices[idx].snsrType=p[1];devices[idx].snsrCount=p[2];devices[idx].capFlags=p[3];devices[idx].online=true;devices[idx].failCount=0;devices[idx].lastSeenMs=millis();}
    return true;
  }
  return false;
}

bool getStatus(uint8_t id) {
  sendCmd(id, CMD_GET_STATUS);
  uint8_t p[8]; uint8_t pLen=0;
  if(readResponse(id,p,pLen,RESPONSE_TIMEOUT_MS)==CMD_STATUS_RESP && pLen>=4) {
    int idx=findDevice(id);
    if(idx>=0){devices[idx].stateVal=p[0];devices[idx].snsrBits=p[1];devices[idx].confirmedPct=p[2];devices[idx].statusFlags=p[3];devices[idx].online=true;devices[idx].failCount=0;devices[idx].lastSeenMs=millis();devices[idx].totalOk++;}
    return true;
  }
  int idx=findDevice(id);
  if(idx>=0){devices[idx].failCount++;devices[idx].totalFail++;if(devices[idx].failCount>=OFFLINE_THRESHOLD&&devices[idx].online){devices[idx].online=false;Serial.printf("[OFFLINE] %d\n",id);}}
  return false;
}

bool sendDeviceCmd(uint8_t id, uint8_t cmd) {
  sendCmd(id,cmd);
  uint8_t p[8]; uint8_t pLen=0;
  bool ok=(readResponse(id,p,pLen,RESPONSE_TIMEOUT_MS)==CMD_ACK && pLen>=1);
  if(ok) { delay(50); getStatus(id); }
  return ok;
}

// Helpers for pending list (Phase A)
int findPendingByMac(const uint8_t mac[6]) {
  for(int i=0;i<pendingCount;i++){
    if(memcmp(pending[i].mac, mac, 6) == 0) return i;
  }
  return -1;
}

// Phase A: broadcast discovery — sends CMD_DISCOVER to BCAST_ID, listens ~600ms for replies.
// Each reply is a JOIN-mode slave's CMD_DISCOVER_RESP with sender=BCAST_ID,
// payload = MAC[6] + cls + snsrType + snsrCount + capFlags = 10 bytes.
// Populates pending[] array (deduplicated by MAC).
void discoverDevices() {
  Serial.println("\n[DISCOVER] Broadcasting CMD_DISCOVER...");
  pendingCount = 0;

  // Broadcast
  while (rs485.available()) rs485.read();
  uint8_t chk = computeChecksum(BCAST_ID, CMD_DISCOVER, 0, NULL);
  rs485SetTX();
  rs485.write(MHDR); rs485.write(BCAST_ID); rs485.write(CMD_DISCOVER);
  rs485.write((uint8_t)0); rs485.write(chk);
  rs485.flush(); rs485SetRX();

  // Listen window — slaves back off 50-250ms then reply; collect all
  unsigned long windowMs = 600;
  unsigned long start = millis();
  uint8_t buf[32]; int bi = 0;

  while (millis() - start < windowMs) {
    while (rs485.available() > 0) {
      buf[bi] = rs485.read();
      bi++;
      // Look for a complete frame: SHDR(1) ID(1) CMD(1) LEN(1) PAYLOAD(LEN) CHK(1)
      // We expect LEN=10. Minimum frame = 14 bytes.
      // Drop bytes before SHDR
      if (bi >= 1 && buf[0] != SHDR) { bi = 0; continue; }
      if (bi >= 14) {
        uint8_t fromId = buf[1], cmd = buf[2], payLen = buf[3];
        if (fromId == BCAST_ID && cmd == CMD_DISCOVER_RESP && payLen == 10) {
          uint8_t rxChk = buf[4+10];
          uint8_t calc = computeChecksum(fromId, cmd, payLen, &buf[4]);
          if (rxChk == calc) {
            uint8_t mac[6];
            memcpy(mac, &buf[4], 6);
            // Dedupe by MAC
            if (findPendingByMac(mac) < 0 && pendingCount < MAX_PENDING) {
              PendingDevice &pd = pending[pendingCount++];
              memcpy(pd.mac, mac, 6);
              pd.cls       = buf[4+6];
              pd.snsrType  = buf[4+7];
              pd.snsrCount = buf[4+8];
              pd.capFlags  = buf[4+9];
              pd.lastSeenMs = millis();
              Serial.printf("[DISCOVER] Found %02X:%02X:%02X:%02X:%02X:%02X cls=%s snsrCount=%d\n",
                mac[0],mac[1],mac[2],mac[3],mac[4],mac[5], clsName(pd.cls), pd.snsrCount);
            } else if (pendingCount >= MAX_PENDING) {
              Serial.println("[DISCOVER] pending[] full, ignoring further");
            }
          } else {
            Serial.println("[DISCOVER] bad checksum, skipping frame");
          }
          // Slide to next: drop the consumed frame
          int frameLen = 5 + payLen;  // SHDR+ID+CMD+LEN+payload+CHK
          for (int k = frameLen; k < bi; k++) buf[k - frameLen] = buf[k];
          bi -= frameLen;
        } else {
          // Not a discover response — slide one byte and keep looking for SHDR
          for (int k = 1; k < bi; k++) buf[k - 1] = buf[k];
          bi--;
        }
      }
    }
    // Yield briefly so we don't starve mvs.handle in case master is loaded
    delay(5);
  }
  Serial.printf("[DISCOVER] Done. %d pending devices.\n\n", pendingCount);
}

// ══════════════════════════════════════════════════════════════
//  SCAN + POLL
// ══════════════════════════════════════════════════════════════
void scanBus() {
  Serial.println("\n======== SCAN ========");
  int found=0;
  for(uint8_t id=1;id<=SCAN_MAX;id++){
    mvs.handle();
    if(pingDevice(id,SCAN_TIMEOUT_MS)){found++;Serial.printf("  %d: %s\n",id,clsName(devices[findDevice(id)].cls));}
    delay(20);
  }
  Serial.printf("======== Found: %d ========\n",found);
  saveDeviceList();
}

void runPoll() {
  if(deviceCount==0||scanRequested) return;
  if(millis()-lastPollTime<POLL_INTERVAL_MS) return;
  lastPollTime=millis();
  int si=pollIndex;
  do{pollIndex=(pollIndex+1)%MAX_DEVICES;if(devices[pollIndex].active)break;}while(pollIndex!=si);
  if(!devices[pollIndex].active) return;
  devices[pollIndex].lastPollMs=millis();
  uint8_t pollId = devices[pollIndex].id;
  getStatus(pollId);
  // Reconcile pump-controller state with motor slave reality (catches manual stops, packet loss)
  Device &d = devices[pollIndex];
  if(d.online && d.cls == CLS_MOTOR){
    bool slaveRunning = (d.stateVal == 1);  // 1 = RUNNING per MS[]
    for(int pi=0; pi<MAX_PUMPS; pi++){
      if(pumps[pi].pumpId != pollId) continue;
      if(pumps[pi].running && !slaveRunning){
        Serial.printf("[PUMP %d] Reconcile: slave reports STOPPED, clearing state\n", pi);
        pumps[pi].running=false; pumps[pi].runStartMs=0; pumps[pi].openConfirmCount=0;
      } else if(!pumps[pi].running && slaveRunning && systemMode==MODE_MANUAL){
        // Slave running but master thinks not — only adopt in MANUAL (rule engine controls in AUTO)
        Serial.printf("[PUMP %d] Reconcile: slave reports RUNNING, adopting (manual)\n", pi);
        pumps[pi].running=true; pumps[pi].runStartMs=millis();
      }
      break;
    }
  }
}

// ══════════════════════════════════════════════════════════════
//  MOTOR GPIO
// ══════════════════════════════════════════════════════════════
void setMotor(bool on) {
  motorRunning=on;
  digitalWrite(MOTOR_PIN, on?MOTOR_ACTIVE:!MOTOR_ACTIVE);
  Serial.printf("[MOTOR-GPIO] %s\n", on?"ON":"OFF");
}

// ══════════════════════════════════════════════════════════════
//  PUMP CONTROL (RS485 or local GPIO)
// ══════════════════════════════════════════════════════════════
bool startPump(uint8_t pumpIdx) {
  if(pumpIdx>=MAX_PUMPS) return false;
  PumpConfig &pc=pumps[pumpIdx];
  if(!pc.enabled || pc.running || pc.coolingDown) return false;

  bool ok;
  if(pc.pumpId==255) { setMotor(true); ok=true; }
  else { ok=sendDeviceCmd(pc.pumpId, CMD_MOTOR_ON); }

  if(ok) {
    pc.running=true;
    pc.runStartMs=millis();
    Serial.printf("[PUMP %d] STARTED\n", pumpIdx);
  }
  return ok;
}

bool stopPump(uint8_t pumpIdx) {
  if(pumpIdx>=MAX_PUMPS) return false;
  PumpConfig &pc=pumps[pumpIdx];
  if(!pc.running) return true;

  bool ok;
  if(pc.pumpId==255) { setMotor(false); ok=true; }
  else { ok=sendDeviceCmd(pc.pumpId, CMD_MOTOR_OFF); }

  // Clear running state regardless of ACK — bus loss shouldn't pin stale "running" forever.
  // If the slave didn't actually stop, next poll will detect it and the rule engine will re-issue.
  pc.running=false;
  pc.runStartMs=0;
  Serial.printf("[PUMP %d] STOPPED%s\n", pumpIdx, ok ? "" : " (no ACK — will re-verify)");
  if(pc.cooldownMin>0) {
    pc.coolingDown=true;
    pc.cooldownStartMs=millis();
  }
  return ok;
}

// ══════════════════════════════════════════════════════════════
//  RULE ENGINE — Core evaluation
// ══════════════════════════════════════════════════════════════
// Check if a pump is allowed to run based on system mode and schedules
bool isPumpAllowed(uint8_t pumpIdx) {
  if(systemMode == MODE_AUTO) return true;
  if(systemMode == MODE_MANUAL) return false;
  if(systemMode == MODE_SCHEDULED) {
    // Allow only if at least one schedule for THIS pump is in RUNNING state
    for(int i=0; i<MAX_SCHEDULES; i++) {
      if(schedules[i].enabled && schedules[i].pumpIdx == pumpIdx && schedules[i].state == SCHED_RUNNING) {
        return true;
      }
    }
    return false;
  }
  return false;
}

void evaluateRules() {
  if(systemMode==MODE_MANUAL) return;

  // In SCHEDULED mode: stop pumps and close valves NOT in active schedule
  if(systemMode == MODE_SCHEDULED) {
    for(int pi=0; pi<MAX_PUMPS; pi++) {
      PumpConfig &pc=pumps[pi];
      if(!pc.enabled) continue;
      if(!isPumpAllowed(pi) && pc.running) {
        Serial.printf("[PUMP %d] Outside schedule — STOPPING\n", pi);
        stopPump(pi);
        // Close all valves linked to this pump
        for(int g=0; g<MAX_TANKS; g++) {
          if(tanks[g].sensorId && tanks[g].pumpIdx==pi && tanks[g].valveId) {
            sendDeviceCmd(tanks[g].valveId, CMD_VALVE_CLOSE);
          }
        }
      }
    }
  }

  // Phase 1: Check each pump for dry run and timer
  for(int pi=0; pi<MAX_PUMPS; pi++) {
    PumpConfig &pc=pumps[pi];
    if(!pc.enabled) continue;
    if(!isPumpAllowed(pi)) continue;  // Skip if not allowed to run

    // Cooldown check
    if(pc.coolingDown) {
      if(millis()-pc.cooldownStartMs >= (unsigned long)pc.cooldownMin*60000UL) {
        pc.coolingDown=false;
        Serial.printf("[PUMP %d] Cooldown done\n", pi);
      }
      continue; // Skip this pump while cooling
    }

    // Dry run check
    if(pc.groundSensorId>0) {
      uint8_t gl=getDeviceLevel(pc.groundSensorId);
      if(gl==0xFF || !isDeviceOnline(pc.groundSensorId)) {
        // Ground sensor offline — safe mode
        if(pc.running) {
          Serial.printf("[PUMP %d] Ground sensor offline — STOPPING\n", pi);
          stopPump(pi);
          // Close all valves for this pump AFTER pump stops
          for(int g=0;g<MAX_TANKS;g++) {
            if(tanks[g].sensorId && tanks[g].pumpIdx==pi && tanks[g].valveId) {
              sendDeviceCmd(tanks[g].valveId, CMD_VALVE_CLOSE);
              tanks[g].faulted=true; tanks[g].faultReason=FAULT_DRY_RUN;
            }
          }
        }
        pc.dryRun=true;
        continue;
      }
      if(gl < pc.groundMinLevel) {
        if(pc.running) {
          Serial.printf("[PUMP %d] DRY RUN (ground=%d%%) — STOPPING\n", pi, gl);
          stopPump(pi);
          for(int g=0;g<MAX_TANKS;g++) {
            if(tanks[g].sensorId && tanks[g].pumpIdx==pi && tanks[g].valveId) {
              sendDeviceCmd(tanks[g].valveId, CMD_VALVE_CLOSE);
              tanks[g].faulted=true; tanks[g].faultReason=FAULT_DRY_RUN;
            }
          }
        }
        pc.dryRun=true;
        continue;
      }
      pc.dryRun=false;
    }

    // Max run timer
    if(pc.running && pc.maxRunMin>0) {
      if(millis()-pc.runStartMs >= (unsigned long)pc.maxRunMin*60000UL) {
        Serial.printf("[PUMP %d] MAX TIME — STOPPING\n", pi);
        stopPump(pi);
        // Close all valves AFTER pump stop
        for(int g=0;g<MAX_TANKS;g++) {
          if(tanks[g].sensorId && tanks[g].pumpIdx==pi && tanks[g].valveId) {
            sendDeviceCmd(tanks[g].valveId, CMD_VALVE_CLOSE);
          }
        }
        continue;
      }
    }
  }

  // Phase 2: Evaluate each group — fault checks + compute wantsOpen/wantsClose + needsPump (with hysteresis)
  // Faults auto-clear when underlying condition has cleared for FAULT_CLEAR_THRESHOLD consecutive polls.
  // FAULT_DRY_RUN is excluded — requires manual reset via dashboard.
  const uint8_t FAULT_CLEAR_THRESHOLD = 3;
  for(int i=0; i<MAX_TANKS; i++) {
    Tank &g=tanks[i];
    g.wantsOpen=false; g.wantsClose=false;
    if(!g.sensorId || !g.enabled) { g.needsPump=false; g.clearStreak=0; continue; }

    // Compute live conditions ONCE
    bool sensorOffline = !isDeviceOnline(g.sensorId);
    bool valveOffline  = (g.valveId && !isDeviceOnline(g.valveId));
    bool valveFaulted  = (g.valveId && isDeviceFaulted(g.valveId));
    bool dipGap        = !sensorOffline && hasSensorError(g.sensorId);

    // If currently faulted: try to auto-recover (except DRY_RUN which needs manual reset)
    if(g.faulted) {
      bool conditionStillBad = false;
      if(g.faultReason==FAULT_OFFLINE) conditionStillBad = sensorOffline || valveOffline;
      else if(g.faultReason==FAULT_VALVE)   conditionStillBad = valveFaulted;
      else if(g.faultReason==FAULT_DIP_GAP) conditionStillBad = dipGap || sensorOffline;
      else if(g.faultReason==FAULT_DRY_RUN) conditionStillBad = true; // manual only
      else conditionStillBad = true;

      if(conditionStillBad) { g.clearStreak=0; g.needsPump=false; continue; }
      g.clearStreak++;
      if(g.clearStreak < FAULT_CLEAR_THRESHOLD) { g.needsPump=false; continue; }
      Serial.printf("[TANK %d] Auto-cleared fault %d after %d clean polls\n", i, g.faultReason, g.clearStreak);
      g.faulted=false; g.faultReason=FAULT_NONE; g.clearStreak=0;
      // Fall through to normal evaluation
    }

    // Not faulted (or just cleared): check for new fault conditions
    if(sensorOffline) {
      g.faulted=true; g.faultReason=FAULT_OFFLINE; g.needsPump=false; g.clearStreak=0;
      if(g.valveId) sendDeviceCmd(g.valveId, CMD_VALVE_CLOSE);
      Serial.printf("[TANK %d] Sensor %d offline\n", i, g.sensorId);
      continue;
    }
    if(valveOffline) {
      g.faulted=true; g.faultReason=FAULT_OFFLINE; g.needsPump=false; g.clearStreak=0;
      Serial.printf("[TANK %d] Valve %d offline\n", i, g.valveId);
      continue;
    }
    if(valveFaulted) {
      g.faulted=true; g.faultReason=FAULT_VALVE; g.needsPump=false; g.clearStreak=0;
      Serial.printf("[TANK %d] Valve %d FAULT\n", i, g.valveId);
      continue;
    }
    if(dipGap) {
      g.faulted=true; g.faultReason=FAULT_DIP_GAP; g.needsPump=false; g.clearStreak=0;
      if(g.valveId) sendDeviceCmd(g.valveId, CMD_VALVE_CLOSE);
      Serial.printf("[TANK %d] Sensor %d DIP GAP — tank out\n", i, g.sensorId);
      continue;
    }

    uint8_t level=getDeviceLevel(g.sensorId);
    if(level==0xFF) { g.needsPump=false; continue; }

    if(g.valveId) {
      uint8_t valveState=getDeviceState(g.valveId);
      g.wantsOpen  = (level <= g.lowThresh && valveState == 4);                                // CLOSED + level low
      g.wantsClose = (level >= g.highThresh && (valveState == 2 || valveState == 1));          // OPEN/OPENING + level high
      // needsPump = valve is currently OPEN or OPENING (or wants to open)
      g.needsPump  = (valveState == 1 || valveState == 2 || g.wantsOpen);
    } else {
      // Sensor-only with hysteresis
      if(level <= g.lowThresh) g.needsPump = true;
      else if(level >= g.highThresh) g.needsPump = false;
      // else keep current g.needsPump (hysteresis between thresholds)
    }
  }

  // Phase 3: Per-valve decision via tank chain (Option C)
  // For each unique valveId in tanks[], collect tanks in index order, apply nextOpValve AND/OR chain,
  // resolve to single OPEN or CLOSE command. Pump-safety still enforced for CLOSE.
  bool valveProcessed[MAX_TANKS] = {false};  // tracks which valves we've already resolved
  for(int i=0; i<MAX_TANKS; i++) {
    Tank &g=tanks[i];
    if(!g.valveId || !g.sensorId || !g.enabled || g.faulted) continue;
    if(valveProcessed[i]) continue;

    uint8_t vid = g.valveId;
    // Mark all tanks sharing this valve as processed (avoid duplicate evaluation)
    for(int k=i; k<MAX_TANKS; k++) if(tanks[k].valveId == vid) valveProcessed[k] = true;

    // Walk tanks sharing this valve, build chain using nextOpValve
    bool result = false, first = true;
    uint8_t prevOp = LOGIC_OR;
    int activeCount = 0;
    int firstTankIdx = -1;
    for(int k=0; k<MAX_TANKS; k++) {
      Tank &t=tanks[k];
      if(t.valveId != vid || !t.sensorId) continue;
      if(!t.enabled || t.faulted) continue;
      activeCount++;
      if(firstTankIdx < 0) firstTankIdx = k;
      // Tank's vote on whether THIS valve should be open: wantsOpen=YES, wantsClose=NO, otherwise hold previous
      // Compute fresh-vote: based on level vs thresholds (independent of valve current state for chain decision)
      uint8_t lvl = getDeviceLevel(t.sensorId);
      bool tankWantOpen = (lvl != 0xFF && lvl <= t.lowThresh);
      bool tankWantClose = (lvl != 0xFF && lvl >= t.highThresh);
      // If between thresholds: vote = current valve state (hysteresis at valve level)
      uint8_t vState = getDeviceState(vid);
      bool currentlyOpen = (vState == 1 || vState == 2);  // OPENING or OPEN
      bool vote = tankWantOpen ? true : tankWantClose ? false : currentlyOpen;

      if(first) { result = vote; first = false; }
      else {
        if(prevOp == LOGIC_AND) result = result && vote;
        else                    result = result || vote;
      }
      prevOp = t.nextOpValve;
    }
    if(activeCount == 0) continue;

    uint8_t vState = getDeviceState(vid);
    bool currentlyOpen = (vState == 1 || vState == 2);
    Tank &leadTank = tanks[firstTankIdx];

    if(!result) {
      // Decision: CLOSE this valve
      // Pump safety: if this valve is feeding a pump and is the last open one, stop pump first
      if(currentlyOpen && leadTank.pumpIdx < MAX_PUMPS) {
        PumpConfig &pc = pumps[leadTank.pumpIdx];
        int openCount = countAnyOpenValves(leadTank.pumpIdx);
        if(pc.running && openCount <= pc.closeBeforePump) {
          Serial.printf("[PUMP %d] Last %d valves — STOPPING PUMP FIRST\n", leadTank.pumpIdx, openCount);
          stopPump(leadTank.pumpIdx);
          pc.openConfirmCount = 0;
          delay(100);
        }
      }
      if(currentlyOpen || vState == 0) {  // OPEN/OPENING/RECOVERY
        sendDeviceCmd(vid, CMD_VALVE_CLOSE);
        Serial.printf("[VALVE %d] Chain CLOSE (active tanks=%d)\n", vid, activeCount);
      }
    } else {
      // Decision: OPEN this valve
      // Pump-safety gates: skip OPEN if pump not allowed, dry-run, cooling down
      if(leadTank.pumpIdx < MAX_PUMPS) {
        if(!isPumpAllowed(leadTank.pumpIdx)) continue;
        if(pumps[leadTank.pumpIdx].dryRun) continue;
        if(pumps[leadTank.pumpIdx].coolingDown) continue;
      }
      if(!currentlyOpen && vState != 0) {  // not already opening/open/recovery
        sendDeviceCmd(vid, CMD_VALVE_OPEN);
        Serial.printf("[VALVE %d] Chain OPEN (active tanks=%d)\n", vid, activeCount);
      }
    }
  }
  // Clear legacy wants flags (chain replaces them)
  for(int i=0; i<MAX_TANKS; i++) { tanks[i].wantsOpen=false; tanks[i].wantsClose=false; }

  // Phase 5: Per-pump decision via group voting + AND/OR chain
  // Evaluation: process tanks linked to pump in index order, applying nextOpPump left-to-right
  const uint8_t OPEN_CONFIRM_THRESHOLD = 5;        // 5 consecutive polls confirming valve OPEN
  for(int pi=0; pi<MAX_PUMPS; pi++) {
    PumpConfig &pc=pumps[pi];
    if(!pc.enabled) {
      pc.openConfirmCount = 0;
      if(pc.running) { Serial.printf("[PUMP %d] Disabled while running — STOPPING\n", pi); stopPump(pi); }
      continue;
    }
    if(pc.coolingDown) { pc.openConfirmCount = 0; continue; }
    if(pc.dryRun) { pc.openConfirmCount = 0; continue; }
    if(!isPumpAllowed(pi)) {
      pc.openConfirmCount = 0;
      if(pc.running) { Serial.printf("[PUMP %d] Not allowed (mode/schedule/ground) — STOPPING\n", pi); stopPump(pi); }
      continue;
    }

    // Collect tanks for this pump (left-to-right by index), skip disabled/faulted
    bool result = false;
    bool first = true;
    uint8_t prevOp = LOGIC_OR;
    int activeGroupCount = 0;
    for(int i=0; i<MAX_TANKS; i++) {
      Tank &g=tanks[i];
      if(!g.sensorId || g.pumpIdx != pi) continue;
      if(!g.enabled || g.faulted) continue;
      activeGroupCount++;
      if(first) {
        result = g.needsPump;
        first = false;
      } else {
        if(prevOp == LOGIC_AND) result = result && g.needsPump;
        else                    result = result || g.needsPump;  // OR or END default
      }
      prevOp = g.nextOpPump;
    }
    if(activeGroupCount == 0) { pc.openConfirmCount = 0; continue; }

    // Decision made. Now act.
    if(result) {
      // Pump should be ON
      if(!pc.running) {
        // Option C: if ANY sensor-only group voted yes, start immediately.
        // Only require valve confirmation when the only "yes" voters have valves.
        bool sensorOnlyVotedYes = false;
        bool valveGroupVotedYes = false;
        for(int i=0; i<MAX_TANKS; i++) {
          Tank &g=tanks[i];
          if(!g.sensorId || g.pumpIdx!=pi || !g.enabled || g.faulted) continue;
          if(!g.needsPump) continue;
          if(g.valveId) valveGroupVotedYes = true;
          else          sensorOnlyVotedYes = true;
        }

        if(sensorOnlyVotedYes) {
          // Sensor-only group says go — start now, no valve gate
          Serial.printf("[PUMP %d] Sensor-only group needs pump — STARTING\n", pi);
          startPump(pi);
          pc.openConfirmCount = 0;
        } else if(valveGroupVotedYes) {
          // Only valve tanks voting yes → require valve open confirmation
          int openCount = countOpenValves(pi);
          if(openCount >= pc.minValvesForPump) {
            pc.openConfirmCount++;
            if(pc.openConfirmCount >= OPEN_CONFIRM_THRESHOLD) {
              Serial.printf("[PUMP %d] %d valves OPEN confirmed (%d polls) — STARTING\n", pi, openCount, pc.openConfirmCount);
              startPump(pi);
              pc.openConfirmCount = 0;
            } else {
              Serial.printf("[PUMP %d] %d valves OPEN, confirm %d/%d\n", pi, openCount, pc.openConfirmCount, OPEN_CONFIRM_THRESHOLD);
            }
          } else {
            pc.openConfirmCount = 0;
          }
        }
      }
    } else {
      // Pump should be OFF
      pc.openConfirmCount = 0;
      if(pc.running) {
        // Check pump safety: if valves still in open state, close them first
        int anyOpen = countAnyOpenValves(pi);
        if(anyOpen <= pc.closeBeforePump) {
          Serial.printf("[PUMP %d] Decision OFF + %d open valves — STOPPING\n", pi, anyOpen);
          stopPump(pi);
        }
        // else: there are valves open, Phase 3 will handle closing safely
      }
    }
  }
}

// ══════════════════════════════════════════════════════════════
//  NTP
// ══════════════════════════════════════════════════════════════
void initNTP() {
  configTime(19800, 0, "pool.ntp.org", "time.nist.gov"); // IST UTC+5:30
  Serial.println("[NTP] Syncing...");
}

bool checkNTP() {
  struct tm t;
  if(getLocalTime(&t, 100)) {
    if(!ntpSynced) { Serial.printf("[NTP] Synced: %02d:%02d:%02d\n", t.tm_hour, t.tm_min, t.tm_sec); ntpSynced=true; }
    return true;
  }
  return false;
}

// ══════════════════════════════════════════════════════════════
//  SCHEDULE ENGINE
// ══════════════════════════════════════════════════════════════
void evaluateSchedules() {
  if(systemMode != MODE_SCHEDULED) return;
  if(!ntpSynced) return;

  struct tm now;
  if(!getLocalTime(&now, 10)) return;
  int nowMin = now.tm_hour*60 + now.tm_min;
  int dow = (now.tm_wday+6)%7; // Convert: Sun=0 → Mon=0

  for(int i=0; i<MAX_SCHEDULES; i++) {
    PumpSchedule &sc=schedules[i];
    if(!sc.enabled || sc.pumpIdx>=MAX_PUMPS) continue;

    int startMin=sc.startHour*60+sc.startMin;
    int endMin=sc.endHour*60+sc.endMin;
    bool inWindow=(nowMin>=startMin && nowMin<endMin && (sc.daysOfWeek & (1<<dow)));

    switch(sc.state) {
      case SCHED_IDLE:
        if(inWindow) {
          sc.state=SCHED_PRIMING;
          sc.attempt=0;
          sc.phaseStartMs=millis();
          startPump(sc.pumpIdx);
          Serial.printf("[SCHED %d] PRIMING\n", i);
        }
        break;

      case SCHED_PRIMING:
        if(!inWindow) { stopPump(sc.pumpIdx); sc.state=SCHED_IDLE; break; }
        if(millis()-sc.phaseStartMs >= (unsigned long)sc.primingSec*1000UL) {
          sc.state=SCHED_DETECTING;
          sc.phaseStartMs=millis();
          sc.waterPresentMs=0;
          Serial.printf("[SCHED %d] DETECTING\n", i);
        }
        break;

      case SCHED_DETECTING: {
        if(!inWindow) { stopPump(sc.pumpIdx); sc.state=SCHED_IDLE; break; }
        uint8_t gl=getDeviceLevel(pumps[sc.pumpIdx].groundSensorId);
        if(gl!=0xFF && gl>=sc.waterMinLevel) {
          sc.waterPresentMs+=POLL_INTERVAL_MS;
        } else {
          sc.waterPresentMs=0;
        }
        if(sc.waterPresentMs >= (unsigned long)sc.debounceSec*1000UL) {
          sc.state=SCHED_RUNNING;
          Serial.printf("[SCHED %d] WATER DETECTED — RUNNING\n", i);
          // Enable auto mode for tanks on this pump
          for(int g=0;g<MAX_TANKS;g++)
            if(tanks[g].pumpIdx==sc.pumpIdx && tanks[g].sensorId) tanks[g].enabled=true;
        }
        if(millis()-sc.phaseStartMs > 30000UL && sc.waterPresentMs==0) {
          // No water after 30s
          stopPump(sc.pumpIdx);
          sc.attempt++;
          if(sc.attempt>=sc.retryCount) {
            sc.state=SCHED_SAFE_MODE;
            Serial.printf("[SCHED %d] ALL RETRIES FAILED — SAFE MODE\n", i);
          } else {
            sc.state=SCHED_RETRYING;
            sc.phaseStartMs=millis();
            Serial.printf("[SCHED %d] RETRY %d/%d\n", i, sc.attempt, sc.retryCount);
          }
        }
        break;
      }

      case SCHED_RUNNING:
        if(!inWindow) {
          // End of window — stop everything
          stopPump(sc.pumpIdx);
          for(int g=0;g<MAX_TANKS;g++)
            if(tanks[g].pumpIdx==sc.pumpIdx && tanks[g].valveId)
              sendDeviceCmd(tanks[g].valveId, CMD_VALVE_CLOSE);
          sc.state=SCHED_IDLE;
          Serial.printf("[SCHED %d] WINDOW ENDED\n", i);
        }
        // While running, evaluateRules() handles threshold logic
        break;

      case SCHED_RETRYING:
        if(!inWindow) { sc.state=SCHED_IDLE; break; }
        if(millis()-sc.phaseStartMs >= (unsigned long)sc.retryDelayMin*60000UL) {
          sc.state=SCHED_PRIMING;
          sc.phaseStartMs=millis();
          startPump(sc.pumpIdx);
          Serial.printf("[SCHED %d] RETRY PRIMING\n", i);
        }
        break;

      case SCHED_SAFE_MODE:
        if(!inWindow) {
          sc.state=SCHED_IDLE;
          sc.attempt=0;
          Serial.printf("[SCHED %d] SAFE MODE RESET\n", i);
        }
        break;
    }
  }
}

// ══════════════════════════════════════════════════════════════
//  CORS helper
// ══════════════════════════════════════════════════════════════
void sendJSON(WebServer* srv, int code, const String &json) {
  srv->sendHeader("Access-Control-Allow-Origin","*");
  srv->sendHeader("Access-Control-Allow-Methods","GET,POST,OPTIONS");
  srv->sendHeader("Access-Control-Allow-Headers","Content-Type");
  srv->send(code,"application/json",json);
}

// ══════════════════════════════════════════════════════════════
//  DASHBOARD — PROGMEM
// ══════════════════════════════════════════════════════════════
const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>SenseFlow Master v4</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:system-ui;background:#0f172a;color:#e2e8f0;padding:12px}
.c{background:#1e293b;border-radius:12px;padding:14px;margin-bottom:10px}
h1{font-size:20px;color:#0ea5e9}
.badge{display:inline-block;padding:2px 8px;border-radius:10px;font-size:10px;font-weight:700}
.on{background:#16a34a;color:#fff}.off{background:#dc2626;color:#fff}
.snr{background:#0ea5e9;color:#fff}.vlv{background:#8b5cf6;color:#fff}.mtr{background:#f59e0b;color:#fff}
.auto{background:#16a34a;color:#fff}.manual{background:#64748b;color:#fff}.sched{background:#8b5cf6;color:#fff}
.btn{padding:6px 14px;border:none;border-radius:6px;font-size:11px;font-weight:600;cursor:pointer;margin:2px;color:#fff}
.bg{background:#16a34a}.br{background:#dc2626}.bb{background:#2563eb}.by{background:#f59e0b}.bgy{background:#475569}
.dev{background:#1e293b;border-radius:10px;padding:12px;margin-bottom:8px;border:1px solid #334155}
.bar{background:#334155;border-radius:6px;height:12px;overflow:hidden;margin:4px 0}
.fill{height:12px;border-radius:6px;transition:width 0.5s}
.lb{color:#64748b;font-size:12px}
</style></head><body>
<div class='c'>
<h1>SenseFlow Master v4</h1>
<div id='info' style='font-size:11px;color:#64748b;margin:4px 0'>Loading...</div>
<div id='modeBar' style='margin-top:8px'></div>
</div>
<div id='content'></div>
<div id='ft' style='text-align:center;font-size:10px;color:#334155;margin-top:12px'></div>
<script>
var CLS={1:'Valve',2:'Sensor',3:'Motor'};
var VS=['RECOVERY','OPENING','OPEN','CLOSING','CLOSED','FAULT','LS_ERR'];
var MS=['STOPPED','RUNNING'];
var MODE=['MANUAL','AUTO','SCHEDULED'];
var d=null;

function api(u){return fetch(u).then(r=>r.json())}
function doScan(){api('/mstatus?action=scan').catch(()=>{})}
function doCmd(id,a){api('/mcmd?id='+id+'&action='+a).then(()=>setTimeout(up,500)).catch(()=>{})}
function doMotor(s){api('/mmotor?set='+s).then(()=>setTimeout(up,500)).catch(()=>{})}
function doMode(m){api('/mmode?set='+m).then(()=>setTimeout(up,500)).catch(()=>{})}
function bc(p){return p>=75?'#16a34a':p>=50?'#f59e0b':p>=25?'#ea580c':'#dc2626'}

function up(){
api('/mstatus').then(function(r){d=r;render()}).catch(function(){
document.getElementById('info').textContent='Connection lost...';});
}

function render(){
if(!d)return;
var m=d.mode||0;
document.getElementById('info').textContent='Devices: '+d.count+' | Mode: '+MODE[m]+' | Uptime: '+fmt(d.uptime);
var mb='<button class="btn bb" onclick="doScan()">Scan</button> ';
mb+='<button class="btn '+(m==0?'bg':'bgy')+'" onclick="doMode(0)">MANUAL</button> ';
mb+='<button class="btn '+(m==1?'bg':'bgy')+'" onclick="doMode(1)">AUTO</button> ';
mb+='<button class="btn '+(m==2?'bg':'bgy')+'" onclick="doMode(2)">SCHEDULED</button>';
document.getElementById('modeBar').innerHTML=mb;
var h='';
if(d.devices&&d.devices.length>0){d.devices.forEach(function(v){
h+='<div class="dev">';
h+='<div style="display:flex;justify-content:space-between;align-items:center">';
h+='<div><b>ID '+v.id+'</b> <span class="badge '+(v.cls==1?'vlv':v.cls==3?'mtr':'snr')+'">'+(CLS[v.cls]||'?')+'</span></div>';
h+='<span class="badge '+(v.online?'on':'off')+'">'+(v.online?'ON':'OFF')+'</span></div>';
if(v.online){
if(v.cls==1){var sn=VS[v.state]||'?';var sc=v.state==2?'#16a34a':v.state==4?'#dc2626':'#3b82f6';
h+='<div style="font-size:18px;font-weight:700;color:'+sc+';margin:4px 0">'+sn+'</div>';
if(m==0){h+='<button class="btn bg" onclick="doCmd('+v.id+',\'open\')">OPEN</button>';
h+='<button class="btn br" onclick="doCmd('+v.id+',\'close\')">CLOSE</button>';
if(v.state==5||v.state==0)h+='<button class="btn bgy" onclick="doCmd('+v.id+',\'reset\')">RESET</button>';}}
if(v.cls==3){var mn=MS[v.state]||'?';var mc=v.state==1?'#16a34a':'#64748b';
h+='<div style="font-size:18px;font-weight:700;color:'+mc+';margin:4px 0">'+mn+'</div>';
if(m==0){h+='<button class="btn bg" onclick="doCmd('+v.id+',\'on\')">ON</button>';
h+='<button class="btn br" onclick="doCmd('+v.id+',\'off\')">OFF</button>';}}
if(v.pct>=0&&v.pct<255){var p=v.pct;var c=bc(p);
h+='<div style="margin-top:6px"><div class="lb">Level: <b style="color:'+c+'">'+p+'%</b></div>';
h+='<div class="bar"><div class="fill" style="width:'+p+'%;background:'+c+'"></div></div></div>';}}
h+='</div>';});}
else{h='<div class="dev" style="text-align:center;color:#475569">No devices</div>';}
document.getElementById('content').innerHTML=h;
document.getElementById('ft').textContent='v4.0 | '+d.count+' devices';
}

function fmt(s){if(s<60)return s+'s';if(s<3600)return Math.floor(s/60)+'m';return Math.floor(s/3600)+'h '+Math.floor((s%3600)/60)+'m'}
up();setInterval(up,3000);
</script></body></html>
)rawliteral";

String buildDashboard() { return String(DASHBOARD_HTML); }

// ══════════════════════════════════════════════════════════════
//  SERIAL COMMANDS
// ══════════════════════════════════════════════════════════════
void processSerial(String cmd) {
  cmd.trim(); if(cmd.length()==0) return;
  String l=cmd; l.toLowerCase();
  Serial.print("\n> "); Serial.println(cmd);

  if(l=="scan"){scanBus();return;}
  if(l=="discover"){discoverDevices();
    Serial.printf("  Pending devices: %d\n",pendingCount);
    for(int i=0;i<pendingCount;i++){PendingDevice&pd=pending[i];
      Serial.printf("  %d: %02X:%02X:%02X:%02X:%02X:%02X %s snsr=%d\n",i,
        pd.mac[0],pd.mac[1],pd.mac[2],pd.mac[3],pd.mac[4],pd.mac[5],
        clsName(pd.cls),pd.snsrCount);}
    return;}
  if(l=="list"){
    for(int i=0;i<MAX_DEVICES;i++){if(!devices[i].active)continue;Device&d=devices[i];
    Serial.printf("  %2d: %-7s %s pct=%d st=%d\n",d.id,clsName(d.cls),d.online?"ON":"OFF",d.confirmedPct,d.stateVal);}return;}
  if(l=="mode manual"){systemMode=MODE_MANUAL;saveRulesConfig();Serial.println("  MANUAL");return;}
  if(l=="mode auto"){systemMode=MODE_AUTO;saveRulesConfig();Serial.println("  AUTO");return;}
  if(l=="mode scheduled"){systemMode=MODE_SCHEDULED;saveRulesConfig();Serial.println("  SCHEDULED");return;}
  if(l=="rules"){
    Serial.printf("  Mode: %s\n",modeName(systemMode));
    for(int i=0;i<MAX_TANKS;i++){Tank&g=tanks[i];if(!g.sensorId)continue;
    Serial.printf("  T%d: sns=%d vlv=%d pump=%d lo=%d hi=%d %s%s\n",i,g.sensorId,g.valveId,g.pumpIdx,g.lowThresh,g.highThresh,g.enabled?"EN":"DIS",g.faulted?" FAULT":"");}
    for(int i=0;i<MAX_PUMPS;i++){PumpConfig&p=pumps[i];if(!p.pumpId)continue;
    Serial.printf("  P%d: id=%d ground=%d min=%d%% minV=%d max=%dmin %s%s\n",i,p.pumpId,p.groundSensorId,p.groundMinLevel,p.minValvesForPump,p.maxRunMin,p.enabled?"EN":"DIS",p.running?" RUN":"");}
    return;}
  if(l=="motor on"){setMotor(true);return;}
  if(l=="motor off"){setMotor(false);return;}
  if(l=="clearwifi"){mvs.clearSavedWiFi();Serial.println("  Cleared");return;}
  if(l.startsWith("wifi ")){
    String params=cmd.substring(5);
    int sp2=params.indexOf(' ');
    String ssid=sp2>0?params.substring(0,sp2):params;
    String pass=sp2>0?params.substring(sp2+1):"";
    ssid.trim(); pass.trim();
    if(ssid.length()==0){Serial.println("Usage: wifi <ssid> <password>");return;}
    Preferences wp; wp.begin("mvsconnect",false);
    wp.putString("ssid",ssid); wp.putString("password",pass); wp.putBool("valid",true); wp.end();
    Serial.printf("  WiFi saved: %s — rebooting\n",ssid.c_str());
    delay(500); ESP.restart();
  }
  if(l=="time"){struct tm t;if(getLocalTime(&t))Serial.printf("  %02d:%02d:%02d\n",t.tm_hour,t.tm_min,t.tm_sec);else Serial.println("  No NTP");return;}
  if(l=="help"){
    Serial.println("  scan, list, rules, mode manual/auto/scheduled");
    Serial.println("  ping/status/open/close/on/off <id>, motor on/off");
    Serial.println("  wifi <ssid> <password>, clearwifi, time");return;}

  int sp=l.indexOf(' ');
  if(sp>0){
    String v=l.substring(0,sp); int id=cmd.substring(sp+1).toInt();
    if(id<1||id>50){Serial.println("  Bad ID");return;}
    if(v=="ping"){Serial.println(pingDevice(id,RESPONSE_TIMEOUT_MS)?"  ON":"  OFF");return;}
    if(v=="status"){if(getStatus(id)){int ix=findDevice(id);if(ix>=0)Serial.printf("  st=%d pct=%d bits=0x%02X fl=0x%02X\n",devices[ix].stateVal,devices[ix].confirmedPct,devices[ix].snsrBits,devices[ix].statusFlags);}else Serial.println("  No resp");return;}
    if(v=="open"){Serial.println(sendDeviceCmd(id,CMD_VALVE_OPEN)?"  OK":"  FAIL");return;}
    if(v=="close"){Serial.println(sendDeviceCmd(id,CMD_VALVE_CLOSE)?"  OK":"  FAIL");return;}
    if(v=="on"){Serial.println(sendDeviceCmd(id,CMD_MOTOR_ON)?"  OK":"  FAIL");return;}
    if(v=="off"){Serial.println(sendDeviceCmd(id,CMD_MOTOR_OFF)?"  OK":"  FAIL");return;}
    if(v=="reset"){Serial.println(sendDeviceCmd(id,CMD_RESET_FAULT)?"  OK":"  FAIL");return;}
  }
  Serial.println("  Type 'help'");
}

// ══════════════════════════════════════════════════════════════
//  SETUP
// ══════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(MOTOR_PIN, OUTPUT);
  digitalWrite(MOTOR_PIN, !MOTOR_ACTIVE);

  pinMode(RS485_DIR_PIN, OUTPUT);
  digitalWrite(RS485_DIR_PIN, LOW);
  rs485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  loadDeviceList();
  loadRulesConfig();

  WiFi.mode(WIFI_AP_STA);
  String apName=String(DEVICE_NAME)+"_mvstech";
  WiFi.softAP(apName.c_str(), AP_PASSWORD);
  Serial.println("AP: "+apName);

  mvs.setCustomHTML([](){return buildDashboard();});
  mvs.begin();

  // API: status + scan
  mvs.addEndpoint("/mstatus",[&](){
    WebServer*srv=mvs.getServer();
    if(srv->hasArg("action")&&srv->arg("action")=="scan"){scanRequested=true;sendJSON(srv,200,"{\"status\":\"scanning\"}");return;}
    String j="{\"devices\":[";bool f=true;
    for(int i=0;i<MAX_DEVICES;i++){if(!devices[i].active)continue;Device&d=devices[i];
    if(!f)j+=",";f=false;
    j+="{\"id\":"+String(d.id)+",\"cls\":"+String(d.cls)+",\"snsrType\":"+String(d.snsrType)+",\"snsrCount\":"+String(d.snsrCount);
    j+=",\"online\":"+String(d.online?"true":"false")+",\"state\":"+String(d.stateVal);
    j+=",\"pct\":"+String(d.confirmedPct==0xFF?-1:(int)d.confirmedPct)+",\"bits\":"+String(d.snsrBits);
    j+=",\"flags\":"+String(d.statusFlags);
    unsigned long ago=d.lastSeenMs>0?(millis()-d.lastSeenMs)/1000:0;
    j+=",\"ago\":"+String(ago)+",\"ok\":"+String(d.totalOk)+",\"fail\":"+String(d.totalFail);
    j+=",\"n\":\""+jsonEscape(d.name)+"\"}";
    }
    j+="],\"motor\":"+String(motorRunning?"true":"false")+",\"count\":"+String(deviceCount);
    j+=",\"mode\":"+String(systemMode)+",\"uptime\":"+String(millis()/1000)+"}";
    sendJSON(srv,200,j);
  });

  // API: commands
  mvs.addEndpoint("/mcmd",[&](){
    WebServer*srv=mvs.getServer();
    if(!srv->hasArg("id")||!srv->hasArg("action")){sendJSON(srv,400,"{\"error\":\"missing\"}");return;}
    int id=srv->arg("id").toInt();String a=srv->arg("action");
    if(systemMode!=MODE_MANUAL){sendJSON(srv,200,"{\"error\":\"auto mode\",\"ok\":false}");return;}
    bool ok=false;
    if(a=="open")ok=sendDeviceCmd(id,CMD_VALVE_OPEN);
    else if(a=="close")ok=sendDeviceCmd(id,CMD_VALVE_CLOSE);
    else if(a=="on")ok=sendDeviceCmd(id,CMD_MOTOR_ON);
    else if(a=="off")ok=sendDeviceCmd(id,CMD_MOTOR_OFF);
    else if(a=="reset")ok=sendDeviceCmd(id,CMD_RESET_FAULT);
    // Reconcile pump-controller state if this motor ID maps to a configured pump
    if(a=="on"||a=="off"){
      for(int pi=0; pi<MAX_PUMPS; pi++){
        if(pumps[pi].pumpId == id){
          if(a=="on"){pumps[pi].running=true; pumps[pi].runStartMs=millis(); pumps[pi].coolingDown=false; pumps[pi].dryRun=false;}
          else       {pumps[pi].running=false; pumps[pi].runStartMs=0; pumps[pi].coolingDown=false; pumps[pi].openConfirmCount=0;}
          break;
        }
      }
    }
    sendJSON(srv,200,"{\"ok\":"+String(ok?"true":"false")+"}");
  });

  // API: motor GPIO
  mvs.addEndpoint("/mmotor",[&](){
    WebServer*srv=mvs.getServer();
    if(systemMode==MODE_MANUAL&&srv->hasArg("set")){
      bool on = (srv->arg("set")=="on");
      setMotor(on);
      // Reconcile any pump using local GPIO (pumpId==255)
      for(int pi=0; pi<MAX_PUMPS; pi++){
        if(pumps[pi].pumpId == 255){
          if(on){pumps[pi].running=true; pumps[pi].runStartMs=millis(); pumps[pi].coolingDown=false; pumps[pi].dryRun=false;}
          else  {pumps[pi].running=false; pumps[pi].runStartMs=0; pumps[pi].coolingDown=false; pumps[pi].openConfirmCount=0;}
          break;
        }
      }
    }
    sendJSON(srv,200,"{\"motor\":"+String(motorRunning?"true":"false")+"}");
  });

  // API: set mode
  mvs.addEndpoint("/mmode",[&](){
    WebServer*srv=mvs.getServer();
    if(srv->hasArg("set")){
      int m=srv->arg("set").toInt();
      if(m>=0&&m<=2){systemMode=m;saveRulesConfig();Serial.printf("[MODE] %s\n",modeName(systemMode));}
    }
    sendJSON(srv,200,"{\"mode\":"+String(systemMode)+"}");
  });

  // API: get rules config
  mvs.addEndpoint("/mrules",[&](){
    WebServer*srv=mvs.getServer();
    String j="{\"mode\":"+String(systemMode)+",\"pumps\":[";
    for(int i=0;i<MAX_PUMPS;i++){
      if(i)j+=",";
      PumpConfig&p=pumps[i];
      j+="{\"id\":"+String(p.pumpId)+",\"gs\":"+String(p.groundSensorId)+",\"gl\":"+String(p.groundMinLevel);
      j+=",\"mv\":"+String(p.minValvesForPump)+",\"cb\":"+String(p.closeBeforePump);
      j+=",\"mr\":"+String(p.maxRunMin)+",\"cd\":"+String(p.cooldownMin)+",\"en\":"+String(p.enabled?"true":"false");
      j+=",\"run\":"+String(p.running?"true":"false")+",\"dry\":"+String(p.dryRun?"true":"false")+",\"cool\":"+String(p.coolingDown?"true":"false");
      uint32_t runSec = p.running ? (millis()-p.runStartMs)/1000UL : 0;
      uint32_t coolSec = p.coolingDown ? (millis()-p.cooldownStartMs)/1000UL : 0;
      j+=",\"rs\":"+String(runSec)+",\"cs\":"+String(coolSec);
      j+=",\"n\":\""+jsonEscape(p.name)+"\"}";
    }
    j+="],\"tanks\":[";
    for(int i=0;i<MAX_TANKS;i++){
      if(i)j+=",";
      Tank&g=tanks[i];
      j+="{\"s\":"+String(g.sensorId)+",\"v\":"+String(g.valveId)+",\"p\":"+String(g.pumpIdx);
      j+=",\"lo\":"+String(g.lowThresh)+",\"hi\":"+String(g.highThresh)+",\"en\":"+String(g.enabled?"true":"false");
      j+=",\"op\":"+String(g.nextOpPump);
      j+=",\"ov\":"+String(g.nextOpValve);
      j+=",\"np\":"+String(g.needsPump?"true":"false");
      j+=",\"fault\":"+String(g.faulted?"true":"false")+",\"fr\":"+String(g.faultReason);
      j+=",\"n\":\""+jsonEscape(g.name)+"\"}";
    }
    j+="],\"schedules\":[";
    for(int i=0;i<MAX_SCHEDULES;i++){
      if(i)j+=",";
      PumpSchedule&s=schedules[i];
      j+="{\"p\":"+String(s.pumpIdx)+",\"sh\":"+String(s.startHour)+",\"sm\":"+String(s.startMin);
      j+=",\"eh\":"+String(s.endHour)+",\"em\":"+String(s.endMin)+",\"dw\":"+String(s.daysOfWeek);
      j+=",\"pr\":"+String(s.primingSec)+",\"db\":"+String(s.debounceSec)+",\"rc\":"+String(s.retryCount);
      j+=",\"rd\":"+String(s.retryDelayMin)+",\"wl\":"+String(s.waterMinLevel)+",\"en\":"+String(s.enabled?"true":"false");
      j+=",\"st\":"+String(s.state)+",\"at\":"+String(s.attempt)+"}";
    }
    j+="]}";
    sendJSON(srv,200,j);
  });

  // API: set tank
  mvs.addEndpoint("/msettank",[&](){
    WebServer*srv=mvs.getServer();
    if(!srv->hasArg("idx")){sendJSON(srv,400,"{\"error\":\"missing idx\"}");return;}
    int idx=srv->arg("idx").toInt();
    if(idx<0||idx>=MAX_TANKS){sendJSON(srv,400,"{\"error\":\"bad idx\"}");return;}
    Tank&g=tanks[idx];
    if(srv->hasArg("s"))g.sensorId=srv->arg("s").toInt();
    if(srv->hasArg("v"))g.valveId=srv->arg("v").toInt();
    if(srv->hasArg("p"))g.pumpIdx=srv->arg("p").toInt();
    if(srv->hasArg("lo"))g.lowThresh=srv->arg("lo").toInt();
    if(srv->hasArg("hi"))g.highThresh=srv->arg("hi").toInt();
    if(srv->hasArg("en"))g.enabled=(srv->arg("en")=="1");
    if(srv->hasArg("op")){int v=srv->arg("op").toInt();if(v>=0&&v<=2)g.nextOpPump=v;}
    if(srv->hasArg("ov")){int v=srv->arg("ov").toInt();if(v>=0&&v<=2)g.nextOpValve=v;}
    if(srv->hasArg("n"))sanitizeName(srv->arg("n"), g.name);
    g.faulted=false;g.faultReason=FAULT_NONE;
    saveRulesConfig();
    sendJSON(srv,200,"{\"ok\":true}");
  });

  // API: set pump
  mvs.addEndpoint("/msetpump",[&](){
    WebServer*srv=mvs.getServer();
    if(!srv->hasArg("idx")){sendJSON(srv,400,"{\"error\":\"missing idx\"}");return;}
    int idx=srv->arg("idx").toInt();
    if(idx<0||idx>=MAX_PUMPS){sendJSON(srv,400,"{\"error\":\"bad idx\"}");return;}
    PumpConfig&p=pumps[idx];
    if(srv->hasArg("id"))p.pumpId=srv->arg("id").toInt();
    if(srv->hasArg("gs"))p.groundSensorId=srv->arg("gs").toInt();
    if(srv->hasArg("gl"))p.groundMinLevel=srv->arg("gl").toInt();
    if(srv->hasArg("mv"))p.minValvesForPump=srv->arg("mv").toInt();
    if(srv->hasArg("cb"))p.closeBeforePump=srv->arg("cb").toInt();
    if(srv->hasArg("mr"))p.maxRunMin=srv->arg("mr").toInt();
    if(srv->hasArg("cd"))p.cooldownMin=srv->arg("cd").toInt();
    if(srv->hasArg("en"))p.enabled=(srv->arg("en")=="1");
    if(srv->hasArg("n"))sanitizeName(srv->arg("n"), p.name);
    saveRulesConfig();
    sendJSON(srv,200,"{\"ok\":true}");
  });

  // API: set schedule
  mvs.addEndpoint("/msetsched",[&](){
    WebServer*srv=mvs.getServer();
    if(!srv->hasArg("idx")){sendJSON(srv,400,"{\"error\":\"missing idx\"}");return;}
    int idx=srv->arg("idx").toInt();
    if(idx<0||idx>=MAX_SCHEDULES){sendJSON(srv,400,"{\"error\":\"bad idx\"}");return;}
    PumpSchedule&s=schedules[idx];
    if(srv->hasArg("p"))s.pumpIdx=srv->arg("p").toInt();
    if(srv->hasArg("sh"))s.startHour=srv->arg("sh").toInt();
    if(srv->hasArg("sm"))s.startMin=srv->arg("sm").toInt();
    if(srv->hasArg("eh"))s.endHour=srv->arg("eh").toInt();
    if(srv->hasArg("em"))s.endMin=srv->arg("em").toInt();
    if(srv->hasArg("dw"))s.daysOfWeek=srv->arg("dw").toInt();
    if(srv->hasArg("pr"))s.primingSec=srv->arg("pr").toInt();
    if(srv->hasArg("db"))s.debounceSec=srv->arg("db").toInt();
    if(srv->hasArg("rc"))s.retryCount=srv->arg("rc").toInt();
    if(srv->hasArg("rd"))s.retryDelayMin=srv->arg("rd").toInt();
    if(srv->hasArg("wl"))s.waterMinLevel=srv->arg("wl").toInt();
    if(srv->hasArg("en"))s.enabled=(srv->arg("en")=="1");
    s.state=SCHED_IDLE;s.attempt=0;
    saveRulesConfig();
    sendJSON(srv,200,"{\"ok\":true}");
  });

  // API: reset group fault
  mvs.addEndpoint("/mresetfault",[&](){
    WebServer*srv=mvs.getServer();
    if(srv->hasArg("idx")){
      int idx=srv->arg("idx").toInt();
      if(idx>=0&&idx<MAX_TANKS){tanks[idx].faulted=false;tanks[idx].faultReason=FAULT_NONE;}
    }
    sendJSON(srv,200,"{\"ok\":true}");
  });

  // API: set device friendly name (keyed by device ID, persisted in NVS)
  mvs.addEndpoint("/msetdevname",[&](){
    WebServer*srv=mvs.getServer();
    if(!srv->hasArg("id")||!srv->hasArg("n")){sendJSON(srv,400,"{\"error\":\"missing id or n\"}");return;}
    int id=srv->arg("id").toInt();
    if(id<1||id>50){sendJSON(srv,400,"{\"error\":\"bad id\"}");return;}
    int idx=findDevice(id);
    if(idx<0){sendJSON(srv,404,"{\"error\":\"device not found\"}");return;}
    sanitizeName(srv->arg("n"), devices[idx].name);
    saveDeviceName(id, devices[idx].name);
    sendJSON(srv,200,"{\"ok\":true}");
  });

  // Phase A: discovery — trigger a broadcast sweep or return current pending list
  mvs.addEndpoint("/mdiscover",[&](){
    WebServer*srv=mvs.getServer();
    if(srv->hasArg("action") && srv->arg("action")=="trigger"){
      discoverRequested=true;
      sendJSON(srv,200,"{\"status\":\"discovering\"}");
      return;
    }
    // Return pending list as JSON
    String j="{\"pending\":[";
    for(int i=0;i<pendingCount;i++){
      if(i)j+=",";
      PendingDevice&pd=pending[i];
      char macStr[18];
      snprintf(macStr,sizeof(macStr),"%02X:%02X:%02X:%02X:%02X:%02X",
        pd.mac[0],pd.mac[1],pd.mac[2],pd.mac[3],pd.mac[4],pd.mac[5]);
      j+="{\"mac\":\""+String(macStr)+"\",\"cls\":"+String(pd.cls);
      j+=",\"snsrType\":"+String(pd.snsrType)+",\"snsrCount\":"+String(pd.snsrCount);
      j+=",\"flags\":"+String(pd.capFlags)+"}";
    }
    j+="],\"count\":"+String(pendingCount);
    j+=",\"discovering\":"+String(discoverRequested?"true":"false")+"}";
    sendJSON(srv,200,j);
  });

  // WiFi STA — non-blocking: check serial during connect attempt
  Serial.println("Connecting to WiFi (serial commands work during wait)...");
  if(mvs.hasSavedWiFi()) {
    WiFi.begin();
    unsigned long wifiStart=millis();
    bool wifiOk=false;
    while(millis()-wifiStart < 10000) {
      if(WiFi.status()==WL_CONNECTED){wifiOk=true;break;}
      // Process serial commands while waiting
      while(Serial.available()){
        char c=Serial.read();
        if(c=='\n'||c=='\r'){if(inputBuf.length()>0){processSerial(inputBuf);inputBuf="";}}
        else inputBuf+=c;
      }
      delay(100);
    }
    if(wifiOk) {
      Serial.println("WiFi: "+WiFi.localIP().toString());
      if(MDNS.begin("senseflow-master")){MDNS.addService("http","tcp",mvs.getPort());Serial.println("mDNS: senseflow-master.local");}
      initNTP();
    } else {
      Serial.println("AP only — WiFi failed");
    }
  } else {
    Serial.println("AP only — no saved WiFi");
  }

  mvsota.begin(DEVICE_NAME,FIRMWARE_VERSION,FIRMWARE_CODE);

  Serial.println("\n========================================");
  Serial.printf("  SenseFlow Master v%s\n", FIRMWARE_VERSION);
  Serial.printf("  Mode: %s\n", modeName(systemMode));
  Serial.println("  Type 'help' for commands");
  Serial.println("========================================\n");

  scanBus();
}

// ══════════════════════════════════════════════════════════════
//  LOOP
// ══════════════════════════════════════════════════════════════
void loop() {
  mvs.handle();
  if(!mvsota.isUpdating()) mvsota.handle();

  if(scanRequested){scanRequested=false;scanBus();}
  if(discoverRequested){discoverRequested=false;discoverDevices();}

  runPoll();
  evaluateRules();
  evaluateSchedules();

  if(WiFi.status()==WL_CONNECTED && !ntpSynced) checkNTP();

  while(Serial.available()){
    char c=Serial.read();
    if(c=='\n'||c=='\r'){if(inputBuf.length()>0){processSerial(inputBuf);inputBuf="";}}
    else inputBuf+=c;
  }
}
