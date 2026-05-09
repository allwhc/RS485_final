#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Firebase_ESP_Client.h>
#include <EEPROM.h>
#include <time.h>

// Provide the token generation process info.
#include "addons/TokenHelper.h"
// Provide the RTDB payload printing info and other helper functions.
#include "addons/RTDBHelper.h"

// Firebase configuration
#define DATABASE_URL "https://water-tank-54cf6-default-rtdb.firebaseio.com/"
#define DATABASE_SECRET "N2AAeZUJrAd4TapgVQt6XpjyK3qYuz1IPZmMTlDo"

// Hardware pins
#define LED_PIN 2

// EEPROM configuration
#define EEPROM_SIZE 512
#define MAGIC_BYTE1 0xAB
#define MAGIC_BYTE2 0xCD
#define WIFI_CONFIGURED_FLAG 0x01

// EEPROM offsets
#define OFFSET_MAGIC1 0
#define OFFSET_MAGIC2 1
#define OFFSET_WIFI_CONFIGURED 2
#define OFFSET_WIFI_SSID 3           // 32 bytes
#define OFFSET_WIFI_PASSWORD 35      // 64 bytes

// Captive Portal Configuration
#define AP_SSID_PREFIX "TankMonitor_"
#define CAPTIVE_PORTAL_TIMEOUT 300000  // 5 minutes

// Firmware version
#define FIRMWARE_VERSION "3.0.0"

// Timing intervals (SIMPLIFIED - No ownership checking needed!)
#define DATA_SEND_INTERVAL 5000       // 5 seconds
#define CONTROL_CHECK_INTERVAL 2000   // 2 seconds

// Firebase objects
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// Web Server and DNS for captive portal
WebServer server(80);
DNSServer dnsServer;

// Global variables (SIMPLIFIED - No ownership tracking!)
String deviceCode = "";
String realMAC = "";
String wifiSSID = "";
String wifiPassword = "";
bool isWiFiConfigured = false;
bool isCaptivePortalActive = false;
bool internetAvailable = false;
bool isDeviceRegistered = false;

unsigned long lastDataSend = 0;
unsigned long lastControlCheck = 0;
unsigned long captivePortalStartTime = 0;

// Function declarations
void generateDeviceIdentifiers();
void checkStoredWiFiCredentials();
bool connectToWiFi();
bool checkInternetConnectivity();
void startCaptivePortal();
void setupWebServerRoutes();
void handleCaptivePortalRequest();
String generateCaptivePortalHTML();
void handleWiFiScan();
void handleWiFiConfiguration();
void handleDeviceInfo();
void saveWiFiCredentials(String ssid, String password);
void clearEEPROM();
void writeStringToEEPROM(int offset, String data, int maxLength);
String readStringFromEEPROM(int offset, int maxLength);
void initializeFirebase();
void checkDeviceRegistration();
void handleSerialCommand(String command);
void handleAdminCommand();
void blinkLEDTest(int count);
void handleTestSensor();
void sendTestData(float waterLevel, time_t timestamp, String dateTime);
void sendSensorData();
void checkControlCommands();
void showStatus();
void showHelp();
void handleReset();
void handleResetWiFi();
void blinkLED(int interval);

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n=== ESP32 Tank Monitor Starting ===");
  Serial.println("Firmware Version: " + String(FIRMWARE_VERSION));
  Serial.println("🔄 SUBSCRIPTION MODEL - Simplified Architecture");
  
  // Initialize LED pin
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  
  // Initialize EEPROM
  EEPROM.begin(EEPROM_SIZE);
  
  // Generate device identifiers
  generateDeviceIdentifiers();
  
  // Check stored WiFi credentials
  checkStoredWiFiCredentials();
  
  // Check if WiFi is configured
  if (isWiFiConfigured && wifiSSID.length() > 0) {
    // Try to connect to stored WiFi
    if (connectToWiFi()) {
      // WiFi connected, check internet
      if (checkInternetConnectivity()) {
        Serial.println("✅ Internet available");
        internetAvailable = true;
        initializeFirebase();
        checkDeviceRegistration();
        
        // Solid LED for normal operation
        digitalWrite(LED_PIN, HIGH);
      } else {
        Serial.println("❌ No internet connectivity");
        Serial.println("Starting captive portal for WiFi reconfiguration...");
        startCaptivePortal();
      }
    } else {
      Serial.println("❌ WiFi connection failed");
      Serial.println("Starting captive portal for WiFi reconfiguration...");
      startCaptivePortal();
    }
  } else {
    Serial.println("📡 No WiFi credentials configured");
    Serial.println("Starting captive portal for initial WiFi setup...");
    startCaptivePortal();
  }
  
  Serial.println("=== Setup Complete ===");
  Serial.println("🎯 Device sends to: /devices/" + deviceCode);
  Serial.println("🎮 Device controls: /devices/" + deviceCode + "/controls");
  Serial.println("📡 Send 'ADMIN' for device information");
  Serial.println("📚 Send 'HELP' for available commands");
  Serial.println("");
}

void loop() {

   // Handle serial commands
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    handleSerialCommand(command);
  }
  
  
  // Handle captive portal if active
  if (isCaptivePortalActive) {
    dnsServer.processNextRequest();
    server.handleClient();
    
    // Check captive portal timeout
    if (millis() - captivePortalStartTime > CAPTIVE_PORTAL_TIMEOUT) {
      Serial.println("Captive portal timeout. Restarting...");
      ESP.restart();
    }
    
    // Blink LED to indicate captive portal mode
    static unsigned long lastBlink = 0;
    if (millis() - lastBlink > 1000) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      lastBlink = millis();
    }
    
    return;
  }
  
 
  // 🎯 SIMPLIFIED LOGIC: Just send data if internet available
  if (internetAvailable && isDeviceRegistered) {
    // Send sensor data to shared device path
    if (millis() - lastDataSend > DATA_SEND_INTERVAL) {
      sendSensorData();
      lastDataSend = millis();
    }
    
    // Check for control commands from shared control path
    if (millis() - lastControlCheck > CONTROL_CHECK_INTERVAL) {
      checkControlCommands();
      lastControlCheck = millis();
    }
  } else if (internetAvailable && !isDeviceRegistered) {
    // Blink LED to indicate device not registered
    blinkLED(2000); // 2 second intervals
  }
  
  delay(100);
}

void generateDeviceIdentifiers() {
  // Initialize WiFi to get proper MAC address
  WiFi.mode(WIFI_STA);
  delay(100);
  
  realMAC = WiFi.macAddress();
  realMAC.replace(":", "");
  realMAC.toUpperCase();
  deviceCode = "TM_" + realMAC;
  
  Serial.println("Device Code: " + deviceCode);
  Serial.println("MAC Address: " + WiFi.macAddress());
  Serial.println("Real MAC: " + realMAC);
}

void checkStoredWiFiCredentials() {
  // Check magic bytes
  if (EEPROM.read(OFFSET_MAGIC1) != MAGIC_BYTE1 || 
      EEPROM.read(OFFSET_MAGIC2) != MAGIC_BYTE2) {
    Serial.println("EEPROM not initialized. Setting up for first use...");
    clearEEPROM();
    return;
  }
  
  // Check WiFi configuration flag
  isWiFiConfigured = (EEPROM.read(OFFSET_WIFI_CONFIGURED) == WIFI_CONFIGURED_FLAG);
  
  if (isWiFiConfigured) {
    wifiSSID = readStringFromEEPROM(OFFSET_WIFI_SSID, 32);
    wifiPassword = readStringFromEEPROM(OFFSET_WIFI_PASSWORD, 64);
    Serial.println("Stored WiFi found: " + wifiSSID);
  } else {
    Serial.println("No WiFi configured. Will start captive portal.");
    wifiSSID = "";
    wifiPassword = "";
  }
}

bool connectToWiFi() {
  if (wifiSSID.length() == 0) {
    Serial.println("No WiFi SSID available");
    return false;
  }
  
  Serial.println("Connecting to WiFi: " + wifiSSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(wifiSSID.c_str(), wifiPassword.c_str());
  
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println();
    Serial.println("✅ WiFi connected!");
    Serial.println("IP address: " + WiFi.localIP().toString());
    Serial.println("RSSI: " + String(WiFi.RSSI()) + " dBm");
    
    // Blink LED to indicate WiFi connected
    for (int i = 0; i < 3; i++) {
      digitalWrite(LED_PIN, HIGH);
      delay(200);
      digitalWrite(LED_PIN, LOW);
      delay(200);
    }
    
    return true;
  } else {
    Serial.println();
    Serial.println("❌ WiFi connection failed!");
    return false;
  }
}

bool checkInternetConnectivity() {
  if (WiFi.status() != WL_CONNECTED) return false;
  
  Serial.println("Checking internet connectivity...");
  WiFiClient client;
  if (client.connect("8.8.8.8", 53)) {
    client.stop();
    Serial.println("✅ Internet connectivity confirmed");
    return true;
  }
  
  Serial.println("❌ No internet connectivity");
  return false;
}

void startCaptivePortal() {
  isCaptivePortalActive = true;
  captivePortalStartTime = millis();
  
  // Create unique AP name using MAC address
  String apName = String(AP_SSID_PREFIX) + realMAC.substring(6);
  
  Serial.println("Starting captive portal...");
  Serial.println("AP Name: " + apName);
  Serial.println("No password required (open network)");
  
  // Start open access point (no password)
  WiFi.mode(WIFI_AP);
  WiFi.softAP(apName.c_str());
  
  delay(1000);
  
  IPAddress apIP = WiFi.softAPIP();
  Serial.println("AP IP address: " + apIP.toString());
  
  // Start DNS server for captive portal
  dnsServer.start(53, "*", apIP);
  
  // Setup web server routes
  setupWebServerRoutes();
  server.begin();
  
  Serial.println("🌐 Captive portal started");
  Serial.println("Connect to WiFi: " + apName);
  Serial.println("Open any website to configure WiFi");
}

void setupWebServerRoutes() {
  // Captive portal detection
  server.on("/generate_204", handleCaptivePortalRequest);
  server.on("/gen_204", handleCaptivePortalRequest);
  server.on("/library/test/success.html", handleCaptivePortalRequest);
  server.on("/hotspot-detect.html", handleCaptivePortalRequest);
  server.on("/connectivity-check.html", handleCaptivePortalRequest);
  server.on("/check_network_status.txt", handleCaptivePortalRequest);
  server.on("/ncsi.txt", handleCaptivePortalRequest);
  
  // Main setup page
  server.on("/", handleCaptivePortalRequest);
  server.on("/setup", handleCaptivePortalRequest);
  
  // WiFi scan endpoint
  server.on("/scan", handleWiFiScan);
  
  // WiFi configuration endpoint
  server.on("/configure", HTTP_POST, handleWiFiConfiguration);
  
  // Device info endpoint
  server.on("/info", handleDeviceInfo);
  
  // 404 handler - redirect to captive portal
  server.onNotFound(handleCaptivePortalRequest);
}

void handleCaptivePortalRequest() {
  String html = generateCaptivePortalHTML();
  server.send(200, "text/html", html);
}

String generateCaptivePortalHTML() {
  String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'>";
  html += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
  html += "<title>Tank Monitor WiFi Setup</title>";
  html += "<style>";
  html += "* { margin: 0; padding: 0; box-sizing: border-box; }";
  html += "body { font-family: Arial, sans-serif; background: linear-gradient(135deg, #667eea 0%, #764ba2 100%); min-height: 100vh; display: flex; align-items: center; justify-content: center; padding: 20px; }";
  html += ".container { background: white; border-radius: 20px; box-shadow: 0 15px 35px rgba(0, 0, 0, 0.2); overflow: hidden; width: 100%; max-width: 500px; }";
  html += ".header { background: linear-gradient(135deg, #667eea 0%, #764ba2 100%); color: white; padding: 30px; text-align: center; }";
  html += ".header h1 { font-size: 1.8em; margin-bottom: 10px; }";
  html += ".header p { opacity: 0.9; }";
  html += ".content { padding: 30px; }";
  html += ".device-info { background: #f8f9fa; padding: 15px; border-radius: 10px; margin-bottom: 25px; text-align: center; }";
  html += ".device-info h3 { color: #495057; margin-bottom: 10px; }";
  html += ".device-info p { font-family: monospace; color: #6c757d; margin: 5px 0; }";
  html += ".subscription-info { background: #e7f3ff; padding: 15px; border-radius: 10px; margin-bottom: 25px; border-left: 4px solid #007bff; }";
  html += ".subscription-info h4 { color: #0056b3; margin-bottom: 8px; }";
  html += ".subscription-info p { color: #004085; font-size: 0.9em; line-height: 1.4; }";
  html += ".form-group { margin-bottom: 20px; }";
  html += ".form-group label { display: block; margin-bottom: 8px; color: #495057; font-weight: 500; }";
  html += ".form-input { width: 100%; padding: 12px 15px; border: 2px solid #e9ecef; border-radius: 8px; font-size: 1em; }";
  html += ".form-input:focus { outline: none; border-color: #667eea; box-shadow: 0 0 0 3px rgba(102, 126, 234, 0.1); }";
  html += ".wifi-networks { max-height: 200px; overflow-y: auto; border: 2px solid #e9ecef; border-radius: 8px; margin-bottom: 15px; }";
  html += ".wifi-item { padding: 12px 15px; border-bottom: 1px solid #e9ecef; cursor: pointer; display: flex; justify-content: space-between; align-items: center; }";
  html += ".wifi-item:hover { background: #f8f9fa; }";
  html += ".wifi-item:last-child { border-bottom: none; }";
  html += ".wifi-name { font-weight: 500; color: #495057; }";
  html += ".wifi-signal { font-size: 0.9em; color: #6c757d; }";
  html += ".wifi-secure { font-size: 0.8em; color: #dc3545; }";
  html += ".setup-button { width: 100%; padding: 12px; border: none; border-radius: 8px; background: linear-gradient(135deg, #667eea 0%, #764ba2 100%); color: white; font-size: 1em; font-weight: 500; cursor: pointer; margin-bottom: 10px; }";
  html += ".setup-button:hover { transform: translateY(-2px); }";
  html += ".setup-button:disabled { opacity: 0.6; cursor: not-allowed; }";
  html += ".scan-button { background: linear-gradient(135deg, #28a745 0%, #20c997 100%); }";
  html += ".status { padding: 10px; border-radius: 5px; margin-top: 15px; text-align: center; display: none; }";
  html += ".success { background: #d4edda; color: #155724; border: 1px solid #c3e6cb; }";
  html += ".error { background: #f8d7da; color: #721c24; border: 1px solid #f5c6cb; }";
  html += ".info { background: #d1ecf1; color: #0c5460; border: 1px solid #bee5eb; }";
  html += ".loading { display: none; text-align: center; margin: 10px 0; }";
  html += ".loading::after { content: ''; width: 20px; height: 20px; border: 2px solid #f3f3f3; border-top: 2px solid #667eea; border-radius: 50%; display: inline-block; animation: spin 1s linear infinite; }";
  html += "@keyframes spin { 0% { transform: rotate(0deg); } 100% { transform: rotate(360deg); } }";
  html += "</style></head><body>";
  html += "<div class='container'>";
  html += "<div class='header'><h1>🚰 Tank Monitor</h1><p>WiFi Network Setup</p></div>";
  html += "<div class='content'>";
  html += "<div class='device-info'>";
  html += "<h3>📱 Device Information</h3>";
  html += "<p><strong>Device:</strong> " + deviceCode + "</p>";
  html += "<p><strong>MAC:</strong> " + WiFi.macAddress() + "</p>";
  html += "<p><strong>Firmware:</strong> " + String(FIRMWARE_VERSION) + " (Subscription Model)</p>";
  html += "<p><strong>Status:</strong> Waiting for WiFi</p>";
  html += "</div>";
  
  // Subscription model info
  html += "<div class='subscription-info'>";
  html += "<h4>🔄 New Subscription Model</h4>";
  html += "<p>This device uses a <strong>subscription system</strong>. Once connected, multiple users can subscribe to this device using the device code above. All subscribers can monitor and control the device together!</p>";
  html += "</div>";
  
  // WiFi scan button
  html += "<button type='button' class='setup-button scan-button' onclick='scanWiFi()'>🔍 Scan for WiFi Networks</button>";
  html += "<div class='loading' id='scanLoading'></div>";
  
  // WiFi networks list
  html += "<div class='wifi-networks' id='wifiNetworks' style='display: none;'></div>";
  
  // WiFi configuration form
  html += "<form method='POST' action='/configure' id='wifiForm'>";
  html += "<div class='form-group'>";
  html += "<label for='ssid'>WiFi Network Name (SSID)</label>";
  html += "<input type='text' id='ssid' name='ssid' class='form-input' required>";
  html += "</div>";
  html += "<div class='form-group'>";
  html += "<label for='password'>WiFi Password</label>";
  html += "<input type='password' id='password' name='password' class='form-input' placeholder='Leave empty for open networks'>";
  html += "</div>";
  html += "<button type='submit' class='setup-button'>🌐 Connect to WiFi</button>";
  html += "</form>";
  html += "<div id='status' class='status'></div>";
  html += "</div></div>";
  
  // JavaScript for functionality
  html += "<script>";
  html += "function scanWiFi() {";
  html += "  document.getElementById('scanLoading').style.display = 'block';";
  html += "  fetch('/scan').then(response => response.json()).then(data => {";
  html += "    document.getElementById('scanLoading').style.display = 'none';";
  html += "    showWiFiNetworks(data.networks);";
  html += "  }).catch(error => {";
  html += "    document.getElementById('scanLoading').style.display = 'none';";
  html += "    console.error('Scan failed:', error);";
  html += "  });";
  html += "}";
  html += "function showWiFiNetworks(networks) {";
  html += "  const container = document.getElementById('wifiNetworks');";
  html += "  container.innerHTML = '';";
  html += "  networks.forEach(network => {";
  html += "    const item = document.createElement('div');";
  html += "    item.className = 'wifi-item';";
  html += "    item.onclick = () => selectNetwork(network.ssid);";
  html += "    item.innerHTML = `";
  html += "      <div>";
  html += "        <div class='wifi-name'>${network.ssid}</div>";
  html += "        ${network.secure ? '<div class=\\'wifi-secure\\'>🔒 Secured</div>' : '<div class=\\'wifi-secure\\'>🔓 Open</div>'}";
  html += "      </div>";
  html += "      <div class='wifi-signal'>${network.rssi} dBm</div>`;";
  html += "  });";
  html += "  container.style.display = 'block';";
  html += "}";
  html += "function selectNetwork(ssid) {";
  html += "  document.getElementById('ssid').value = ssid;";
  html += "}";
  html += "document.getElementById('wifiForm').onsubmit = function() {";
  html += "  document.querySelector('button[type=submit]').textContent = '🔄 Connecting...';";
  html += "  document.querySelector('button[type=submit]').disabled = true;";
  html += "  var status = document.getElementById('status');";
  html += "  status.textContent = 'Connecting to WiFi network...';";
  html += "  status.className = 'status info';";
  html += "  status.style.display = 'block';";
  html += "};";
  html += "</script></body></html>";
  return html;
}

void handleWiFiScan() {
  Serial.println("Scanning for WiFi networks...");
  
  int networkCount = WiFi.scanNetworks();
  String json = "{\"networks\":[";
  
  for (int i = 0; i < networkCount; i++) {
    if (i > 0) json += ",";
    json += "{";
    json += "\"ssid\":\"" + WiFi.SSID(i) + "\",";
    json += "\"rssi\":" + String(WiFi.RSSI(i)) + ",";
    json += "\"secure\":" + String(WiFi.encryptionType(i) != WIFI_AUTH_OPEN ? "true" : "false");
    json += "}";
  }
  
  json += "]}";
  
  server.send(200, "application/json", json);
  Serial.println("WiFi scan completed. Found " + String(networkCount) + " networks");
}

void handleWiFiConfiguration() {
  String ssid = server.arg("ssid");
  String password = server.arg("password");
  
  Serial.println("Received WiFi configuration:");
  Serial.println("SSID: " + ssid);
  Serial.println("Password: [" + String(password.length()) + " characters]");
  
  if (ssid.length() > 0 && ssid.length() <= 32) {
    saveWiFiCredentials(ssid, password);
    server.send(200, "text/plain", "success");
    Serial.println("WiFi credentials saved. Restarting...");
    delay(2000);
    ESP.restart();
  } else {
    server.send(400, "text/plain", "Invalid SSID length");
  }
}

void handleDeviceInfo() {
  String json = "{";
  json += "\"deviceCode\":\"" + deviceCode + "\",";
  json += "\"mac\":\"" + WiFi.macAddress() + "\",";
  json += "\"firmware\":\"" + String(FIRMWARE_VERSION) + "\",";
  json += "\"model\":\"subscription\",";
  json += "\"uptime\":" + String(millis() / 1000) + ",";
  json += "\"freeHeap\":" + String(ESP.getFreeHeap());
  json += "}";
  
  server.send(200, "application/json", json);
}

void saveWiFiCredentials(String ssid, String password) {
  writeStringToEEPROM(OFFSET_WIFI_SSID, ssid, 32);
  writeStringToEEPROM(OFFSET_WIFI_PASSWORD, password, 64);
  EEPROM.write(OFFSET_WIFI_CONFIGURED, WIFI_CONFIGURED_FLAG);
  EEPROM.commit();
  
  wifiSSID = ssid;
  wifiPassword = password;
  isWiFiConfigured = true;
  
  Serial.println("WiFi credentials saved to EEPROM");
}

void clearEEPROM() {
  for (int i = 0; i < EEPROM_SIZE; i++) {
    EEPROM.write(i, 0);
  }
  
  EEPROM.write(OFFSET_MAGIC1, MAGIC_BYTE1);
  EEPROM.write(OFFSET_MAGIC2, MAGIC_BYTE2);
  EEPROM.commit();
  
  isWiFiConfigured = false;
  wifiSSID = "";
  wifiPassword = "";
  
  Serial.println("EEPROM cleared. Device will start captive portal.");
}

void writeStringToEEPROM(int offset, String data, int maxLength) {
  for (int i = 0; i < maxLength; i++) {
    if (i < data.length()) {
      EEPROM.write(offset + i, data[i]);
    } else {
      EEPROM.write(offset + i, 0);
    }
  }
}

String readStringFromEEPROM(int offset, int maxLength) {
  String result = "";
  for (int i = 0; i < maxLength; i++) {
    byte c = EEPROM.read(offset + i);
    if (c == 0) break;
    result += (char)c;
  }
  return result;
}

void initializeFirebase() {
  if (WiFi.status() != WL_CONNECTED || !internetAvailable) return;
  
  // Configure time for Indian Standard Time (UTC+5:30)
  configTime(19800, 0, "pool.ntp.org");
  
  // Configure Firebase
  config.database_url = DATABASE_URL;
  config.signer.tokens.legacy_token = DATABASE_SECRET;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);
  
  Serial.println("✅ Firebase initialized");
}

void checkDeviceRegistration() {
  if (WiFi.status() != WL_CONNECTED || !internetAvailable) return;
  
  // Check if device exists in catalog
  String devicePath = "/deviceCatalog/" + deviceCode;
  if (Firebase.RTDB.get(&fbdo, devicePath.c_str())) {
    if (fbdo.dataTypeEnum() != fb_esp_rtdb_data_type_null) {
      isDeviceRegistered = true;
      Serial.println("✅ Device found in catalog - ready for subscriptions");
      Serial.println("🎯 Data path: /devices/" + deviceCode);
      Serial.println("🎮 Control path: /devices/" + deviceCode + "/controls");
      
      // Solid LED to indicate device is ready
      digitalWrite(LED_PIN, HIGH);
    } else {
      Serial.println("⚠️ Device not registered in catalog");
      Serial.println("🔧 Register device through admin panel first");
      // Slow blink to indicate not registered
      blinkLED(2000); // 2 second intervals
    }
  } else {
    Serial.println("❌ Error checking device registration: " + fbdo.errorReason());
  }
}

void handleSerialCommand(String command) {
  command.toUpperCase();
  command.trim();
  
  if (command == "ADMIN") {
    handleAdminCommand();
  }
  else if (command.startsWith("BLINK_LED ")) {
    String countStr = command.substring(10);
    int count = countStr.toInt();
    if (count > 0 && count <= 10) {
      blinkLEDTest(count);
    }
  }
  else if (command == "BLINK_LED") {
    blinkLEDTest(3);
  }
  else if (command == "TEST_SENSOR") {
    handleTestSensor();
  }
  else if (command == "STATUS") {
    showStatus();
  }
  else if (command == "HELP") {
    showHelp();
  }
  else if (command == "RESET") {
    handleReset();
  }
  else if (command == "RESET_WIFI") {
    handleResetWiFi();
  }
  else if (command != "") {
    Serial.println("Unknown command: " + command);
    Serial.println("Type HELP for available commands");
  }
}

void handleAdminCommand() {

  /*
  // First show the traditional readable format for serial monitor
  Serial.println("\n=== ADMIN DEVICE INFO ===");
  Serial.println("🎯 SUBSCRIPTION MODEL DEVICE");
  Serial.println("Device Code: " + deviceCode);
  Serial.println("MAC Address: " + WiFi.macAddress());
  Serial.println("Real MAC: " + realMAC);
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("IP Address: " + WiFi.localIP().toString());
    Serial.println("WiFi SSID: " + wifiSSID);
    Serial.println("RSSI: " + String(WiFi.RSSI()) + " dBm");
  } else if (isCaptivePortalActive) {
    Serial.println("IP Address: " + WiFi.softAPIP().toString() + " (AP Mode)");
    Serial.println("WiFi Status: Captive Portal Active");
  } else {
    Serial.println("WiFi Status: Disconnected");
  }
  
  Serial.println("Firmware: " + String(FIRMWARE_VERSION));
  Serial.println("Internet Available: " + String(internetAvailable ? "YES" : "NO"));
  Serial.println("Registered: " + String(isDeviceRegistered ? "YES" : "NO"));
  Serial.println("Model: SUBSCRIPTION");
  Serial.println("Data Path: /devices/" + deviceCode + "/data");
  Serial.println("Control Path: /devices/" + deviceCode + "/controls");
  Serial.println("Subscriber Path: /devices/" + deviceCode + "/subscribers");
  Serial.println("Uptime: " + String(millis()/1000) + " seconds");
  Serial.println("Free Heap: " + String(ESP.getFreeHeap()) + " bytes");
  */
  // Get current time if available
  String currentTime = "--";
  time_t now;
  time(&now);
  if (now > 1000000) { // Check if time is synced
    struct tm timeinfo;
    localtime_r(&now, &timeinfo);
    char dateTime[64];
    strftime(dateTime, sizeof(dateTime), "%Y-%m-%d %H:%M:%S IST", &timeinfo);
    currentTime = String(dateTime);
    //Serial.println("Current Time: " + currentTime);
  }
  
  Serial.println("========================");
  
  // Now send compact admin data for web parsing
  // Format: ADMIN_DATA:field1|field2|field3|...
  String adminData = "ADMIN_DATA:";
  adminData += deviceCode + "|";                                    // 0: Device Code
  adminData += WiFi.macAddress() + "|";                            // 1: MAC Address
  adminData += realMAC + "|";                                      // 2: Real MAC
  
  // IP Address handling
  if (WiFi.status() == WL_CONNECTED) {
    adminData += WiFi.localIP().toString() + "|";                  // 3: IP Address
    adminData += wifiSSID + "|";                                   // 4: WiFi SSID
    adminData += String(WiFi.RSSI()) + "|";                       // 5: RSSI
    adminData += "Connected|";                                     // 6: WiFi Status
  } else if (isCaptivePortalActive) {
    adminData += WiFi.softAPIP().toString() + "|";                 // 3: IP Address (AP)
    adminData += "Captive Portal|";                               // 4: WiFi SSID
    adminData += "0|";                                            // 5: RSSI
    adminData += "Captive Portal Active|";                       // 6: WiFi Status
  } else {
    adminData += "--|";                                           // 3: IP Address
    adminData += "--|";                                           // 4: WiFi SSID
    adminData += "0|";                                            // 5: RSSI
    adminData += "Disconnected|";                                 // 6: WiFi Status
  }
  
  adminData += String(FIRMWARE_VERSION) + "|";                     // 7: Firmware
  adminData += String(internetAvailable ? "YES" : "NO") + "|";    // 8: Internet
  adminData += String(isDeviceRegistered ? "YES" : "NO") + "|";   // 9: Registered
  adminData += "SUBSCRIPTION|";                                    // 10: Device Model (replaces User Assigned)
  adminData += "/devices/" + deviceCode + "|";                    // 11: Device Base Path (replaces User UID)
  adminData += String(millis()/1000) + "|";                       // 12: Uptime
  adminData += String(ESP.getFreeHeap()) + "|";                   // 13: Free Heap
  adminData += currentTime;                                        // 14: Current Time
  
  // Send the formatted admin data
  Serial.println(adminData);
}

void blinkLEDTest(int count) {
  Serial.println("Blinking LED " + String(count) + " times...");
  
  bool currentState = digitalRead(LED_PIN);
  
  for (int i = 0; i < count; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(200);
    digitalWrite(LED_PIN, LOW);
    delay(200);
  }
  
  digitalWrite(LED_PIN, currentState);
  Serial.println("LED test completed");
}

void handleTestSensor() {
  Serial.println("Generating test sensor data...");
  
  float testWaterLevel = random(0, 10100) / 100.0;
  
  time_t now;
  time(&now);
  struct tm timeinfo;
  localtime_r(&now, &timeinfo);
  char dateTime[64];
  strftime(dateTime, sizeof(dateTime), "%Y-%m-%d %H:%M:%S", &timeinfo);
  
  Serial.println("Test Data:");
  Serial.println("  Water Level: " + String(testWaterLevel, 1) + "%");
  Serial.println("  Timestamp: " + String(now));
  Serial.println("  DateTime: " + String(dateTime));
  
  if (internetAvailable && isDeviceRegistered) {
    sendTestData(testWaterLevel, now, dateTime);
  } else {
    Serial.println("Device not ready - data not sent to Firebase");
  }
}

void sendTestData(float waterLevel, time_t timestamp, String dateTime) {
  if (WiFi.status() != WL_CONNECTED || !internetAvailable || !isDeviceRegistered) return;
  
  FirebaseJson testData;
  testData.set("waterLevel", waterLevel);
  testData.set("timestamp", (int)timestamp);
  testData.set("dateTime", dateTime);
  testData.set("deviceId", deviceCode);
  testData.set("testData", true);
  
  // 🎯 SUBSCRIPTION MODEL: Send to shared device path
  String dataPath = "/devices/" + deviceCode + "/data";
  
  if (Firebase.RTDB.setJSON(&fbdo, dataPath.c_str(), &testData)) {
    Serial.println("✅ Test data sent to subscription model");
    Serial.println("📍 Path: " + dataPath);
  } else {
    Serial.println("❌ Failed to send test data: " + fbdo.errorReason());
  }
}

// 🎯 SIMPLIFIED sendSensorData - No ownership checking!
void sendSensorData() {
  if (WiFi.status() != WL_CONNECTED || !internetAvailable || !isDeviceRegistered) return;
  
  // Generate random water level data
  float waterLevel = random(0, 10100) / 100.0;
  
  time_t now;
  time(&now);
  struct tm timeinfo;
  localtime_r(&now, &timeinfo);
  char dateTime[64];
  strftime(dateTime, sizeof(dateTime), "%Y-%m-%d %H:%M:%S", &timeinfo);
  
  FirebaseJson sensorData;
  sensorData.set("waterLevel", waterLevel);
  sensorData.set("timestamp", (int)now);
  sensorData.set("dateTime", String(dateTime));
  sensorData.set("deviceId", deviceCode);
  
  // 🎯 SUBSCRIPTION MODEL: Always send to shared device path
  String dataPath = "/devices/" + deviceCode + "/data";
  
  if (Firebase.RTDB.setJSON(&fbdo, dataPath.c_str(), &sensorData)) {
    Serial.println("✅ Data sent to subscribers - Water: " + String(waterLevel, 1) + "%");
  } else {
    Serial.println("❌ Data send failed: " + fbdo.errorReason());
  }
}

// 🎯 SIMPLIFIED checkControlCommands - No ownership checking!
void checkControlCommands() {
  if (WiFi.status() != WL_CONNECTED || !internetAvailable || !isDeviceRegistered) return;
  
  // 🎯 SUBSCRIPTION MODEL: Check shared control path
  String ledControlPath = "/devices/" + deviceCode + "/controls/ledControl";
  
  if (Firebase.RTDB.getBool(&fbdo, ledControlPath.c_str())) {
    bool ledCommand = fbdo.boolData();
    
    // Apply LED control (if not in captive portal mode)
    if (!isCaptivePortalActive) {
      digitalWrite(LED_PIN, ledCommand ? HIGH : LOW);
    }
    
    // Update LED status for all subscribers
    String ledStatusPath = "/devices/" + deviceCode + "/controls/ledStatus";
    Firebase.RTDB.setBool(&fbdo, ledStatusPath.c_str(), ledCommand);
    
    Serial.println("🎮 LED " + String(ledCommand ? "ON" : "OFF") + " (from subscriber)");
  }
}

void showStatus() {
  Serial.println("\n=== DEVICE STATUS ===");
  Serial.println("🎯 Model: SUBSCRIPTION ARCHITECTURE");
  Serial.println("Device Code: " + deviceCode);
  Serial.println("WiFi Configured: " + String(isWiFiConfigured ? "YES" : "NO"));
  Serial.println("WiFi SSID: " + wifiSSID);
  Serial.println("WiFi Status: " + String(WiFi.status() == WL_CONNECTED ? "Connected" : "Disconnected"));
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("IP Address: " + WiFi.localIP().toString());
    Serial.println("RSSI: " + String(WiFi.RSSI()) + " dBm");
  } else if (isCaptivePortalActive) {
    Serial.println("AP IP Address: " + WiFi.softAPIP().toString());
    Serial.println("Captive Portal: Active");
  }
  
  Serial.println("Internet Available: " + String(internetAvailable ? "YES" : "NO"));
  Serial.println("Device Registered: " + String(isDeviceRegistered ? "YES" : "NO"));
  Serial.println("Firmware: " + String(FIRMWARE_VERSION));
  Serial.println("Uptime: " + String(millis()/1000) + "s");
  Serial.println("===================");
}

void showHelp() {
  Serial.println("\n=== AVAILABLE COMMANDS ===");
  Serial.println("🎯 SUBSCRIPTION MODEL DEVICE");
  Serial.println("");
  Serial.println("ADMIN          - Show device information");
  Serial.println("BLINK_LED [n]  - Blink LED n times (default: 3)");
  Serial.println("TEST_SENSOR    - Generate test sensor data");
  Serial.println("STATUS         - Show device status");
  Serial.println("RESET          - Restart device");
  Serial.println("RESET_WIFI     - Clear WiFi credentials & restart");
  Serial.println("HELP           - Show this help");
  Serial.println("");
  Serial.println("Examples:");
  Serial.println("  BLINK_LED 5");
  Serial.println("  RESET_WIFI");
  Serial.println("");
  Serial.println("🎯 Subscription Model Features:");
  Serial.println("• Device sends data to: /devices/" + deviceCode + "/data");
  Serial.println("• Device checks controls: /devices/" + deviceCode + "/controls");
  Serial.println("• No ownership tracking needed");
  Serial.println("• Multiple users can subscribe simultaneously");
  Serial.println("• Simplified, robust architecture");
  Serial.println("");
  Serial.println("WiFi Setup:");
  Serial.println("Connect to: TankMonitor_[MAC] (open network)");
  Serial.println("Configure WiFi through web interface");
  Serial.println("=========================");
}

void handleReset() {
  Serial.println("Restarting device in 3 seconds...");
  delay(3000);
  ESP.restart();
}

void handleResetWiFi() {
  Serial.println("Clearing WiFi credentials and restarting...");
  Serial.println("Device will start captive portal on next boot.");
  
  EEPROM.write(OFFSET_WIFI_CONFIGURED, 0);
  writeStringToEEPROM(OFFSET_WIFI_SSID, "", 32);
  writeStringToEEPROM(OFFSET_WIFI_PASSWORD, "", 64);
  EEPROM.commit();
  
  delay(2000);
  ESP.restart();
}

void blinkLED(int interval) {
  static unsigned long lastBlink = 0;
  static bool ledState = false;
  
  if (millis() - lastBlink > interval) {
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState);
    lastBlink = millis();
  }
}