/*
 * MvsOTA Basic Example
 * ====================
 * 
 * IMPORTANT: WiFi must be started BEFORE mvsota.begin()!
 * 
 * After uploading this sketch:
 * 1. Connect to the ESP32's WiFi AP (ESP32_OTA_Demo)
 * 2. Run: python mvsconnect_firmware_manager.py --device 192.168.4.1
 * 3. If update available, run with --update flag
 */

#include <WiFi.h>
#include <mvsota_esp32.h>

// ============================================
// FIRMWARE VERSION - Update this for each release!
// ============================================
#define FIRMWARE_VERSION "1.0.0"

// Firmware Code - Security code for OTA verification
// Format: PRODUCT-TYPE-YEAR-HASH (e.g., SF-STD-2024-XK9M)
// This must match what the app expects for this device type
#define FIRMWARE_CODE "SF-STD-2024-XK9M"

// Device name (can be dynamic, loaded from EEPROM, etc.)
String deviceName = "MyDevice";

// WiFi AP settings
const char* AP_SSID = "ESP32_OTA_Demo";
const char* AP_PASS = "12345678";

// Create MvsOTA instance (server created later in begin())
MvsOTA mvsota;

void setup() {
    Serial.begin(115200);
    delay(1000);
    
    Serial.println("\n\n=================================");
    Serial.println("  MvsOTA Basic Example");
    Serial.println("=================================");
    Serial.printf("  Firmware Version: %s\n", FIRMWARE_VERSION);
    Serial.printf("  Device Name: %s\n", deviceName.c_str());
    Serial.println("=================================\n");
    
    // *** IMPORTANT: Start WiFi FIRST! ***
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    
    Serial.printf("WiFi AP Started: %s\n", AP_SSID);
    Serial.printf("IP Address: %s\n", WiFi.softAPIP().toString().c_str());
    
    // *** THEN initialize MvsOTA (after WiFi is up) ***
    // Pass firmwareCode as 3rd parameter for security verification
    mvsota.begin(deviceName, FIRMWARE_VERSION, FIRMWARE_CODE);
    
    // Optional: Set callbacks for OTA events
    mvsota.onStart([]() {
        Serial.println(">>> OTA Update Starting...");
    });
    
    mvsota.onProgress([](int percent, size_t current, size_t total) {
        // Progress is printed by library
    });
    
    mvsota.onEnd([](bool success) {
        if (success) {
            Serial.println(">>> OTA Update Successful! Restarting...");
        } else {
            Serial.println(">>> OTA Update Failed!");
        }
    });
    
    mvsota.onError([](const char* error) {
        Serial.printf(">>> OTA Error: %s\n", error);
    });
    
    Serial.println("\nReady for OTA updates!");
    Serial.println("Connect to WiFi and run:");
    Serial.println("  python mvsconnect_firmware_manager.py --device 192.168.4.1");
}

void loop() {
    // Handle OTA - MUST be called in loop!
    mvsota.handle();
    
    // Your other code here...
    
    delay(10);
}
