/*
 * MvsOTA Integration Example
 * ==========================
 *
 * Shows how to integrate MvsOTA into an existing ESP32 project
 * with minimal code changes.
 *
 * WHAT TO ADD TO YOUR EXISTING PROJECT:
 *
 * 1. Include the library:
 *      #include <mvsota_esp32.h>
 *
 * 2. Define firmware version and security code at top:
 *      #define FIRMWARE_VERSION "1.5.0"
 *      #define FIRMWARE_CODE "SF-STD-2024-XK9M"
 *
 * 3. Create MvsOTA instance:
 *      MvsOTA mvsota;
 *
 * 4. In setup(), after WiFi starts:
 *      mvsota.begin(deviceName, FIRMWARE_VERSION, FIRMWARE_CODE);
 *
 * 5. In loop():
 *      if (!mvsota.isUpdating()) {
 *          mvsota.handle();
 *      }
 *
 * That's it! Only 5 lines of code to add OTA capability.
 */

#include <WiFi.h>
#include <WebServer.h>
#include <mvsota_esp32.h>  // Step 1: Include library

// Step 2: Define firmware version and security code
#define FIRMWARE_VERSION "1.5.0"
#define FIRMWARE_CODE "SF-STD-2024-XK9M"  // Security code for OTA verification

// Your existing variables
String deviceName = "SenseFlow_Tank1";
WebServer server(80);

// Step 3: Create MvsOTA instance
MvsOTA mvsota;

// Your existing functions
void handleRoot() {
    String html = "<!DOCTYPE html><html><head>";
    html += "<title>" + deviceName + "</title>";
    html += "</head><body>";
    html += "<h1>" + deviceName + "</h1>";
    html += "<p>Firmware Version: " + String(FIRMWARE_VERSION) + "</p>";
    html += "<p>OTA Status: " + String(mvsota.isUpdating() ? "Updating..." : "Ready") + "</p>";
    html += "</body></html>";
    server.send(200, "text/html", html);
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    
    Serial.println("=== Your Existing Project ===");
    Serial.printf("Device: %s\n", deviceName.c_str());
    Serial.printf("Version: %s\n", FIRMWARE_VERSION);
    
    // Your existing WiFi setup
    WiFi.mode(WIFI_AP);
    WiFi.softAP((deviceName + "_mvstech").c_str(), "mvstech9867");
    Serial.printf("AP IP: %s\n", WiFi.softAPIP().toString().c_str());
    
    // Your existing web server setup
    server.on("/", handleRoot);
    server.begin();
    Serial.println("Web server started on port 80");
    
    // Step 4: Initialize MvsOTA (add this after WiFi starts)
    // Pass firmwareCode as 3rd param for security verification
    mvsota.begin(deviceName, FIRMWARE_VERSION, FIRMWARE_CODE);
    
    // Optional: Add callbacks for your hardware
    mvsota.onStart([]() {
        // Turn off motors/relays during update
        // digitalWrite(RELAY_PIN, LOW);
        Serial.println("OTA starting - hardware secured");
    });
    
    mvsota.onProgress([](int percent, size_t current, size_t total) {
        // Update LED to show progress
        // ws2812_setColor(0, map(percent, 0, 100, 50, 255), map(percent, 0, 100, 50, 255));
    });
    
    Serial.println("\n=== MvsOTA Ready ===");
}

void loop() {
    // Your existing code
    server.handleClient();
    
    // Step 5: Handle MvsOTA (add this to your loop)
    if (!mvsota.isUpdating()) {
        mvsota.handle();
    }
    
    // Your other existing code...
    
    delay(10);
}
