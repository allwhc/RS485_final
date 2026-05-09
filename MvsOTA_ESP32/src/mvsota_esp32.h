/*
 * MvsOTA - ESP32 OTA Update Library for Android App
 * ==================================================
 * 
 * Simple library to enable firmware updates via Android app or Python script.
 * Works in both AP mode and WiFi station mode.
 * 
 * Usage:
 *   #include <mvsota_esp32.h>
 *   
 *   MvsOTA mvsota;
 *   
 *   void setup() {
 *     WiFi.softAP("MyDevice");  // Start WiFi first!
 *     mvsota.begin("MyDevice", "1.5.0");
 *   }
 *   
 *   void loop() {
 *     mvsota.handle();
 *   }
 * 
 * Author: MV Solutions
 * License: MIT
 */

#ifndef MVSOTA_ESP32_H
#define MVSOTA_ESP32_H

#include <Arduino.h>
#include <WiFi.h>
#include <Update.h>
#include <MD5Builder.h>

// Default OTA port
#define MVSOTA_DEFAULT_PORT 8089

// Buffer size for receiving firmware
#define MVSOTA_BUFFER_SIZE 1024

// Timeout for receiving data (ms)
#define MVSOTA_TIMEOUT_MS 30000

// Callback function types
typedef void (*MvsOTAStartCallback)();
typedef void (*MvsOTAProgressCallback)(int percent, size_t current, size_t total);
typedef void (*MvsOTAEndCallback)(bool success);
typedef void (*MvsOTAErrorCallback)(const char* error);

class MvsOTA {
public:
    /**
     * Constructor
     * @param port TCP port for OTA server (default: 8089)
     */
    MvsOTA(uint16_t port = MVSOTA_DEFAULT_PORT);
    
    /**
     * Destructor
     */
    ~MvsOTA();
    
    /**
     * Initialize OTA server - MUST be called AFTER WiFi is started!
     * @param deviceName Name of this device (e.g., "Tank-Controller-1")
     * @param version Firmware version (e.g., "1.5.0")
     * @param firmwareCode Optional security code (e.g., "SF-STD-2024-XK9M")
     */
    void begin(const char* deviceName, const char* version, const char* firmwareCode = "");

    /**
     * Initialize OTA server with String parameters
     */
    void begin(String deviceName, String version, String firmwareCode = "");
    
    /**
     * Handle incoming OTA connections - call this in loop()
     */
    void handle();
    
    /**
     * Check if OTA update is in progress
     */
    bool isUpdating();
    
    /**
     * Set callback for when OTA starts
     */
    void onStart(MvsOTAStartCallback callback);
    
    /**
     * Set callback for progress updates
     */
    void onProgress(MvsOTAProgressCallback callback);
    
    /**
     * Set callback for when OTA ends (success or fail)
     */
    void onEnd(MvsOTAEndCallback callback);
    
    /**
     * Set callback for errors
     */
    void onError(MvsOTAErrorCallback callback);
    
    /**
     * Get current firmware version
     */
    String getVersion();
    
    /**
     * Get device name
     */
    String getDeviceName();
    
    /**
     * Set/update device name (useful if name changes after begin())
     */
    void setDeviceName(const char* name);
    void setDeviceName(String name);

    /**
     * Get firmware security code
     */
    String getFirmwareCode();

    /**
     * Set/update firmware code
     */
    void setFirmwareCode(const char* code);
    void setFirmwareCode(String code);

private:
    WiFiServer* _server;  // Pointer - created in begin()
    uint16_t _port;
    String _deviceName;
    String _version;
    String _firmwareCode;  // Security code for firmware verification
    bool _updating;
    bool _initialized;
    
    // Callbacks
    MvsOTAStartCallback _onStart;
    MvsOTAProgressCallback _onProgress;
    MvsOTAEndCallback _onEnd;
    MvsOTAErrorCallback _onError;
    
    // Internal functions
    void handleClient(WiFiClient& client);
    void handleInfoCommand(WiFiClient& client);
    void handleOTACommand(WiFiClient& client, String command);
    void performUpdate(WiFiClient& client, size_t fileSize, String expectedMd5);
    void sendError(WiFiClient& client, const char* error);
};

#endif // MVSOTA_ESP32_H
