/*
 * MvsOTA - ESP32 OTA Update Library Implementation
 */

#include "mvsota_esp32.h"

MvsOTA::MvsOTA(uint16_t port) {
    _port = port;
    _server = nullptr;  // Don't create server yet!
    _updating = false;
    _initialized = false;
    _firmwareCode = "";
    _onStart = nullptr;
    _onProgress = nullptr;
    _onEnd = nullptr;
    _onError = nullptr;
}

MvsOTA::~MvsOTA() {
    if (_server != nullptr) {
        _server->stop();
        delete _server;
        _server = nullptr;
    }
}

void MvsOTA::begin(const char* deviceName, const char* version, const char* firmwareCode) {
    _deviceName = String(deviceName);
    _version = String(version);
    _firmwareCode = String(firmwareCode);

    // Create server now (WiFi should be initialized by now)
    if (_server == nullptr) {
        _server = new WiFiServer(_port);
    }

    _server->begin();
    _initialized = true;

    Serial.printf("[MvsOTA] Server started on port %d\n", _port);
    Serial.printf("[MvsOTA] Device: %s, Version: %s\n", _deviceName.c_str(), _version.c_str());
    if (_firmwareCode.length() > 0) {
        Serial.printf("[MvsOTA] Firmware Code: %s\n", _firmwareCode.c_str());
    }
}

void MvsOTA::begin(String deviceName, String version, String firmwareCode) {
    begin(deviceName.c_str(), version.c_str(), firmwareCode.c_str());
}

void MvsOTA::handle() {
    if (!_initialized || _server == nullptr) return;  // Not initialized yet
    if (_updating) return;  // Don't accept new connections during update
    
    WiFiClient client = _server->available();
    if (client) {
        handleClient(client);
    }
}

bool MvsOTA::isUpdating() {
    return _updating;
}

void MvsOTA::onStart(MvsOTAStartCallback callback) {
    _onStart = callback;
}

void MvsOTA::onProgress(MvsOTAProgressCallback callback) {
    _onProgress = callback;
}

void MvsOTA::onEnd(MvsOTAEndCallback callback) {
    _onEnd = callback;
}

void MvsOTA::onError(MvsOTAErrorCallback callback) {
    _onError = callback;
}

String MvsOTA::getVersion() {
    return _version;
}

String MvsOTA::getDeviceName() {
    return _deviceName;
}

void MvsOTA::setDeviceName(const char* name) {
    _deviceName = String(name);
}

void MvsOTA::setDeviceName(String name) {
    _deviceName = name;
}

String MvsOTA::getFirmwareCode() {
    return _firmwareCode;
}

void MvsOTA::setFirmwareCode(const char* code) {
    _firmwareCode = String(code);
}

void MvsOTA::setFirmwareCode(String code) {
    _firmwareCode = code;
}

void MvsOTA::handleClient(WiFiClient& client) {
    Serial.println("[MvsOTA] Client connected");
    
    // Wait for command (5 second timeout)
    unsigned long start = millis();
    while (!client.available() && millis() - start < 5000) {
        delay(10);
    }
    
    if (!client.available()) {
        Serial.println("[MvsOTA] No data received, closing");
        client.stop();
        return;
    }
    
    // Read command
    String command = client.readStringUntil('\n');
    command.trim();
    Serial.printf("[MvsOTA] Command: %s\n", command.c_str());
    
    // Handle INFO command
    if (command == "INFO") {
        handleInfoCommand(client);
        return;
    }
    
    // Handle OTA command
    if (command.startsWith("OTA:")) {
        handleOTACommand(client, command);
        return;
    }
    
    // Unknown command
    Serial.printf("[MvsOTA] Unknown command: %s\n", command.c_str());
    sendError(client, "UNKNOWN_COMMAND");
}

void MvsOTA::handleInfoCommand(WiFiClient& client) {
    // Response format: deviceName,version,firmwareCode
    // Android app will determine device type from version prefix
    // firmwareCode is optional - empty string if not set
    String info = _deviceName + "," + _version + "," + _firmwareCode;
    client.println(info);
    Serial.printf("[MvsOTA] Sent info: %s\n", info.c_str());
    client.stop();
}

void MvsOTA::handleOTACommand(WiFiClient& client, String command) {
    // Parse: OTA:SIZE:123456:MD5:abcdef...
    int sizeStart = command.indexOf("SIZE:") + 5;
    int sizeEnd = command.indexOf(":", sizeStart);
    size_t fileSize = command.substring(sizeStart, sizeEnd).toInt();
    
    int md5Start = command.indexOf("MD5:") + 4;
    String expectedMd5 = command.substring(md5Start);
    expectedMd5.trim();
    expectedMd5.toLowerCase();
    
    Serial.printf("[MvsOTA] Firmware size: %d, MD5: %s\n", fileSize, expectedMd5.c_str());
    
    // Validate size
    if (fileSize == 0) {
        sendError(client, "INVALID_SIZE");
        return;
    }
    
    // Check available space
    if (fileSize > ESP.getFreeSketchSpace()) {
        Serial.printf("[MvsOTA] Not enough space. Need: %d, Have: %d\n", fileSize, ESP.getFreeSketchSpace());
        sendError(client, "INSUFFICIENT_SPACE");
        return;
    }
    
    performUpdate(client, fileSize, expectedMd5);
}

void MvsOTA::performUpdate(WiFiClient& client, size_t fileSize, String expectedMd5) {
    _updating = true;
    
    Serial.println("[MvsOTA] Starting firmware update...");
    
    // Call start callback
    if (_onStart) {
        _onStart();
    }
    
    // Begin update
    if (!Update.begin(fileSize)) {
        Serial.printf("[MvsOTA] Update.begin failed: %s\n", Update.errorString());
        sendError(client, "UPDATE_BEGIN_FAILED");
        _updating = false;
        if (_onEnd) _onEnd(false);
        return;
    }
    
    // Signal ready
    client.println("READY");
    Serial.println("[MvsOTA] Sent READY, receiving firmware...");
    
    // Receive and write firmware
    size_t written = 0;
    uint8_t buffer[MVSOTA_BUFFER_SIZE];
    MD5Builder md5;
    md5.begin();
    
    int lastPercent = -1;
    unsigned long lastActivity = millis();
    
    while (written < fileSize) {
        // Timeout check
        if (millis() - lastActivity > MVSOTA_TIMEOUT_MS) {
            Serial.println("[MvsOTA] Timeout - no data received!");
            Update.abort();
            sendError(client, "TIMEOUT");
            _updating = false;
            if (_onError) _onError("TIMEOUT");
            if (_onEnd) _onEnd(false);
            return;
        }
        
        if (client.available()) {
            lastActivity = millis();
            
            size_t toRead = min((size_t)client.available(), sizeof(buffer));
            toRead = min(toRead, fileSize - written);
            
            size_t bytesRead = client.read(buffer, toRead);
            
            if (bytesRead > 0) {
                // Write to flash
                size_t bytesWritten = Update.write(buffer, bytesRead);
                if (bytesWritten != bytesRead) {
                    Serial.printf("[MvsOTA] Write error: expected %d, wrote %d\n", bytesRead, bytesWritten);
                    Update.abort();
                    sendError(client, "WRITE_FAILED");
                    _updating = false;
                    if (_onError) _onError("WRITE_FAILED");
                    if (_onEnd) _onEnd(false);
                    return;
                }
                
                // Update MD5
                md5.add(buffer, bytesRead);
                written += bytesRead;
                
                // Progress callback
                int percent = (written * 100) / fileSize;
                if (percent != lastPercent) {
                    lastPercent = percent;
                    
                    if (percent % 5 == 0) {
                        Serial.printf("[MvsOTA] Progress: %d%%\n", percent);
                    }
                    
                    if (_onProgress) {
                        _onProgress(percent, written, fileSize);
                    }
                }
            }
        }
        delay(1);
    }
    
    Serial.println("[MvsOTA] All data received, verifying MD5...");
    
    // Verify MD5
    md5.calculate();
    String actualMd5 = md5.toString();
    actualMd5.toLowerCase();
    
    Serial.printf("[MvsOTA] Expected: %s\n", expectedMd5.c_str());
    Serial.printf("[MvsOTA] Actual:   %s\n", actualMd5.c_str());
    
    if (actualMd5 != expectedMd5) {
        Serial.println("[MvsOTA] MD5 MISMATCH!");
        Update.abort();
        sendError(client, "MD5_MISMATCH");
        _updating = false;
        if (_onError) _onError("MD5_MISMATCH");
        if (_onEnd) _onEnd(false);
        return;
    }
    
    Serial.println("[MvsOTA] MD5 verified OK!");
    
    // Finalize update
    if (Update.end(true)) {
        Serial.println("[MvsOTA] Update successful!");
        client.println("OK");
        client.flush();
        delay(100);
        client.stop();
        
        if (_onEnd) _onEnd(true);
        
        Serial.println("[MvsOTA] Restarting in 2 seconds...");
        delay(2000);
        ESP.restart();
    } else {
        Serial.printf("[MvsOTA] Update.end failed: %s\n", Update.errorString());
        sendError(client, "UPDATE_END_FAILED");
        _updating = false;
        if (_onError) _onError("UPDATE_END_FAILED");
        if (_onEnd) _onEnd(false);
    }
}

void MvsOTA::sendError(WiFiClient& client, const char* error) {
    String errorMsg = "ERROR:" + String(error);
    client.println(errorMsg);
    Serial.printf("[MvsOTA] Sent error: %s\n", errorMsg.c_str());
    client.stop();
}
