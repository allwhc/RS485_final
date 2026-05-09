# MvsOTA ESP32 Library

Simple Arduino library to enable firmware updates on ESP32 via Android app or Python script.

## Features

- Works in **AP mode** (no internet needed)
- Works in **WiFi station mode** (home WiFi)
- Simple TCP protocol on port 8089
- MD5 verification for data integrity
- **Firmware code security** for OTA verification
- Progress callbacks for LED feedback
- Only ~3KB flash overhead
- Drop-in library - just 5 lines to add!

## Installation

### Method 1: Arduino IDE Library Manager (Coming Soon)
1. Sketch → Include Library → Manage Libraries
2. Search for "MvsOTA"
3. Click Install

### Method 2: Manual Installation
1. Download `mvsota_esp32.zip`
2. Arduino IDE → Sketch → Include Library → Add .ZIP Library
3. Select the downloaded zip file

### Method 3: Copy to Libraries Folder
1. Extract `mvsota_esp32` folder
2. Copy to: `Documents/Arduino/libraries/`
3. Restart Arduino IDE

## Quick Start

**IMPORTANT:** WiFi must be started BEFORE `mvsota.begin()`!

Add just 5 lines to your existing project:

```cpp
#include <mvsota_esp32.h>              // 1. Include library

#define FIRMWARE_VERSION "1.0.0"        // 2. Define version
#define FIRMWARE_CODE "SF-STD-2024-XK9M" // Security code for verification

MvsOTA mvsota;                          // 3. Create instance

void setup() {
    // Your existing setup...
    WiFi.softAP("MyDevice_mvstech", "password");  // WiFi FIRST!

    mvsota.begin(deviceName, FIRMWARE_VERSION, FIRMWARE_CODE);   // 4. Initialize AFTER WiFi
}

void loop() {
    mvsota.handle();                    // 5. Handle in loop

    // Your existing code...
}
```

That's it! Your device now supports OTA updates.

## Firmware Code Security

The `firmwareCode` parameter adds security verification for OTA updates. The Android app validates this code before allowing firmware updates.

**Format:** `PRODUCT-TYPE-YEAR-HASH`
**Example:** `SF-STD-2024-XK9M`

- `SF` - Product line (SenseFlow)
- `STD` - Device type (Standard)
- `2024` - Year code
- `XK9M` - Unique hash

The firmware code is optional. If not provided, the device will still work but without the security verification feature.

## Version Numbering Convention

The first digit of the version indicates device type:

| Prefix | Device Type |
|--------|-------------|
| 1.x.x  | SenseFlow Smart Plug |
| 2.x.x  | SenseFlow Monitoring |
| 3.x.x  | ThermoApp Data Logger |
| 4.x.x  | Smart Locker |

Example: Version `2.3.1` = SenseFlow Monitoring device, version 2.3.1

## Updating Firmware

### Using Python Script

```bash
# Check device version
python mvsconnect_firmware_manager.py --device 192.168.4.1

# Update if available
python mvsconnect_firmware_manager.py --device 192.168.4.1 --update
```

### Using Android App (MvsConnect)
1. Connect to device WiFi
2. Open MvsConnect app
3. Tap "Check for Updates"
4. Follow prompts

## Callbacks (Optional)

```cpp
void setup() {
    mvsota.begin(deviceName, FIRMWARE_VERSION, FIRMWARE_CODE);
    
    // Called when OTA starts
    mvsota.onStart([]() {
        digitalWrite(RELAY_PIN, LOW);  // Turn off motor
        Serial.println("OTA starting...");
    });
    
    // Called during upload (0-100%)
    mvsota.onProgress([](int percent, size_t current, size_t total) {
        // Update LED or display
        analogWrite(LED_PIN, map(percent, 0, 100, 0, 255));
    });
    
    // Called when OTA ends
    mvsota.onEnd([](bool success) {
        if (success) {
            Serial.println("Update successful!");
        }
    });
    
    // Called on error
    mvsota.onError([](const char* error) {
        Serial.printf("Error: %s\n", error);
    });
}
```

## API Reference

### Constructor
```cpp
MvsOTA mvsota;                    // Default port 8089
MvsOTA mvsota(8090);              // Custom port
```

### Methods
| Method | Description |
|--------|-------------|
| `begin(name, version, firmwareCode)` | Initialize with device name, version, and optional firmware code |
| `handle()` | Process OTA requests (call in loop) |
| `isUpdating()` | Returns true during update |
| `getVersion()` | Get current version string |
| `getDeviceName()` | Get device name |
| `setDeviceName(name)` | Update device name |
| `getFirmwareCode()` | Get firmware security code |
| `setFirmwareCode(code)` | Update firmware security code |

### Callbacks
| Callback | Parameters | Description |
|----------|------------|-------------|
| `onStart(fn)` | none | Called when OTA begins |
| `onProgress(fn)` | percent, current, total | Called during upload |
| `onEnd(fn)` | success (bool) | Called when complete |
| `onError(fn)` | error (const char*) | Called on error |

## Protocol Details

The library uses a simple TCP protocol on port 8089:

### INFO Command
```
Client: INFO\n
Server: deviceName,version,firmwareCode\n
```

### OTA Command
```
Client: OTA:SIZE:123456:MD5:abcdef...\n
Server: READY\n
Client: [binary firmware data]
Server: OK\n (or ERROR:reason\n)
```

## Troubleshooting

### "assert failed: xQueueSemaphoreTake" crash on boot
- **Cause:** `mvsota.begin()` was called BEFORE WiFi was started
- **Fix:** Make sure `WiFi.softAP()` or `WiFi.begin()` is called BEFORE `mvsota.begin()`

### "Connection refused on port 8089"
- Make sure `mvsota.handle()` is called in loop()
- Check that WiFi AP is running

### "MD5 mismatch"
- Firmware file may be corrupted
- Re-export binary from Arduino IDE

### "Update.begin failed"
- Not enough flash space for OTA
- Use partition scheme with OTA support

### ESP32 boot-looping after bad upload
To recover:
1. Hold **BOOT** button on ESP32
2. Click **Upload** in Arduino IDE
3. Keep holding **BOOT** until upload starts
4. Release **BOOT** button

## License

MIT License - Feel free to use in commercial projects.

## Author

MV Solutions
