NEWRS485 Project — SenseFlow RS485 Master-Slave System
=======================================================

Structure:
  v1.0_slave/   — Full unified slave firmware v1.0
                   Runtime configurable: valve (none/230V/24V), sensor (none/DIP 1-6/ultrasonic)
                   Includes: RS485, MvsConnect, MvsOTA, addressable LED, serial commands
                   Protocol: [0xAA][ID][CMD][LEN][PAYLOAD][XOR]

  v1.0_master/  — Basic master firmware v1.0
                   Extended protocol, scan/ping/status/open/close commands
                   Serial monitor interface

  trials/       — Debug/test versions (temporary, for troubleshooting)

Port Mapping (as of 2026-04-12):
  COM12 = Master ESP32
  COM5  = Slave ESP32 (was ID 2, then ID 4 with basic code, now unified slave)
  COM14 = Slave ESP32 (ID 3, still has old Basic_Slave code)

Compile:
  arduino-cli compile --fqbn "esp32:esp32:esp32:PartitionScheme=min_spiffs" <sketch_folder>

Flash:
  arduino-cli upload --fqbn "esp32:esp32:esp32:PartitionScheme=min_spiffs" -p COMx <sketch_folder>

Notes:
  - ESP32 core: esp32:esp32 v3.2.0
  - Arduino CLI: v1.3.1
  - Partition: Minimal SPIFFS (1.9MB APP / 190KB SPIFFS)
  - WiFi crash observed on COM5 after flash erase — under investigation
