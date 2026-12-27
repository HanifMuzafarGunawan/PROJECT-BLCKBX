# Graph Report - ESPCAM  (2026-12-23)

## Corpus Check
- 2 files · ~4,869 words
- Verdict: corpus is large enough that graph structure adds value.

## Summary
- 72 nodes · 152 edges · 7 communities
- Extraction: 100% EXTRACTED · 0% INFERRED · 0% AMBIGUOUS
- Token cost: 0 input · 0 output

## Community Hubs (Navigation)
- ESPCAM.ino
- ESP32-CAM Blackbox — Komunikasi, RTC, SD Card, MQTT ThingsBoard + Kamera
- Troubleshooting
- String
- logInfo
- SensorData
- logWarn

## God Nodes (most connected - your core abstractions)
1. `logInfo()` - 17 edges
2. `captureAndSendImage()` - 13 edges
3. `logWarn()` - 12 edges
4. `logError()` - 11 edges
5. `SensorData` - 10 edges
6. `saveToSD()` - 10 edges
7. `processIncomingLine()` - 10 edges
8. `loop()` - 10 edges
9. `setup()` - 8 edges
10. `connectMQTT()` - 7 edges

## Surprising Connections (you probably didn't know these)
- `parseIncoming()` --references--> `SensorData`  [EXTRACTED]
  ESPCAM/ESPCAM.ino → ESPCAM/ESPCAM.ino  _Bridges community 5 → community 3_
- `logError()` --references--> `String`  [EXTRACTED]
  ESPCAM/ESPCAM.ino →   _Bridges community 3 → community 4_
- `logWarn()` --references--> `String`  [EXTRACTED]
  ESPCAM/ESPCAM.ino →   _Bridges community 3 → community 6_
- `mqttPublishImageBase64()` --references--> `String`  [EXTRACTED]
  ESPCAM/ESPCAM.ino →   _Bridges community 3 → community 0_
- `connectMQTT()` --calls--> `blinkLed()`  [EXTRACTED]
  ESPCAM/ESPCAM.ino → ESPCAM/ESPCAM.ino  _Bridges community 6 → community 4_

## Import Cycles
- None detected.

## Communities (7 total, 0 thin omitted)

### Community 0 - "ESPCAM.ino"
Cohesion: 0.13
Nodes (3): base64EncodedLen(), mqttCallback(), mqttPublishImageBase64()

### Community 1 - "ESP32-CAM Blackbox — Komunikasi, RTC, SD Card, MQTT ThingsBoard + Kamera"
Cohesion: 0.15
Nodes (12): Capture gambar (kamera), Cara kerja singkat, Catatan keamanan, ESP32-CAM Blackbox — Komunikasi, RTC, SD Card, MQTT ThingsBoard + Kamera, Format data dari ESP32 DevKit V1, Kebutuhan library (Arduino IDE), Konfigurasi pin (PENTING), Konfigurasi yang wajib diisi (+4 more)

### Community 2 - "Troubleshooting"
Cohesion: 0.15
Nodes (13): 10. Waktu/timestamp salah, 11. Kamera gagal init / gambar gagal, 12. Gambar tidak terkirim ke MQTT, 1. Gagal upload / "Failed to connect", 2. Bootloop / brownout / restart terus, 3. WiFi tidak connect, 4. MQTT gagal connect (rc code), 5. Data tidak masuk ke dashboard ThingsBoard (+5 more)

### Community 3 - "String"
Cohesion: 0.47
Nodes (8): captureAndSendImage(), getTimestamp(), getTimestampForFilename(), isCaptureCommand(), parseIncoming(), processIncomingLine(), sanitizeCsv(), saveToSD()

### Community 4 - "logInfo"
Cohesion: 0.47
Nodes (9): connectMQTT(), initCamera(), initRTC(), initSDCard(), initUART(), logError(), logInfo(), saveImageToSD() (+1 more)

### Community 5 - "SensorData"
Cohesion: 0.29
Nodes (7): publishToThingsBoard(), SensorData, deviceId, rawPayload, rssi, timestamp, valid

### Community 6 - "logWarn"
Cohesion: 0.60
Nodes (5): blinkLed(), connectWiFi(), handleUART(), logWarn(), loop()

## Knowledge Gaps
- **5 isolated node(s):** `deviceId`, `rawPayload`, `timestamp`, `rssi`, `valid`
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 40 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Troubleshooting` connect `Troubleshooting` to `ESP32-CAM Blackbox — Komunikasi, RTC, SD Card, MQTT ThingsBoard + Kamera`?**
  _High betweenness centrality (0.089) - this node is a cross-community bridge._
- **What connects `deviceId`, `rawPayload`, `timestamp` to the rest of the system?**
  _5 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `ESPCAM.ino` be split into smaller, more focused modules?**
  _Cohesion score 0.13333333333333333 - nodes in this community are weakly interconnected._
- **Why does `ESP32-CAM Blackbox — Komunikasi, RTC, SD Card, MQTT ThingsBoard + Kamera` connect `ESP32-CAM Blackbox — Komunikasi, RTC, SD Card, MQTT ThingsBoard + Kamera` to `Troubleshooting`?**
  _High betweenness centrality (0.089) - this node is a cross-community bridge._
- **Why does `SensorData` connect `SensorData` to `ESPCAM.ino`, `String`?**
  _High betweenness centrality (0.085) - this node is a cross-community bridge._