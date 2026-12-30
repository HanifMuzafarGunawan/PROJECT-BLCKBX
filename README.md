<div align="center">
<pre>
┏━┓┏━┓┏━┓ ┏┓┏━╸┏━╸╺┳╸   ┏┓ ╻  ┏━╸╻┏ ┏┓ ╻ ╻
┣━┛┣┳┛┃ ┃  ┃┣╸ ┃   ┃    ┣┻┓┃  ┃  ┣┻┓┣┻┓┏╋┛
╹  ╹┗╸┗━┛┗━┛┗━╸┗━╸ ╹    ┗━┛┗━╸┗━╸╹ ╹┗━┛╹ ╹
</pre>

<b>ESP32 vehicle blackbox: sensors, motor control, camera, SD logging, and MQTT telemetry.</b>

<p>
  <img alt="Platform" src="https://img.shields.io/badge/platform-ESP32%20%7C%20ESP32--CAM-111827?style=flat-square" />
  <img alt="RTOS" src="https://img.shields.io/badge/FreeRTOS-enabled-0ea5a4?style=flat-square" />
  <img alt="MQTT" src="https://img.shields.io/badge/MQTT-ThingsBoard-0a84ff?style=flat-square" />
  <img alt="License" src="https://img.shields.io/badge/license-MIT-6b7280?style=flat-square" />
</p>
</div>

---

## What it is

**PROJECT BLCKBX** is a two-node embedded blackbox for a small vehicle/robot build.

- **ESP32 (main node)** reads encoders, HC-SR04, DS18B20, IMU (I2C), LDR, joystick, pedals, and rocker switch; runs local gas/brake motor control (L298N); sends a raw UART frame.
- **ESP32-CAM (logger node)** receives the frame, stamps it with DS3231 RTC time, stores logs/images to SD card, and publishes telemetry (and camera snapshots) to ThingsBoard over MQTT.

## Features

- FreeRTOS task-based acquisition + local motor control
- UART2 link (`ESP32 <-> ESP32-CAM`) with ACK status
- DS3231 RTC timestamping
- SD_MMC logging (`.csv`) and JPEG image capture
- MQTT telemetry to ThingsBoard (`v1/devices/me/telemetry`)
- Plain pin-map docs for bring-up and wiring

## Project structure

```text
PROJECT-BLCKBX/
├── ESP32/
│   ├── ESP32/ESP32.ino                  # Main ESP32 firmware (FreeRTOS, sensors, motor)
│   ├── ESP32CAM/ESP32CAM.ino            # (legacy copy) ESP32-CAM sketch
│   ├── dokumentasi_skematik_rangkaian_esp32.md
│   └── readme.md                        # ESP32 node details
├── ESPCAM/
│   ├── ESPCAM/ESPCAM.ino                # ESP32-CAM firmware (UART, RTC, SD, MQTT, camera)
│   ├── buatkan codingan komunikasi.txt  # Original requirement note
│   └── README.md                        # ESP32-CAM node details
├── LICENSE
└── README.md
```

## Quick start

### 1) Clone

```bash
git clone git@github.com:HanifMuzafarGunawan/PROJECT-BLCKBX.git
cd PROJECT-BLCKBX
```

HTTPS alternative:

```bash
git clone https://github.com/HanifMuzafarGunawan/PROJECT-BLCKBX.git
```

### 2) Flash the firmware

| Node | Open | Board (Arduino IDE) | Baud |
|---|---|---|---|
| Main ESP32 | `ESP32/ESP32/ESP32.ino` | ESP32 Dev Module (or your board) | 115200 |
| ESP32-CAM | `ESPCAM/ESPCAM/ESPCAM.ino` | AI Thinker ESP32-CAM | 115200 |

### 3) Configure

- Set WiFi, ThingsBoard host/token in `ESPCAM/ESPCAM/ESPCAM.ino` (`KONFIGURASI WIFI & THINGSBOARD`).
- Verify pins match your wiring (UART/SD_MMC/I2C can conflict on ESP32-CAM; see `ESPCAM/README.md`).
- Common GND is required between ESP32, ESP32-CAM, sensors, and power.

### 4) Libraries (Arduino Library Manager)

`ESP32`: **OneWire**, **DallasTemperature**.  
`ESPCAM`: **RTClib**, **PubSubClient**, **ArduinoJson**. (ESP32 core libs included.)

## Wiring (core link)

| ESP32 main | ESP32-CAM | Note |
|---|---|---|
| D17 (TX2) | U0R / RX | cross-over |
| D16 (RX2) | U0T / TX | cross-over |
| GND | GND | common ground |

> Full pin map: [`ESP32/dokumentasi_skematik_rangkaian_esp32.md`](ESP32/dokumentasi_skematik_rangkaian_esp32.md). HC-SR04 Echo needs a voltage divider (5V → 3.3V). DS18B20 needs a 4.7k pull-up.

## Documentation

- [ESP32 main node](ESP32/readme.md) — RTOS tasks, motor control, UART frame format
- [ESP32-CAM node](ESPCAM/README.md) — WiFi/MQTT/SD/camera setup and troubleshooting
- [Schematic / pin map](ESP32/dokumentasi_skematik_rangkaian_esp32.md)

---

## Multilingual overview

<details open>
<summary><b>🇮🇩 Bahasa Indonesia</b></summary>

**PROJECT BLCKBX** adalah blackbox kendaraan berbasis dua node ESP32. ESP32 utama membaca sensor (encoder, HC-SR04, DS18B20, IMU, LDR, joystick, pedal, rocker) dan mengontrol motor L298N secara lokal, lalu mengirim data mentah lewat UART. ESP32-CAM menerima data, memberi timestamp RTC DS3231, menyimpan ke SD card, dan mengirim telemetry/foto ke ThingsBoard via MQTT. Lihat struktur folder, cara clone, dan konfigurasi pin/WiFi di bagian atas.
</details>

<details>
<summary><b>🇬🇧 English</b></summary>

**PROJECT BLCKBX** is a two-node ESP32 vehicle blackbox. The main ESP32 reads sensors (encoder, HC-SR04, DS18B20, IMU, LDR, joystick, pedals, rocker) and handles local L298N motor control, then sends raw data over UART. The ESP32-CAM receives it, timestamps with a DS3231 RTC, logs to SD card, and publishes telemetry/photos to ThingsBoard via MQTT. See the structure, clone steps, and pin/WiFi configuration above.
</details>

<details>
<summary><b>🇨🇳 中文</b></summary>

**PROJECT BLCKBX** 是一个基于双 ESP32 节点的车载黑匣子。主 ESP32 负责读取传感器（编码器、HC-SR04、DS18B20、IMU、LDR、摇杆、踏板、摇臂开关）并本地控制 L298N 电机，通过 UART 发送原始数据。ESP32-CAM 接收数据，使用 DS3231 RTC 添加时间戳，写入 SD 卡，并通过 MQTT 将遥测/照片上传到 ThingsBoard。请参考上方的目录结构、克隆方式和引脚/WiFi 配置。
</details>

<details>
<summary><b>🇪🇸 Español</b></summary>

**PROJECT BLCKBX** es una caja negra vehicular de dos nodos ESP32. El ESP32 principal lee sensores (encoder, HC-SR04, DS18B20, IMU, LDR, joystick, pedales, interruptor) y controla localmente el motor L298N, luego envía datos crudos por UART. El ESP32-CAM los recibe, añade marca de tiempo con RTC DS3231, guarda en tarjeta SD y publica telemetría/fotos en ThingsBoard por MQTT. Consulta la estructura, los pasos de clonación y la configuración de pines/WiFi arriba.
</details>

<details>
<summary><b>🇷🇺 Русский</b></summary>

**PROJECT BLCKBX** — это автомобильный «чёрный ящик» на двух узлах ESP32. Основной ESP32 считывает датчики (энкодер, HC-SR04, DS18B20, IMU, LDR, джойстик, педали, тумблер) и локально управляет мотором L298N, затем отправляет сырые данные по UART. ESP32-CAM принимает их, добавляет метку времени RTC DS3231, записывает на SD-карту и публикует телеметрию/фото в ThingsBoard по MQTT. См. структуру, шаги клонирования и настройку пинов/WiFi выше.
</details>

## License

[MIT](LICENSE)
