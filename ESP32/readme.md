# ESP32 Utama - Project Blackbox

Folder ini berisi kode **FreeRTOS (RTOS bawaan ESP32 Arduino Core)** untuk **ESP32 utama** berdasarkan `dokumentasi_skematik_rangkaian_esp32.md`. ESP32 utama membaca seluruh pin/modul, menjalankan **kontrol motor lokal (Gas/Rem → L298N)**, lalu mengirim frame mentah `T|...` lewat UART2 ke `ESP32CAM/ESP32CAM.ino`. ESP32-CAM yang menyusun JSON rapi (dengan timestamp RTC), menyimpan ke SD, mengirim ke ThingsBoard, dan membalas ACK JSON. ESP32 utama **tidak** menjalankan perintah dari ESP32-CAM.

## File

- `ESP32/ESP32.ino` — sketch utama berbasis FreeRTOS (8 task, mutex state & serial, akuisisi + kontrol motor lokal).
- `ESP32CAM/ESP32CAM.ino` — receiver frame `T|...`, pembuat JSON rapi + RTC, logger SD, publisher MQTT ThingsBoard, pengirim ACK JSON.
- `dokumentasi_skematik_rangkaian_esp32.md` — referensi skematik/pinout.

## Pemetaan Pin per Modul (sesuai dokumentasi)

| Modul | Pin ESP32 | Fungsi / Catatan |
|---|---|---|
| Encoder C1 | D13 (GPIO13) | Interrupt RISING |
| Encoder C2 | D14 (GPIO14) | Interrupt RISING |
| Driver L298N | D25 (ENA), D18 (IN1), D21 (IN2) | PWM kecepatan dari Gas dikurangi Rem; **jumper ENA dilepas** |
| Sensor IMU (I2C) | D26 (GPIO26) | SDA |
| Sensor IMU (I2C) | D27 (GPIO27) | SCL |
| HC-SR04 | D23 (GPIO23) | Trig (output 10 µs) |
| HC-SR04 | D19 (GPIO19) | Echo — **wajib pembagi tegangan 1k/2k** ke 3.3V |
| DS18B20 | D4 (GPIO4) | DATA — **wajib pull-up 4.7k ke 3.3V** |
| Sensor Cahaya LDR | D34 (GPIO34) | OUT — input-only (ADC1) |
| Joystick | VP / GPIO36 | VRx — input-only (ADC1) |
| Joystick | VN / GPIO39 | VRy — input-only (ADC1) |
| Potensiometer 1 / **Rem** (Port 1) | D32 (GPIO32) | ADC1 — idle 4095 = 0% rem, turun saat direm |
| Potensiometer 2 / **Setir** (Port 2) | D33 (GPIO33) | ADC1 |
| Potensiometer 3 / **Gas** (Port 3) | D35 (GPIO35) | ADC1, input-only — idle ~2400–2500 = 0% gas, naik saat digas |
| Saklar rocker | D15 (GPIO15, ADC2_CH3) | **Vin > 5V = ON, Vin < 5V = OFF** — **wajib pembagi 10k/3,3k** ke D15; default sebagai enable motor |
| ESP32-CAM | D16 (RX2 / GPIO16) | ← U0T (TX) CAM, UART2 |
| ESP32-CAM | D17 (TX2 / GPIO17) | → U0R (RX) CAM, UART2 |

## Arsitektur FreeRTOS

Setiap perangkat keras dipetakan ke satu task agar tidak ada akses bersama ke bus/perangkat keras:

| Task | Modul / Pin | Core | Prioritas | Periode |
|---|---|---|---|---|
| `Encoder` | Encoder C1/C2 (D13, D14) | 1 | +3 | 50 ms |
| `Ultrasonic` | HC-SR04 (D23, D19) | 0 | +2 | 200 ms |
| `DS18B20` | DS18B20 (D4) | 0 | +2 | 1000 ms |
| `IMU_I2C` | IMU I2C (D26, D27) | 0 | +2 | 1000 ms |
| `ADC1` | LDR, Joy, Rem/Setir/Gas (D32/33/35) + Rocker D15 (ADC2_CH3) | 0 | +2 | 100 ms |
| `Control` | Gas/Rem → PWM L298N (D25 ENA, D18 IN1, D21 IN2) | 1 | +4 | 50 ms |
| `CamUART2` | UART2 CAM (D16 RX2, D17 TX2), frame `T|...` tiap 1 s + baca ACK | 0 | +2 | 10 ms |
| `Monitor` | Serial USB (debug 115200) | 1 | +1 | 1000 ms |

- **`stateMutex`** melindungi struct `SystemState` (snapshot antar task).
- **`printMutex`** melindungi `Serial` USB agar keluaran task tidak saling menyela.
- **I2C (`Wire`), OneWire, `analogRead()`, dan `Serial2` masing-masing hanya dipakai satu task** → bebas race condition tanpa mutex tambahan.
- Counter encoder di-update di ISR (`IRAM_ATTR`) dan dibaca dengan `noInterrupts()/interrupts()`.
- `setup()` mengakhiri `loopTask` Arduino dengan `vTaskDelete(NULL)` setelah semua task dibuat; `loop()` tidak dijalankan. Semua task memakai `vTaskDelayUntil()` (bukan `delay()`).

## Protokol UART2 ESP32 Utama ↔ ESP32-CAM (115200 8N1, cross-over, GND bersama)

| Arah | Format (1 baris, diakhiri `\n`) |
|---|---|
| ESP32 → CAM | `T\|<seq>\|<ms>\|<encC1>\|<encC2>\|<dist_cm\|NA>\|<temp_c\|NA>\|<ldr>\|<joyx>\|<joyy>\|<rem>\|<setir>\|<gas>\|<rocker>\|<rocker_mv>\|<i2c_ok>\|<i2c_count>\|<gasPct>\|<remPct>\|<motorCmdPct>\|<motorPwm>\|<transmisi>\|<joySw>` |
| CAM → ESP32 | `{"type":"ack","src":"ESP32_CAM","seq":<seq>,"rtc":"...","sd":true,"mqtt":false}` |

- 6 field terakhir (`gasPct`, `remPct`, `motorCmdPct`, `motorPwm`, `transmisi`, `joySw`) opsional di CAM untuk kompatibilitas firmware lama.
- `transmisi` = huruf gigi dari joystick X/Y: `1`, `2`, `3`, `4`, `5`, `R` (mundur), `N` (Netral); `joySw` = 0/1 tombol joystick.
- `NA` = pembacaan tidak valid (CAM mengubahnya menjadi `null` di JSON).
- `rocker_mv` = tegangan input dalam mV (integer), `i2c_ok` = 0/1.
- ACK hanya untuk indikasi `LINK=OK/WAITING` di Serial Monitor; ESP32 **tidak** menjalankan perintah dari CAM.
- Di ESP32-CAM, UART0 (GPIO1/3) dipakai khusus link ini (`CAM_ENABLE_DEBUG = 0`), jangan aktifkan log debug saat ESP32 utama terhubung.

## Dependensi Library (Arduino IDE)

Install lewat Library Manager:

Untuk `ESP32/ESP32.ino`:
- **OneWire** (oleh Paul Stoffregen)
- **DallasTemperature** (oleh Miles Burton)

Untuk `ESP32CAM/ESP32CAM.ino`:
- **PubSubClient** (oleh Nick O'Leary)
- **RTClib** (oleh Adafruit)

Library bawaan ESP32 core (sudah tersedia): `WiFi`/`Wire`/`SD_MMC`/`FS`/`Arduino.h`/`LEDC`.

## Cara Build & Upload

1. Install **ESP32 board package** di Arduino IDE (Boards Manager: "esp32" oleh Espressif).
2. Pilih board yang sesuai (mis. *ESP32 Dev Module* / board expansion yang dipakai).
3. Buka `ESP32/ESP32.ino`.
4. Pilih port serial yang benar, lalu **Upload**.
5. Buka Serial Monitor pada **115200 baud**.

## Perilaku Kode (Bring-up RTOS)

- `TaskMonitor` mencetak status setiap **1000 ms**: counter & delta encoder, jarak HC-SR04, suhu DS18B20, alamat I2C, 6 nilai ADC, status rocker, PWM ENA, dan jumlah byte diterima dari CAM.
- `TaskAnalog` membaca **Rocker (D15 / ADC2_CH3)** lewat pembagi **10 kΩ (atas) / 3,3 kΩ (bawah)** (rasio 0,248, ADC aman sampai Vin ≈ 13,3V): **Vin > 5,0V = ON**, **Vin < 5,0V = OFF**. Threshold dihitung otomatis dari `ROCKER_ON_VOLTAGE = 5.0f` → `ROCKER_ON_THRESHOLD ≈ 1540` count, dengan debounce 2 sampel (~200 ms). Monitor menampilkan `Vin=`, `raw=`, dan `thr=` untuk kalibrasi.
- `TaskCamUart` mengirim frame mentah `T|...` ke ESP32-CAM setiap **1 detik**, menerima ACK JSON dari CAM, dan menampilkan status `LINK=OK/WAITING` di Monitor.
- `TaskIMU` memindai alamat I2C (D26/D27); tambahkan driver IMU spesifik di dalam task ini setelah tipe modul dipastikan.
- `TaskControl` mengatur motor L298N tiap **50 ms** (lihat bagian berikutnya). ESP32 utama **tidak** memproses perintah dari CAM.

## Kontrol Motor Gas / Rem (lokal di ESP32)

- **Gas (Port 3 / D35)**: idle/no-gas ≈ `2400–2500` → **0%** (`GAS_IDLE_RAW = 2450`), makin digas naik sampai `4095` → **100%** (`GAS_MAX_RAW`).
- **Rem (Port 1 / D32)**: idle **4095 → 0% rem** (dinormalisasi di kode, bukan dibaca sebagai "rem penuh"). Begitu nilai turun di bawah 4095 mulai dihitung rem%, sampai `REM_FULL_RAW = 1500` → **100% rem**. Bila idle ADC sedikit ber-noise, turunkan `REM_START_RAW` (mis. `4000`) untuk deadband.
- **Perintah motor**: `motorCmdPct = gasPct - remPct` (di-clamp `0–100%`). Contoh: gas 80% + rem 30% → motor 50%; rem penuh saat gas aktif → motor 0%.
- **PWM**: `motorCmdPct` dipetakan ke duty `0–255` pada **ENA (D25, 20 kHz)**, arah maju `IN1 = HIGH, IN2 = LOW`; duty 0 → `IN1 = IN2 = LOW` (stop). **Lepas jumper ENA** pada modul L298N.
- **Enable**: default motor aktif hanya saat **rocker ON** (`MOTOR_REQUIRE_ROCKER = true`). Set ke `false` jika ingin menguji gas/rem tanpa saklar rocker.
- Serial Monitor menampilkan `Rem(...) (x%) | Gas(...) (y%)`, `Motor cmd=z% | PWM=d/255`, dan `Transmisi=g (X=.. Y=..)`; nilai yang sama ikut terkirim ke CAM di field `motor` dan `transmisi` pada JSON/CSV ThingsBoard.

## Transmisi Joystick (X/Y → gigi)

- Sumbu joystick X = **VP / GPIO36**, Y = **VN / GPIO39** (ADC1). Tombol joystick (SW) opsional: set `PIN_JOY_SW` (mis. `5`) — default `-1` karena **D4 sudah dipakai DS18B20**.
- `bacaGigi()` (dijalankan di `TaskAnalog` tiap 100 ms) mengklasifikasi posisi dengan prioritas: sudut ekstrem dulu (gigi 5, 1, 2), lalu sisi (3, 4, R), sisanya **N** (Netral). Threshold di kalibrasi lewat `JOY_EDGE_LOW / JOY_EDGE_HIGH / JOY_CENTER / JOY_TOL_1800`.
- Gear dikirim ke ESP32-CAM sebagai field `transmisi` (huruf) + `joySw` (0/1), muncul di JSON MQTT (`"transmisi":{"gear":"...","joy_sw":...}`) dan kolom CSV `transmisi,joy_sw`.

## Troubleshooting

### 1. Upload gagal / port tidak terdeteksi
- Error `Could not open /dev/ttyUSB0: No such file or directory` berarti **port tidak ada**: ESP32 belum terhubung, kabel charge-only, atau nomor port berbeda.
- Di Linux, cek port yang muncul saat kabel dicolok:
  ```bash
  ls -l /dev/ttyUSB* /dev/ttyACM*
  lsusb | grep -iE 'cp210|ch340|1a86|10c4'
  ```
  lalu pilih port hasil tersebut di **Tools > Port** Arduino IDE (bisa `/dev/ttyUSB1`, `/dev/ttyACM0`, dll.).
- Pastikan kabel **data** (bukan charge-only) dan driver USB-serial terpasang (CP210x/CH340).
- Jika error `[Errno 16] Device or resource busy`, ada proses lain (biasanya **Serial Monitor** Arduino IDE) yang memegang port. Tutup Serial Monitor lalu cek:
  ```bash
  fuser -v /dev/ttyUSB0     # atau: lsof /dev/ttyUSB0
  kill <PID>                # hanya jika proses yakin adalah serial-monitor/terminal
  ```
  Lalu Upload ulang; buka Serial Monitor setelah upload selesai.
- Jika error `device reports readiness to read but returned no data (device disconnected or multiple access on port?)`, cek dua hal:
  1. **Multiple access**: lebih dari satu Serial Monitor / instance Arduino IDE membuka port yang sama (periksa `fuser -v /dev/ttyUSB0` — bisa muncul beberapa PID `serial-monitor`). Tutup semua Serial Monitor dan instance IDE lama, lalu Upload ulang.
  2. **Device benar-benar putus saat upload**: cek log kernel apakah CP210x/CH340 sering disconnect-reconnect:
     ```bash
     journalctl -k --since "15 minutes ago" | grep -iE 'cp210|ch340|USB disconnect'
     ```
     Bila muncul `USB disconnect` berulang, masalahnya **kabel/connector/port USB atau suplai daya**, bukan kode: ganti kabel data pendek berkwalitas, colok langsung ke port USB belakang (tanpa hub), matikan beban motor saat upload, dan periksa konektor micro-USB di board.
- Tekan/tahan tombol **BOOT** saat proses upload jika ESP32 tidak masuk bootloader otomatis.
- User harus berada di grup `dialout` agar bisa mengakses port (`sudo usermod -aG dialout $USER`, lalu logout/login).

### 2. ESP32 reset / brownout saat motor aktif
- **Jangan** menyuplai motor dari pin 5V/3.3V ESP32. Gunakan PSU eksternal untuk L298N/motor.
- Pastikan **GND common** antara ESP32, L298N, sensor, dan PSU.
- Tambahkan kapasitor decoupling pada suplai motor (mis. 100uF–1000uF) sesuai kebutuhan.

### 3. HC-SR04 selalu "out of range" / pembacaan tidak stabil
- Pastikan **Echo lewat pembagi tegangan 1k/2k** ke D19 (Echo HC-SR04 = 5V).
- Cek wiring: `Trig -> D23`, `Echo -> D19`, `VCC -> 5V`, `GND -> GND`.
- Objek terlalu dekat (<2 cm) atau terlalu jauh/menyerap suara bisa menyebabkan timeout.

### 4. DS18B20 "tidak terbaca"
- Pastikan **pull-up 4.7k** antara DATA (D4) dan **3.3V**.
- Cek urutan kaki DS18B20 (VDD/DATA/GND) sesuai varian (TO-92 vs modul).
- Pastikan VDD ke 3.3V dan GND common.

### 5. IMU tidak terdeteksi di scan I2C
- Cek wiring: `SDA -> D26`, `SCL -> D27`, VCC/GND sesuai modul.
- Pastikan alamat I2C benar dan modul mendukung tegangan 3.3V (atau level shifter bila perlu).
- Beberapa modul IMU butuh pull-up pada SDA/SCL (sering sudah ada di modul breakout).

### 6. Encoder tidak bertambah
- Cek jalur C1/C2 ke D13/D14 dan GND/ VCC encoder.
- Pastikan level sinyal encoder kompatibel 3.3V (jangan beri 5V langsung ke GPIO).
- Jika noise, pertimbangkan filter hardware/kapasitor kecil atau gunakan mode encoder quadrature (library) saat pengembangan lanjut.

### 7. Nilai ADC "loncat-loncat" / tidak akurat
- Ini wajar pada ADC ESP32 (non-linear/noisy). Gunakan rata-rata (moving average), kalibrasi, atau karakterisasi ADC.
- Pastikan sensor analog memakai referensi/GND yang sama.
- Pin ADC2 bisa konflik saat WiFi aktif; desain ini sudah memakai pin **ADC1** (D32-D36/D39) — pertahankan.

### 8. UART ESP32-CAM tidak berkomunikasi (`LINK=WAITING`)
- Pastikan **cross-over**: `ESP32 D16(RX2) <- U0T(GPIO1 TX) CAM`, `ESP32 D17(TX2) -> U0R(GPIO3 RX) CAM`.
- Samakan baud rate di kedua sisi (**115200 8N1**).
- Pastikan GND common. Kedua sisi adalah logika 3,3V (aman langsung).
- Pastikan `CAM_ENABLE_DEBUG 0` di `ESP32CAM.ino`: jika debug UART0 dinyalakan saat kabel link terpasang, log debug akan ikut terkirim ke ESP32 utama.
- Di Serial Monitor ESP32 utama harus tampil `TX frames=` bertambah tiap 1 detik dan `[CAM->ESP32] {"type":"ack",...}` bila link aktif.
- Saat flash ESP32-CAM, lepaskan dulu koneksi UART ke ESP32 utama untuk menghindari konflik.

### 9. Motor tidak berputar saat digas
- Pastikan **jumper ENA dilepas** dan D25/D18/D21 terhubung ke ENA/IN1/IN2 L298N, serta GND common dengan PSU motor.
- Cek `Rocker(D15)` di Serial Monitor: default motor hanya aktif saat **ON (>5V)**. Untuk bench test tanpa rocker, set `MOTOR_REQUIRE_ROCKER = false`.
- Pastikan `Gas(Port3/D35)` naik di atas `GAS_IDLE_RAW` (2450). Kalibrasi `GAS_IDLE_RAW` / `GAS_MAX_RAW` bila potensiometer tidak mencapai 2450–4095.
- Bila rem terasa mengurangi gas terlalu awal, cek `Rem(Port1/D32)` (4095 = 0% rem) dan atur `REM_START_RAW` / `REM_FULL_RAW`.

### 10. Saklar rocker D15 (Vin > 5V = ON, Vin < 5V = OFF) tidak terdeteksi / salah status
- **WAJIB pembagi tegangan 10 kΩ (atas) / 3,3 kΩ (bawah)** sebelum D15 (rasio 0,248): 5V → 1,24V, 12V → 2,98V di ADC. **Jangan pernah menempelkan >3,3V langsung ke GPIO ESP32** (merusak pin).
- **Jangan pakai pembagi lama 1k/1,2k** untuk threshold ini: pada Vin > 5V, tegangan ke D15 bisa melewati 3,3V dan merusak ESP32.
- Ubah `ROCKER_R_TOP_KOHM` / `ROCKER_R_BOT_KOHM` di kode sesuai resistor yang benar-benar terpasang; pastikan `Vin_maks × rasio ≤ 3,3V`.
- D15 dibaca via **ADC2_CH3**; `ROCKER_ON_THRESHOLD` dihitung otomatis dari `ROCKER_ON_VOLTAGE = 5.0f`. Karena ADC ESP32 non-linear, kalibrasi dengan melihat `Vin=` di Serial Monitor saat kondisi OFF dan ON, lalu sesuaikan `ROCKER_ON_VOLTAGE` / `ADC_REF_VOLT` bila perlu.
- Pastikan **WiFi tidak dipakai** (kode ini tidak memakai WiFi), karena ADC2 bentrok dengan WiFi.
- GPIO15 adalah strapping pin; **HIGH saat boot adalah kondisi normal** (default internal pull-up), jadi sinyal yang sudah dibagi aman untuk boot.

### 11. Task RTOS restart / `Guru Meditation Error` / stack overflow
- Periksa ukuran stack di `xTaskCreatePinnedToCore(...)`; naikkan (mis. 3072 → 4096 byte) bila serial monitor melaporkan `Stack canary watchpoint triggered`.
- Jangan memanggil `delay()` lama di dalam task; pakai `vTaskDelay()` / `vTaskDelayUntil()` agar task lain tetap jalan.
- Jangan mengakses `Wire`, `OneWire`, `analogRead()`, `Serial2`, atau `Serial` dari task yang bukan pemiliknya tanpa mutex — gunakan `stateMutex` / `printMutex`.
- Enable **Tools → Core Debug Level → Info** jika ingin melihat detail watchdog.

## Catatan Keamanan Hardware

- **Jangan** masukkan >3,3V langsung ke GPIO ESP32 (termasuk Echo HC-SR04 dan jalur saklar D15 yang kini bisa >5V).
- Gunakan **common ground** untuk semua modul.
- Periksa ulang polaritas PSU sebelum menyalakan rangkaian.

## Langkah Lanjut (saran)

- Isi `WIFI_SSID`, `WIFI_PASS`, dan `TB_TOKEN` di `ESP32CAM/ESP32CAM.ino` (dan `TB_HOST` sesuai region ThingsBoard).
- Tambahkan driver IMU spesifik (mis. MPU6050/ADXL345) di `taskIMU` sesuai modul yang dipakai.
- Implementasikan pembacaan encoder quadrature (A/B) jika tersedia untuk arah & resolusi.
- Pisahkan konfigurasi pin ke `config.h` jika proyek berkembang.
