# ESP32-CAM Blackbox — Komunikasi, RTC, SD Card, MQTT ThingsBoard + Kamera

Proyek ini berisi kode untuk **ESP32-CAM (AI-Thinker)** yang berfungsi sebagai node penerima/logger:

- Komunikasi UART dengan **ESP32 DevKit V1**
- Membaca waktu dari modul **RTC DS3231** (I2C)
- Menerima data dari ESP32 DevKit V1
- Menyimpan data ke **SD Card** (SD_MMC, mode 1-bit)
- Mengirim data ke **MQTT ThingsBoard** (telemetry)
- **Menangkap gambar** dengan kamera ESP32-CAM, menyimpan ke SD, dan mengirim ke MQTT (base64)

> Status: template awal. **Pin perlu disesuaikan** dengan wiring aktual Anda.

## Struktur file

```
Code/
├── ESPCAM/
│   └── ESPCAM.ino        # Kode utama ESP32-CAM
├── buatkan codingan komunikasi.txt  # Spesifikasi kebutuhan
└── README.md             # Dokumen ini (setup + troubleshooting)
```

## Kebutuhan library (Arduino IDE)

Install lewat *Library Manager*:

- **RTClib** (Adafruit) — RTC DS3231/DS1307
- **PubSubClient** (Nick O'Leary) — MQTT
- **ArduinoJson** (Benoit Blanchon, v6/v7) — payload JSON
- Board: **esp32 by Espressif** (Board Manager)

Pilih board: **AI Thinker ESP32-CAM**.

## Konfigurasi yang wajib diisi

Buka `ESPCAM/ESPCAM.ino` dan sesuaikan bagian `KONFIGURASI WIFI & THINGSBOARD`:

```cpp
const char* WIFI_SSID     = "NAMA_WIFI_ANDA";
const char* WIFI_PASSWORD = "PASSWORD_WIFI_ANDA";
const char* MQTT_SERVER   = "mqtt.eu.thingsboard.cloud"; // EU cloud (atau thingsboard.cloud / IP lokal)
const uint16_t MQTT_PORT  = 1883;
const char* TB_TOKEN      = "TOKEN_DEVICE_THINGSBOARD";
```

Untuk proyek ini, device ThingsBoard yang dipakai:
- **Device ID:** `abee81f0-feb0-11f1-8237-c7b0b2d5fcb8`
- **Access Token:** `nE3xbdfngsomrjusN8RU`
- **MQTT host:** `mqtt.eu.thingsboard.cloud:1883`

Cara ambil token ThingsBoard:
1. Login ThingsBoard.
2. **Devices** → pilih/buat device → **Details**.
3. **Copy access token** → tempel ke `TB_TOKEN`.

## Konfigurasi pin (PENTING)

Semua pin ada di bagian `KONFIGURASI PIN` di `ESPCAM.ino`. Sesuaikan dengan wiring Anda.

Default di kode (template):

| Fungsi | Pin | Catatan |
|---|---:|---|
| UART2 RX (dari TX DevKit) | GPIO 14 | **Bentrok dengan SD_MMC CLK** |
| UART2 TX (ke RX DevKit) | GPIO 15 | **Bentrok dengan SD_MMC CMD** |
| I2C SDA (RTC) | GPIO 13 | Cek bentrok dengan SD |
| I2C SCL (RTC) | GPIO 12 | Cek bentrok dengan SD/flash |
| SD_MMC 1-bit | CLK=14, CMD=15, D0=2 | Default SD_MMC |

### ⚠️ Konflik pin default (harus diselesaikan)

Konfigurasi default **sengaja menunjukkan kebutuhan** tapi **bentrok**: UART2 (14/15) memakai pin yang sama dengan SD_MMC (CLK=14, CMD=15). Anda harus memilih salah satu strategi:

1. **Pindahkan UART2 ke pin lain yang aman** (rekomendasi), lalu biarkan SD_MMC 1-bit di pin default.
   - Contoh alternatif (uji sesuai board Anda): RX=3, TX=1 hanya untuk debug (tidak aman saat upload), atau gunakan pin GPIO yang tersedia dan tidak dipakai kamera/SD.
   - Pastikan pin yang dipilih tidak dipakai oleh kamera/PSRAM/flash.
2. **Gunakan SD SPI (library `SD.h`)** dengan pin SPI custom, sehingga UART2 bisa di 14/15.
3. **Gunakan dua UART/strategi lain** (mis. ESP-NOW/serial via pin berbeda) — butuh penyesuaian kode.

Karena ini bergantung wiring fisik, kode dibiarkan sebagai template dan pin ditandai untuk disesuaikan.

## Format data dari ESP32 DevKit V1

Kirim satu baris per data (akhiri dengan `\n`). Format yang didukung:

1. **JSON** (disarankan):
   ```
   {"id":"devkit01","temp":28.5,"hum":70}
   ```
2. **CSV**:
   ```
   devkit01,28.5,70
   ```
3. **String bebas** (akan disimpan/dikirim sebagai `data_raw`).

ESP32-CAM akan membalas ACK lewat UART:
- `ACK:OK` → tersimpan & terkirim MQTT
- `ACK:SAVED_LOCAL` → tersimpan ke SD, tapi MQTT gagal

## Cara kerja singkat

1. Boot → init UART, RTC, SD, kamera, WiFi, MQTT.
2. Loop: jaga koneksi WiFi/MQTT, baca UART.
3. Saat ada baris data dari DevKit:
   - Ambil timestamp dari RTC (atau fallback `NO_RTC+<detik>` jika RTC gagal).
   - Simpan ke SD (`/data_log.csv`, format CSV).
   - Publish telemetry ke ThingsBoard topic `v1/devices/me/telemetry`.
4. Saat ada perintah `CAPTURE` (via UART) atau trigger MQTT/auto:
   - Ambil gambar JPEG dari kamera.
   - Simpan ke SD sebagai `/img_YYYYMMDD_HHMMSS.jpg` (jika aktif).
   - Kirim ke MQTT ThingsBoard sebagai JSON berisi gambar base64 (jika aktif).
5. Heartbeat status tiap 30 detik di Serial Monitor (termasuk status CAM).

## Output ke ThingsBoard

Payload telemetry sensor (contoh, dari DevKit via UART):

```json
{
  "device_id": "devkit01",
  "timestamp": "2026-12-22 10:30:00",
  "rssi": -55,
  "data": {"id":"devkit01","temp":28.5,"hum":70},
  "id": "devkit01",
  "temp": 28.5,
  "hum": 70
}
```

Jika payload dari DevKit adalah JSON, field-nya juga disalin ke level atas agar mudah dipakai di widget ThingsBoard. Jika bukan JSON, field menjadi `data_raw`.

Contoh test kirim manual ke ThingsBoard (sesuai device ini):

```bash
mosquitto_pub -d -q 1 -h mqtt.eu.thingsboard.cloud -p 1883 -t v1/devices/me/telemetry -u "nE3xbdfngsomrjusN8RU" -m '{"temperature":25}'
```

Payload gambar (contoh, dikirim ke topik telemetry yang sama):

```json
{
  "device_id": "esp32cam01",
  "timestamp": "2026-12-22 10:30:00",
  "rssi": -55,
  "image_format": "jpeg",
  "image_size": 12345,
  "image": "<base64_jpeg>"
}
```

Catatan: gambar dikirim sebagai base64 di dalam JSON MQTT. Karena ukuran besar, atur resolusi/quality agar muat di buffer MQTT (`MQTT_BUFFER_SIZE`).

## Troubleshooting

### 1. Gagal upload / "Failed to connect"
- Pastikan board: **AI Thinker ESP32-CAM**.
- Tekan & tahan tombol **IO0/BOOT** saat proses upload (tergantung board USB-TTL).
- **Lepaskan kabel RX/TX eksternal** (DevKit/RTC sharing) saat upload.
- Gunakan baud upload 115200 (atau 460800 jika stabil).
- Cek kabel USB-TTL: TX→RX, RX→TX, GND common, 5V stabil.

### 2. Bootloop / brownout / restart terus
- ESP32-CAM sensitif daya. Gunakan suplai **5V yang kuat** (>= 1A).
- Hindari power hanya dari USB-TTL lemah.
- Tambah kapasitor 100–470uF di VCC-GND jika perlu.
- Lepas SD Card saat tes awal untuk isolasi masalah.

### 3. WiFi tidak connect
- Pastikan SSID/password benar (case-sensitive).
- Gunakan WiFi 2.4 GHz (ESP32 tidak support 5 GHz).
- Cek jarak sinyal / hotspot.
- Pantau Serial Monitor 115200 untuk status `Menghubungkan WiFi...`.

### 4. MQTT gagal connect (rc code)
- `rc=-2`: network gagal — cek WiFi, DNS, firewall, alamat server.
- `rc=5`: not authorized — **token ThingsBoard salah**.
- `rc=-4`: timeout — server tidak bisa dijangkau/port diblok.
- Pastikan `MQTT_SERVER` dan `MQTT_PORT` benar.
  - ThingsBoard Cloud: `thingsboard.cloud`, port `1883`.
  - Lokal: IP server, port `1883` (default).
- Pastikan token dipakai sebagai **username** (kode sudah benar), password kosong.

### 5. Data tidak masuk ke dashboard ThingsBoard
- Cek device token sudah benar.
- Buka **Devices → Latest telemetry** untuk memastikan data masuk.
- Pastikan topik: `v1/devices/me/telemetry`.
- Pastikan payload JSON valid (lihat Serial log "Telemetry terkirim").
- Cek waktu device (kalau timestamp aneh, lihat RTC).

### 6. RTC tidak terbaca
- Cek wiring SDA/SCL sesuai `I2C_SDA/I2C_SCL`.
- Cek alamat I2C (umumnya DS3231 = `0x68`). Bisa scan I2C untuk memastikan.
- Pastikan modul RTC dapat VCC 3.3V dan GND common.
- Baterai coin-cell RTC terpasang (untuk menjaga waktu saat mati).
- Jika log: `RTC tidak ditemukan` → wiring/alamat salah.

### 7. SD Card gagal mount / gagal tulis
- Format SD ke **FAT32**.
- Gunakan kartu <= 32GB untuk kompatibilitas terbaik.
- Cek wiring/pin SD_MMC (mode 1-bit: D0, CLK, CMD).
- Jangan pakai pin SD untuk fungsi lain (lihat konflik pin di atas).
- Jika "Gagal membuka file log untuk append": kartu mungkin penuh/corrupt; coba kartu lain.
- Pastikan SD_MMC 1-bit (`SD_MMC.begin("/sdcard", true)`).

### 8. Data UART tidak masuk / karakter aneh
- **Baud harus sama** di kedua sisi (`UART_BAUD`, default 9600).
- Pastikan wiring silang: TX DevKit → RX ESP32-CAM, RX DevKit ← TX ESP32-CAM.
- **GND harus common** antara ESP32-CAM dan DevKit V1.
- Jangan pakai pin yang bentrok dengan upload/SD.
- Kirim data diakhiri newline (`\n`).
- Cek level tegangan (keduanya 3.3V logic, aman).

### 9. Konflik SD_MMC vs UART (paling umum di desain ini)
- Gejala: SD gagal mount saat UART aktif, atau UART kacau saat SD aktif.
- Penyebab: pin dipakai bersama (default 14/15).
- Solusi: pilih strategi pin di bagian "Konflik pin default" di atas.

### 10. Waktu/timestamp salah
- Jika RTC kehilangan daya: kode akan set ke waktu kompilasi (sekali).
- Ganti baterai RTC.
- Untuk akurasi lebih tinggi: sinkronkan RTC via NTP saat WiFi connect (bisa ditambahkan).

### 11. Kamera gagal init / gambar gagal
- Pastikan board **AI Thinker ESP32-CAM** dan pin kamera tidak diubah.
- Kamera memakai banyak pin; jangan bentrok dengan RTC/UART/SD.
- Jika `PSRAM tidak terdeteksi`: turunkan resolusi (kode otomatis pakai QQVGA).
- Error saat capture (`fb null`): cek suplai daya (kamera butuh arus saat capture), tambahkan delay setelah init, atau turunkan `frame_size`.
- Jika brownout saat capture: pakai suplai 5V kuat, tambah kapasitor.

### 12. Gambar tidak terkirim ke MQTT
- Payload gambar base64 besar. Pastikan `MQTT_BUFFER_SIZE` cukup (default 65536).
- Kecilkan `CAPTURE_FRAME_SIZE` (mis. `FRAMESIZE_QQVGA`/`FRAMESIZE_QVGA`) dan naikkan `CAPTURE_JPEG_QUALITY` (angka lebih besar = kualitas lebih rendah, file lebih kecil).
- Broker/ThingsBoard bisa menolak payload besar; cek limit broker.
- Pastikan WiFi stabil dan MQTT masih connected (`MQTT=OK` di heartbeat).
- Untuk gambar besar, pertimbangkan kirim via HTTP/endpoint file alih-alih MQTT telemetry.

## Capture gambar (kamera)

Konfigurasi di `ESPCAM.ino`:

```cpp
const bool AUTO_CAPTURE_ENABLED         = false;  // true = capture otomatis berkala
const unsigned long CAPTURE_INTERVAL_MS = 60000;  // interval auto-capture
const framesize_t CAPTURE_FRAME_SIZE    = FRAMESIZE_QVGA;
const int CAPTURE_JPEG_QUALITY          = 12;     // lebih kecil = lebih bagus & lebih besar
const bool SAVE_IMAGE_TO_SD             = true;
const bool SEND_IMAGE_TO_MQTT           = true;
const size_t MQTT_BUFFER_SIZE           = 65536;  // buffer payload MQTT
```

Cara trigger capture:
- **Dari DevKit via UART:** kirim baris `CAPTURE` (atau `{"cmd":"capture"}`).
- **Dari MQTT:** publish pesan berisi `capture` ke topik RPC/yang di-subscribe (template callback sudah mendeteksi kata `capture`; sesuaikan topik subscribe sesuai kebutuhan).
- **Otomatis:** set `AUTO_CAPTURE_ENABLED = true`.

Hasil capture:
- Disimpan ke SD: `/img_YYYYMMDD_HHMMSS.jpg`
- Dikirim ke MQTT ThingsBoard (telemetry) sebagai field `image` (base64 JPEG)
- Balasan ke DevKit via UART: `IMG:SAVED:MQTTOK` (atau kombinasi status)

## Yang bisa dikembangkan berikutnya

- Sinkronisasi waktu RTC dari NTP saat WiFi tersedia.
- Format payload ThingsBoard dengan field terpisah per sensor.
- Buffer/retry antrian jika MQTT down (tulis "pending" lalu flush).
- OTA update.
- Mode deep sleep untuk hemat daya.
- Penanganan RPC/atribut ThingsBoard (kontrol dari dashboard) yang lebih lengkap.
- Upload gambar via HTTP ke ThingsBoard/endpoint lain (lebih efisien untuk file besar).

## Catatan keamanan

- Jangan commit `WIFI_PASSWORD` dan `TB_TOKEN` asli ke repo publik.
- Pertimbangkan pakai file `secrets.h` yang di-ignore git untuk kredensial.
