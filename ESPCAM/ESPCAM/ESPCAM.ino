/*
  ESP32-CAM - Komunikasi + RTC + SD Card + MQTT ThingsBoard + Kamera
  -------------------------------------------------------------------
  Fungsi utama (sesuai kebutuhan proyek):
  - Komunikasi UART dengan ESP32 DevKit V1
  - Membaca waktu dari modul RTC (DS3231 / DS1307 via I2C)
  - Menerima data dari ESP32 DevKit V1
  - Menyimpan data ke SD Card
  - Mengirim data ke MQTT ThingsBoard
  - Menangkap gambar (kamera ESP32-CAM) dan mengirim ke MQTT + simpan SD

  CATATAN PENTING:
  - Pin bisa disesuaikan di bagian "KONFIGURASI PIN".
  - Untuk ESP32-CAM AI-Thinker, SD_MMC 1-bit mode direkomendasikan.
  - Jika upload gagal, lepaskan kabel RX/TX serial eksternal saat flashing.
  - Lepas jumper IO0-GND setelah upload, lalu tekan RST.

  Library yang dibutuhkan (Arduino IDE / PlatformIO):
  - RTClib (Adafruit)
  - PubSubClient (Nick O'Leary)
  - ArduinoJson (Benoit Blanchon) v6+
  - Board: ESP32 by Espressif (pilih "AI Thinker ESP32-CAM")
*/

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include "RTClib.h"
#include "FS.h"
#include "SD_MMC.h"
#include <ArduinoJson.h>
#include "esp_camera.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ============================================================
// KONFIGURASI WIFI & THINGSBOARD
// ============================================================
const char* WIFI_SSID     = "DihKoqAku?";
const char* WIFI_PASSWORD = "BocilTuyul30";

// ThingsBoard Cloud EU: mqtt.eu.thingsboard.cloud:1883
// ThingsBoard Cloud default: thingsboard.cloud
// ThingsBoard lokal: ganti dengan IP server, contoh "192.168.1.100"
const char* MQTT_SERVER   = "mqtt.eu.thingsboard.cloud";
const uint16_t MQTT_PORT  = 1883;

// Token akses device dari ThingsBoard (Device -> Details -> Copy access token)
// Device ID (ThingsBoard): abee81f0-feb0-11f1-8237-c7b0b2d5fcb8
const char* TB_TOKEN      = "nE3xbdfngsomrjusN8RU";
const char* TB_CLIENT_ID  = "abee81f0-feb0-11f1-8237-c7b0b2d5fcb8"; // gunakan Device ID / unik

// Topik ThingsBoard untuk telemetry
const char* TB_TELEMETRY_TOPIC = "v1/devices/me/telemetry";

// ============================================================
// KONFIGURASI PIN (SESUAIKAN DI SINI)
// ============================================================
// --- UART ke ESP32 DevKit V1 ---
// ESP32-CAM punya UART0 (USB/Serial) dan UART2.
// Hindari GPIO 1/3 jika sedang pakai USB-UART untuk upload/debug.
// Contoh aman (sesuaikan dengan wiring Anda):
//
// Referensi wiring dari tabel proyek:
//   ESP32-CAM U0T -> DevKit RX2 (D16)
//   ESP32-CAM U0R -> DevKit TX2 (D17)
// Jika pakai U0T/U0R (GPIO1/3), jangan pakai Serial debug bersamaan.
// Sesuaikan RXD2/TXD2 dengan pin fisik yang benar-benar Anda pakai.
#define RXD2 14  // RX ESP32-CAM  <- TX DevKit V1
#define TXD2 15  // TX ESP32-CAM  -> RX DevKit V1
#define UART_BAUD 9600

// --- I2C untuk RTC DS3231 ---
// Default Wire: SDA=21, SCL=22 pada banyak board ESP32,
// tapi pada ESP32-CAM pin ini perlu dicek karena beberapa bentrok dengan SD.
// Sesuaikan sesuai modul/wiring Anda.
#define I2C_SDA 13
#define I2C_SCL 12

// --- SD Card (SD_MMC) ---
// mode 1-bit memakai pin: CMD=15, CLK=14, D0=2
// PERHATIAN: pin SD_MMC bisa bentrok dengan UART di atas.
// Pilih salah satu strategi:
//   1) Pakai SD_MMC 1-bit DAN pindahkan UART ke pin lain (mis. RX=3,TX=1 hanya untuk test,
//      atau gunakan GPIO lain yang tersedia).
//   2) Pakai SPI SD (library SD.h) dengan pin SPI custom.
// Di bawah ini contoh default 1-bit; sesuaikan sebelum pakai.
#define SD_MMC_1BIT true

// --- LED indikator (opsional) ---
// GPIO 33 = LED merah built-in ESP32-CAM AI-Thinker (active LOW)
#define LED_PIN 33
#define LED_ON  LOW
#define LED_OFF HIGH

// --- Pin kamera AI-Thinker (umumnya jangan diubah) ---
#define CAM_PWDN_GPIO_NUM     32
#define CAM_RESET_GPIO_NUM    -1
#define CAM_XCLK_GPIO_NUM      0
#define CAM_SIOD_GPIO_NUM     26
#define CAM_SIOC_GPIO_NUM     27
#define CAM_Y9_GPIO_NUM       35
#define CAM_Y8_GPIO_NUM       34
#define CAM_Y7_GPIO_NUM       39
#define CAM_Y6_GPIO_NUM       36
#define CAM_Y5_GPIO_NUM       21
#define CAM_Y4_GPIO_NUM       19
#define CAM_Y3_GPIO_NUM       18
#define CAM_Y2_GPIO_NUM        5
#define CAM_VSYNC_GPIO_NUM    25
#define CAM_HREF_GPIO_NUM     23
#define CAM_PCLK_GPIO_NUM     22

// ============================================================
// KONFIGURASI UMUM
// ============================================================
const unsigned long WIFI_RETRY_MS      = 10000;
const unsigned long MQTT_RETRY_MS      = 5000;
const unsigned long SENSOR_READ_MS     = 2000;  // interval pembacaan/pengiriman
const unsigned long SERIAL_TIMEOUT_MS  = 1000;
const char* LOG_FILE_PATH              = "/data_log.jsonl"; // JSON Lines (1 objek JSON per baris)
const char* LOG_HEADER                 = ""; // tidak dipakai untuk JSONL

// --- Kamera / Capture ---
const bool AUTO_CAPTURE_ENABLED         = false;  // true = ambil gambar otomatis berkala
const unsigned long CAPTURE_INTERVAL_MS = 60000;  // interval capture otomatis (ms)
const framesize_t CAPTURE_FRAME_SIZE    = FRAMESIZE_QVGA; // QQVGA/VGA/SVGA/UXGA dll
const int CAPTURE_JPEG_QUALITY          = 12;     // 10-63 (lebih kecil = lebih bagus & lebih besar)
const bool SAVE_IMAGE_TO_SD             = true;   // simpan foto ke SD
const bool SEND_IMAGE_TO_MQTT           = true;   // kirim foto ke MQTT (base64)
const size_t MQTT_BUFFER_SIZE           = 65536;  // buffer MQTT untuk payload gambar (bytes)

// ============================================================
// OBJEK GLOBAL
// ============================================================
WiFiClient espClient;
PubSubClient mqtt(espClient);
RTC_DS3231 rtc;

bool rtcReady    = false;
bool sdReady     = false;
bool cameraReady = false;
bool rtcWarned   = false;

unsigned long lastWifiAttempt = 0;
unsigned long lastMqttAttempt = 0;
unsigned long lastProcessMs   = 0;
unsigned long lastCaptureMs   = 0;

String serialBuffer = "";

// Struktur data yang diterima dari DevKit
struct SensorData {
  String deviceId;
  String rawPayload;   // payload asli dari DevKit (CSV/JSON/string)
  String timestamp;    // waktu dari RTC
  int rssi;
  bool valid;
};

SensorData lastData;

// ============================================================
// UTILITAS LED & LOG SERIAL
// ============================================================
void blinkLed(uint8_t times, uint16_t delayMs = 120) {
  pinMode(LED_PIN, OUTPUT);
  for (uint8_t i = 0; i < times; i++) {
    digitalWrite(LED_PIN, LED_ON);
    delay(delayMs);
    digitalWrite(LED_PIN, LED_OFF);
    delay(delayMs);
  }
}

void logInfo(const String& msg) {
  Serial.print("[INFO] ");
  Serial.println(msg);
}

void logWarn(const String& msg) {
  Serial.print("[WARN] ");
  Serial.println(msg);
}

void logError(const String& msg) {
  Serial.print("[ERR ] ");
  Serial.println(msg);
}

// ============================================================
// WIFI
// ============================================================
void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  unsigned long now = millis();
  if (now - lastWifiAttempt < WIFI_RETRY_MS && lastWifiAttempt != 0) return;
  lastWifiAttempt = now;

  logInfo("Menghubungkan WiFi ke: " + String(WIFI_SSID));
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  // Tunggu sebentar (non-blocking totalnya dibatasi loop)
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 5000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    logInfo("WiFi terhubung. IP: " + WiFi.localIP().toString());
    blinkLed(2, 80);
  } else {
    logWarn("WiFi belum terhubung. Akan coba lagi.");
  }
}

// ============================================================
// MQTT / THINGSBOARD
// ============================================================
volatile bool captureRequested = false;
String captureTrigger = "mqtt";

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  // Handler untuk pesan masuk (RPC/atribut) jika dibutuhkan nanti.
  String msg;
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  logInfo("MQTT masuk [" + String(topic) + "]: " + msg);

  // Perintah sederhana via MQTT: {"cmd":"capture"} atau "capture"
  String lower = msg;
  lower.toLowerCase();
  if (lower.indexOf("capture") >= 0) {
    logInfo("Perintah capture diterima via MQTT.");
    captureTrigger = "mqtt";
    captureRequested = true; // dieksekusi di loop utama
  }
}

void connectMQTT() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (mqtt.connected()) return;

  unsigned long now = millis();
  if (now - lastMqttAttempt < MQTT_RETRY_MS && lastMqttAttempt != 0) return;
  lastMqttAttempt = now;

  mqtt.setServer(MQTT_SERVER, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(MQTT_BUFFER_SIZE); // penting untuk payload gambar base64

  logInfo("Menghubungkan MQTT ke ThingsBoard...");
  // ThingsBoard: username = token, password = kosong/null
  bool ok = mqtt.connect(TB_CLIENT_ID, TB_TOKEN, NULL);
  if (ok) {
    logInfo("MQTT terhubung ke ThingsBoard.");
    // Subscribe RPC jika diperlukan:
    // mqtt.subscribe("v1/devices/me/rpc/request/+");
    blinkLed(3, 60);
  } else {
    logError("MQTT gagal, rc=" + String(mqtt.state()) + " (5=auth gagal, -2=network)");
  }
}

bool publishToThingsBoard(const SensorData& data) {
  if (!mqtt.connected()) {
    logWarn("MQTT tidak terhubung, publish dibatalkan.");
    return false;
  }

  // Payload JSON untuk ThingsBoard telemetry.
  // Struktur rapi: metadata ESP32-CAM + objek "data" (payload asli DevKit).
  // Jika payload DevKit adalah JSON, field top-level juga disalin agar mudah
  // dipakai di widget ThingsBoard (mis. temp_c, dist_cm, enc, adc, ctrl).
  StaticJsonDocument<1536> doc;
  doc["device_id"] = data.deviceId; // sumber data (DevKit)
  doc["timestamp"] = data.timestamp; // waktu RTC ESP32-CAM
  doc["rssi"]      = data.rssi;      // RSSI WiFi ESP32-CAM

  StaticJsonDocument<1024> nested;
  DeserializationError err = deserializeJson(nested, data.rawPayload);
  if (!err) {
    // Simpan payload asli sebagai objek "data" (struktur modul tetap rapi)
    doc["data"] = nested.as<JsonVariant>();

    // Salin juga field top-level untuk kemudahan dashboard ThingsBoard
    for (JsonPair kv : nested.as<JsonObject>()) {
      const char* key = kv.key().c_str();
      if (strcmp(key, "device_id") != 0 && strcmp(key, "timestamp") != 0 && strcmp(key, "rssi") != 0) {
        doc[key] = kv.value();
      }
    }
  } else {
    // Bukan JSON valid: kirim sebagai data_raw agar tetap tercatat
    doc["data_raw"] = data.rawPayload;
  }

  char buffer[1536];
  size_t n = serializeJson(doc, buffer, sizeof(buffer));
  if (n == 0) {
    logError("Gagal serialize JSON (buffer penuh?).");
    return false;
  }

  bool ok = mqtt.publish(TB_TELEMETRY_TOPIC, buffer);
  if (ok) {
    logInfo("Telemetry terkirim: " + String(buffer));
  } else {
    logError("Gagal publish telemetry.");
  }
  return ok;
}

// ============================================================
// BASE64 (untuk kirim gambar via MQTT JSON)
// ============================================================
static const char BASE64_CHARS[] =
  "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
  "abcdefghijklmnopqrstuvwxyz"
  "0123456789+/";

size_t base64EncodedLen(size_t inputLen) {
  return ((inputLen + 2) / 3) * 4;
}

// Encode bytes ke base64 dan langsung tulis ke MQTT stream (chunked).

// Implementasi base64 streaming yang benar
size_t mqttPublishImageBase64(const uint8_t* jpgBuf, size_t jpgLen,
                              const String& deviceId, const String& timestamp, int rssi) {
  if (!mqtt.connected()) {
    logWarn("MQTT tidak terhubung, gambar tidak dikirim.");
    return 0;
  }

  // Bangun prefix dan suffix JSON
  String prefix = "{\"device_id\":\"" + deviceId + "\",";
  prefix += "\"timestamp\":\"" + timestamp + "\",";
  prefix += "\"rssi\":" + String(rssi) + ",";
  prefix += "\"image_format\":\"jpeg\",";
  prefix += "\"image_size\":" + String((unsigned long)jpgLen) + ",";
  prefix += "\"image\":\"";

  const char* suffix = "\"}";

  size_t b64Len = base64EncodedLen(jpgLen);
  size_t totalLen = prefix.length() + b64Len + strlen(suffix);

  logInfo("Mulai publish gambar MQTT. JPEG=" + String((unsigned long)jpgLen) +
          "B, base64=" + String((unsigned long)b64Len) +
          "B, total=" + String((unsigned long)totalLen) + "B");

  if (totalLen > MQTT_BUFFER_SIZE) {
    logError("Payload gambar melebihi MQTT_BUFFER_SIZE. Kecilkan resolusi/quality.");
    return 0;
  }

  if (!mqtt.beginPublish(TB_TELEMETRY_TOPIC, totalLen, false)) {
    logError("beginPublish gagal (buffer terlalu kecil / koneksi).");
    return 0;
  }

  // Tulis prefix
  mqtt.write((const uint8_t*)prefix.c_str(), prefix.length());

  // Tulis base64 dalam blok 3 byte -> 4 char
  size_t i = 0;
  size_t written = 0;
  char out[4];
  while (i < jpgLen) {
    uint8_t b0 = jpgBuf[i++];
    uint8_t b1 = (i < jpgLen) ? jpgBuf[i++] : 0;
    uint8_t b2 = (i < jpgLen) ? jpgBuf[i++] : 0;

    out[0] = BASE64_CHARS[b0 >> 2];
    out[1] = BASE64_CHARS[((b0 & 0x03) << 4) | ((b1 & 0xF0) >> 4)];
    out[2] = BASE64_CHARS[((b1 & 0x0F) << 2) | ((b2 & 0xC0) >> 6)];
    out[3] = BASE64_CHARS[b2 & 0x3F];

    // Padding pada blok terakhir
    size_t rem = jpgLen % 3;
    bool lastBlock = (i >= jpgLen);
    if (lastBlock && rem == 1) {
      out[2] = '=';
      out[3] = '=';
    } else if (lastBlock && rem == 2) {
      out[3] = '=';
    }

    mqtt.write((const uint8_t*)out, 4);
    written += 4;

    // Yield sesekali agar watchdog tidak reset
    if ((written % 1024) == 0) {
      delay(0);
      yield();
    }
  }

  // Tulis suffix
  mqtt.write((const uint8_t*)suffix, strlen(suffix));

  bool ok = mqtt.endPublish();
  if (ok) {
    logInfo("Gambar terkirim ke MQTT (" + String((unsigned long)written) + " chars base64).");
    return written;
  } else {
    logError("endPublish gagal saat kirim gambar.");
    return 0;
  }
}

// ============================================================
// RTC
// ============================================================
String getTimestamp() {
  if (!rtcReady) {
    // Fallback: millis sejak boot
    unsigned long ms = millis() / 1000;
    char buf[32];
    snprintf(buf, sizeof(buf), "NO_RTC+%lus", ms);
    return String(buf);
  }

  DateTime now = rtc.now();
  char buf[32];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d",
           now.year(), now.month(), now.day(),
           now.hour(), now.minute(), now.second());
  return String(buf);
}

String getTimestampForFilename() {
  if (!rtcReady) {
    unsigned long ms = millis() / 1000;
    char buf[32];
    snprintf(buf, sizeof(buf), "NO_RTC_%lu", ms);
    return String(buf);
  }
  DateTime now = rtc.now();
  char buf[32];
  snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d",
           now.year(), now.month(), now.day(),
           now.hour(), now.minute(), now.second());
  return String(buf);
}

void initRTC() {
  Wire.begin(I2C_SDA, I2C_SCL);
  if (!rtc.begin()) {
    logError("RTC tidak ditemukan. Cek wiring SDA/SCL dan alamat I2C.");
    rtcReady = false;
    return;
  }

  rtcReady = true;
  if (rtc.lostPower()) {
    logWarn("RTC kehilangan daya, set waktu ke waktu kompilasi.");
    // Set sekali ke waktu compile; sesuaikan jika perlu waktu NTP/manual.
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }

  logInfo("RTC siap. Waktu: " + getTimestamp());
}

// ============================================================
// SD CARD
// ============================================================
void initSDCard() {
  if (!SD_MMC.begin("/sdcard", SD_MMC_1BIT)) {
    logError("SD Card gagal mount. Cek kartu, format FAT32, dan wiring.");
    sdReady = false;
    return;
  }

  uint8_t cardType = SD_MMC.cardType();
  if (cardType == CARD_NONE) {
    logError("Tidak ada SD Card terdeteksi.");
    sdReady = false;
    return;
  }

  sdReady = true;
  uint64_t cardSize = SD_MMC.cardSize() / (1024 * 1024);
  logInfo("SD Card siap. Ukuran: " + String((unsigned long)cardSize) + " MB");

  // Buat file log jika belum ada (JSONL: 1 objek JSON per baris, tanpa header)
  if (!SD_MMC.exists(LOG_FILE_PATH)) {
    File f = SD_MMC.open(LOG_FILE_PATH, FILE_WRITE);
    if (f) {
      f.close();
      logInfo("File log dibuat: " + String(LOG_FILE_PATH));
    } else {
      logError("Gagal membuat file log.");
    }
  }
}

String sanitizeText(const String& input) {
  String out = input;
  out.replace("\n", " ");
  out.replace("\r", " ");
  return out;
}

bool saveToSD(const SensorData& data, const String& status) {
  if (!sdReady) {
    logWarn("SD belum siap, data tidak disimpan.");
    return false;
  }

  File f = SD_MMC.open(LOG_FILE_PATH, FILE_APPEND);
  if (!f) {
    logError("Gagal membuka file log untuk append.");
    // Coba re-init sekali
    SD_MMC.end();
    initSDCard();
    f = SD_MMC.open(LOG_FILE_PATH, FILE_APPEND);
    if (!f) return false;
  }

  // Simpan sebagai JSON Lines (1 objek JSON per baris) agar rapi & mudah diproses.
  StaticJsonDocument<1536> doc;
  doc["timestamp"] = data.timestamp;
  doc["device_id"] = data.deviceId;
  doc["rssi"]      = data.rssi;
  doc["status"]    = status;

  StaticJsonDocument<1024> nested;
  DeserializationError err = deserializeJson(nested, data.rawPayload);
  if (!err) {
    doc["data"] = nested.as<JsonVariant>(); // struktur modul (enc/adc/ctrl/imu/dst) tetap utuh
  } else {
    doc["data_raw"] = sanitizeText(data.rawPayload);
  }

  char buffer[1536];
  size_t n = serializeJson(doc, buffer, sizeof(buffer));
  bool ok = false;
  if (n > 0) {
    ok = f.println(buffer);
  } else {
    logError("Gagal serialize JSON untuk SD (buffer penuh?).");
  }
  f.close();

  if (ok) {
    logInfo("Data disimpan ke SD: " + String(buffer));
  } else {
    logError("Gagal menulis ke SD.");
  }
  return ok;
}

bool saveImageToSD(const uint8_t* buf, size_t len, const String& path) {
  if (!sdReady) {
    logWarn("SD belum siap, gambar tidak disimpan.");
    return false;
  }

  File f = SD_MMC.open(path.c_str(), FILE_WRITE);
  if (!f) {
    logError("Gagal membuka file gambar: " + path);
    return false;
  }
  size_t written = f.write(buf, len);
  f.close();

  if (written == len) {
    logInfo("Gambar disimpan ke SD: " + path + " (" + String((unsigned long)len) + " bytes)");
    return true;
  }
  logError("Tulis gambar tidak lengkap: " + String((unsigned long)written) + "/" + String((unsigned long)len));
  return false;
}

// ============================================================
// KAMERA
// ============================================================
void initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = CAM_Y2_GPIO_NUM;
  config.pin_d1       = CAM_Y3_GPIO_NUM;
  config.pin_d2       = CAM_Y4_GPIO_NUM;
  config.pin_d3       = CAM_Y5_GPIO_NUM;
  config.pin_d4       = CAM_Y6_GPIO_NUM;
  config.pin_d5       = CAM_Y7_GPIO_NUM;
  config.pin_d6       = CAM_Y8_GPIO_NUM;
  config.pin_d7       = CAM_Y9_GPIO_NUM;
  config.pin_xclk     = CAM_XCLK_GPIO_NUM;
  config.pin_pclk     = CAM_PCLK_GPIO_NUM;
  config.pin_vsync    = CAM_VSYNC_GPIO_NUM;
  config.pin_href     = CAM_HREF_GPIO_NUM;
  config.pin_sccb_sda = CAM_SIOD_GPIO_NUM;
  config.pin_sccb_scl = CAM_SIOC_GPIO_NUM;
  config.pin_pwdn     = CAM_PWDN_GPIO_NUM;
  config.pin_reset    = CAM_RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  // Pengaturan kualitas/ukuran
  if (psramFound()) {
    config.frame_size   = CAPTURE_FRAME_SIZE;
    config.jpeg_quality = CAPTURE_JPEG_QUALITY;
    config.fb_count     = 2;
    config.fb_location  = CAMERA_FB_IN_PSRAM;
    logInfo("PSRAM terdeteksi. Kamera pakai frame buffer PSRAM.");
  } else {
    config.frame_size   = FRAMESIZE_QQVGA;
    config.jpeg_quality = 15;
    config.fb_count     = 1;
    config.fb_location  = CAMERA_FB_IN_DRAM;
    logWarn("PSRAM tidak terdeteksi. Kamera pakai resolusi kecil (QQVGA).");
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    logError("Inisialisasi kamera gagal. err=0x" + String((unsigned int)err, HEX));
    cameraReady = false;
    return;
  }

  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    // Penyesuaian opsional untuk AI-Thinker (bisa diubah sesuai kebutuhan)
    s->set_brightness(s, 0);     // -2..2
    s->set_contrast(s, 0);       // -2..2
    s->set_saturation(s, 0);     // -2..2
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_gain_ctrl(s, 1);
    s->set_lenc(s, 1);
  }

  cameraReady = true;
  logInfo("Kamera siap.");
}

bool captureAndSendImage(const String& triggerSource) {
  if (!cameraReady) {
    logError("Kamera belum siap, capture dibatalkan.");
    return false;
  }

  logInfo("Mengambil gambar... (trigger=" + triggerSource + ")");

  // Buang frame lama agar dapat frame terbaru
  camera_fb_t* fb = esp_camera_fb_get();
  if (fb) {
    esp_camera_fb_return(fb);
    fb = NULL;
  }

  fb = esp_camera_fb_get();
  if (!fb) {
    logError("Gagal mengambil gambar (fb null).");
    return false;
  }

  logInfo("Gambar diambil: " + String((unsigned long)fb->len) + " bytes, " +
          String(fb->width) + "x" + String(fb->height));

  String ts = getTimestamp();
  String tsFile = getTimestampForFilename();
  String filename = "/img_" + tsFile + ".jpg";
  bool saved = false;
  bool sent  = false;

  // Simpan ke SD
  if (SAVE_IMAGE_TO_SD) {
    saved = saveImageToSD(fb->buf, fb->len, filename);
  }

  // Kirim ke MQTT (base64 JSON) seperti data lainnya
  if (SEND_IMAGE_TO_MQTT) {
    if (!mqtt.connected()) {
      connectMQTT();
    }
    String deviceId = "esp32cam01";
    sent = mqttPublishImageBase64(fb->buf, fb->len, deviceId, ts, (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0) > 0;
  }

  // Catat event capture ke log CSV
  SensorData meta;
  meta.deviceId = "esp32cam01";
  meta.rawPayload = "image=" + filename + " size=" + String((unsigned long)fb->len);
  meta.timestamp = ts;
  meta.rssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
  meta.valid = true;
  String status = String("capture_") + (saved ? "saved" : "nosd") + "_" + (sent ? "mqttok" : "mqttfail");
  saveToSD(meta, status);

  esp_camera_fb_return(fb);

  // Kirim info balik ke DevKit
  String ack = "IMG:" + String(saved ? "SAVED" : "NOSAVE") + ":" + String(sent ? "MQTTOK" : "MQTTFAIL") + "\n";
  Serial2.print(ack);

  blinkLed(sent ? 2 : 1, 60);
  return saved || sent;
}

// ============================================================
// KOMUNIKASI UART DENGAN DEVKIT V1
// ============================================================
// Format yang diharapkan dari DevKit (salah satu):
//   1) JSON (disarankan, sesuai modul):
//      {
//        "src": "ESP32_MAIN",
//        "seq": 12,
//        "ms": 123456,
//        "enc":  { "c1": 120, "d1": 4, "c2": 118, "d2": 4 },
//        "dist_cm": 25.40,
//        "temp_c": 28.50,
//        "imu":  { "ok": true, "count": 1 },
//        "adc":  { "ldr": 1830, "joyx": 2048, "joyy": 2035, "setir": 2100, "gas": 3000, "rem": 120 },
//        "ctrl": { "rocker": true, "rocker_v": 5.20, "pwm": 187, "dir": "FWD" }
//      }
//      Catatan: dist_cm / temp_c boleh null jika sensor tidak terbaca.
//   2) CSV : devkit01,28.5,70
//   3) String bebas (akan tetap disimpan & dikirim sebagai raw)
//   4) Perintah: CAPTURE  atau  {"cmd":"capture"}

void initUART() {
  // Serial2: RXD2, TXD2
  Serial2.begin(UART_BAUD, SERIAL_8N1, RXD2, TXD2);
  Serial2.setTimeout(SERIAL_TIMEOUT_MS);
  logInfo("UART2 siap. RX=" + String(RXD2) + " TX=" + String(TXD2) + " baud=" + String(UART_BAUD));
}

SensorData parseIncoming(const String& line) {
  SensorData d;
  d.rawPayload = line;
  d.timestamp  = getTimestamp();
  d.rssi       = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
  d.deviceId   = "devkit01";
  d.valid      = line.length() > 0;

  // Coba deteksi JSON untuk ambil device_id (ukuran cukup untuk payload modul lengkap)
  StaticJsonDocument<768> doc;
  DeserializationError err = deserializeJson(doc, line);
  if (!err) {
    if (doc.containsKey("id")) d.deviceId = String((const char*)doc["id"]);
    else if (doc.containsKey("device_id")) d.deviceId = String((const char*)doc["device_id"]);
    else if (doc.containsKey("src")) d.deviceId = String((const char*)doc["src"]); // contoh: "ESP32_MAIN"
  } else {
    // Coba CSV: field pertama dianggap device_id jika bukan angka
    int comma = line.indexOf(',');
    if (comma > 0) {
      String first = line.substring(0, comma);
      bool numeric = true;
      for (size_t i = 0; i < first.length(); i++) {
        if (!isDigit(first[i]) && first[i] != '.' && first[i] != '-') { numeric = false; break; }
      }
      if (!numeric) d.deviceId = first;
    }
  }
  return d;
}

bool isCaptureCommand(const String& line) {
  String t = line;
  t.trim();
  String lower = t;
  lower.toLowerCase();
  if (lower == "capture" || lower == "photo" || lower == "snap" || lower == "img") return true;
  // JSON command
  if (lower.indexOf("\"cmd\"") >= 0 && lower.indexOf("capture") >= 0) return true;
  if (lower.indexOf("\"action\"") >= 0 && lower.indexOf("capture") >= 0) return true;
  return false;
}

void processIncomingLine(const String& line) {
  String clean = line;
  clean.trim();
  if (clean.length() == 0) return;

  logInfo("Data diterima dari DevKit: " + clean);

  // Perintah capture gambar
  if (isCaptureCommand(clean)) {
    logInfo("Perintah CAPTURE diterima dari DevKit.");
    captureAndSendImage("uart");
    return;
  }

  SensorData data = parseIncoming(clean);
  lastData = data;

  // Simpan ke SD dulu (supaya data tidak hilang walau MQTT gagal)
  bool saved = saveToSD(data, "received");

  // Kirim ke ThingsBoard
  bool sent = publishToThingsBoard(data);

  // Update status simpanan jika perlu
  if (saved && !sent) {
    // Opsional: tulis status gagal kirim sebagai baris terpisah/status update
    logWarn("Data tersimpan lokal, tapi belum terkirim ke ThingsBoard.");
  }

  // Kirim ACK balik ke DevKit (opsional)
  String ack = sent ? "ACK:OK\n" : "ACK:SAVED_LOCAL\n";
  Serial2.print(ack);
}

void handleUART() {
  while (Serial2.available()) {
    char c = (char)Serial2.read();
    if (c == '\n') {
      processIncomingLine(serialBuffer);
      serialBuffer = "";
    } else if (c != '\r') {
      serialBuffer += c;
      // Guard: hindari buffer kepenuhan
      if (serialBuffer.length() > 512) {
        logWarn("Buffer UART terlalu panjang, dibuang.");
        serialBuffer = "";
      }
    }
  }
}

// ============================================================
// SETUP & LOOP
// ============================================================
void setup() {
  // Matikan brownout detector (opsional, membantu saat lonjakan arus kamera/WiFi)
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("==============================================");
  Serial.println(" ESP32-CAM Blackbox - ESP32 DevKit + RTC + SD + MQTT + CAMERA");
  Serial.println("==============================================");

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LED_OFF);

  initUART();
  initRTC();
  initSDCard();
  initCamera();
  connectWiFi();
  connectMQTT();

  logInfo("Setup selesai. Menunggu data dari ESP32 DevKit V1...");
  logInfo("Kirim perintah 'CAPTURE' via UART untuk ambil & kirim gambar.");
}

void loop() {
  // Jaga koneksi
  if (WiFi.status() != WL_CONNECTED) {
    connectWiFi();
  } else {
    if (!mqtt.connected()) connectMQTT();
    mqtt.loop();
  }

  // Terima data dari DevKit
  handleUART();

  // Capture yang diminta via MQTT callback
  if (captureRequested) {
    captureRequested = false;
    captureAndSendImage(captureTrigger);
  }

  // Capture otomatis berkala (opsional)
  unsigned long now = millis();
  if (AUTO_CAPTURE_ENABLED && (now - lastCaptureMs >= CAPTURE_INTERVAL_MS)) {
    lastCaptureMs = now;
    captureAndSendImage("auto");
  }

  // (Opsional) heartbeat periodik - berguna untuk memastikan device hidup
  if (now - lastProcessMs >= 30000) {
    lastProcessMs = now;
    logInfo("Heartbeat. RTC=" + getTimestamp() +
            " WiFi=" + String(WiFi.status() == WL_CONNECTED ? "OK" : "DOWN") +
            " MQTT=" + String(mqtt.connected() ? "OK" : "DOWN") +
            " SD=" + String(sdReady ? "OK" : "DOWN") +
            " CAM=" + String(cameraReady ? "OK" : "DOWN"));

    if (!rtcReady && !rtcWarned) {
      logWarn("RTC tidak aktif - timestamp memakai millis().");
      rtcWarned = true;
    }
  }
}
