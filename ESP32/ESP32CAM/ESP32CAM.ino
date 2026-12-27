/*
  ESP32-CAM - Project Blackbox (AI-Thinker)
  -----------------------------------------
  Peran: menerima frame mentah dari ESP32 utama, lalu:
  - Menyusun JSON telemetri rapi (timestamp realtime dari RTC DS3231)
  - KIRIM telemetri ke ThingsBoard MQTT tiap 5 detik (SEMUA data, TANPA foto)
  - FOTO kamera diambil tiap 5 detik, disimpan HANYA di SD card
    (tidak dikirim ke MQTT) sebagai /img/IMG_YYYYMMDD_HHMMSS.jpg
  - BACKUP: seluruh data (telemetri JSON + status) disimpan ke SD card
    (/blackbox_log.csv + /telemetry_latest.json), foto juga di SD
  - Membalas ACK JSON ke ESP32 utama (status link/RTC/SD/MQTT)

  === JADWAL (5 detik) ===
  | Aksi                              | Periode | Target          |
  |-----------------------------------|---------|-----------------|
  | Terima frame UART dari ESP32      | kontinu | -               |
  | Publish telemetri MQTT            | 5 s     | ThingsBoard     |
  | Ambil + simpan foto JPEG          | 5 s     | SD card saja    |
  | Simpan backup CSV + latest.json   | 5 s     | SD card         |

  === PENGAMAN (safety) ===
  - SD_MMC diakses HANYA dari satu task (taskBlackbox), tidak ada tulis paralel.
  - Framebuffer kamera (esp_camera_fb_get) SELALU dikembalikan
    (esp_camera_fb_return) di semua jalur, termasuk saat gagal simpan.
  - Kamera OFF (power down) di luar jendela capture untuk hemat daya/panas;
    PSRAM wajib ada (cek saat setup), kalau tidak, kamera dimatikan tapi
    telemetri tetap jalan.
  - RTC gagal -> pakai waktu compile + millis (fallback), ditandai di JSON.
  - SD gagal mount -> telemetri tetap dikirim ke MQTT (SD dicoba ulang tiap 10 s).
  - MQTT gagal -> antrean offline maksimal 20 payload (drop tertua), dikirim
    ulang saat tersambung; semua tetap dibackup ke SD.
  - Filename foto unik per detik; jika gagal tulis, fb tetap dikembalikan.

  === WIRING LINK (cross-over, 115200 8N1, GND bersama) ===
  | ESP32 Utama        |      | ESP32-CAM             |
  |--------------------|------|-----------------------|
  | D16 (RX2 / GPIO16) | <--- | U0T (TX / GPIO1)      |
  | D17 (TX2 / GPIO17) | ---> | U0R (RX / GPIO3)      |

  UART0 (GPIO1/3) khusus link ke ESP32 utama. Debug UART0 dimatikan
  (CAM_ENABLE_DEBUG = 0) agar tidak mengotori aliran data.
  Saat flashing ESP32-CAM, lepaskan koneksi UART ke ESP32 utama.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include "RTClib.h"
#include "FS.h"
#include "SD_MMC.h"
#include "esp_camera.h"
#include "img_converters.h" // tidak wajib, disertakan agar toolchain JPEG lengkap
#include "esp_task_wdt.h"
#include <stdarg.h>
#include <math.h>
#include <time.h>

// =====================
// DEBUG (0 = UART0 khusus link data, JANGAN diaktifkan saat ESP32 terhubung)
// =====================
#define CAM_ENABLE_DEBUG 0

static void debugPrintf(const char *fmt, ...) {
#if CAM_ENABLE_DEBUG
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.println(buf);
#else
  (void)fmt;
#endif
}

// =====================
// CONFIG WIFI / THINGSBOARD
// =====================
static const char *WIFI_SSID = "DihKoqAku?";
static const char *WIFI_PASS = "BocilTuyul30";

static const char *TB_HOST       = "mqtt.eu.thingsboard.cloud";
static const uint16_t TB_PORT    = 1883;
static const char *TB_CLIENT_ID  = "xpcgo83m7uwqq1buu9zn";
static const char *TB_USERNAME   = "gi9qtpqwv9w0g384pw3o";
static const char *TB_PASSWORD   = "mhqedohrd8xu2a0xpyos";
static const char *TB_TELEMETRY_TOPIC = "v1/devices/me/telemetry";

// =====================
// CONFIG PIN
// =====================
static const int CAM_UART_RX_PIN = 3;   // U0R <- TX2 ESP32 utama (D17)
static const int CAM_UART_TX_PIN = 1;   // U0T -> RX2 ESP32 utama (D16)
static const uint32_t CAM_UART_BAUD = 115200;

// I2C RTC (SD_MMC 1-bit memakai CMD=15, CLK=14, D0=2; GPIO4/13 bebas)
static const int RTC_SDA_PIN = 13;
static const int RTC_SCL_PIN = 4;

static const bool SD_USE_1BIT = true;

// Kamera AI-Thinker (pin tetap, tidak boleh diubah)
#define CAM_PIN_PWDN 32
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 0
#define CAM_PIN_SIOD 26
#define CAM_PIN_SIOC 27
#define CAM_PIN_Y9 35
#define CAM_PIN_Y8 34
#define CAM_PIN_Y7 39
#define CAM_PIN_Y6 36
#define CAM_PIN_Y5 21
#define CAM_PIN_Y4 19
#define CAM_PIN_Y3 18
#define CAM_PIN_Y2 5
#define CAM_PIN_VSYNC 25
#define CAM_PIN_HREF 23
#define CAM_PIN_PCLK 22

// =====================
// KONFIGURASI UMUM
// =====================
static const uint32_t WIFI_RETRY_MS = 5000;
static const uint32_t MQTT_RETRY_MS = 5000;
static const uint32_t SD_RETRY_MS = 10000;
static const uint32_t SEND_PERIOD_MS = 1000;   // kirim telemetri MQTT tiap 1 detik
static const uint32_t PHOTO_PERIOD_MS = 5000;  // foto tiap 5 detik (hemat SD & arus)
static const uint32_t PHOTO_WARMUP_MS = 200;   // jeda setelah kamera ON
static const uint32_t PHOTO_MAX_AGE_MS = 8000; // foto lebih tua -> dianggap basi
static const char *LOG_PATH = "/blackbox_log.csv";
static const char *LATEST_PATH = "/telemetry_latest.json";
static const char *IMG_DIR = "/img";
static const size_t MQTT_QUEUE_MAX = 20;       // antre offline (drop tertua)

static uint32_t lastSeenSeq = 0; // seq frame terakhir dari ESP32 utama (untuk ACK)
static bool testSent = false;    // true setelah sample test telemetry terkirim
static bool unstableBoot = false; // true bila reset beruntun >=3 (sistem tidak stabil)

// =====================
// PROTOKOL DARI ESP32 UTAMA (frame mentah)
// =====================
// T|<seq>|<ms>|<encC1>|<encC2>|<dist_cm|NA>|<temp_c|NA>|<ldr>|<joyx>|<joyy>|
//  <rem>|<setir>|<gas>|<rocker>|<rocker_mv>|<i2c_ok>|<i2c_count>|
//  <gas_pct>|<rem_pct>|<motor_cmd_pct>|<motor_pwm>|<transmisi>|<joy_sw>
// <transmisi> = '1','2','3','4','5','R','N'; <joy_sw> = 0/1
static const int FRAME_FIELD_COUNT = 23;

// =====================
// GLOBAL OBJECTS
// =====================
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
RTC_DS3231 rtc;
bool rtcFound = false;
bool sdReady = false;
bool camReady = false;
bool psramOk = false;

// Forward declarations (prototype Arduino IDE disisipkan sebelum struct)
struct MainFrame;
struct TelemetryRecord;
static bool parseRawFrame(const char *line, MainFrame &f);
static String buildTelemetryJson(const TelemetryRecord &r);
static String buildAckJson(uint32_t seq, const String &stamp,
                           bool sdOk, bool mqttOk);
static String buildCsvLine(const TelemetryRecord &r, const String &json, bool mqttOk);
static bool setupCameraSafe();
static void setupRtcSafe();

// =====================
// WAKTU (RTC + fallback)
// =====================
static uint32_t bootEpoch = 0; // epoch saat millis()=0 (fallback tanpa RTC)
static bool timeValid = false;

static void syncTimeSource() {
  if (rtcFound) {
    DateTime now = rtc.now();
    if (now.year() > 2000 && now.year() < 3000) {
      bootEpoch = (uint32_t)now.unixtime() - (uint32_t)(millis() / 1000UL);
      timeValid = true;
      return;
    }
  }
  timeValid = false; // RTC tidak valid: pakai waktu compile
}

static uint32_t currentEpoch() {
  return bootEpoch + (uint32_t)(millis() / 1000UL);
}

static String makeStamp(uint32_t epoch) {
  DateTime dt = DateTime((time_t)epoch);
  char buf[32];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d",
           dt.year(), dt.month(), dt.day(), dt.hour(), dt.minute(), dt.second());
  return String(buf);
}

static String makeStamp() { return makeStamp(currentEpoch()); }

static String makeImgFilename(uint32_t epoch) {
  DateTime dt = DateTime((time_t)epoch);
  char buf[48];
  snprintf(buf, sizeof(buf), "%s/IMG_%04u%02u%02u_%02u%02u%02u.jpg",
           IMG_DIR, dt.year(), dt.month(), dt.day(),
           dt.hour(), dt.minute(), dt.second());
  return String(buf);
}

// =====================
// PARSER FRAME MENTAH
// =====================
static char *nextTok(char **p) {
  char *start = *p;
  if (!start) return nullptr;
  char *sep = strchr(start, '|');
  if (sep) {
    *sep = '\0';
    *p = sep + 1;
  } else {
    *p = nullptr;
  }
  return start;
}

static bool parseU32(const char *s, uint32_t &out) {
  if (!s || !*s) return false;
  char *end = nullptr;
  unsigned long v = strtoul(s, &end, 10);
  if (end == s || *end != '\0') return false;
  out = (uint32_t)v;
  return true;
}

static bool parseI32(const char *s, long &out) {
  if (!s || !*s) return false;
  char *end = nullptr;
  long v = strtol(s, &end, 10);
  if (end == s || *end != '\0') return false;
  out = v;
  return true;
}

static bool parseI32(const char *s, int &out) {
  long v = 0;
  if (!parseI32(s, v)) return false;
  out = (int)v;
  return true;
}

static bool parseFloat(const char *s, float &out) {
  if (!s || !*s) return false;
  char *end = nullptr;
  float v = strtof(s, &end);
  if (end == s || *end != '\0' || isnan(v)) return false;
  out = v;
  return true;
}

struct MainFrame {
  uint32_t seq = 0;
  uint32_t ms = 0;
  long encC1 = 0;
  long encC2 = 0;
  float distCm = NAN;
  bool distValid = false;
  float tempC = NAN;
  bool tempValid = false;
  int ldr = 0;
  int joyx = 0;
  int joyy = 0;
  int rem = 0;
  int setir = 0;
  int gas = 0;
  bool rocker = false;
  float rockerVin = 0.0f;
  bool i2cOk = false;
  uint8_t i2cCount = 0;
  uint8_t gasPct = 0;      // 0-100
  uint8_t remPct = 0;      // 0-100
  uint8_t motorCmdPct = 0; // 0-100 (gas - rem)
  uint8_t motorPwm = 0;    // 0-255
  char transmisi = 'N';    // '1'..'5','R','N'
  bool joySw = false;      // tombol joystick
};

static bool parseRawFrame(const char *line, MainFrame &f) {
  char buf[192];
  strncpy(buf, line, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';

  char *tok[FRAME_FIELD_COUNT];
  size_t n = 0;
  char *p = buf;
  while (p && n < FRAME_FIELD_COUNT) {
    tok[n++] = nextTok(&p);
  }
  if (p != nullptr || n != FRAME_FIELD_COUNT) return false;
  if (strcmp(tok[0], "T") != 0) return false;

  MainFrame out;
  long rocker = 0, rockerMv = 0, i2cOk = 0, i2cCnt = 0;
  long gasPct = 0, remPct = 0, cmdPct = 0, motorPwm = 0, joySw = 0;

  bool ok =
      parseU32(tok[1], out.seq) &&
      parseU32(tok[2], out.ms) &&
      parseI32(tok[3], out.encC1) &&
      parseI32(tok[4], out.encC2) &&
      (strcmp(tok[5], "NA") == 0 || parseFloat(tok[5], out.distCm)) &&
      (strcmp(tok[6], "NA") == 0 || parseFloat(tok[6], out.tempC)) &&
      parseI32(tok[7], out.ldr) &&
      parseI32(tok[8], out.joyx) &&
      parseI32(tok[9], out.joyy) &&
      parseI32(tok[10], out.rem) &&
      parseI32(tok[11], out.setir) &&
      parseI32(tok[12], out.gas) &&
      parseI32(tok[13], rocker) &&
      parseI32(tok[14], rockerMv) &&
      parseI32(tok[15], i2cOk) &&
      parseI32(tok[16], i2cCnt) &&
      parseI32(tok[17], gasPct) &&
      parseI32(tok[18], remPct) &&
      parseI32(tok[19], cmdPct) &&
      parseI32(tok[20], motorPwm);
  if (!ok) return false;
  // tok[21] = transmisi (1 karakter gear valid), tok[22] = joySw (0/1)
  if (strlen(tok[21]) != 1 || strchr("12345RN", tok[21][0]) == nullptr) return false;
  if (!parseI32(tok[22], joySw)) return false;
  out.distValid = !isnan(out.distCm);
  out.tempValid = !isnan(out.tempC);
  out.rocker = (rocker != 0);
  out.rockerVin = rockerMv / 1000.0f;
  out.i2cOk = (i2cOk != 0);
  out.i2cCount = (uint8_t)constrain((int)i2cCnt, 0, 8);
  out.gasPct = (uint8_t)constrain((int)gasPct, 0, 100);
  out.remPct = (uint8_t)constrain((int)remPct, 0, 100);
  out.motorCmdPct = (uint8_t)constrain((int)cmdPct, 0, 100);
  out.motorPwm = (uint8_t)constrain((int)motorPwm, 0, 255);
  out.transmisi = tok[21][0];
  out.joySw = (joySw != 0);

  f = out;
  return true;
}

// =====================
// RECORD TELEMETRI (frame + konteks lokal)
// =====================
struct TelemetryRecord {
  MainFrame frame;
  uint32_t epoch = 0;
  bool timeValid = false;
  String stamp;
  bool photoSaved = false;
  char photoFile[48] = "";
  bool photoFresh = false;
  uint32_t photoTakenMs = 0;
};

static TelemetryRecord lastRecord;   // record terakhir (untuk foto & retry)
static bool hasLastRecord = false;
static uint32_t lastSentSeq = 0;     // seq frame terakhir yang sudah dikirim MQTT

// =====================
// JSON / CSV
// =====================
static String jsonEscape(const String &s) {
  String out;
  out.reserve(s.length() + 8);
  for (int i = 0; i < (int)s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if ((unsigned char)c < 0x20) {
      char b[8];
      snprintf(b, sizeof(b), "\\u%04x", (unsigned char)c);
      out += b;
    } else {
      out += c;
    }
  }
  return out;
}

static String csvEscape(const String &s) {
  String out = s;
  out.replace("\"", "\"\"");
  return "\"" + out + "\"";
}

// JSON telemetri rapi (foto TIDAK dikirim ke MQTT, hanya nama/statusnya di SD)
// Key FLAT (datar) agar mudah dipakai di dashboard ThingsBoard.
static String buildTelemetryJson(const TelemetryRecord &r) {
  const MainFrame &f = r.frame;
  String j;
  j.reserve(768);
  j += "{";
  // timestamp realtime (epoch ms dari RTC + string stamp)
  j += "\"ts\":" + String((unsigned long long)r.epoch * 1000ULL) + ",";
  j += "\"timestamp\":\"" + jsonEscape(r.stamp) + "\",";
  j += "\"time_valid\":" + String(r.timeValid ? "true" : "false") + ",";
  j += "\"device\":\"ESP32_CAM\",";
  // nomor urut frame & waktu ESP32 utama
  j += "\"sequence\":" + String(f.seq) + ",";
  j += "\"esp32_uptime_ms\":" + String(f.ms) + ",";
  // encoder roda (hitungan pulsa)
  j += "\"encoder_c1\":" + String(f.encC1) + ",";
  j += "\"encoder_c2\":" + String(f.encC2) + ",";
  // sensor jarak & suhu (null bila tidak terbaca)
  j += "\"jarak_cm\":" + (f.distValid ? String(f.distCm, 2) : String("null")) + ",";
  j += "\"suhu_c\":" + (f.tempValid ? String(f.tempC, 2) : String("null")) + ",";
  // IMU (I2C)
  j += "\"imu_terhubung\":" + String(f.i2cOk ? "true" : "false") + ",";
  j += "\"imu_jumlah_device\":" + String(f.i2cCount) + ",";
  // sensor ADC mentah
  j += "\"cahaya_ldr\":" + String(f.ldr) + ",";
  j += "\"joystick_x\":" + String(f.joyx) + ",";
  j += "\"joystick_y\":" + String(f.joyy) + ",";
  j += "\"pedal_rem_raw\":" + String(f.rem) + ",";
  j += "\"pot_setir_raw\":" + String(f.setir) + ",";
  j += "\"pedal_gas_raw\":" + String(f.gas) + ",";
  // kendaraan: pedal & motor
  j += "\"gas_persen\":" + String(f.gasPct) + ",";
  j += "\"rem_persen\":" + String(f.remPct) + ",";
  j += "\"motor_persen\":" + String(f.motorCmdPct) + ",";
  j += "\"motor_pwm\":" + String(f.motorPwm) + ",";
  j += "\"gigi_transmisi\":\"" + String(String(f.transmisi).c_str()) + "\",";
  j += "\"tombol_joystick\":" + String(f.joySw ? "true" : "false") + ",";
  // saklar rocker (kunci kontak)
  j += "\"rocker_on\":" + String(f.rocker ? "true" : "false") + ",";
  j += "\"rocker_voltase\":" + String(f.rockerVin, 3) + ",";
  // kamera (foto hanya di SD)
  j += "\"foto_tersimpan\":" + String(r.photoSaved ? "true" : "false") + ",";
  if (r.photoSaved) j += "\"foto_file\":\"" + jsonEscape(String(r.photoFile)) + "\",";
  j += "\"foto_terbaru\":" + String(r.photoFresh ? "true" : "false") + ",";
  // status sistem
  j += "\"status_sd\":" + String(sdReady ? "true" : "false") + ",";
  j += "\"status_mqtt\":" + String(mqtt.connected() ? "true" : "false") + ",";
  j += "\"status_rtc\":" + String(rtcFound ? "true" : "false") + ",";
  j += "\"status_kamera\":" + String(camReady ? "true" : "false");
  j += "}";
  return j;
}

// Sisipkan 2 flag di akhir JSON (sebelum '}' terakhir):
// data_sumber = "esp32" (ada frame dari ESP32 utama) / "none" (heartbeat kosong)
// link_esp32  = true jika frame seq-nya lebih baru dari yang sudah dikirim
static String appendLinkFlags(const String &json, const char *sumber, bool linkOk) {
  String out = json;
  int pos = out.lastIndexOf('}');
  if (pos < 0) return out;
  String ins = String(",\"data_sumber\":\"") + sumber + "\",\"link_esp32\":" +
               (linkOk ? "true" : "false");
  out = out.substring(0, pos) + ins + out.substring(pos);
  return out;
}

static String buildAckJson(uint32_t seq, const String &stamp,
                           bool sdOk, bool mqttOk) {
  String a;
  a.reserve(192);
  a += "{\"type\":\"ack\",\"src\":\"ESP32_CAM\",\"seq\":";
  a += String(seq);
  a += ",\"rtc\":\"" + jsonEscape(stamp) + "\",";
  a += "\"sd\":" + String(sdOk ? "true" : "false");
  a += ",\"mqtt\":" + String(mqttOk ? "true" : "false");
  a += ",\"cam\":" + String(camReady ? "true" : "false");
  a += ",\"last_seq\":" + String(lastSeenSeq);
  a += ",\"unstable_boot\":" + String(unstableBoot ? "true" : "false");
  a += "}";
  return a;
}

static String buildCsvLine(const TelemetryRecord &r, const String &json, bool mqttOk) {
  const MainFrame &f = r.frame;
  String line;
  line.reserve(768);
  line += r.stamp; line += ",";
  line += String(f.seq); line += ",";
  line += String(f.ms); line += ",";
  line += String(f.encC1); line += ",";
  line += String(f.encC2); line += ",";
  line += f.distValid ? String(f.distCm, 2) : String(""); line += ",";
  line += f.tempValid ? String(f.tempC, 2) : String(""); line += ",";
  line += String(f.i2cOk ? 1 : 0); line += ",";
  line += String(f.i2cCount); line += ",";
  line += String(f.ldr); line += ",";
  line += String(f.joyx); line += ",";
  line += String(f.joyy); line += ",";
  line += String(f.rem); line += ",";
  line += String(f.setir); line += ",";
  line += String(f.gas); line += ",";
  line += String(f.rocker ? 1 : 0); line += ",";
  line += String(f.rockerVin, 3); line += ",";
  line += String(f.gasPct); line += ",";
  line += String(f.remPct); line += ",";
  line += String(f.motorCmdPct); line += ",";
  line += String(f.motorPwm); line += ",";
  line += String(f.transmisi); line += ",";
  line += String(f.joySw ? 1 : 0); line += ",";
  line += String(r.photoSaved ? 1 : 0); line += ",";
  line += csvEscape(String(r.photoFile)); line += ",";
  line += String(mqttOk ? 1 : 0); line += ",";
  line += csvEscape(json);
  return line;
}
// =====================
// SD CARD (semua tulis SD hanya dari taskBlackbox)
// =====================
static bool appendToSd(const String &path, const String &line) {
  if (!sdReady) return false;
  File f = SD_MMC.open(path, FILE_APPEND);
  if (!f) return false;
  bool ok = f.println(line);
  f.close();
  return ok;
}

static bool writeAtomically(const String &path, const String &data) {
  // Tulis ke file temp lalu rename -> tidak ada file setengah tertulis
  if (!sdReady) return false;
  String tmp = path + ".tmp";
  SD_MMC.remove(tmp);
  File f = SD_MMC.open(tmp, FILE_WRITE);
  if (!f) return false;
  bool ok = (f.print(data) == data.length());
  f.close();
  if (!ok) {
    SD_MMC.remove(tmp);
    return false;
  }
  SD_MMC.remove(path);
  return SD_MMC.rename(tmp, path);
}

static void ensureSdHeader() {
  if (!sdReady) return;
  if (SD_MMC.exists(LOG_PATH)) return;
  File f = SD_MMC.open(LOG_PATH, FILE_WRITE);
  if (!f) return;
  f.println("timestamp,seq,esp32_ms,enc_c1,enc_c2,dist_cm,temp_c,i2c_ok,i2c_count,"
            "ldr,joyx,joyy,rem,setir,gas,rocker,rocker_v,gas_pct,rem_pct,"
            "motor_cmd_pct,motor_pwm,gear,joy_sw,photo_saved,photo_file,"
            "mqtt,json");
  f.close();
}

static void ensureImgDir() {
  if (!sdReady) return;
  if (!SD_MMC.exists(IMG_DIR)) SD_MMC.mkdir(IMG_DIR);
}

static bool tryMountSd() {
  if (sdReady) return true;
  if (!SD_MMC.begin("/sdcard", SD_USE_1BIT)) return false;
  if (SD_MMC.cardType() == CARD_NONE) return false;
  sdReady = true;
  ensureImgDir();
  ensureSdHeader();
  return true;
}

// =====================
// KAMERA (tahan-gagal: coba ringan dulu, naik ke VGA hanya jika sukses)
// =====================
static bool cameraInitWith(framesize_t fs, int fbCount) {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = CAM_PIN_Y2;
  config.pin_d1 = CAM_PIN_Y3;
  config.pin_d2 = CAM_PIN_Y4;
  config.pin_d3 = CAM_PIN_Y5;
  config.pin_d4 = CAM_PIN_Y6;
  config.pin_d5 = CAM_PIN_Y7;
  config.pin_d6 = CAM_PIN_Y8;
  config.pin_d7 = CAM_PIN_Y9;
  config.pin_xclk = CAM_PIN_XCLK;
  config.pin_pclk = CAM_PIN_PCLK;
  config.pin_vsync = CAM_PIN_VSYNC;
  config.pin_href = CAM_PIN_HREF;
  config.pin_sscb_sda = CAM_PIN_SIOD;
  config.pin_sscb_scl = CAM_PIN_SIOC;
  config.pin_pwdn = CAM_PIN_PWDN;
  config.pin_reset = CAM_PIN_RESET;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = fs;
  config.jpeg_quality = 12;
  config.fb_count = fbCount;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;

  if (esp_camera_init(&config) != ESP_OK) return false;

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 0);   // sesuaikan orientasi modul
    s->set_hmirror(s, 0);
  }
  return true;
}

static bool setupCameraSafe() {
  psramOk = psramFound();
  if (!psramOk) {
    debugPrintf("[CAM] PSRAM tidak tersedia, kamera dimatikan (telemetri tetap jalan)");
    return false;
  }
  // Heap harus cukup sebelum berani init kamera
  if (ESP.getFreeHeap() < 100000) {
    debugPrintf("[CAM] Heap rendah (%u), kamera dimatikan", (unsigned)ESP.getFreeHeap());
    return false;
  }

  // Percobaan 1: QVGA + 1 framebuffer (ringan, arus kecil) -> paling tahan brown-out
  if (cameraInitWith(FRAMESIZE_QVGA, 1)) {
    // Heap masih lega? Naik ke VGA 2 buffer untuk kualitas lebih baik
    if (ESP.getFreeHeap() > 150000 && cameraInitWith(FRAMESIZE_VGA, 2)) {
      debugPrintf("[CAM] init VGA ok");
    } else {
      debugPrintf("[CAM] tetap QVGA (heap terbatas)");
    }
    return true;
  }

  // Percobaan 2: QVGA gagal juga -> matikan kamera, jangan panic
  debugPrintf("[CAM] esp_camera_init gagal (kamera nonaktif, MQTT tetap jalan)");
  return false;
}

// RTC aman: I2C bisa hang -> jaga agar tidak menggantung setup()
static void setupRtcSafe() {
  Wire.begin(RTC_SDA_PIN, RTC_SCL_PIN);
  Wire.setTimeOut(50); // ms: I2C tidak menggantung lama
  if (!rtc.begin()) {
    debugPrintf("[RTC] RTC tidak ditemukan (fallback: waktu compile + millis)");
    rtcFound = false;
    syncTimeSource();
    return;
  }
  rtcFound = true;
  if (rtc.lostPower()) {
    debugPrintf("[RTC] RTC lost power, set ke waktu compile");
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }
  syncTimeSource();
  debugPrintf("[RTC] %s", makeStamp().c_str());
}

// Ambil 1 frame, simpan ke SD sebagai JPEG. Selalu kembalikan framebuffer.
static bool capturePhotoToSd(uint32_t epoch, char *outName, size_t outNameLen) {
  if (!camReady || !sdReady) return false;

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    debugPrintf("[CAM] fb_get gagal");
    return false;
  }

  bool ok = false;
  if (fb->format == PIXFORMAT_JPEG && fb->len > 0) {
    String name = makeImgFilename(epoch); // nama unik per detik
    SD_MMC.remove(name);                  // timpa bila detik sama
    File f = SD_MMC.open(name, FILE_WRITE);
    if (f) {
      if (f.write(fb->buf, fb->len) == fb->len) {
        ok = true;
      }
      f.close();
      if (!ok) SD_MMC.remove(name); // buang file setengah tertulis
    }
    if (ok) {
      strncpy(outName, name.c_str(), outNameLen - 1);
      outName[outNameLen - 1] = '\0';
    }
  }

  // Framebuffer SELALU dikembalikan (aman)
  esp_camera_fb_return(fb);
  return ok;
}

// =====================
// WIFI / MQTT
// =====================
static void ensureWifi() {
  if (WiFi.status() == WL_CONNECTED) return;
  static uint32_t lastAttempt = 0;
  uint32_t now = millis();
  if (now - lastAttempt < WIFI_RETRY_MS) return;
  lastAttempt = now;
  debugPrintf("[WIFI] Connecting to %s...", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

// Antrean offline sederhana (drop tertua saat penuh)
static String mqttQueue[MQTT_QUEUE_MAX];
static size_t mqttQueueHead = 0;
static size_t mqttQueueLen = 0;

static void queuePush(const String &payload) {
  if (mqttQueueLen == MQTT_QUEUE_MAX) {
    mqttQueue[mqttQueueHead] = payload; // timpa tertua
    mqttQueueHead = (mqttQueueHead + 1) % MQTT_QUEUE_MAX;
  } else {
    mqttQueue[(mqttQueueHead + mqttQueueLen) % MQTT_QUEUE_MAX] = payload;
    mqttQueueLen++;
  }
}

static bool publishOrQueue(const String &payload) {
  if (mqtt.connected()) {
    if (mqtt.publish(TB_TELEMETRY_TOPIC, payload.c_str())) return true;
  }
  queuePush(payload);
  return false;
}

static void flushMqttQueue() {
  if (!mqtt.connected()) return;
  while (mqttQueueLen > 0) {
    const String &payload = mqttQueue[mqttQueueHead];
    if (!mqtt.publish(TB_TELEMETRY_TOPIC, payload.c_str())) return; // coba lagi nanti
    mqttQueueHead = (mqttQueueHead + 1) % MQTT_QUEUE_MAX;
    mqttQueueLen--;
  }
}

static void ensureMqtt() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (mqtt.connected()) return;
  static uint32_t lastAttempt = 0;
  uint32_t now = millis();
  if (now - lastAttempt < MQTT_RETRY_MS) return;
  lastAttempt = now;

  // ThingsBoard MQTT Basic credentials (identik dengan mosquitto_pub:
  // -i clientID  -u username  -P password)
  bool ok = mqtt.connect(TB_CLIENT_ID, TB_USERNAME, TB_PASSWORD);
  if (ok) {
    testSent = false; // kirim ulang sample test setiap kali (re)connect
    debugPrintf("[MQTT] connected (host=%s port=%u client=%s)",
                TB_HOST, (unsigned)TB_PORT, TB_CLIENT_ID);
  } else {
    // rc: -4 = tidak ada respons, -2 = server ditolak, 4 = kredensial salah
    debugPrintf("[MQTT] connect gagal rc=%d (cek TB_HOST/TB_USERNAME/TB_PASSWORD)", (int)mqtt.state());
  }
}

// =====================
// FUNCTION KHUSUS: UJI KIRIM DATA SAMPLE KE THINGSBOARD
// Setara dengan:
//   mosquitto_pub -d -q 1 -h mqtt.eu.thingsboard.cloud -p 1883
//     -t v1/devices/me/telemetry -i "xpcgo83m7uwqq1buu9zn"
//     -u "gi9qtpqwv9w0g384pw3o" -P "mhqedohrd8xu2a0xpyos" -m '{"temperature":25}'
// (payload mosquitto "{temperature:25}" tanpa kutip invalid JSON;
//  di sini dipakai JSON valid agar ThingsBoard menerima)
// Mengirim 1x setiap kali koneksi MQTT terbentuk.
// =====================
static bool sendTestTelemetry() {
  if (!mqtt.connected()) return false;
  const char *testPayload = "{\"temperature\":25}";
  bool ok = mqtt.publish(TB_TELEMETRY_TOPIC, testPayload);
  debugPrintf("[MQTT] Test telemetry %s (%s)",
              ok ? "terkirim" : "GAGAL", testPayload);

  // Laporkan hasilnya ke ESP32 utama lewat ACK JSON (serial debug CAM mati)
  String a;
  a += "{\"type\":\"test\",\"src\":\"ESP32_CAM\",\"test_publish\":";
  a += ok ? "true" : "false";
  a += ",\"host\":\"" + jsonEscape(String(TB_HOST)) + "\",";
  a += "\"client\":\"" + jsonEscape(String(TB_CLIENT_ID)) + "\"}";
  Serial.println(a);
  return ok;
}

// =====================
// LINK UART DARI ESP32 UTAMA
// =====================

// =====================
// JSON / CSV
// =====================

static void handleMainLine(const char *line) {
  MainFrame f;
  if (!parseRawFrame(line, f)) {
    debugPrintf("[UART] Frame diabaikan (bukan T|... valid)");
    return;
  }

  lastSeenSeq = f.seq;

  syncTimeSource();
  TelemetryRecord r;
  r.frame = f;
  r.epoch = currentEpoch();
  r.timeValid = timeValid;
  r.stamp = makeStamp(r.epoch);
  r.photoSaved = false;
  r.photoFresh = false;

  lastRecord = r;
  hasLastRecord = true;

  // ACK langsung (dipakai ESP32 utama untuk monitoring link)
  Serial.println(buildAckJson(f.seq, r.stamp, sdReady, mqtt.connected()));
}

static void readUartFromMain() {
  static char buf[192];
  static size_t len = 0;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = '\0';
      if (len > 0) handleMainLine(buf);
      len = 0;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    } else {
      len = 0; // overflow: buang baris rusak
    }
  }
}

// =====================
// SETUP (tahan-crash: WiFi+MQTT dulu, periferal rentan belakangan)
// =====================
void setup() {
  // Watchdog loop task: 30 detik. Jika loop menggantung (I2C/SD hang),
  // ESP32 reset terkontrol, bukan mati total (API core 4.x).
  esp_task_wdt_config_t wdtCfg = {
      .timeout_ms = 30000,
      .idle_core_mask = 0,
      .trigger_panic = true,
  };
  esp_task_wdt_reconfigure(&wdtCfg);   // watchdog TWDT sudah diinit core
  esp_task_wdt_add(NULL);

  // Deteksi reboot-loop: reset beruntun <30 s. Kalau terjadi 3x,
  // reset counter-nya (data di RTC memory, bertahan antar reboot)
  // supaya kita tahu di ACK bahwa sistem tidak stabil.
  RTC_DATA_ATTR static uint32_t bootCount = 0;
  RTC_DATA_ATTR static uint32_t lastBootMs = 0;
  bootCount++;
  uint32_t now0 = millis();
  if (lastBootMs != 0 && now0 < 30000) {
    // cepat reboot lagi
  } else {
    bootCount = 1; // reboot lambat / pertama = normal
  }
  lastBootMs = 0; // diisi lagi saat loop pertama
  unstableBoot = (bootCount >= 3);

  Serial.begin(CAM_UART_BAUD, SERIAL_8N1, CAM_UART_RX_PIN, CAM_UART_TX_PIN);
  delay(300);

  // 1) WiFi + MQTT dulu (prioritas utama)
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);          // stabilitas MQTT 1 Hz
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(TB_HOST, TB_PORT);
  mqtt.setBufferSize(1024);      // payload telemetry ~700 byte
  mqtt.setKeepAlive(60);         // detik: aman untuk WiFi lambat/fluktuatif
  mqtt.setSocketTimeout(15);     // detik: batas tunggu balasan broker

  // 2) RTC aman (I2C hang tidak menggantung sistem)
  setupRtcSafe();

  // 3) SD card (gagal → retry tiap 10 detik di loop, bukan crash)
  tryMountSd();

  // 4) Kamera terakhir (paling rentan). Gagal → camReady=false,
  //    telemetri tetap jalan normal (tidak ada boot loop).
  camReady = setupCameraSafe();

  debugPrintf("[OK] Setup selesai (sd=%d cam=%d rtc=%d psram=%d)",
              (int)sdReady, (int)camReady, (int)rtcFound, (int)psramOk);
}

// =====================
// LOOP: jadwal 5 detik (telemetri + foto), link UART kontinu
// =====================
void loop() {
  static uint32_t lastSend = 0;
  static uint32_t lastPhoto = 0;
  static uint32_t lastSdRetry = 0;

  esp_task_wdt_reset(); // jaga agar watchdog tidak me-reset saat loop normal

  ensureWifi();
  ensureMqtt();
  if (mqtt.connected()) {
    mqtt.loop();

    // Kirim data sample uji ({"temperature":25}) 1x setiap kali baru connect
    if (!testSent) {
      testSent = true;
      sendTestTelemetry();
      mqtt.loop();
    }

    flushMqttQueue();
  }

  // Coba mount ulang SD tiap 10 detik bila gagal
  if (!sdReady) {
    uint32_t now = millis();
    if (now - lastSdRetry >= SD_RETRY_MS) {
      lastSdRetry = now;
      tryMountSd();
    }
  }

  readUartFromMain();

  uint32_t now = millis();

  // --- Ambil + simpan foto tiap 5 detik (SD card saja, tidak ke MQTT) ---
  if (camReady && now - lastPhoto >= PHOTO_PERIOD_MS) {
    lastPhoto = now;
    syncTimeSource();
    uint32_t epoch = currentEpoch();
    char photoName[48] = "";
    bool saved = capturePhotoToSd(epoch, photoName, sizeof(photoName));
    if (saved && hasLastRecord) {
      strncpy(lastRecord.photoFile, photoName, sizeof(lastRecord.photoFile) - 1);
      lastRecord.photoFile[sizeof(lastRecord.photoFile) - 1] = '\0';
      lastRecord.photoSaved = true;
      lastRecord.photoTakenMs = now;
      lastRecord.photoFresh = true;
    }
  }
  // Foto dianggap basi bila lebih tua dari PHOTO_MAX_AGE_MS
  if (hasLastRecord && lastRecord.photoFresh &&
      now - lastRecord.photoTakenMs > PHOTO_MAX_AGE_MS) {
    lastRecord.photoFresh = false;
  }

  // --- Kirim telemetri + backup SD tiap 5 detik ---
  if (now - lastSend >= SEND_PERIOD_MS) {
    lastSend = now;
    if (!hasLastRecord) {
      // Belum ada frame dari ESP32 utama: kirim heartbeat status lokal.
      // Tetap dikirim tiap 5 detik agar ThingsBoard tidak diam (data kosong),
      // ditandai "data_sumber":"none" agar mudah dibedakan di dashboard.
      syncTimeSource();
      TelemetryRecord hb;
      hb.epoch = currentEpoch();
      hb.timeValid = timeValid;
      hb.stamp = makeStamp(hb.epoch);
      String payload = appendLinkFlags(buildTelemetryJson(hb), "none", false);
      publishOrQueue(payload);
      appendToSd(LOG_PATH, buildCsvLine(hb, payload, mqtt.connected()));
      writeAtomically(LATEST_PATH, payload + "\n");
    } else {
      TelemetryRecord r = lastRecord;
      r.epoch = currentEpoch();
      r.timeValid = timeValid;
      r.stamp = makeStamp(r.epoch);
      // Tetap kirim walaupun UART dari ESP32 utama lama tidak datang
      // (nilai terakhir + timestamp baru). link_esp32=true hanya jika
      // seq frame lebih baru dari yang sudah pernah dikirim (frame @1 detik).
      bool frameBaru = (r.frame.seq != lastSentSeq);
      String payload = appendLinkFlags(buildTelemetryJson(r), "esp32", frameBaru);
      if (frameBaru) lastSentSeq = r.frame.seq;
      bool published = publishOrQueue(payload);

      // Backup ke SD: CSV + latest.json (atomic)
      appendToSd(LOG_PATH, buildCsvLine(r, payload, published));
      writeAtomically(LATEST_PATH, payload + "\n");

      lastRecord = r; // simpan untuk siklus berikutnya
    }
  }
}
