/*
  ESP32 Utama - Project Blackbox (FreeRTOS / Arduino-ESP32)
  ---------------------------------------------------------
  Peran: PEMBACA PIN & MODUL + kontrol motor lokal (gas/rem).
  - Membaca seluruh sensor/pin sesuai dokumentasi_skematik_rangkaian_esp32.md.
  - TIDAK memproses perintah dari ESP32-CAM.
  - Kontrol motor L298N dilakukan lokal dari pedal Gas/Rem (bukan dari CAM).
  - Mengirim frame data mentah "T|..." lewat UART2 ke ESP32-CAM.
  - ESP32-CAM yang menyusun JSON rapi + timestamp RTC, menyimpan ke SD,
    dan mengirim ke ThingsBoard, lalu membalas ACK JSON ke ESP32 ini.

  === PIN MAP (wajib sesuai wiring) ===
  | Modul                 | Pin ESP32            | Keterangan                         |
  |-----------------------|----------------------|------------------------------------|
  | Encoder C1            | D13 (GPIO13)         | Interrupt RISING                   |
  | Encoder C2            | D14 (GPIO14)         | Interrupt RISING                   |
  | IMU SDA (I2C)         | D26 (GPIO26)         | I2C data                           |
  | IMU SCL (I2C)         | D27 (GPIO27)         | I2C clock                          |
  | HC-SR04 Trig          | D23 (GPIO23)         | Output 10us                        |
  | HC-SR04 Echo          | D19 (GPIO19)         | WAJIB pembagi tegangan 1k/2k       |
  | DS18B20 DATA          | D4  (GPIO4)          | WAJIB pull-up 4.7k ke 3.3V         |
  | LDR OUT               | D34 (GPIO34)         | ADC1, input-only                   |
  | Joystick VRx          | VP  (GPIO36)         | ADC1, input-only                   |
  | Joystick VRy          | VN  (GPIO39)         | ADC1, input-only                   |
  | Pot 1 / Rem (Port 1)  | D32 (GPIO32)         | ADC1                               |
  | Pot 2 / Setir (Port 2)| D33 (GPIO33)         | ADC1                               |
  | Pot 3 / Gas (Port 3)  | D35 (GPIO35)         | ADC1, input-only                   |
  | Saklar rocker         | D15 (GPIO15)         | ADC2_CH3: Vin > 5V = ON, < 5V = OFF* |
  | ESP32-CAM U0T (TX)    | D16 (RX2 / GPIO16)   | UART2 RX, cross-over               |
  | ESP32-CAM U0R (RX)    | D17 (TX2 / GPIO17)   | UART2 TX, cross-over               |

  Pin L298N (D25 ENA, D18 IN1, D21 IN2) dikendalikan lokal oleh TaskControl
  berdasarkan Gas/Rem (bukan perintah dari ESP32-CAM).

  === DAFTAR TASK ===
  | Task           | Modul              | Core | Prioritas | Periode |
  |----------------|--------------------|------|-----------|---------|
  | TaskEncoder    | Encoder C1/C2      | 1    | +3        | 50 ms   |
  | TaskUltrasonic | HC-SR04            | 0    | +2        | 200 ms  |
  | TaskTemp       | DS18B20            | 0    | +2        | 1000 ms |
  | TaskIMU        | IMU / I2C          | 0    | +2        | 1000 ms |
  | TaskAnalog     | ADC1 (6 ch) + D15  | 0    | +2        | 100 ms  |
  | TaskControl    | Gas/Rem -> L298N   | 1    | +4        | 50 ms   |
  | TaskCamUart    | UART2 ESP32-CAM    | 0    | +2        | 10 ms   |
  | TaskMonitor    | Serial USB (debug) | 1    | +1        | 1000 ms |

  === PROTOKOL UART2 (ESP32 -> ESP32-CAM) ===
  115200 8N1, satu baris diakhiri '\n' (23 field, pemisah '|'):
  T|<seq>|<ms>|<encC1>|<encC2>|<dist_cm|NA>|<temp_c|NA>|<ldr>|<joyx>|<joyy>|
   <rem>|<setir>|<gas>|<rocker>|<rocker_mv>|<i2c_ok>|<i2c_count>|
   <gasPct>|<remPct>|<motorCmdPct>|<motorPwm>|<transmisi>|<joySw>
  <transmisi> = huruf gigi: '1','2','3','4','5','R','N' (Netral).
  <joySw> = 0/1 tombol joystick.

  === PROTOKOL UART2 (ESP32-CAM -> ESP32, ACK) ===
  {"type":"ack","src":"ESP32_CAM","seq":<seq>,"rtc":"...","sd":true,"mqtt":false}
  ACK hanya dipakai untuk indikasi status link di Monitor; tidak ada eksekusi perintah.

  Catatan hardware:
  - Echo HC-SR04 5V WAJIB lewat pembagi tegangan (1k/2k) sebelum D19.
  - Saklar rocker D15: Vin > 5,0V = ON, Vin < 5,0V = OFF.
    * GPIO ESP32 HANYA 3.3V: WAJIB pembagi tegangan 10k (atas) / 3.3k (bawah)
      sebelum D15 -> rasio 0,248, aman untuk Vin hingga ~13,3V
      (5V -> 1,24V di ADC; 12V -> 2,98V di ADC).
      JANGAN hubungkan >3,3V langsung ke D15 (merusak ESP32).
      Ubah ROCKER_R_TOP_KOHM / ROCKER_R_BOT_KOHM bila Vin maksimal berbeda.
    * Tegangan input dihitung kembali dari ADC2_CH3 dan dibandingkan
      ROCKER_ON_VOLTAGE (5,0V). Kalibrasi lewat log "Vin=" di Serial Monitor.
  - DS18B20 WAJIB pull-up 4.7k ke 3.3V pada jalur DATA (D4).
  - GND bersama (common ground) untuk ESP32, sensor, PSU, ESP32-CAM.
*/

#include <Arduino.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <math.h>

// =====================
// PIN MAP (sesuai dokumen)
// =====================
// Encoder motor DC
static const int PIN_ENC_C1 = 13;    // D13
static const int PIN_ENC_C2 = 14;    // D14

// L298N (kontrol motor lokal berdasarkan gas/rem)
static const int PIN_L298N_ENA = 25; // D25 (PWM) - jumper ENA harus dilepas
static const int PIN_L298N_IN1 = 18; // D18
static const int PIN_L298N_IN2 = 21; // D21

// IMU (I2C)
static const int PIN_IMU_SDA = 26;   // D26
static const int PIN_IMU_SCL = 27;   // D27

// HC-SR04
static const int PIN_US_TRIG = 23;   // D23
static const int PIN_US_ECHO = 19;   // D19 (LEWAT PEMBAGI TEGANGAN 1k/2k)

// DS18B20
static const int PIN_DS18B20 = 4;    // D4 (PULL-UP 4.7k ke 3.3V)

// Sensor analog (semua ADC1)
static const int PIN_LDR = 34;       // D34 (input-only)
static const int PIN_JOY_VRX = 36;   // VP / GPIO36 (input-only) - joystick X
static const int PIN_JOY_VRY = 39;   // VN / GPIO39 (input-only) - joystick Y
// Tombol joystick (opsional): set nomor GPIO bila kabel SW dipasang, mis. 5 (D5).
// -1 = tidak dibaca (D4 sudah dipakai DS18B20).
static const int PIN_JOY_SW = -1;
static const int PIN_REM = 32;       // D32 (Pot 1 / Port 1) - Rem
static const int PIN_SETIR = 33;     // D33 (Pot 2 / Port 2) - Setir
static const int PIN_GAS = 35;       // D35 (Pot 3 / Port 3) - Gas (input-only)

// Saklar rocker: Vin > 5,0V = ON, Vin < 5,0V = OFF
// WAJIB pembagi tegangan sebelum D15: R_ATAS dari sinyal ke D15, R_BAWAH D15 ke GND.
// Default 10k / 3,3k -> rasio 0,248 -> ADC aman sampai Vin ~13,3V.
static const int PIN_ROCKER = 15;           // D15 (ADC2_CH3)
static const float ROCKER_R_TOP_KOHM = 10.0f;
static const float ROCKER_R_BOT_KOHM = 3.3f;
static const float ROCKER_DIVIDER = ROCKER_R_BOT_KOHM / (ROCKER_R_TOP_KOHM + ROCKER_R_BOT_KOHM);
static const float ROCKER_ON_VOLTAGE = 5.0f; // > 5V ON, < 5V OFF (di sisi input)
static const float ADC_REF_VOLT = 3.3f;      // perkiraan full-scale ADC 11dB
static const float ADC_MAX_COUNT = 4095.0f;
// Threshold dalam count ADC (5,0V * rasio / 3,3V * 4095 ~= 1540)
static const int ROCKER_ON_THRESHOLD =
    (int)(ROCKER_ON_VOLTAGE * ROCKER_DIVIDER / ADC_REF_VOLT * ADC_MAX_COUNT);

// UART2 ke ESP32-CAM
static const int PIN_CAM_RX2 = 16;   // D16 RX2 <- U0T ESP32-CAM
static const int PIN_CAM_TX2 = 17;   // D17 TX2 -> U0R ESP32-CAM
static const uint32_t CAM_BAUD = 115200;

// =====================
// KONFIGURASI
// =====================
static const uint32_t SERIAL_BAUD = 115200;
static const uint32_t ULTRASONIC_TIMEOUT_US = 30000UL; // 30 ms ~ 5 m max

// Kalibrasi pedal Gas / Rem (ADC 0-4095)
// Gas (Port 3 / D35): nilai idle/no-gas sekitar 2400-2500, di atas itu = gas.
static const int GAS_IDLE_RAW = 2450;   // <= nilai ini dianggap tidak nginjak gas
static const int GAS_MAX_RAW  = 4095;   // gas penuh (mentah)
// Rem (Port 1 / D32): sensor idle = 4095 (tidak direm). Saat direm nilai TURUN (<4095).
// Di code dinormalisasi jadi persen rem: 4095 -> 0%, sedikit turun -> mulai rem,
// sampai REM_FULL_RAW -> 100%. Ubah REM_START_RAW (mis. 4000) bila noise idle perlu deadband.
static const int REM_REST_RAW  = 4095;       // tidak direm (mentah) = 0% rem
static const int REM_START_RAW = REM_REST_RAW; // mulai rem tepat di bawah 4095
static const int REM_FULL_RAW  = 1500;       // rem penuh (sesuaikan jika perlu)

// Safety: motor hanya aktif saat saklar rocker ON (Vin > 5V).
// Set false bila ingin motor mengikuti gas/rem tanpa syarat rocker ON (mis. saat bench test).
static const bool MOTOR_REQUIRE_ROCKER = true;

// Kalibrasi transmisi joystick (X = VRx/GPIO36, Y = VRy/GPIO39, ADC 0-4095)
// Sesuai logika yang diberikan; sesuaikan setelah kalibrasi joystick fisik.
static const int JOY_EDGE_LOW  = 400;   // mentok bawah (0..400)
static const int JOY_EDGE_HIGH = 3700;  // mentok atas (3700..4095)
static const int JOY_CENTER    = 1800;  // tengah sumbu
static const int JOY_TOL_1800  = 450;   // toleransi sekitar tengah (1350..2250)
static const int JOY_G5_X_MIN  = 3600;  // gigi 5: X >= 3600 dan Y >= EDGE_HIGH
static const int JOY_G1_X_MIN  = 2500;  // gigi 1: X >= 2500 dan Y <= EDGE_LOW
static const int JOY_G2_X_MAX  = 1800;  // gigi 2: X <= 1800 dan Y <= EDGE_LOW
static const int JOY_G4_Y_MAX  = 1920 + 250; // gigi 4: X <= EDGE_LOW dan Y <= 2170

// Periode tiap task (ms)
static const uint32_t PERIOD_ENCODER_MS = 50;
static const uint32_t PERIOD_ULTRASONIC_MS = 200;
static const uint32_t PERIOD_TEMP_MS = 1000;
static const uint32_t PERIOD_IMU_MS = 1000;
static const uint32_t PERIOD_ANALOG_MS = 100;
static const uint32_t PERIOD_CAM_MS = 10;
static const uint32_t PERIOD_CAM_FRAME_MS = 1000;  // kirim frame mentah tiap 1 detik
static const uint32_t CAM_LINK_TIMEOUT_MS = 5000;  // ACK belum diterima -> LINK WAITING
static const uint32_t PERIOD_CONTROL_MS = 50;     // kontrol motor gas/rem
static const uint32_t PERIOD_MONITOR_MS = 1000;

// Prioritas (relatif terhadap tskIDLE_PRIORITY=1)
static const UBaseType_t PRIO_MONITOR = tskIDLE_PRIORITY + 1;
static const UBaseType_t PRIO_SENSOR = tskIDLE_PRIORITY + 2;
static const UBaseType_t PRIO_ENCODER = tskIDLE_PRIORITY + 3;
static const UBaseType_t PRIO_CONTROL = tskIDLE_PRIORITY + 4;

// Core affinity
static const BaseType_t CORE_0 = 0; // PRO_CPU
static const BaseType_t CORE_1 = 1; // APP_CPU (Arduino loopTask default)

// PWM (LEDC) untuk L298N ENA
static const int PWM_CHANNEL = 0;
static const int PWM_FREQ = 20000;   // 20 kHz
static const int PWM_RES_BITS = 8;   // 0-255

// =====================
// SHARED STATE (dilindungi mutex)
// =====================
typedef struct {
  // Encoder
  long encC1;
  long encC2;
  long encDeltaC1;
  long encDeltaC2;

  // HC-SR04
  float distanceCm;
  bool distanceValid;

  // DS18B20
  float temperatureC;
  bool tempValid;

  // I2C / IMU
  bool i2cOk;
  uint8_t i2cCount;
  uint8_t i2cAddr[8];

  // ADC1
  int ldr;
  int joyVrx;
  int joyVry;
  int rem;     // Port 1 (D32)
  int setir;   // Port 2 (D33)
  int gas;     // Port 3 (D35)

  // Transmisi joystick (X/Y -> gigi '1','2','3','4','5','R','N')
  char transmisi;     // huruf gigi hasil bacaGigi()
  bool joySwPressed;  // true saat tombol joystick ditekan (jika PIN_JOY_SW >= 0)

  // Saklar rocker (hanya dibaca)
  int rockerRaw;      // ADC2_CH3 (untuk kalibrasi)
  float rockerVin;    // tegangan input hasil konversi balik dari pembagi (Volt)
  bool rockerOn;      // true saat Vin > 5,0V

  // Turunan pedal (untuk kontrol motor lokal)
  uint8_t gasPct;      // 0-100% (hasil normalisasi dari raw gas)
  uint8_t remPct;      // 0-100% (0 = tidak direm/4095, 100 = rem penuh)
  uint8_t motorCmdPct; // 0-100% perintah akhir setelah rem mengurangi gas
  uint8_t motorPwm;    // 0-255 PWM aktual ke ENA

  // UART2 CAM (link status)
  uint32_t camTxFrames;
  uint32_t camRxBytes;
  uint32_t camRxLines;
  uint32_t camAckSeq;
  uint32_t camLastAckMs;
  bool camLinkOk;
  char lastCamLine[96];
} SystemState;

static SystemState state = {};
static SemaphoreHandle_t stateMutex = nullptr;
static SemaphoreHandle_t printMutex = nullptr;

static inline void stateLock() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
}
static inline void stateUnlock() {
  xSemaphoreGive(stateMutex);
}

// Ambil "seq" dari ACK JSON CAM hanya untuk monitoring link (bukan perintah)
static bool parseAckSeq(const char *json, uint32_t &out) {
  const char *key = "\"seq\":";
  const char *p = strstr(json, key);
  if (!p) return false;
  p += strlen(key);
  while (*p == ' ' || *p == '\t') p++;
  if (*p < '0' || *p > '9') return false;
  char *end = nullptr;
  unsigned long v = strtoul(p, &end, 10);
  if (end == p) return false;
  out = (uint32_t)v;
  return true;
}

// Frame mentah untuk ESP32-CAM (CAM yang menyusun JSON rapi)
static String buildRawFrame(const SystemState &s, uint32_t seq) {
  char distStr[16] = "NA";
  char tempStr[16] = "NA";
  if (s.distanceValid) snprintf(distStr, sizeof(distStr), "%.2f", s.distanceCm);
  if (s.tempValid) snprintf(tempStr, sizeof(tempStr), "%.2f", s.temperatureC);

  char frame[240];
  int n = snprintf(frame, sizeof(frame),
                   "T|%lu|%lu|%ld|%ld|%s|%s|%d|%d|%d|%d|%d|%d|%d|%ld|%d|%u|%u|%u|%u|%u|%c|%d",
                   (unsigned long)seq,
                   (unsigned long)millis(),
                   s.encC1, s.encC2,
                   distStr, tempStr,
                   s.ldr, s.joyVrx, s.joyVry, s.rem, s.setir, s.gas,
                   s.rockerOn ? 1 : 0,
                   (long)lround(s.rockerVin * 1000.0f),
                   s.i2cOk ? 1 : 0,
                   (unsigned)s.i2cCount,
                   (unsigned)s.gasPct,
                   (unsigned)s.remPct,
                   (unsigned)s.motorCmdPct,
                   (unsigned)s.motorPwm,
                   s.transmisi ? s.transmisi : 'N',
                   s.joySwPressed ? 1 : 0);
  if (n < 0 || n >= (int)sizeof(frame)) return "";
  return String(frame);
}

// =====================
// OBJEK SENSOR (milik task tertentu, tidak diakses lintas task)
// =====================
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18b20(&oneWire);

// Encoder counters di-update ISR
static volatile long encC1Raw = 0;
static volatile long encC2Raw = 0;

void IRAM_ATTR isrEncoderC1() {
  encC1Raw++;
}

void IRAM_ATTR isrEncoderC2() {
  encC2Raw++;
}

// =====================
// HELPER
// =====================
static float readUltrasonicCm() {
  digitalWrite(PIN_US_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_US_ECHO, HIGH, ULTRASONIC_TIMEOUT_US);
  if (duration == 0) return NAN;
  return (duration * 0.0343f) / 2.0f;
}


static inline int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static uint8_t gasRawToPct(int raw) {
  if (raw <= GAS_IDLE_RAW) return 0;
  long span = (long)GAS_MAX_RAW - (long)GAS_IDLE_RAW;
  if (span <= 0) return 0;
  long pct = ((long)raw - (long)GAS_IDLE_RAW) * 100L / span;
  return (uint8_t)clampInt((int)pct, 0, 100);
}

static uint8_t remRawToPct(int raw) {
  // 4095 (idle) -> 0% rem; makin turun di bawah 4095 -> makin besar % rem.
  if (raw >= REM_REST_RAW) return 0;
  int clamped = clampInt(raw, REM_FULL_RAW, REM_REST_RAW);
  long span = (long)REM_START_RAW - (long)REM_FULL_RAW;
  if (span <= 0) return 100;
  long pct = ((long)REM_START_RAW - (long)clamped) * 100L / span;
  return (uint8_t)clampInt((int)pct, 0, 100);
}

static void setMotorPwm(uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_L298N_ENA, duty);
#else
  ledcWrite(PWM_CHANNEL, duty);
#endif
}

// Transmisi joystick: X = VRx (GPIO36), Y = VRy (GPIO39), ADC 0-4095.
// Urutan pengecekan mengikuti logika yang diberikan (ekstrem dulu, lalu sisi, sisanya Netral).
static char bacaGigi(int x, int y) {
  // 1. Cek posisi sudut / ekstrem dulu agar tidak bentrok
  if (x >= JOY_G5_X_MIN && y >= JOY_EDGE_HIGH) return '5';
  if (x >= JOY_G1_X_MIN && y <= JOY_EDGE_LOW)  return '1';
  if (x <= JOY_G2_X_MAX && y <= JOY_EDGE_LOW)  return '2';

  // 2. Cek posisi sisi / tengah-samping
  if (x >= JOY_EDGE_HIGH && abs(y - JOY_CENTER) <= JOY_TOL_1800) return '3';
  if (x <= JOY_EDGE_LOW  && y <= JOY_G4_Y_MAX)                    return '4';
  if (y >= JOY_EDGE_HIGH && abs(x - JOY_CENTER) <= JOY_TOL_1800) return 'R';

  // 3. Selain titik di atas dianggap Netral
  return 'N';
}
// =====================
// TASK: ENCODER (D13, D14)
// =====================
static void taskEncoder(void *arg) {
  (void)arg;
  TickType_t lastWake = xTaskGetTickCount();
  long prevC1 = 0, prevC2 = 0;

  for (;;) {
    long c1, c2;
    noInterrupts();
    c1 = encC1Raw;
    c2 = encC2Raw;
    interrupts();

    stateLock();
    state.encC1 = c1;
    state.encC2 = c2;
    state.encDeltaC1 = c1 - prevC1;
    state.encDeltaC2 = c2 - prevC2;
    stateUnlock();

    prevC1 = c1;
    prevC2 = c2;
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_ENCODER_MS));
  }
}

// =====================
// TASK: HC-SR04 (D23 Trig, D19 Echo)
// =====================
static void taskUltrasonic(void *arg) {
  (void)arg;
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    float cm = readUltrasonicCm();
    stateLock();
    state.distanceCm = cm;
    state.distanceValid = !isnan(cm);
    stateUnlock();

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_ULTRASONIC_MS));
  }
}

// =====================
// TASK: DS18B20 (D4)
// =====================
static void taskTemperature(void *arg) {
  (void)arg;
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    ds18b20.requestTemperatures();
    float tempC = ds18b20.getTempCByIndex(0);
    bool valid = (tempC != DEVICE_DISCONNECTED_C);

    stateLock();
    state.temperatureC = valid ? tempC : NAN;
    state.tempValid = valid;
    stateUnlock();

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_TEMP_MS));
  }
}

// =====================
// TASK: IMU / I2C (D26 SDA, D27 SCL)
// Saat ini melakukan probe alamat I2C.
// Tambahkan driver IMU spesifik (mis. MPU6050) di sini setelah modul dipastikan.
// =====================
static void taskIMU(void *arg) {
  (void)arg;
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    uint8_t found[8] = {0};
    uint8_t count = 0;
    bool ok = true;

    // I2C diakses HANYA oleh task ini -> aman tanpa mutex Wire
    for (uint8_t addr = 1; addr < 127 && count < 8; addr++) {
      Wire.beginTransmission(addr);
      if (Wire.endTransmission() == 0) {
        found[count++] = addr;
      }
    }
    if (count == 0) ok = false;

    stateLock();
    state.i2cOk = ok;
    state.i2cCount = count;
    for (uint8_t i = 0; i < 8; i++) state.i2cAddr[i] = found[i];
    stateUnlock();

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_IMU_MS));
  }
}

// =====================
// TASK: ADC (ADC1 D34/36/39/32/33/35 + ADC2_CH3 D15 rocker)
// Satu-satunya task yang memanggil analogRead() -> tidak ada kontensi ADC
// =====================
static void taskAnalog(void *arg) {
  (void)arg;
  TickType_t lastWake = xTaskGetTickCount();
  bool prevRockerHigh = false;
  bool rockerStable = false;

  for (;;) {
    int ldr = analogRead(PIN_LDR);
    int vrx = analogRead(PIN_JOY_VRX);
    int vry = analogRead(PIN_JOY_VRY);
    int rem = analogRead(PIN_REM);
    int setir = analogRead(PIN_SETIR);
    int gas = analogRead(PIN_GAS);
    int rockerRaw = analogRead(PIN_ROCKER); // GPIO15 = ADC2_CH3 (WiFi tidak dipakai)
    // Konversi balik ke tegangan sisi input sebelum pembagi
    float rockerVin = (rockerRaw / ADC_MAX_COUNT) * ADC_REF_VOLT / ROCKER_DIVIDER;

    // Vin > 5,0V = ON, Vin < 5,0V = OFF; debounce 2 sampel berturut-turut (~200 ms)
    bool rockerHigh = (rockerRaw > ROCKER_ON_THRESHOLD);
    if (rockerHigh == prevRockerHigh) {
      rockerStable = rockerHigh;
    }
    prevRockerHigh = rockerHigh;

    // Normalisasi pedal:
    // - GAS (Port 3 / D35): idle 2400-2500 => 0%, di atas idle naik sampai 4095 => 100%
    // - REM (Port 1 / D32): idle 4095 => 0% (tidak direm), turun saat direm => sampai 100%
    uint8_t gasPct = gasRawToPct(gas);
    uint8_t remPct = remRawToPct(rem);
    // Rem mengurangi gas (selisih). Contoh: gas 80%, rem 30% => motor 50%.
    int cmdPct = (int)gasPct - (int)remPct;
    cmdPct = clampInt(cmdPct, 0, 100);

    // Transmisi dari sumbu X/Y joystick
    char gear = bacaGigi(vrx, vry);
    bool joySwPressed = (PIN_JOY_SW >= 0) && (digitalRead(PIN_JOY_SW) == LOW);

    stateLock();
    state.ldr = ldr;
    state.joyVrx = vrx;
    state.joyVry = vry;
    state.rem = rem;
    state.setir = setir;
    state.gas = gas;
    state.rockerRaw = rockerRaw;
    state.rockerVin = rockerVin;
    state.rockerOn = rockerStable;
    state.gasPct = gasPct;
    state.remPct = remPct;
    state.motorCmdPct = (uint8_t)cmdPct;
    state.transmisi = gear;
    state.joySwPressed = joySwPressed;
    stateUnlock();

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_ANALOG_MS));
  }
}

// =====================
// TASK: KONTROL MOTOR LOKAL (Gas/Rem -> L298N)
// Gas (Port 3/D35): 2400-2500 = no gas (0%), naik ke 4095 = 100%
// Rem (Port 1/D32): 4095 = no rem (0%), turun saat direm => rem% naik
// PWM motor = gas% - rem% (clamp 0-100), dipetakan ke 0-255.
// =====================
static void taskControl(void *arg) {
  (void)arg;
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    stateLock();
    bool rockerOn = state.rockerOn;
    uint8_t cmdPct = state.motorCmdPct;
    stateUnlock();

    // Safety: hanya jalan saat rocker ON (bila MOTOR_REQUIRE_ROCKER = true)
    bool enable = MOTOR_REQUIRE_ROCKER ? rockerOn : true;
    uint8_t duty = enable ? (uint8_t)map(cmdPct, 0, 100, 0, 255) : 0;

    // Arah maju default (IN1/IN2) saat ada duty; stop saat 0
    if (PIN_L298N_IN1 >= 0 && PIN_L298N_IN2 >= 0) {
      if (duty == 0) {
        digitalWrite(PIN_L298N_IN1, LOW);
        digitalWrite(PIN_L298N_IN2, LOW);
      } else {
        digitalWrite(PIN_L298N_IN1, HIGH); // FWD
        digitalWrite(PIN_L298N_IN2, LOW);
      }
    }
    setMotorPwm(duty);

    stateLock();
    state.motorPwm = duty;
    stateUnlock();

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_CONTROL_MS));
  }
}

// =====================
// TASK: UART2 ESP32-CAM (D16 RX2, D17 TX2)
// Mengirim frame mentah T|... secara periodik dan menerima ACK JSON dari CAM.
// TIDAK ada eksekusi perintah dari CAM (kontrol motor murni lokal dari Gas/Rem).
// =====================
static void taskCamUart(void *arg) {
  (void)arg;
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t lastSendMs = 0;
  uint32_t seq = 0;
  char rxLine[128];
  size_t rxLen = 0;

  for (;;) {
    // Terima ACK JSON dari CAM (line-based)
    while (Serial2.available() > 0) {
      char c = (char)Serial2.read();
      if (c == '\r') continue;
      if (c == '\n') {
        rxLine[rxLen] = '\0';
        if (rxLen > 0) {
          uint32_t ackSeq = 0;
          bool isAck = (rxLine[0] == '{') && parseAckSeq(rxLine, ackSeq);

          stateLock();
          strncpy(state.lastCamLine, rxLine, sizeof(state.lastCamLine) - 1);
          state.lastCamLine[sizeof(state.lastCamLine) - 1] = '\0';
          state.camRxBytes += rxLen;
          state.camRxLines++;
          if (isAck) {
            state.camAckSeq = ackSeq;
            state.camLastAckMs = millis();
            state.camLinkOk = true;
          }
          stateUnlock();

          xSemaphoreTake(printMutex, portMAX_DELAY);
          Serial.print(F("[CAM->ESP32] "));
          Serial.println(rxLine);
          xSemaphoreGive(printMutex);
        }
        rxLen = 0;
      } else if (rxLen < sizeof(rxLine) - 1) {
        rxLine[rxLen++] = c;
      } else {
        rxLen = 0; // overflow: reset buffer
      }
    }

    // Cek timeout link berdasarkan ACK terakhir
    stateLock();
    bool linkOk = state.camLinkOk &&
                  (millis() - state.camLastAckMs <= CAM_LINK_TIMEOUT_MS);
    state.camLinkOk = linkOk;
    stateUnlock();

    // Kirim frame data mentah ke CAM secara periodik
    uint32_t nowMs = millis();
    if (nowMs - lastSendMs >= PERIOD_CAM_FRAME_MS) {
      lastSendMs = nowMs;

      SystemState snapshot;
      stateLock();
      snapshot = state;
      stateUnlock();

      String frame = buildRawFrame(snapshot, seq);
      if (frame.length() > 0) {
        Serial2.println(frame);
        stateLock();
        state.camTxFrames++;
        stateUnlock();
        seq++;
      }
    }

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_CAM_MS));
  }
}

// =====================
// TASK: MONITOR SERIAL USB (debug, 1 Hz)
// =====================
static void taskMonitor(void *arg) {
  (void)arg;
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    SystemState s;
    stateLock();
    s = state;
    stateUnlock();

    xSemaphoreTake(printMutex, portMAX_DELAY);
    Serial.println(F("---------- STATUS (FreeRTOS / GAS-REM) ----------"));
    Serial.print(F("Encoder C1(D13): ")); Serial.print(s.encC1);
    Serial.print(F(" (d=")); Serial.print(s.encDeltaC1); Serial.print(F(")"));
    Serial.print(F(" | C2(D14): ")); Serial.print(s.encC2);
    Serial.print(F(" (d=")); Serial.print(s.encDeltaC2); Serial.println(F(")"));

    Serial.print(F("HC-SR04 (D23/D19): "));
    if (s.distanceValid) { Serial.print(s.distanceCm, 2); Serial.println(F(" cm")); }
    else Serial.println(F("out of range / no echo"));

    Serial.print(F("DS18B20 (D4): "));
    if (s.tempValid) { Serial.print(s.temperatureC, 2); Serial.println(F(" C")); }
    else Serial.println(F("tidak terbaca (cek pull-up 4.7k)"));

    Serial.print(F("I2C IMU (D26/D27): "));
    if (s.i2cOk) {
      Serial.print(s.i2cCount); Serial.print(F(" device: "));
      for (uint8_t i = 0; i < s.i2cCount; i++) {
        if (s.i2cAddr[i] < 16) Serial.print('0');
        Serial.print(s.i2cAddr[i], HEX);
        Serial.print(' ');
      }
      Serial.println();
    } else Serial.println(F("tidak ada device"));

    Serial.print(F("LDR(D34)=")); Serial.print(s.ldr);
    Serial.print(F(" | Joy VRx(36)=")); Serial.print(s.joyVrx);
    Serial.print(F(" | Joy VRy(39)=")); Serial.print(s.joyVry);
    Serial.println();
    Serial.print(F("Rem(Port1/D32)=")); Serial.print(s.rem);
    Serial.print(F(" (")); Serial.print(s.remPct); Serial.print(F("%)"));
    Serial.print(F(" | Setir(Port2/D33)=")); Serial.print(s.setir);
    Serial.print(F(" | Gas(Port3/D35)=")); Serial.print(s.gas);
    Serial.print(F(" (")); Serial.print(s.gasPct); Serial.println(F("%)"));
    Serial.print(F("Motor cmd=")); Serial.print(s.motorCmdPct);
    Serial.print(F("% | PWM=")); Serial.print(s.motorPwm); Serial.println(F("/255"));
    Serial.print(F("Transmisi=")); Serial.print(s.transmisi);
    Serial.print(F(" (X=")); Serial.print(s.joyVrx);
    Serial.print(F(" Y=")); Serial.print(s.joyVry);
    Serial.print(F(")"));
    if (PIN_JOY_SW >= 0) Serial.print(s.joySwPressed ? F(" [SW pressed]") : F(""));
    Serial.println();

    Serial.print(F("Rocker(D15): ")); Serial.print(s.rockerOn ? F("ON (>5V)") : F("OFF (<5V)"));
    Serial.print(F(" [Vin=")); Serial.print(s.rockerVin, 2); Serial.print(F("V"));
    Serial.print(F(", raw=")); Serial.print(s.rockerRaw);
    Serial.print(F(", thr=")); Serial.print(ROCKER_ON_THRESHOLD); Serial.println(F("]"));

    Serial.print(F("UART2 CAM(D16/D17): TX frames=")); Serial.print(s.camTxFrames);
    Serial.print(F(" | RX bytes=")); Serial.print(s.camRxBytes);
    Serial.print(F(" | RX lines=")); Serial.print(s.camRxLines);
    Serial.print(F(" | ACK seq=")); Serial.print(s.camAckSeq);
    Serial.print(F(" | LINK=")); Serial.println(s.camLinkOk ? F("OK") : F("WAITING"));
    Serial.print(F("Last CAM line: ")); Serial.println(s.lastCamLine[0] ? s.lastCamLine : "-");
    Serial.println();
    xSemaphoreGive(printMutex);

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MONITOR_MS));
  }
}

// =====================
// SETUP: init hardware + buat mutex + spawn task
// =====================
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);
  Serial.println();
  Serial.println(F("========================================"));
  Serial.println(F(" ESP32 Utama - Project Blackbox (RTOS)"));
  Serial.println(F(" Mode: Sensor + Gas/Rem -> Motor (lokal) + frame T| ke CAM"));
  Serial.println(F("========================================"));

  // --- GPIO digital ---
  pinMode(PIN_US_TRIG, OUTPUT);
  digitalWrite(PIN_US_TRIG, LOW);
  pinMode(PIN_US_ECHO, INPUT); // lewat pembagi tegangan 1k/2k
  pinMode(PIN_ROCKER, INPUT);  // ADC2_CH3, lewat pembagi 10k/3.3k (Vin >5V = ON)

  // --- L298N PWM (kontrol gas/rem) ---
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_L298N_ENA, PWM_FREQ, PWM_RES_BITS);
#else
  ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RES_BITS);
  ledcAttachPin(PIN_L298N_ENA, PWM_CHANNEL);
#endif
  if (PIN_L298N_IN1 >= 0) { pinMode(PIN_L298N_IN1, OUTPUT); digitalWrite(PIN_L298N_IN1, LOW); }
  if (PIN_L298N_IN2 >= 0) { pinMode(PIN_L298N_IN2, OUTPUT); digitalWrite(PIN_L298N_IN2, LOW); }
  setMotorPwm(0);

  // --- Encoder (interrupt) ---
  pinMode(PIN_ENC_C1, INPUT_PULLUP);
  pinMode(PIN_ENC_C2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_C1), isrEncoderC1, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_C2), isrEncoderC2, RISING);

  // --- ADC1 ---
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(PIN_LDR, INPUT);
  pinMode(PIN_JOY_VRX, INPUT);
  pinMode(PIN_JOY_VRY, INPUT);
  pinMode(PIN_SETIR, INPUT);
  pinMode(PIN_GAS, INPUT);
  pinMode(PIN_REM, INPUT);
  if (PIN_JOY_SW >= 0) pinMode(PIN_JOY_SW, INPUT_PULLUP); // LOW saat tombol ditekan

  // --- I2C / IMU ---
  Wire.begin(PIN_IMU_SDA, PIN_IMU_SCL);
  // --- DS18B20 ---
  ds18b20.begin();
  // --- UART2 ke ESP32-CAM ---
  Serial2.begin(CAM_BAUD, SERIAL_8N1, PIN_CAM_RX2, PIN_CAM_TX2);

  // --- Mutex ---
  stateMutex = xSemaphoreCreateMutex();
  printMutex = xSemaphoreCreateMutex();
  if (!stateMutex || !printMutex) {
    Serial.println(F("[FATAL] Gagal membuat mutex!"));
    vTaskDelete(NULL);
    return;
  }

  // --- Spawn task (nama, fungsi, stack, param, prioritas, handle, core) ---
  xTaskCreatePinnedToCore(taskEncoder,    "Encoder",    2048, nullptr, PRIO_ENCODER, nullptr, CORE_1);
  xTaskCreatePinnedToCore(taskUltrasonic, "Ultrasonic", 3072, nullptr, PRIO_SENSOR,  nullptr, CORE_0);
  xTaskCreatePinnedToCore(taskTemperature,"DS18B20",    3072, nullptr, PRIO_SENSOR,  nullptr, CORE_0);
  xTaskCreatePinnedToCore(taskIMU,        "IMU_I2C",    3072, nullptr, PRIO_SENSOR,  nullptr, CORE_0);
  xTaskCreatePinnedToCore(taskAnalog,     "ADC1",       3072, nullptr, PRIO_SENSOR,  nullptr, CORE_0);
  xTaskCreatePinnedToCore(taskControl,    "Control",    2048, nullptr, PRIO_CONTROL, nullptr, CORE_1);
  xTaskCreatePinnedToCore(taskCamUart,    "CamUART2",   3072, nullptr, PRIO_SENSOR,  nullptr, CORE_0);
  xTaskCreatePinnedToCore(taskMonitor,    "Monitor",    4096, nullptr, PRIO_MONITOR, nullptr, CORE_1);

  Serial.println(F("[OK] 8 task FreeRTOS berjalan. Pin map sesuai dokumentasi."));
  Serial.println();

  // Hapus loopTask Arduino agar tidak memakan stack & CPU (kode murni RTOS)
  vTaskDelete(NULL);
}

// Tidak dipakai: setup() menghapus loopTask setelah semua task dibuat.
void loop() {}
