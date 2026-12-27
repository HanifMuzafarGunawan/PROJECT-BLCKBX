
# Dokumentasi Skematik Rangkaian Sistem ESP32

Dokumen ini berisi panduan pemetaan pin (*pinout mapping*), daftar komponen, dan catatan penting perakitan berdasarkan diagram skematik yang diberikan.

---

## 1. Daftar Komponen Utama

* **Mikrokontroler Utama:** ESP32 (dengan *Expansion Board*)
* **Modul Kamera:** ESP32-CAM
* **Driver Motor:** L298N
* **Aktuator:** Motor DC dengan Encoder (C1 & C2)
* **Sensor:**
  * Sensor IMU (I2C: SDA & SCL)
  * Sensor Ultrasonik HC-SR04
  * Sensor Suhu DS18B20 (dengan resistor *pull-up* $4,7\text{ k}\Omega$)
  * Sensor Cahaya LDR (Modul)
* **Input & Kontrol:**
  * Modul Joystick (VRx & VRy)
  * 3x Potensiometer
  * Saklar Rocker (*Rocker Switch*)
* **Lain-lain:**
  * Modul RTC (dengan baterai CR2032 3V) — *terlihat di skematik terhubung ke ESP32-CAM*
  * *Power Supply* eksternal (PSU)
  * *Breadboard*

---

## 2. Tabel Pemetaan Pin (Pinout) — ESP32 Utama

Berikut adalah koneksi pin GPIO pada ESP32 utama ke masing-masing komponen:

| GPIO | Tersambung ke | Catatan |
| :--- | :--- | :--- |
| **D13** | Encoder C1 | |
| **D14** | Encoder C2 | |
| **D25** | L298N ENA | **Lepas jumper ENA** pada modul L298N |
| **D18** | L298N IN1 | Arah motor |
| **D21** | L298N IN2 | Arah motor |
| **D26** | IMU SDA | Jalur data I2C |
| **D27** | IMU SCL | Jalur *clock* I2C |
| **D23** | HC-SR04 Trig | Dipindah |
| **D19** | HC-SR04 Echo | Dipindah, **lewat pembagi tegangan** $1\text{ k}\Omega$ / $2\text{ k}\Omega$ |
| **D4** | DS18B20 DATA | Dipindah, **pull-up** $4,7\text{ k}\Omega$ ke $3,3\text{V}$ |
| **D34** | LDR OUT | Pin *input-only* (ADC1) |
| **VP (36)** | Joystick VRx | Pin *input-only* (ADC1) |
| **VN (39)** | Joystick VRy | Pin *input-only* (ADC1) |
| **D32** | Pot 1 / Rem (Port 1) | Dipindah (ADC1) |
| **D33** | Pot 2 / Setir (Port 2) | Dipindah (ADC1) |
| **D35** | Pot 3 / Gas (Port 3) | Dipindah (ADC1, input-only) |
| **D15** | Saklar rocker | |
| **D16 (RX2)** | ESP32-CAM U0T | Dipindah (Komunikasi Serial UART2) |
| **D17 (TX2)** | ESP32-CAM U0R | Dipindah (Komunikasi Serial UART2) |

---

## 3. Catatan Penting Perakitan

1. **Pembagi Tegangan HC-SR04:**
   Pin `Echo` dari sensor HC-SR04 mengeluarkan logika $5\text{V}$, sedangkan pin GPIO ESP32 hanya toleran terhadap $3,3\text{V}$. Pastikan jalur dari `Echo` menuju **D19** melewati rangkaian pembagi tegangan menggunakan resistor $1\text{ k}\Omega$ dan $2\text{ k}\Omega$ agar ESP32 tidak rusak.
2. **Resistor Pull-Up DS18B20:**
   Pasang resistor $4,7\text{ k}\Omega$ antara jalur **DATA (D4)** dan jalur tegangan **$3,3\text{V}$** agar pembacaan sensor suhu stabil.
3. **Jumper L298N:**
   Lepas *jumper* pada pin **ENA** di driver motor L298N sebelum menghubungkannya ke pin **D25** untuk memungkinkan kontrol kecepatan motor menggunakan sinyal PWM.
4. **Komunikasi Serial (UART2):**
   Pastikan koneksi antara ESP32 utama dan ESP32-CAM disilangkan (*cross-over*):
   * `D16 (RX2)` ESP32 $\leftrightarrow$ `U0T (TX)` ESP32-CAM
   * `D17 (TX2)` ESP32 $\leftrightarrow$ `U0R (RX)` ESP32-CAM
5. **Ground (GND) Bersama:**
   Pastikan semua jalur `GND` (ESP32, *breadboard*, L298N, sensor, dan PSU) terhubung menjadi satu (*common ground*).

   buatkan 
- codingan komunikasi untk esp cam to esp 32 devkit v1
- membaca modul RTC
- menerima data 
- nyimpen data ke sdcard
- da nkirim ke MQTT dengan Thingsboard

buatkan dulu codenya, masalah pin akan disesuaikan 

Ini tabelnya, tinggal kamu copy paste aja:

| Modul | Pin modul | ESP32 |
| --- | --- | --- |
| Encoder motor | C1 | D13 |
| Encoder motor | C2 | D14 |
| L298N | ENA | D25 |
| L298N | IN1 | D18 |
| L298N | IN2 | D21 |
| IMU | SDA | D26 |
| IMU | SCL | D27 |
| HC-SR04 | Trig | D23 |
| HC-SR04 | Echo (lewat pembagi tegangan) | D19 |
| DS18B20 | DATA | D4 |
| LDR | OUT | D34 |
| Joystick | VRx | VP (36) |
| Joystick | VRy | VN (39) |
| Potensiometer 1 | Wiper | D32 |
| Potensiometer 2 | Wiper | D33 |
| Potensiometer 3 | Wiper | D35 |
| Saklar rocker | Tengah | D15 |
| ESP32-CAM | U0T | RX2 (D16) |
| ESP32-CAM | U0R | TX2 (D17) |

Kolom modulnya aku isi ulang di tiap baris biar pas kamu paste ke Excel atau Google Sheets nggak kosong dan tetap rapi.