# 🐭 Micromouse v0.1 (STM32F411CEU6)

[![PlatformIO](https://img.shields.io/badge/PlatformIO-Core%20v6.1+-orange.svg)](https://platformio.org/)
[![Framework](https://img.shields.io/badge/Framework-STM32%20Arduino-blue.svg)](https://github.com/stm32duino/Arduino_Core_STM32)
[![MCU](https://img.shields.io/badge/MCU-STM32F411CEU6%20100MHz-green.svg)](https://www.st.com/en/microcontrollers-microprocessors/stm32f411ce.html)
[![Hardware](https://img.shields.io/badge/EDA-EasyEDA%20Pro-critical.svg)](https://pro.easyeda.com/)
[![Build Status](https://img.shields.io/badge/Build-Passing%20(0%20Errors)-brightgreen.svg)]()

Firmware robot **Micromouse Otonom (Grid 4×4 / 6×6 / hingga 16×16)** berperforma tinggi berbasis mikrokontroler **STM32F411CEU6 (WeAct Black Pill)** (juga mendukung **STM32F401CC**). Dirancang dan disesuaikan secara presisi berdasarkan skematik dan layout PCB EasyEDA Pro dengan sistem kemudi diferensial belakang (*rear-wheel drive*) dan susunan 5 sensor optik IR di depan.

---

## 📑 Daftar Isi
1. [Fitur Utama](#-fitur-utama)
2. [Spesifikasi Perangkat Keras & Kinematika](#-spesifikasi-perangkat-keras--kinematika-hasil-scan-pcb)
3. [Daftar Pinout & Netlist Lengkap](#-daftar-pinout--netlist-lengkap)
4. [Arsitektur Perangkat Lunak](#-arsitektur-perangkat-lunak)
5. [Strategi Navigasi: Scan vs Fast Run](#-strategi-navigasi-scan-vs-fast-run)
6. [Kinematika Diagonal & Pelurusan Otomatis](#-kinematika-navigasi-diagonal--pelurusan-otomatis)
7. [Sensor Fusion: Peran MPU6050 vs Encoder](#-sensor-fusion-peran-mpu6050-vs-encoder)
8. [Antarmuka Pengguna (Tombol, OLED, Buzzer, LED)](#-antarmuka-pengguna-tombol-oled-buzzer-led)
9. [Penyimpanan Memori Flash Non-Volatile](#-penyimpanan-memori-flash-non-volatile)
10. [Perintah Serial CLI](#-perintah-serial-cli)
11. [Panduan Kompilasi & Pengunggahan](#-panduan-kompilasi--pengunggahan)
12. [Prosedur Kalibrasi Lapangan](#-prosedur-kalibrasi-lapangan)
13. [7 Fitur Unggulan Tingkat Kompetisi](#-7-fitur-unggulan-tingkat-kompetisi-competition-ready)

---

## 🚀 Fitur Utama

- **Dual-Mode Navigation Engine (Lantai PWM Tunable + Anti-Stiction Kick-Start)**:
  - **Mode Scan (Eksplorasi Smooth & Tenang)**: Pemetaan labirin menggunakan **State-Space Turn-Aware Floodfill** tepi-ke-tepi dengan laju tenang & stabil (`115 PWM` maju kontinu tanpa berhenti per sel di lorong lurus, `120 PWM` pivot presisi 90°/180° di pusat sel, lantai `MOTOR_MIN_PWM = 80 PWM` + pulsa start anti-stiction singkat `145 PWM / 20 ms`), koreksi garis tengah lorong (*cascaded wall centering + gyro heading lock*), meluncur mulus tanpa berhenti sel-per-sel, dan akurasi sudut $\pm 2.5^\circ$.
  - **Mode Fast Run (Balapan Jalur Tercepat)**: Eksekusi otomatis lintasan optimal dari memori Flash dengan kompresi sprint multi-sel lurus + **Slalom Mengular 45°/90°/180°** (3 pilihan *Speed Tier*: `180` / `220` / `250 PWM`), lalu otomatis kembali ke Start `(0,0)` dengan kecepatan standar (`115 PWM`).
- **Ukuran Grid Labirin Dapat Disesuaikan**: Dikonfigurasi langsung di [`include/config.h`](include/config.h) — default saat ini **`6×6`** (goal di pusat `(2,2)–(3,3)`) untuk arena uji coba sedang, dengan preset siap pakai untuk **`4×4`** hingga standar kompetisi resmi **`16×16`** (goal `(7,7)–(8,8)`).
- **Penyimpanan Permanen di Flash STM32 + Checksum**: Peta labirin otomatis disimpan ke Flash Sector 7 (`0x08060000` pada F411) atau Sector 5 (`0x08020000` pada F401) lengkap dengan *magic number* berdimensi grid dan **checksum FNV-1a 32-bit**. Data tidak hilang saat baterai dicabut.
- **Sensor Fusion Cerdas**: Sinergi MPU6050 Gyro Z (kecepatan sudut & heading tetap terintegrasi selama fase pengereman) dan Wheel Encoders kuadratur (atau mode *encoderless* otomatis terkompensasi voltase baterai).
- **OLED Dashboard Modular & Bebas Dilepas (SSD1306 128×64)**: Program dirancang **100% aman dan lancar dijalankan tanpa layar OLED**. Layar bersifat opsional dan dapat dicolok sewaktu-waktu (*auto-detect hot-plug*). Saat layar tidak dipasang, pemilihan mode dipandu secara akustik oleh **nada Buzzer (bip 1× s.d. 5×)**.
- **Belokan Pivot Murni di Tempat (*Zero Reverse Motion*)**: Robot berhenti presisi di jarak aman dinding depan (`WALL_FRONT_STOP_ADC = 700`) lalu berputar simetris murni di atas sumbu roda (`≥ MOTOR_MIN_TURN_PWM`) tanpa mundur, sehingga roda belakang dan ekor bodi 100% aman dari benturan dinding.
- **Monitor Daya Baterai 1S**: Deteksi voltase baterai terintegrasi dengan proteksi *Critical Under-Voltage Cutoff* (`< 3.50V`) dan peringatan baterai rendah (`< 3.60V`).

---

## 📐 Spesifikasi Perangkat Keras & Kinematika (Hasil Scan PCB)

| Parameter | Dimensi / Keterangan |
| :--- | :--- |
| **Dimensi Papan PCB** | Panjang Outline PCB: **119.38 mm**, Lebar Outline PCB: **114.10 mm** |
| **Dimensi Fisik Robot Total** | Panjang Total: **~122.0 mm** (Ujung TCRT5000 ke pantat belakang), Lebar Total: **~104.0 mm** (Termasuk ban roda kiri & kanan) |
| **Jarak Poros Roda ke Sensor** | **78.60 mm** (Dihitung presisi dari koordinat PCB: as motor $y=-2274$ ke sensor depan $y=+821$) |
| **Wheelbase (Jarak Antar Roda)**| **~82.0 mm** (Jarak antar titik tengah tapak ban roda kiri dan kanan) |
| **Diameter Roda** | **44.0 mm** (`WHEEL_DIAMETER_MM = 44.00f`, roda + ban silikon/karet) |
| **Mikrokontroler (U1)** | **STM32F411CEU6** (ARM Cortex-M4F @ 100 MHz, 512 KB Flash, 128 KB RAM) / opsional STM32F401CC |
| **Driver Motor (U3)** | **TI DRV8833** Dual MOSFET H-Bridge (PWM 100% duty cycle capable) |
| **Motor Penggerak** | 2× Micro Metal Gearmotor N20 dengan Hall Magnetic Quadrature Encoders (360 CPR) atau N20 polos (*auto-detect*) |
| **Sensor Dinding (5x)** | 5× **TCRT5000** Optical Reflective IR Sensors (ADC1 12-bit, diinversi `4095 - raw` agar nilai tinggi = dinding dekat) |
| **IMU / Giroskop (U4)** | **InvenSense MPU6050** 6-DOF IMU (I2C 400 kHz, Gyro Z full-scale $\pm 500^\circ/\text{s}$) |
| **Layar OLED (Opsional)** | **SSD1306** 0.96 inci I2C (128×64 pixel, alamat `0x3C`/`0x3D`, Plug-and-Play) |
| **Catu Daya** | 1S LiPo/Li-Ion (3.7V – 4.2V), pembagi tegangan 10k/10k di pin `PA4` |
| **Dimensi Labirin** | Ukuran sel standar IEEE $180\text{ mm} \times 180\text{ mm}$, tebal dinding $12\text{ mm}$; grid default `6×6` (customizable s.d. `16×16`) |

---

## 🔌 Daftar Pinout & Netlist Lengkap

Pinout di bawah ini disesuaikan dengan skematik EasyEDA Pro dan [`include/config.h`](include/config.h):

```
                          ┌───────────────────────────┐
                          │      STM32F411CEU6        │
                          │        BLACK PILL         │
                          ├───────────────────────────┤
  ENC Right A   ◄─────────┤ PA0                   PB0 ├─────────► IR Front-Left (45°)
  ENC Right B   ◄─────────┤ PA1                   PB1 ├─────────► IR Left (90°)
  IR Right (90°)◄─────────┤ PA2                   PB3 ├─────────► Status LED 2
  IR Front-R(45)◄─────────┤ PA3                   PB4 ├─────────► ENC Left A
  Battery Sense ◄─────────┤ PA4                   PB5 ├─────────► ENC Left B
  IR Front-C (0)◄─────────┤ PA7                   PB6 ├─────────► I2C1 SCL (IMU & OLED)
  Motor L IN2   ──────────┤ PA9                   PB7 ├─────────► I2C1 SDA (IMU & OLED)
  Motor L IN1   ──────────┤ PA10                  PB8 ├─────────► Motor R IN1
  Status LED 1  ──────────┤ PA11                  PB9 ├─────────► Motor R IN2
  Motor nSLEEP  ──────────┤ PA15                 PB10 ├─────────► Piezo Buzzer
  Push SW4      ◄─────────┤ PC14                 PB12 ├─────────► Push SW2
  Push SW3      ◄─────────┤ PC15                 PB13 ├─────────► Push SW1
  Onboard LED   ──────────┤ PC13                      │
                          └───────────────────────────┘
```

### Tabel Rincian Pin:

| Pin STM32 | Nama Net / Makro | Tipe I/O | Komponen Terhubung & Fungsi |
| :--- | :--- | :---: | :--- |
| `PA15` | `PIN_MOTOR_SLEEP` | Output | DRV8833 `nSLEEP` (HIGH = Aktif, LOW = Standby/Hemat Daya) |
| `PA10` | `PIN_MOTOR_L_IN1` | Output (PWM) | Motor Kiri Input 1 (Maju — dibalik di firmware agar polaritas Forward maju) |
| `PA9` | `PIN_MOTOR_L_IN2` | Output (PWM) | Motor Kiri Input 2 (Mundur) |
| `PB8` | `PIN_MOTOR_R_IN1` | Output (PWM) | Motor Kanan Input 1 (Maju) |
| `PB9` | `PIN_MOTOR_R_IN2` | Output (PWM) | Motor Kanan Input 2 (Mundur) |
| `PB4` | `PIN_ENC_L_A` | Input (ExtI) | Encoder Roda Kiri Channel A (Interrupt Kuadratur) |
| `PB5` | `PIN_ENC_L_B` | Input (ExtI) | Encoder Roda Kiri Channel B |
| `PA0` | `PIN_ENC_R_A` | Input (ExtI) | Encoder Roda Kanan Channel A (Interrupt Kuadratur) |
| `PA1` | `PIN_ENC_R_B` | Input (ExtI) | Encoder Roda Kanan Channel B |
| `PB1` | `PIN_IR_LEFT` | Input (ADC1) | Sensor IR Samping Kiri (90°) |
| `PB0` | `PIN_IR_FRONT_L` | Input (ADC1) | Sensor IR Serong Kiri (45°) |
| `PA7` | `PIN_IR_FRONT_C` | Input (ADC1) | Sensor IR Tengah Depan (0°) |
| `PA3` | `PIN_IR_FRONT_R` | Input (ADC1) | Sensor IR Serong Kanan (45°) |
| `PA2` | `PIN_IR_RIGHT` | Input (ADC1) | Sensor IR Samping Kanan (90°) |
| `PA4` | `PIN_BAT_SENSE` | Input (ADC1) | Pembagi Tegangan Baterai 10k + 10k ($V_{bat} = 2 \times V_{pin}$) |
| `PB6` | `PIN_I2C_SCL` | I2C Clock | Bus I2C Bersama: MPU6050 (`0x68`/`0x69`) & SSD1306 OLED (`0x3C`/`0x3D`) |
| `PB7` | `PIN_I2C_SDA` | I2C Data | Bus I2C Bersama: MPU6050 (`0x68`/`0x69`) & SSD1306 OLED (`0x3C`/`0x3D`) |
| `PB10` | `PIN_BUZZER` | Output | Transistor Driver Buzzer Piezo (Active HIGH) |
| `PA11` | `PIN_LED1` | Output | Indikator LED 1 (Active HIGH, aktif saat `ENABLE_SERIAL_DEBUG == false`) |
| `PB3` | `PIN_LED2` | Output | Indikator LED 2 (Active HIGH) |
| `PC13` | `PIN_LED_BOARD` | Output | LED Bawaan WeAct Black Pill (Active LOW) |
| `PB13` | `PIN_SW1` | Input (Pullup) | Tombol 1: Ganti Pilihan Mode Menu (1–5) |
| `PB12` | `PIN_SW2` | Input (Pullup) | Tombol 2: Ganti Speed Tier (di Mode 4) / Pintasan Kalibrasi Cepat |
| `PC15` | `PIN_SW3` | Input (Pullup) | Tombol 3: Emergency Brake Darurat Instan |
| `PC14` | `PIN_SW4` | Input (Pullup) | Tombol 4: START / STOP Mode Aktif |

---

## 🏛 Arsitektur Perangkat Lunak

Program dirancang secara modular dan berorientasi objek dalam C++:

```
📁 micromouse/
├── 📁 include/
│   ├── config.h       # Konfigurasi pin, dimensi fisik, grid maze, kecepatan, threshold, Flash
│   ├── motors.h       # Driver H-Bridge DRV8833 (PWM, Brake, Coast, Sleep)
│   ├── encoders.h     # Interrupt kuadratur & konversi jarak milimeter + auto-detect
│   ├── sensors.h      # Filter EMA 5-channel ADC (inversi), deteksi dinding, error centering & sudut
│   ├── imu.h          # Driver I2C MPU6050 cepat, verifikasi WHO_AM_I, kalibrasi bias Z, integrasi yaw
│   ├── battery.h      # Pembacaan voltase 1S LiPo & kalkulasi persentase daya
│   ├── ui.h           # Debounce tombol SW1–SW4, emergency stop & kendali LED indikator
│   ├── buzzer.h       # Notifikasi nada suara & melodi kemenangan
│   ├── display.h      # Driver OLED SSD1306 dashboard, mini-map dinamis & grafik telemetri
│   ├── maze.h         # State-Space Turn-Aware Floodfill, persistensi Flash + Checksum, path generator
│   └── navigator.h    # Primitif gerak: moveForwardCell, sprintDistance, turn90/180, slalom/diagonal
├── 📁 scripts/
│   ├── upload.py      # Cross-platform uploader (STM32CubeProgrammer CLI / dfu-util)
│   └── setup_udev.sh  # Konfigurasi udev rules Linux untuk USB DFU, CDC & ST-Link
└── 📁 src/
    ├── main.cpp       # Finite State Machine, menu kontrol, sensor reality guard, dispatching mode
    └── *.cpp          # Implementasi masing-masing modul perangkat keras
```

---

## 🏁 Strategi Navigasi: Scan vs Fast Run

```
[ START DI SUDUT (0,0), HADAP UTARA ]
           │
           ▼
┌──────────────────────────────────────────┐
│  MODE 3: SCAN MAZE (EKSPLORASI)          │
│  - Kecepatan maju 115 PWM (tenang)       │
│  - Lurus kontinu tanpa berhenti per sel  │
│  - State-Space Turn-Aware Floodfill      │
│  - Sensor Reality Guard anti-tabrak      │
│  - Belok pivot presisi 90°/180° di pusat │
└──────────────────────────────────────────┘
           │
           ▼ (Goal tercapai — misal (2,2)–(3,3) pada 6×6)
┌──────────────────────────────────────────┐
│  FASE 1 SELESAI: GOAL REACHED!           │
│  - Langsung lanjut mulus tanpa berhenti  │
│  - Target beralih ke TARGET_EXPLORE      │
└──────────────────────────────────────────┘
           │
           ▼ (Eksplorasi sisa sel labirin)
┌──────────────────────────────────────────┐
│  FASE 2: FULL-MAZE EXPLORATION           │
│  - State-Space Floodfill menargetkan sel │
│    belum terjamah (!visited) terdekat    │
│  - Memetakan 100% sel terjangkau agar    │
│    Fast Run menemukan jalur paling cepat │
└──────────────────────────────────────────┘
           │
           ▼ (Kembali ke Start)
┌──────────────────────────────────────────┐
│  AUTO RETURN TO START (0,0)              │
│  - Prioritas sel yang sudah dijelajahi   │
│  - Kecepatan 115 PWM maju / 120 belok    │
│  - Tiba di (0,0) -> Putar ke UTARA!      │
│  - Simpan peta final -> Siap MODE 4!     │
└──────────────────────────────────────────┘
           │
           ▼ (Robot siap di kotak Start, tekan SW4)
┌──────────────────────────────────────────┐
│  MODE 4: FAST RUN (BALAPAN SLALOM)       │
│  - Ekstraksi Jalur Tercepat Optimal      │
│  - Kompresi lurus + Slalom 45°/90°/180°  │
│    (180 / 220 / 250 PWM sesuai Tier)     │
│  - Tiba di Finish -> Stopwatch + Auto    │
│    Return standar (115 PWM) ke (0,0)     │
└──────────────────────────────────────────┘
```

### Perbandingan Karakteristik Operasi:

| Parameter | Mode 3: Scan Maze (Eksplorasi) | Mode 4: Fast Run (Balapan) |
| :--- | :--- | :--- |
| **Tujuan Utama** | Pemetaan dinding 100% akurat tanpa crash | Waktu tempuh tercepat mencapai pusat labirin |
| **Kecepatan Maju** | `115.0` PWM (`SCAN_SPEED_FORWARD`) | `180` / `220` / `250` PWM (Tier 1 / Tier 2 / Tier 3) |
| **Tipe Belokan** | **Pivot presisi 90°/180° di pusat sel** (lurus kontinu tanpa henti per sel; `ENABLE_SCAN_SLALOM = false`) | **Slalom mengular 45°/90°/180° & diagonal** (`ENABLE_SLALOM_FAST_RUN`) |
| **Kecepatan Belok** | `120.0` PWM (`SCAN_SPEED_TURN`, floor `105 PWM`, toleransi $\pm 2.5^\circ$) | `160` / `170` / `195` PWM (sesuai Tier) |
| **Lantai Daya Motor** | **`MOTOR_MIN_PWM = 80 PWM`** (+ kick-start diam `145 PWM / 20 ms`) | **`MOTOR_MIN_PWM = 80 PWM`** (tunable di `config.h`) |
| **Jarak Henti Depan** | `WALL_FRONT_STOP_ADC = 700`, darurat `950` | Kompresi jarak lurus `N × 180 mm` + rem darurat `950` |
| **Gerakan Mundur** | **Tidak ada** (pure in-place pivot, ekor aman) | **Tidak ada** |

---

## 🐍 Kinematika Navigasi Diagonal & Pelurusan Otomatis

### 1. Primitif Gerak Diagonal & Slalom (`src/navigator.cpp`)
[`src/navigator.cpp`](src/navigator.cpp) menyediakan primitif gerak kurva halus `smoothCurveArc()` (`45°` / `90°` / `180°`), `smoothCurveTurn()` (90°), `smoothCurveTurn45()` (45° masuk/keluar diagonal), dan `sprintDiagonalDistance()` (jarak diagonal eksak $\sqrt{180^2 + 180^2} = 254.56\text{ mm}$ per langkah dengan *Optical Post Balancing* dari sensor serong 45° `IR_FRONT_L` dan `IR_FRONT_R`). Mode 4 menggunakan `Maze::generateSlalomPath()` saat `ENABLE_SLALOM_FAST_RUN == true`, atau `Maze::generateFastestPath()` (ortogonal murni) saat `false`.

### 2. Pelurusan Otomatis Tanpa IMU (`Navigator::autoAlignWithWalls`)
Robot juga dilengkapi primitif **Trigonometric Wall Auto-Alignment** yang memanfaatkan selisih pembacaan sensor serong depan (`IR_FRONT_L`, `IR_FRONT_R`) dibandingkan sensor samping (`IR_LEFT`, `IR_RIGHT`):

$$\text{Optical Angle Error } e_\theta = (\text{ADC}_{FR} - \text{ADC}_{FL}) - (\text{ADC}_{R} - \text{ADC}_{L})$$

Pergeseran posisi lateral robot tereliminasi sehingga tersisa komponen kemiringan sudut terhadap lorong. Setelah badan robot sejajar, [`IMU::calibrate()`](src/imu.cpp) dan [`IMU::resetYaw()`](src/imu.cpp) dipanggil untuk mengunci sumbu heading Yaw $= 0.00^\circ$.

---

## ⚖ Sensor Fusion: Peran MPU6050 vs Encoder

Sistem navigasi menggunakan arsitektur **Cascaded Dual-Loop PD Controller**:

```
                 ┌────────────────────────────────────────────────────────┐
                 │          CASCADED DUAL-LOOP PD CONTROLLER              │
                 ├────────────────────────────────────────────────────────┤
                 │                                                        │
Target Jarak ───►│ [LOOP 1: TRANSLASI JARAK] ──────► PWM Base (≥ MIN_PWM) │
(1 Sel / Sprint) │  • Encoder magnetik / waktu terkompensasi voltase      │
                 │  • Front-wall center lock (700 ADC) & emergency (950)  │
                 │                                                        │
Sensor Dinding ─►│ [LOOP 2: WALL OFFSET + GYRO PD] ► PWM Steering         │
& Gyro Yaw Z     │  • Outer loop: targetYawOffset dari sensor kiri/kanan  │
                 │  • Inner loop: Gyro Yaw P-term + Gyro Z D-term damping │
                 │  • Active Proximity Shield (ADC > 1200)                │
                 └───────────────────────────┬────────────────────────────┘
                                             ▼
                     Motor Kiri  = constrain(PWM Base + Steer, 80, 255)
                     Motor Kanan = constrain(PWM Base - Steer, 80, 255)
```

1. **Mengapa Belokan Menggunakan MPU6050?**
   Roda karet di atas permukaan labirin mudah mengalami selip mikro saat berputar cepat. Gyro Z membaca rotasi inersial mutlak tanpa terpengaruh kondisi lantai, dan tetap diintegrasikan selama fase pengereman (`delayWithIMU`) agar tidak kehilangan sudut saat robot melambat.
2. **Mengapa Jarak Menggunakan Encoder?**
   Encoder magnetik memberikan akurasi diskrit per milimeter perjalanan lurus tanpa *drift* akselerometer.
3. **Dukungan Motor N20 Tanpa Encoder (*Encoderless Auto-Detect*)**:
   Diatur lewat `ENCODER_HARDWARE_CONFIG` di [`include/config.h`](include/config.h):
   - **Auto-Detection**: Setelah motor maju `> 120 ms`, sistem mengecek apakah ada pulsa interrupt encoder. Jika tidak ada, sistem otomatis beralih ke mode *Encoderless*.
   - **Estimasi Waktu Terkompensasi Voltase**: Mengompensasi `TIME_PER_CELL_NOMINAL_MS = 1350 ms` terhadap voltase baterai aktual di pin `PA4`.
   - **Post Peaking & Front Wall Lock**: Deteksi *falling-edge* sensor samping ($\Delta\text{ADC} < -600$) menyelaraskan offset jarak longitudinal secara persisten, dan sensor depan (`WALL_FRONT_STOP_ADC = 700`) mengunci posisi henti di depan dinding.

---

## 🎮 Antarmuka Pengguna (Tombol, OLED, Buzzer, LED)

### 1. Alur Operasi Tombol Fisik (*One-Click Start* di Arena)

1. **SEBELUM ROBOT DITARUH**:
   - Nyalakan saklar baterai.
   - **Mode Cerdas Otomatis**:
     - Jika belum ada peta valid di Flash $\rightarrow$ otomatis memilih **Mode 3 (Scan Maze)**.
     - Jika peta labirin valid sudah tersimpan di Flash $\rightarrow$ otomatis memilih **Mode 4 (Fast Run)**.
   - Tekan **`SW1` (PB13)** untuk berpindah mode (1–5). Buzzer berbunyi bip $N\times$ sesuai nomor mode.
   - Saat berada di **Mode 4**, tekan **`SW2` (PB12)** untuk mengganti *Speed Tier* (1 bip = Safe, 2 bip = Aggressive, 3 bip = Insane). Di mode lain, `SW2` berfungsi sebagai pintasan kalibrasi cepat.
2. **TARUH ROBOT DI ARENA**:
   - Letakkan robot di sel sudut Start `(0,0)` menghadap ke **UTARA**.
3. **TEKAN START (`SW4` / PC14)**:
   - Robot membunyikan hitung mundur ~2 detik (*Bip... Bip... GO!*):
     - *Tahap 1*: Waktu menarik tangan menjauhi sensor + kalibrasi ambient IR otomatis (`Sensors::calibrateAmbient(60)`).
     - *Tahap 2*: Robot diam di lantai untuk mengunci nol-bias Gyro MPU6050 (`Yaw = 0.00°`).
     - *GO*: Nada tinggi dan robot langsung melaju! (Menekan **`SW3`** selama hitung mundur akan membatalkan start).
4. **Henti Darurat & Stop**:
   - **`SW3` (PC15)**: **Emergency Brake** instan memutus daya motor seketika di mode apa pun (termasuk di tengah pergerakan).
   - **`SW4` (PC14)**: Toggle **START / STOP**.

### 2. Tampilan Menu OLED (SSD1306)
- **Menu Utama**: Nomor mode, voltase & persentase baterai, *Speed Tier* (di Mode 4), serta status tombol.
- **Diagnostics Screen**: Nilai voltase, sudut Yaw, odometer encoder, status dinding `[L F R]`, dan grafik batang 5 sensor IR.
- **Maze Screen**: Koordinat sel $(X,Y)$, orientasi `(N/E/S/W)`, status `SCAN`/`EXPLORE`/`RETURN`, dan aksi Floodfill berikutnya.
- **Fast Run Screen**: Nomor langkah aktif, perintah (`SPRINT`, `TURN 90 <`, `TURN 90 >`, `PIVOT 180`, `FINISH!`), dan jarak tempuh.
- **Lap Result & Mini-Map**: Menampilkan waktu tempuh presisi milidetik beserta peta grafis dinamis labirin dan posisi robot.

### 3. Konfigurasi Status LED (`ENABLE_LEDS`) & Buzzer
Pada [`include/config.h`](include/config.h):
```cpp
#define ENABLE_SERIAL_DEBUG false // false = PA11 bebas dipakai LED1 | true = aktifkan USB Serial CLI
#define ENABLE_LEDS         true  // true = Aktifkan LED1 & LED2 | false = Matikan LED total
#define BUZZER_ENABLED      true  // true = Aktifkan buzzer | false = Mode senyap
```

- **Pola LED saat `ENABLE_LEDS == true`**:
  - **Mode 1 (Diagnostics)**: LED1 ON, LED2 OFF *(saat running menampilkan deteksi dinding kiri & kanan)*
  - **Mode 2 (Wall Follower)**: LED1 OFF, LED2 ON
  - **Mode 3 (Scan Maze)**: LED1 ON, LED2 ON
  - **Mode 4 (Fast Run)**: LED1 OFF, LED2 OFF
  - **Mode 5 (Calibrate)**: Berkedip bersamaan 3×
- **Umpan Balik Buzzer**: Setiap kali `SW1` ditekan, Buzzer selalu berbunyi bip $1\times$–$5\times$ sesuai mode terpilih (kecuali jika `BUZZER_ENABLED == false`).
- **Onboard LED (`PC13`)**: Berkedip perlahan (*heartbeat*) saat idle sebagai indikator MCU berjalan normal.
- **Catatan Pin `PA11` (`LED1`)**: Pin `PA11` berbagi jalur dengan USB `D-`. Saat `ENABLE_SERIAL_DEBUG` disetel `false`, peripheral USB OTG FS dimatikan dan tidak ada pemanggilan `Serial` yang dieksekusi (`DBG_PRINT`/`DBG_PRINTLN` menjadi no-op), sehingga `PA11` murni berfungsi sebagai GPIO output untuk `LED1`.

---

## 💾 Penyimpanan Memori Flash Non-Volatile

Untuk mempertahankan peta labirin setelah daya dimatikan:
- **Lokasi Memori**:
  - **STM32F411CE (512 KB Flash)**: **Sector 7** di `0x08060000` (128 KB).
  - **STM32F401CC (256 KB Flash)**: **Sector 5** di `0x08020000` (128 KB).
- **Layout Data di Flash**:
  1. `uint32_t magicNumber` — `0xA55B0000 | (MAZE_WIDTH << 8) | MAZE_HEIGHT` (format v2: otomatis memvalidasi kesesuaian dimensi grid).
  2. `uint8_t packed[MAZE_WIDTH][MAZE_HEIGHT]` — bit 0..3 menyimpan bitmask dinding (`N/E/S/W`) dan bit 4 (`0x10`) menyimpan flag `visited` per sel (ditulis aman per 32-bit word).
  3. `uint32_t checksum` — **FNV-1a 32-bit checksum** atas `magicNumber` + seluruh matriks sel terpaket.
- **Prosedur**:
  - Saat robot selesai kembali ke Start `(0,0)`, [`Maze::saveToFlash()`](src/maze.cpp) membersihkan flag error Flash, menghapus sektor, dan menuliskan magic + peta dinding + checksum.
  - Saat booting, [`Maze::loadFromFlash()`](src/maze.cpp) memverifikasi magic dan checksum sebelum memuat peta ke RAM.

---

## 💻 Perintah Serial CLI

Untuk menggunakan Serial CLI via kabel USB Type-C (115200 baud), setel `#define ENABLE_SERIAL_DEBUG true` di [`include/config.h`](include/config.h) lalu unggah ulang firmware:

| Perintah | Deskripsi |
| :--- | :--- |
| `menu` / `help` | Menampilkan bantuan ringkas, voltase baterai, dan status memori peta |
| `diag` / `1` | Mengaktifkan Mode 1 (Streaming data sensor & odometer live) |
| `wall` / `2` | Mengaktifkan Mode 2 (Wall Follower reaktif) |
| `scan` / `3` | Mengaktifkan Mode 3 (Scan Floodfill & Simpan Flash) |
| `fast` / `4` | Mengaktifkan Mode 4 (Fast Run Jalur Tercepat) |
| `cal` / `5` | Menjalankan kalibrasi Gyro & sensor IR di tempat |
| `map` | Mencetak peta labirin format ASCII ke terminal serial |
| `sim` | Menjalankan simulasi solver State-Space Floodfill dari `(0,0)` |
| `motor` / `test` | Tes putar kedua motor DRV8833 maju 1.5 detik @ 160 PWM |
| `stop` / `s` | Menghentikan robot seketika (*Emergency Brake*) |
| `tier` / `speed` | Mengganti Fast Run Speed Tier (Tier 1 → Tier 2 → Tier 3) |
| `tier1` / `safe` | Menyetel Fast Run ke Tier 1 (Safe, 180 PWM sprint) |
| `tier2` / `aggr` | Menyetel Fast Run ke Tier 2 (Aggressive, 220 PWM sprint) |
| `tier3` / `insane` | Menyetel Fast Run ke Tier 3 (Insane Attack, 250 PWM sprint) |
| `buzzer on` / `buzzer off` | Mengaktifkan (`1`) atau menonaktifkan (`0`) suara buzzer secara dinamis |

---

## 🛠 Panduan Kompilasi & Pengunggahan

### Prasyarat
1. [PlatformIO CLI / IDE](https://platformio.org/).
2. WeAct Black Pill terhubung via USB Type-C (USB DFU Bootloader) atau ST-Link V2.
3. **Khusus Pengguna Linux**: jalankan skrip udev rules sekali agar akses USB DFU/CDC tidak terkena *permission denied*:
   ```bash
   sudo ./scripts/setup_udev.sh
   ```

### Kompilasi Proyek
```bash
pio run
```
Untuk board alternatif:
```bash
pio run -e blackpill_f401cc
```

### Mengunggah Firmware (Upload)

#### Metode 1: USB DFU Bootloader (Default — Cukup Kabel USB Type-C)
1. Hubungkan Black Pill via kabel USB Type-C.
2. Masuk ke **Mode DFU**:
   - **Tahan tombol `BOOT0`**
   - **Tekan dan lepas tombol `NRST` (Reset)**
   - **Lepaskan tombol `BOOT0`**
   *(Di Linux, pastikan `lsusb` menampilkan `0483:df11 STMicroelectronics STM Device in DFU Mode`)*
3. Jalankan perintah upload:
   ```bash
   pio run -t upload
   ```
   *Skrip [`scripts/upload.py`](scripts/upload.py) otomatis menggunakan `STM32CubeProgrammer CLI` atau fallback ke `dfu-util`.*

#### Metode 2: ST-Link V2 (SWD Programmer)
Hubungkan `SWDIO`, `SWCLK`, `GND`, `3V3`, lalu jalankan:
```bash
pio run -e blackpill_f411ce_stlink -t upload
```

---

## 🎯 Prosedur Kalibrasi Lapangan

Sebelum memulai perlombaan, lakukan kalibrasi di dalam sel Start `(0,0)`:
1. Tempatkan robot lurus di tengah sel awal `(0,0)`.
2. Tekan tombol **`SW2`** (saat bukan di Mode 4) atau pilih **Mode 5** lalu tekan **`SW4`**.
3. **Jangan menyentuh atau menggerakkan robot selama ~2 detik**:
   - Robot mengambil 150 sampel Gyro Z untuk menghitung *zero-rate bias*.
   - Robot mengambil 50 sampel sensor IR untuk mengukur nominal dinding samping dan menyesuaikan ambang batas ke atas bila cahaya ruangan terang (ambang batas tidak pernah diturunkan di bawah batas aman `650` depan / `600` samping).
4. Buzzer berbunyi nada konfirmasi dan OLED menampilkan `CALIBRATION OK`.

---

## 🏆 7 Fitur Unggulan Tingkat Kompetisi (Competition Ready)

1. **Wall Edge & Post Peaking Longitudinal Odometry Reset (Mode Encoderless)**:
   - Deteksi *falling-edge* pantulan IR samping ($\Delta\text{ADC} < -600$) saat robot melewati ujung tiang/dinding sel ($180\text{ mm}$).
   - Menyelaraskan offset jarak estimasi waktu secara persisten ke kelipatan pas $N \times 180\text{ mm}$.

2. **Deteksi Tabrakan, Sensor Reality Guard & Anti-Stall Failsafe**:
   - Memantau pergerakan roda saat motor menerima daya (`STALL_TIMEOUT_MS = 1200 ms`, `STALL_MIN_PROGRESS_MM = 2.0 mm`) serta rem darurat tabrakan depan (`WALL_FRONT_TOO_CLOSE_ADC = 950`) yang aktif setiap saat.
   - *Sensor Reality Guard* pada mode Scan dan Return mencegah robot berbelok atau maju menabrak dinding fisik nyata.

3. **Proteksi Baterai LiPo Cut-off (Critical Under-Voltage)**:
   - Mengunci start mode penggerak motor (Mode 2, 3, 4) jika tegangan baterai terdeteksi di bawah **`3.50V`** (`BATTERY_CRITICAL_VOLTAGE`), sementara Mode Diagnostics & Calibration tetap dapat diakses.
   - Peringatan *Low Battery* aktif di bawah **`3.60V`** (`BATTERY_LOW_VOLTAGE`) tanpa memblokir loop kontrol saat robot berjalan.

4. **Auto Ambient-Light Calibration & Front-Wall Detection Kebal Cahaya**:
   - Selama jeda hitung mundur start, `Sensors::calibrateAmbient(60)` mengukur cahaya lingkungan dan dinding samping di sel Start.
   - Deteksi dinding depan murni menggunakan sensor tengah `IR_FRONT_C` (`DEFAULT_WALL_FRONT_THRESHOLD = 650 ADC`, adaptif naik bila ruangan sangat terang) sehingga kebal cahaya lampu ruangan dan pantulan dinding samping.
   - Deselerasi halus otomatis menjelang dinding depan dan berhenti presisi pada `WALL_FRONT_STOP_ADC = 700 ADC`.

5. **Multi-Tier Fast Run Speed Presets**:
   - Pilih preset kecepatan Mode 4 secara instan menggunakan tombol **`SW2`** (atau perintah Serial `tier` / `tier1..3`):
     - **Tier 1 (Safe)**: `180 PWM` sprint, `160 PWM` belok.
     - **Tier 2 (Aggressive — Default)**: `220 PWM` sprint, `170 PWM` belok.
     - **Tier 3 (Insane Attack)**: `250 PWM` sprint, `195 PWM` belok.

6. **State-Space Turn-Aware Floodfill (Prioritas Koridor Lurus Panjang)**:
   - Solver menghitung biaya optimal pada ruang state `(x, y, heading)` dengan penalti `TURN_PENALTY_COST = 15` (belok 90°) dan `30` (putar balik 180°).
   - Dijamin bebas osilasi/loop secara matematis, memprioritaskan koridor lurus panjang, dan memprioritaskan sel yang sudah dijelajahi (*visited*) saat pulang ke `(0,0)`.
   - **Fast Run Pesimis (*Visited-Only*)**: `Maze::generateFastestPath()` dan `Maze::generateSlalomPath()` menjalankan Floodfill dengan `visitedOnly = true` sehingga jalur balap Fast Run **100% hanya melewati sel yang benar-benar sudah di-scan** dan tidak pernah menerabas sel belum terpetakan yang mungkin berdinding.

7. **Stopwatch Lap Timer & OLED Dynamic Mini-Map**:
   - Pengukuran waktu tempuh presisi milidetik sejak *GO* hingga garis finish.
   - Layar OLED SSD1306 menampilkan peta grafis labirin dinamis (otomatis menyesuaikan ukuran grid `4×4`, `6×6`, hingga `16×16` pada kanvas 64×64 piksel) lengkap dengan posisi robot dan hasil waktu lap.
