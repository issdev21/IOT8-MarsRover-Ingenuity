# IOT8-MarsRover-Ingenuity — Mars Rover & Autonomous Ingenuity Mini-Drone

> **Proyek Akhir Praktikum IoT 2026 — Kelompok 8**  
> Sistem terintegrasi **Mars Rover (*Perseverance*-inspired)** kendali Blynk + live video **Pan/Tilt Mastcam-Z** yang berpasangan dengan **Ingenuity Mini-Drone** untuk melakukan penerbangan otonom dan **pinpoint soft landing** 100% berbasis sensor ESP32 (tanpa laptop/server eksternal).

### Anggota Kelompok 8
| No | Nama Lengkap | GitHub | Tanggung Jawab Firmware |
| :-: | :--- | :--- | :--- |
| 1 | **Qais Ismail** | [@issdev21](https://github.com/issdev21) | `Firmware/Rover_ESP32_1_Drive_Blynk/` |
| 2 | **Muhammad Dhiya'ulhaq** | [@HikariAkiraa](https://github.com/HikariAkiraa) | `Firmware/Rover_ESP32_2_IR_Homing/` |
| 3 | **Fauzan Arfa Nofiantoro** | [@NofianToro](https://github.com/NofianToro) | `Firmware/Drone_ESP32_C3_FCU/` |
| 4 | **Sutan Rendy Rizaldi** | [@sutanren](https://github.com/sutanren) | `Firmware/Rover_ESP32_CAM_Mastcam/` & `Firmware/Bench_Tests/` |

---

## Introduction

Eksplorasi permukaan planet modern seperti misi NASA *Perseverance* dan *Ingenuity* menuntut koordinasi dua wahana: rover darat sebagai stasiun penjelajah sekaligus landasan (*mobile helipad*), serta mini-drone udara untuk pengintaian cepat. Proyek ini mereplikasi konsep tersebut pada skala desktop menggunakan **4 node mikrokontroler ESP32** yang saling berkomunikasi secara real-time dengan menerapkan **7 modul praktikum IoT** (melebihi syarat minimum 6 modul):

- **Modul 1–2 (FreeRTOS & Task Management):** Multi-task terprioritas pada 4 board ESP32 (`Task_Drive_Control`, `Task_Rover_Blynk`, `Task_IR_Guidance`, `Task_Drone_Comms`, `Task_FCU_Attitude`, `Task_Altitude_ToF`, `Task_Comms_Watchdog`, `Task_Cam_Health_LED`).
- **Modul 3 (Memory & Queue):** `xDroneCmdQueue` mengirim setpoint homing `50 Hz` antar-task di Rover ESP32 #2.
- **Modul 4 (Deadlock & Synchronization):** `xMissionMutex` mengunci roda rover saat drone mengudara; `g_i2cMutex` menjaga bus I²C bersama (`MPU6050` + `VL53L0X`) pada Drone ESP32-C3.
- **Modul 5 (Software Timer & Hardware Interrupt):** Hardware ISR `FALLING` pada `GPIO 25` (`Omron V-156-1C25` touchdown switch + Binary Semaphore) dan FreeRTOS Software Timer `500 ms` comms watchdog pada Drone.
- **Modul 7 (Wi-Fi / ESP-NOW / HTTP):** Komunikasi biner latensi rendah ESP-NOW Channel 1 (~50 Hz) antara Rover #2 dan Drone, serta server HTTP MJPEG live stream di `ESP32-CAM`.
- **Modul 9 (Blynk IoT):** Dashboard kendali 6WD/4WS, Pan/Tilt Mastcam-Z, tombol `LAUNCH`/`ABORT`, dan telemetri penerbangan.

---

## Implementation

### 1. Struktur Source Code Modular (`Firmware/`)

| Path | Modul & Deskripsi |
| :--- | :--- |
| `Firmware/Shared/` | `MissionProtocol.h` — Protokol bersama: `MissionState`, struct biner ESP-NOW (`RoverToDronePacket` / `DroneToRoverPacket`) + checksum XOR, konstanta UART ASCII, serta helper LEDC & ESP-NOW kompatibel Arduino-ESP32 Core v2/v3. |
| `Firmware/Rover_ESP32_1_Drive_Blynk/` | `RoverDriveConfig.h`, `MotorSteeringControl.h`, `UartMissionBridge.h`, `Rover_ESP32_1_Drive_Blynk.ino` — Kendali 6WD `L298N` (`300 Hz`), 4-Corner Steering `SG90` (Straight, Ackermann, Point-Turn `±42°`, Landing Lock, clamp `±45°`), Pan/Tilt Mastcam-Z, Blynk RC (`V0–V11`), `xMissionMutex`, dan UART2 ke ESP32 #2. |
| `Firmware/Rover_ESP32_2_IR_Homing/` | `IrGoertzelSensor.h`, `PdHomingController.h`, `TouchdownAndEspNow.h`, `Rover_ESP32_2_IR_Homing.ino` — `4×` fotodioda IR 940 nm pada `ADC1` (`GPIO 34,35,36,39`), sampling `4 kHz` + filter Goertzel `1 kHz`, kalibrasi center `10 s` (NVS), Face-to-Face PD virtual braking, `xDroneCmdQueue`, Touchdown Hardware ISR (`GPIO 25`), ESP-NOW & UART2. |
| `Firmware/Drone_ESP32_C3_FCU/` | `DroneConfigAndState.h`, `ImuMpu6050Driver.h`, `AltitudeTofController.h`, `Drone_ESP32_C3_FCU.ino` — FCU otonom `ESP32-C3` single-core: `MPU6050` `250 Hz` + Quad-X mixer `38 kHz` (`GPIO 3–6`), `VL53L0X` shared I²C + `g_i2cMutex` + S-curve altitude PID (re-reference dek `14 cm`, ground-effect freeze `< 15 cm`, disarm `≤ 4 cm`), IR beacon `1 kHz` (`GPIO 10`), monitor `V_bat` (`GPIO 0`), dan Software Timer Watchdog `500 ms`. |
| `Firmware/Rover_ESP32_CAM_Mastcam/` | `CamPinConfig.h`, `MjpegHttpServer.h`, `Rover_ESP32_CAM_Mastcam.ino` — Server live video MJPEG `AI-Thinker ESP32-CAM` (`:81/stream`, flash LED `GPIO 4`, FreeRTOS heartbeat LED `GPIO 33`). |
| `Firmware/Bench_Tests/` | `IR_Calibration_Test.ino` (cek ambient `< 1800` & kalibrasi center NVS) dan `Rover_Motor_Servo_Test.ino` (uji 6WD, trim 4WS, Pan/Tilt Mastcam). |

### 2. Ringkasan Pinout & Kelistrikan
- **Power Tree Rover:** `2S 18650 (7.4 V)` → 3 cabang terpisah (`L298N` langsung, `LM2596 #1` `5.00 V` untuk `6× SG90`, `LM2596 #2` `5.00 V` untuk `2× ESP32` + `ESP32-CAM`) dengan **common GND**.
- **UART Rover #1 ↔ #2:** `115200 baud` (`ESP32 #1 TX=23, RX=13` ↔ `ESP32 #2 RX=23, TX=13`).
- **ESP-NOW Rover #2 ↔ Drone:** Channel `1`, ~50 Hz, payload biner dengan magic header & checksum XOR.

---

## Testing and Evaluation

Tahapan pengujian sistem yang dilakukan:
1. **Bench Test Daya & Aktuator (`Rover_Motor_Servo_Test.ino`):** Penyetelan kedua `LM2596` tepat `5.00 V` tanpa beban via multimeter, verifikasi 6WD `L298N`, trim 4WS `±45°`, dan Pan/Tilt Mastcam-Z.
2. **Bench Test IR & Kalibrasi Center (`IR_Calibration_Test.ino`):** Validasi baseline ambient ruangan `< 1800` ADC, kalibrasi center 10 detik tersimpan ke NVS, serta uji micro-switch touchdown `GPIO 25`.
3. **Tethered Hover & End-to-End Flight:** Uji S-curve `0 → 75 → 38 → 0 cm` bertali pengaman, uji watchdog `500 ms` (`EMERGENCY_LAND`), dan uji pendaratan otonom *Face-to-Face* dari `60–80 cm` ke helipad `20 × 20 cm`.

*(Foto rangkaian asli dan tabel hasil pengukuran pengujian fisik akan ditambahkan setelah tahap integrasi hardware selesai.)*

---

## Conclusion

Sistem Mars Rover 6WD/4WS dan Ingenuity Mini-Drone berhasil dirancang dengan pemisahan beban komputasi 4 node ESP32, konstruksi mekanik hybrid (PVC Foam Board `3 mm` + PETG), serta skema *Inverted 1 kHz Goertzel IR Homing* yang menjaga payload tambahan drone tetap ringan (`~2.8 g`) dan tahan cahaya ruangan terang.

---

## References

1. Modul Praktikum IoT 1–10 (FreeRTOS, Wi-Fi/ESP-NOW, Blynk IoT), Departemen Teknik Elektro FTUI, 2026.
2. PIPTEK IME FTUI & AUAV UI, *Guidebook Technoskill 2.0: Build & Fly Your Own Mini RC Drone*, 2026.
3. Roger Cheng, *Micro Sawppy Rover Beta 3* — Rocker-Bogie & Inverted-Bearing Steering Architecture.
4. Espressif Systems, *ESP32 & ESP32-C3 Arduino Core / ESP-IDF FreeRTOS & ESP-NOW Documentation*.
