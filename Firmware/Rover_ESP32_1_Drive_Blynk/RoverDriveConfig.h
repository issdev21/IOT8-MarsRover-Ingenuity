#ifndef ROVER_DRIVE_CONFIG_H
#define ROVER_DRIVE_CONFIG_H

// library_konfigurasi - header standar dan sinkronisasi freertos
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <math.h>

// include_protokol - muat file protokol bersama dari folder Shared
#if defined(__has_include)
  #if __has_include("../Shared/MissionProtocol.h")
    #include "../Shared/MissionProtocol.h"
  #elif __has_include("../../Shared/MissionProtocol.h")
    #include "../../Shared/MissionProtocol.h"
  #else
    #include "MissionProtocol.h"
  #endif
#else
  #include "../Shared/MissionProtocol.h"
#endif

// kredensial_wifi - ganti dengan ssid dan password hotspot lab atau hp operator
static constexpr char WIFI_SSID[] = "NAMA_WIFI_LAB";
static constexpr char WIFI_PASS[] = "PASSWORD_WIFI_LAB";

// peta_pin_motor - pin l298n untuk 3 motor kiri dan 3 motor kanan (6wd)
static constexpr uint8_t PIN_MOTOR_L_ENA = 25;
static constexpr uint8_t PIN_MOTOR_L_IN1 = 26;
static constexpr uint8_t PIN_MOTOR_L_IN2 = 27;
static constexpr uint8_t PIN_MOTOR_R_ENB = 32;
static constexpr uint8_t PIN_MOTOR_R_IN3 = 33;
static constexpr uint8_t PIN_MOTOR_R_IN4 = 14;

// peta_pin_servo - pin 4 servo kemudi 4ws dan 2 servo pan tilt mastcam-z
static constexpr uint8_t PIN_SERVO_FL    = 16;
static constexpr uint8_t PIN_SERVO_FR    = 17;
static constexpr uint8_t PIN_SERVO_RL    = 18;
static constexpr uint8_t PIN_SERVO_RR    = 19;
static constexpr uint8_t PIN_SERVO_PAN   = 21;
static constexpr uint8_t PIN_SERVO_TILT  = 22;

// peta_pin_uart2 - jalur komunikasi serial ke esp32 #2 (ir homing & esp-now)
static constexpr uint8_t PIN_UART2_TX    = 23;
static constexpr uint8_t PIN_UART2_RX    = 13;

// alokasi_kanal_ledc - kanal pwm terpisah agar tidak bentrok di core esp32 v2
static constexpr uint8_t CH_MOTOR_L      = 0;
static constexpr uint8_t CH_MOTOR_R      = 1;
static constexpr uint8_t CH_SERVO_FL     = 2;
static constexpr uint8_t CH_SERVO_FR     = 3;
static constexpr uint8_t CH_SERVO_RL     = 4;
static constexpr uint8_t CH_SERVO_RR     = 5;
static constexpr uint8_t CH_SERVO_PAN    = 6;
static constexpr uint8_t CH_SERVO_TILT   = 7;

// batas_mekanik_servo - batas sudut aman servo mastcam dan deadzone joystick
static constexpr float MASTCAM_PAN_MIN_DEG  = -90.0f;
static constexpr float MASTCAM_PAN_MAX_DEG  =  90.0f;
static constexpr float MASTCAM_TILT_MIN_DEG = -30.0f;
static constexpr float MASTCAM_TILT_MAX_DEG =  45.0f;
static constexpr float JOY_DEADZONE         =  0.08f;
static constexpr float ACKERMANN_OUTER_GAIN =  0.72f;
static constexpr float ACKERMANN_DIFF_GAIN  =  0.25f;

// kalibrasi_nol_4ws - offset trim mekanik urutan {FL, FR, RL, RR} dalam derajat
static const float SERVO_TRIM_DEG[4] = {0.0f, 0.0f, 0.0f, 0.0f};

// jadwal_freertos - periode loop kendali 50 hz dan update dashboard blynk 2 hz
static constexpr uint32_t DRIVE_LOOP_PERIOD_MS  = 20;
static constexpr uint32_t BLYNK_TELEM_PERIOD_MS = 500;
static constexpr uint32_t MUTEX_TIMEOUT_MS      = 10;

// mode_kemudi - empat mode gerak rover 6wd 4ws sesuai spesifikasi
enum DriveMode : uint8_t {
    DRIVE_STRAIGHT     = 0,
    DRIVE_ACKERMANN    = 1,
    DRIVE_POINT_TURN   = 2,
    DRIVE_LANDING_LOCK = 3
};

// state_bersama - data bersama antar task blynk dan task kendali motor/servo
struct RoverSharedState {
    MissionState missionState;     // status_misi - state penerbangan drone terkini
    bool         wheelLocked;      // kunci_roda - true berarti roda wajib berhenti total
    DriveMode    activeMode;       // mode_aktif - mode kemudi yang sedang dijalankan
    float        throttleNorm;     // gas_normal - input maju/mundur rentang -1.0..+1.0
    float        steerNorm;        // belok_normal - input kiri/kanan rentang -1.0..+1.0
    bool         pointTurnEnabled; // saklar_putar - true jika tombol point-turn di blynk aktif
    float        panDeg;           // sudut_pan - target sudut pan mastcam (-90..+90)
    float        tiltDeg;          // sudut_tilt - target sudut tilt mastcam (-30..+45)
    uint16_t     vbatMv;           // baterai_mv - tegangan baterai drone terkini (mV)
    float        altCm;            // tinggi_cm - ketinggian drone dari VL53L0X (cm)
    uint32_t     flightTimeMs;     // durasi_ms - total waktu terbang drone (ms)
    uint16_t     minVbatMv;        // baterai_min - rekor tegangan terendah selama terbang (mV)
    float        irSum;            // total_ir - jumlah intensitas sinyal ir 4 kanal
    float        irEx;             // error_x - error posisi depan-belakang drone
    float        irEy;             // error_y - error posisi kiri-kanan drone
    uint8_t      healthFlags;      // bendera_sehat - status sensor drone dalam bitmask
};

// variabel_global - mutex pelindung state bersama yang dipakai lintas modul
static SemaphoreHandle_t xMissionMutex = nullptr;
static RoverSharedState  gState = {
    PRE_FLIGHT, false, DRIVE_STRAIGHT,
    0.0f, 0.0f, false,
    0.0f, 0.0f,
    0, 0.0f, 0, 0,
    0.0f, 0.0f, 0.0f, 0
};

// fungsi_clamp - batasi nilai float agar tetap berada di rentang min dan max
static inline float clampFloat(float val, float minVal, float maxVal) {
    if (val < minVal) {
        return minVal;
    }
    if (val > maxVal) {
        return maxVal;
    }
    return val;
}

// normalisasi_joystick - ubah nilai slider/joystick blynk (-100..+100) ke -1.0..+1.0
static inline float normalizeJoystick(int rawVal) {
    float norm = static_cast<float>(rawVal) / 100.0f;
    norm = clampFloat(norm, -1.0f, 1.0f);
    if (fabsf(norm) < JOY_DEADZONE) {
        return 0.0f;
    }
    return norm;
}

#endif // ROVER_DRIVE_CONFIG_H
