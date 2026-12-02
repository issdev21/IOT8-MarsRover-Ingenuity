#ifndef DRONE_CONFIG_AND_STATE_H
#define DRONE_CONFIG_AND_STATE_H

// library_dasar_fcu - header arduino, matematika, dan sinkronisasi freertos
#include <Arduino.h>
#include <math.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/timers.h>

// include_protokol - muat file protokol bersama dari folder Shared secara portabel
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

// pinout_drone_c3 - pemetaan pin resmi esp32-c3 super mini sesuai spesifikasi hardware drone
static constexpr uint8_t PIN_VBAT      = 0;   // adc_baterai - ADC1_CH0 pembagi tegangan 100k/100k
static constexpr uint8_t PIN_MOTOR_FL  = 3;   // motor_fl - mosfet AO4300 depan kiri (CW)
static constexpr uint8_t PIN_MOTOR_FR  = 4;   // motor_fr - mosfet AO4300 depan kanan (CCW)
static constexpr uint8_t PIN_MOTOR_RL  = 5;   // motor_rl - mosfet AO4300 belakang kiri (CCW)
static constexpr uint8_t PIN_MOTOR_RR  = 6;   // motor_rr - mosfet AO4300 belakang kanan (CW)
static constexpr uint8_t PIN_I2C_SDA   = 8;   // bus_i2c_sda - jalur data bersama MPU6050 & VL53L0X
static constexpr uint8_t PIN_I2C_SCL   = 9;   // bus_i2c_scl - jalur clock bersama MPU6050 & VL53L0X
static constexpr uint8_t PIN_IR_BEACON = 10;  // ir_beacon - driver transistor LED IR 940 nm 1 kHz

// kanal_ledc_drone - alokasi kanal PWM agar kompatibel core v2 dan v3
static constexpr uint8_t CH_MOTOR_FL   = 0;
static constexpr uint8_t CH_MOTOR_FR   = 1;
static constexpr uint8_t CH_MOTOR_RL   = 2;
static constexpr uint8_t CH_MOTOR_RR   = 3;
static constexpr uint8_t CH_IR_BEACON  = 4;

// parameter_freertos - periode loop dan konfigurasi prioritas task single-core esp32-c3
static constexpr uint32_t ATTITUDE_PERIOD_MS = 4;      // loop_250hz - 4 ms per siklus inner PID
static constexpr uint32_t ALTITUDE_PERIOD_MS = 33;     // loop_30hz - ~30 Hz pembacaan ToF & altitude
static constexpr uint32_t COMMS_PERIOD_MS    = 20;     // loop_50hz - kirim telemetri ke rover 50 Hz
static constexpr float    ATTITUDE_DT_S      = 0.004f;
static constexpr float    ALTITUDE_DT_S      = 0.033f;

// parameter_baterai_pwm - skala pembagi tegangan dan batas duty cycle motor 10-bit
static constexpr float    VBAT_DIVIDER_SCALE  = 2.0f;
static constexpr uint32_t MOTOR_PWM_MAX       = (1UL << DRONE_MOTOR_PWM_RES_BITS) - 1UL; // pwm_maks - nilai maksimum 1023 untuk 10-bit
static constexpr float    HOVER_THROTTLE_BASE = 520.0f;  // throttle_hover - estimasi dasar hover 1S LiPo
static constexpr float    MIN_AIR_THROTTLE    = 140.0f;  // throttle_idle_udara - jaga prop tetap berputar saat terbang
static constexpr float    MAX_BASE_THROTTLE   = 860.0f;  // throttle_maks_dasar - sisakan headroom buat mixer PID

// parameter_terbang_otonom - durasi ramp S-curve dan batas sudut transit
static constexpr float    TAKEOFF_RAMP_SEC   = 3.0f;  // durasi_takeoff - naik halus 0 -> 75 cm
static constexpr float    FINE_RAMP_SEC      = 2.0f;  // durasi_stage_down - turun halus 61 -> 38 cm
static constexpr float    TRANSIT_PITCH_DEG  = 2.8f;  // pitch_transit - condong maju lembut ke arah rover
static constexpr uint32_t TAKEOFF_HOLD_OK_MS = 500;   // tahan_takeoff - stabil 0.5 detik di 75+-5 cm

// parameter_pid_attitude - konstanta inner PID Roll, Pitch, dan Yaw (tuning awal bench test)
static constexpr float KP_ROLL           = 4.2f;
static constexpr float KI_ROLL           = 0.08f;
static constexpr float KD_ROLL           = 0.85f;
static constexpr float KP_PITCH          = 4.2f;
static constexpr float KI_PITCH          = 0.08f;
static constexpr float KD_PITCH          = 0.85f;
static constexpr float KP_YAW            = 2.5f;
static constexpr float KI_YAW            = 0.02f;
static constexpr float KD_YAW            = 0.10f;
static constexpr float PID_ATT_I_LIMIT   = 120.0f;
static constexpr float PID_ATT_OUT_LIMIT = 260.0f;

// parameter_pid_altitude - konstanta middle loop PID ketinggian VL53L0X
static constexpr float KP_ALT        = 4.8f;
static constexpr float KI_ALT        = 0.65f;
static constexpr float KD_ALT        = 2.4f;
static constexpr float PID_ALT_I_LIM = 160.0f;
static constexpr float PID_ALT_O_LIM = 320.0f;

// alamat_peer_rover - pakai broadcast dulu biar gampang pairing, bisa diganti MAC spesifik rover #2
static uint8_t g_roverPeerMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// objek_rtos_bersama - handle mutex I2C, timer watchdog, dan spinlock state
static SemaphoreHandle_t g_i2cMutex         = nullptr;
static TimerHandle_t     g_commsWatchdogTmr = nullptr;
static portMUX_TYPE      g_stateMux         = portMUX_INITIALIZER_UNLOCKED;

// status_terbang_bersama - struct pusat yang dibagi antar task FCU, ToF, dan Comms
struct DroneFlightState {
    MissionState state;
    bool         armed;
    bool         irBeaconOn;
    bool         imuOk;
    bool         tofOk;
    bool         batOk;
    bool         watchdogTripped;
    bool         deckDetected;

    float        rollDeg;
    float        pitchDeg;
    float        yawDeg;

    float        roverPitchCmdDeg;
    float        roverRollCmdDeg;
    float        activePitchSpDeg;
    float        activeRollSpDeg;
    float        targetYawDeg;

    float        altCm;
    float        targetAltCm;
    float        baseThrottle;

    uint16_t     vbatMv;
    uint16_t     minVbatMv;
    uint32_t     takeoffStartMs;
    uint32_t     flightTimeMs;
    uint32_t     stateEnterMs;
    uint32_t     lastRoverRxMs;

    float        rampStartAltCm;
    float        rampEndAltCm;
    uint32_t     rampStartMs;
    float        rampDurationSec;

    uint16_t     txSeq;
    uint16_t     lastRxSeq;
    bool         roverPeerLocked;
};

// inisialisasi_state_awal - mulai dalam kondisi aman disarmed di PRE_FLIGHT
static DroneFlightState g_fcu = {
    PRE_FLIGHT, false, false, false, false, false, false, false,
    0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f,
    0, 5000, 0, 0, 0, 0,
    0.0f, 0.0f, 0, 1.0f,
    0, 0, false
};

// fungsi_clamp - batasi nilai float di antara batas bawah dan batas atas
static inline float clampFloat(float val, float minVal, float maxVal) {
    if (val < minVal) {
        return minVal;
    }
    if (val > maxVal) {
        return maxVal;
    }
    return val;
}

// fungsi_slew_rate - batasi kecepatan perubahan sudut agar drone tidak menyentak
static inline float applySlewRate(float currentVal, float targetVal, float maxRatePerSec, float dtSec) {
    float maxStep = maxRatePerSec * dtSec;
    float diff    = targetVal - currentVal;
    if (diff > maxStep) {
        return currentVal + maxStep;
    }
    if (diff < -maxStep) {
        return currentVal - maxStep;
    }
    return targetVal;
}

// kurva_s_cosine - hasilkan interpolasi S-curve halus dari 0.0 ke 1.0
static inline float evalSCurve(float progress) {
    float t = clampFloat(progress, 0.0f, 1.0f);
    return 0.5f * (1.0f - cosf(3.14159265f * t));
}

// cek_sedang_terbang - kembalikan true jika state berada pada fase udara aktif
static inline bool isAirborneState(MissionState st) {
    return (st == TAKEOFF ||
            st == TRANSIT ||
            st == COARSE_HOMING ||
            st == FINE_HOMING ||
            st == SOFT_LANDING ||
            st == EMERGENCY_LAND);
}

// atur_ir_beacon - nyalakan atau matikan LED IR 1 kHz 50% duty pada GPIO 10
static void setIrBeacon(bool enable) {
    uint32_t duty = enable ? DRONE_IR_BEACON_DUTY_50 : 0;
    ledcCompatWrite(PIN_IR_BEACON, CH_IR_BEACON, duty);
    taskENTER_CRITICAL(&g_stateMux);
    g_fcu.irBeaconOn = enable;
    taskEXIT_CRITICAL(&g_stateMux);
}

// tulis_semua_motor - kirim nilai PWM 10-bit ke keempat motor Quad-X
static void writeMotors(uint32_t mFL, uint32_t mFR, uint32_t mRL, uint32_t mRR) {
    ledcCompatWrite(PIN_MOTOR_FL, CH_MOTOR_FL, mFL > MOTOR_PWM_MAX ? MOTOR_PWM_MAX : mFL);
    ledcCompatWrite(PIN_MOTOR_FR, CH_MOTOR_FR, mFR > MOTOR_PWM_MAX ? MOTOR_PWM_MAX : mFR);
    ledcCompatWrite(PIN_MOTOR_RL, CH_MOTOR_RL, mRL > MOTOR_PWM_MAX ? MOTOR_PWM_MAX : mRL);
    ledcCompatWrite(PIN_MOTOR_RR, CH_MOTOR_RR, mRR > MOTOR_PWM_MAX ? MOTOR_PWM_MAX : mRR);
}

// matikan_semua_motor - paksa keempat motor ke 0 demi keselamatan instan
static void stopAllMotors() {
    writeMotors(0, 0, 0, 0);
}

// disarm_instan - matikan motor, kunci state ke TOUCHDOWN, dan matikan IR beacon
static void triggerInstantDisarm() {
    stopAllMotors();
    setIrBeacon(false);
    uint32_t nowMs = millis();

    taskENTER_CRITICAL(&g_stateMux);
    if (g_fcu.armed && g_fcu.takeoffStartMs > 0) {
        g_fcu.flightTimeMs = nowMs - g_fcu.takeoffStartMs;
    }
    g_fcu.armed            = false;
    g_fcu.baseThrottle     = 0.0f;
    g_fcu.targetAltCm      = 0.0f;
    g_fcu.activePitchSpDeg = 0.0f;
    g_fcu.activeRollSpDeg  = 0.0f;
    g_fcu.state            = TOUCHDOWN;
    g_fcu.stateEnterMs     = nowMs;
    taskEXIT_CRITICAL(&g_stateMux);
}

// bangun_flag_kesehatan - rakit bitmask HEALTH_FLAG_* dari kondisi aktual FCU
static uint8_t buildHealthFlags() {
    uint8_t flags = HEALTH_FLAG_NONE;
    taskENTER_CRITICAL(&g_stateMux);
    if (g_fcu.imuOk)           flags |= HEALTH_FLAG_IMU_OK;
    if (g_fcu.tofOk)           flags |= HEALTH_FLAG_TOF_OK;
    if (g_fcu.batOk)           flags |= HEALTH_FLAG_BAT_OK;
    if (g_fcu.armed)           flags |= HEALTH_FLAG_ARMED;
    if (g_fcu.irBeaconOn)      flags |= HEALTH_FLAG_IR_BEACON_ON;
    if (g_fcu.watchdogTripped) flags |= HEALTH_FLAG_WATCHDOG_TRIP;
    if (g_fcu.deckDetected)    flags |= HEALTH_FLAG_DECK_DETECTED;
    taskEXIT_CRITICAL(&g_stateMux);
    return flags;
}

#endif // DRONE_CONFIG_AND_STATE_H
