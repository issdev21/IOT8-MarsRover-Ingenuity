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

// library_sistem - muat library bawaan esp32, freertos, i2c, esp-now, dan sensor tof
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include <string.h>
#include <VL53L0X.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <freertos/timers.h>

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

// konstanta_mpu6050 - alamat dan register dasar IMU untuk baca langsung via Wire.h
static constexpr uint8_t MPU6050_ADDR         = 0x68;
static constexpr uint8_t MPU6050_REG_SMPLRT   = 0x19;
static constexpr uint8_t MPU6050_REG_CONFIG   = 0x1A;
static constexpr uint8_t MPU6050_REG_GYRO_CFG = 0x1B;
static constexpr uint8_t MPU6050_REG_ACC_CFG  = 0x1C;
static constexpr uint8_t MPU6050_REG_ACC_XH   = 0x3B;
static constexpr uint8_t MPU6050_REG_PWR_MGMT = 0x6B;
static constexpr uint8_t MPU6050_REG_WHO_AM_I = 0x75;
static constexpr float   MPU6050_ACCEL_LSB_G  = 4096.0f;  // skala_accel - sensitivitas ±8g
static constexpr float   MPU6050_GYRO_LSB_DPS = 65.5f;    // skala_gyro - sensitivitas ±500 dps
static constexpr float   RAD_TO_DEG_F         = 57.2957795f;

// parameter_freertos - periode loop dan konfigurasi prioritas task single-core esp32-c3
static constexpr uint32_t ATTITUDE_PERIOD_MS   = 4;       // loop_250hz - 4 ms per siklus inner PID
static constexpr uint32_t ALTITUDE_PERIOD_MS   = 33;      // loop_30hz - ~30 Hz pembacaan ToF & altitude
static constexpr uint32_t COMMS_PERIOD_MS      = 20;      // loop_50hz - kirim telemetri ke rover 50 Hz
static constexpr float    ATTITUDE_DT_S        = 0.004f;
static constexpr float    ALTITUDE_DT_S        = 0.033f;

// parameter_baterai_pwm - skala pembagi tegangan dan batas duty cycle motor 10-bit
static constexpr float    VBAT_DIVIDER_SCALE   = 2.0f;
static constexpr uint32_t MOTOR_PWM_MAX        = (1UL << DRONE_MOTOR_PWM_RES_BITS) - 1UL; // pwm_maks - nilai maksimum 1023 untuk 10-bit
static constexpr float    HOVER_THROTTLE_BASE  = 520.0f;  // throttle_hover - estimasi dasar hover 1S LiPo
static constexpr float    MIN_AIR_THROTTLE     = 140.0f;  // throttle_idle_udara - jaga prop tetap berputar saat terbang
static constexpr float    MAX_BASE_THROTTLE    = 860.0f;  // throttle_maks_dasar - sisakan headroom buat mixer PID

// parameter_terbang_otonom - durasi ramp S-curve dan batas sudut transit
static constexpr float    TAKEOFF_RAMP_SEC     = 3.0f;    // durasi_takeoff - naik halus 0 -> 75 cm
static constexpr float    FINE_RAMP_SEC        = 2.0f;    // durasi_stage_down - turun halus 61 -> 38 cm
static constexpr float    TRANSIT_PITCH_DEG    = 2.8f;    // pitch_transit - condong maju lembut ke arah rover
static constexpr uint32_t TAKEOFF_HOLD_OK_MS   = 500;     // tahan_takeoff - stabil 0.5 detik di 75±5 cm

// parameter_pid_attitude - konstanta inner PID Roll, Pitch, dan Yaw (tuning awal bench test)
static constexpr float KP_ROLL   = 4.2f;
static constexpr float KI_ROLL   = 0.08f;
static constexpr float KD_ROLL   = 0.85f;
static constexpr float KP_PITCH  = 4.2f;
static constexpr float KI_PITCH  = 0.08f;
static constexpr float KD_PITCH  = 0.85f;
static constexpr float KP_YAW    = 2.5f;
static constexpr float KI_YAW    = 0.02f;
static constexpr float KD_YAW    = 0.10f;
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

// objek_hardware_rtos - handle mutex I2C, timer watchdog, spinlock state, dan sensor VL53L0X
static SemaphoreHandle_t g_i2cMutex          = nullptr;
static TimerHandle_t     g_commsWatchdogTmr  = nullptr;
static portMUX_TYPE      g_stateMux          = portMUX_INITIALIZER_UNLOCKED;
static VL53L0X           g_tofSensor;
static bool              g_tofInitialized    = false;

// kalibrasi_imu - offset gyro dan sudut awal accel hasil kalibrasi saat boot
struct ImuCalibration {
    float gxOffDps;
    float gyOffDps;
    float gzOffDps;
    float rollOffDeg;
    float pitchOffDeg;
};
static ImuCalibration g_imuCal = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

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
    float diff = targetVal - currentVal;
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
    g_fcu.armed = false;
    g_fcu.baseThrottle = 0.0f;
    g_fcu.targetAltCm = 0.0f;
    g_fcu.activePitchSpDeg = 0.0f;
    g_fcu.activeRollSpDeg = 0.0f;
    g_fcu.state = TOUCHDOWN;
    g_fcu.stateEnterMs = nowMs;
    taskEXIT_CRITICAL(&g_stateMux);
}

// tulis_reg_mpu6050 - tulis 1 byte konfigurasi ke register MPU6050 lewat Wire
static bool mpuWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return (Wire.endTransmission(true) == 0);
}

// baca_reg_mpu6050 - baca sejumlah byte berurutan dari register MPU6050
static bool mpuReadRegs(uint8_t startReg, uint8_t *buf, size_t len) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(startReg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    size_t got = Wire.requestFrom(static_cast<int>(MPU6050_ADDR), static_cast<int>(len), static_cast<int>(true));
    if (got != len) {
        return false;
    }
    for (size_t i = 0; i < len; ++i) {
        buf[i] = static_cast<uint8_t>(Wire.read());
    }
    return true;
}

// init_mpu6050 - cek WHO_AM_I lalu setel sample rate, DLPF, range ±8g dan ±500 dps
static bool initMpu6050() {
    uint8_t whoAmI = 0;
    if (!mpuReadRegs(MPU6050_REG_WHO_AM_I, &whoAmI, 1)) {
        return false;
    }
    if (whoAmI != 0x68 && whoAmI != 0x70 && whoAmI != 0x98) {
        return false;
    }
    if (!mpuWriteReg(MPU6050_REG_PWR_MGMT, 0x01)) return false; // clock_pll - pakai PLL X-gyro
    delay(50);
    if (!mpuWriteReg(MPU6050_REG_SMPLRT,   0x03)) return false; // rate_250hz - 1 kHz / (1 + 3) = 250 Hz
    if (!mpuWriteReg(MPU6050_REG_CONFIG,   0x03)) return false; // dlpf_44hz - filter getaran motor
    if (!mpuWriteReg(MPU6050_REG_GYRO_CFG, 0x08)) return false; // range_gyro - ±500 dps
    if (!mpuWriteReg(MPU6050_REG_ACC_CFG,  0x10)) return false; // range_accel - ±8g
    return true;
}

// baca_data_mpu6050 - ambil 14 byte accel + temp + gyro mentah lalu konversi ke g dan dps
static bool readMpu6050Raw(float &axG, float &ayG, float &azG, float &gxDps, float &gyDps, float &gzDps) {
    uint8_t raw[14];
    if (!mpuReadRegs(MPU6050_REG_ACC_XH, raw, sizeof(raw))) {
        return false;
    }
    int16_t ax = static_cast<int16_t>((raw[0] << 8) | raw[1]);
    int16_t ay = static_cast<int16_t>((raw[2] << 8) | raw[3]);
    int16_t az = static_cast<int16_t>((raw[4] << 8) | raw[5]);
    int16_t gx = static_cast<int16_t>((raw[8] << 8) | raw[9]);
    int16_t gy = static_cast<int16_t>((raw[10] << 8) | raw[11]);
    int16_t gz = static_cast<int16_t>((raw[12] << 8) | raw[13]);

    axG   = static_cast<float>(ax) / MPU6050_ACCEL_LSB_G;
    ayG   = static_cast<float>(ay) / MPU6050_ACCEL_LSB_G;
    azG   = static_cast<float>(az) / MPU6050_ACCEL_LSB_G;
    gxDps = static_cast<float>(gx) / MPU6050_GYRO_LSB_DPS;
    gyDps = static_cast<float>(gy) / MPU6050_GYRO_LSB_DPS;
    gzDps = static_cast<float>(gz) / MPU6050_GYRO_LSB_DPS;
    return true;
}

// kalibrasi_startup_mpu - ambil 500 sampel diam saat boot untuk cari bias gyro dan tilt awal
static bool calibrateMpu6050Startup() {
    constexpr int SAMPLES = 500;
    double sumGx = 0.0, sumGy = 0.0, sumGz = 0.0;
    double sumRoll = 0.0, sumPitch = 0.0;
    int validCount = 0;

    for (int i = 0; i < SAMPLES; ++i) {
        float ax, ay, az, gx, gy, gz;
        if (readMpu6050Raw(ax, ay, az, gx, gy, gz)) {
            sumGx += gx;
            sumGy += gy;
            sumGz += gz;
            sumRoll  += atan2f(ay, az) * RAD_TO_DEG_F;
            sumPitch += atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F;
            validCount++;
        }
        delay(2);
    }

    if (validCount < 100) {
        return false;
    }

    g_imuCal.gxOffDps    = static_cast<float>(sumGx / validCount);
    g_imuCal.gyOffDps    = static_cast<float>(sumGy / validCount);
    g_imuCal.gzOffDps    = static_cast<float>(sumGz / validCount);
    g_imuCal.rollOffDeg  = static_cast<float>(sumRoll / validCount);
    g_imuCal.pitchOffDeg = static_cast<float>(sumPitch / validCount);
    return true;
}

// init_tof_vl53l0x - inisialisasi sensor ketinggian VL53L0X pada mode kontinu ~30 Hz
static bool initTofSensor() {
    g_tofSensor.setTimeout(10);
    if (!g_tofSensor.init()) {
        g_tofInitialized = false;
        return false;
    }
    g_tofSensor.setMeasurementTimingBudget(30000); // budget_30ms - cocok untuk loop 30 Hz
    g_tofSensor.startContinuous(30);
    g_tofInitialized = true;
    return true;
}

// baca_tegangan_baterai - konversi pembacaan ADC GPIO 0 ke milivolt dikali pembagi 2.0
static uint16_t readVbatMilliVolts() {
    uint32_t adcMv = analogReadMilliVolts(PIN_VBAT);
    float vbat = static_cast<float>(adcMv) * VBAT_DIVIDER_SCALE;
    return static_cast<uint16_t>(vbat + 0.5f);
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

// transisi_state_fcu - ganti state misi sambil atur ramp ketinggian dan re-reference dek 14 cm
static void transitionMissionState(MissionState nextState) {
    uint32_t nowMs = millis();

    taskENTER_CRITICAL(&g_stateMux);
    MissionState prevState = g_fcu.state;
    if (prevState == nextState) {
        taskEXIT_CRITICAL(&g_stateMux);
        return;
    }

    g_fcu.state = nextState;
    g_fcu.stateEnterMs = nowMs;

    switch (nextState) {
        case PRE_FLIGHT:
            g_fcu.armed = false;
            g_fcu.baseThrottle = 0.0f;
            g_fcu.targetAltCm = 0.0f;
            g_fcu.watchdogTripped = false;
            g_fcu.deckDetected = false;
            break;

        case TAKEOFF:
            g_fcu.armed = true;
            g_fcu.watchdogTripped = false;
            g_fcu.deckDetected = false;
            g_fcu.takeoffStartMs = nowMs;
            g_fcu.flightTimeMs = 0;
            g_fcu.minVbatMv = (g_fcu.vbatMv > 0) ? g_fcu.vbatMv : 4200;
            g_fcu.targetYawDeg = g_fcu.yawDeg;
            g_fcu.rampStartAltCm = g_fcu.altCm;
            g_fcu.rampEndAltCm = TARGET_TAKEOFF_ALT_CM;
            g_fcu.rampStartMs = nowMs;
            g_fcu.rampDurationSec = TAKEOFF_RAMP_SEC;
            break;

        case TRANSIT:
            g_fcu.targetAltCm = TARGET_TAKEOFF_ALT_CM;
            break;

        case COARSE_HOMING:
            // kompensasi_dek_14cm - geser referensi target relatif dek agar drone tidak lonjak ke atas
            g_fcu.deckDetected = true;
            if (g_fcu.targetAltCm > COARSE_DECK_ALT_CM) {
                float shiftedTarget = g_fcu.targetAltCm - HELIPAD_DECK_HEIGHT_CM;
                g_fcu.targetAltCm = clampFloat(shiftedTarget, COARSE_DECK_ALT_CM, TARGET_TAKEOFF_ALT_CM);
            } else {
                g_fcu.targetAltCm = COARSE_DECK_ALT_CM;
            }
            break;

        case FINE_HOMING:
            // turun_bertahap_fine - ramp S-curve halus dari ketinggian saat ini ke 38 cm di atas dek
            g_fcu.deckDetected = true;
            g_fcu.rampStartAltCm = g_fcu.altCm;
            g_fcu.rampEndAltCm = FINE_DECK_ALT_CM;
            g_fcu.rampStartMs = nowMs;
            g_fcu.rampDurationSec = FINE_RAMP_SEC;
            break;

        case SOFT_LANDING:
        case EMERGENCY_LAND:
            g_fcu.targetAltCm = g_fcu.altCm;
            break;

        case TOUCHDOWN:
            g_fcu.armed = false;
            g_fcu.baseThrottle = 0.0f;
            g_fcu.targetAltCm = 0.0f;
            break;
    }
    taskEXIT_CRITICAL(&g_stateMux);

    // atur_beacon_state - nyalakan IR beacon saat terbang, matikan saat touchdown
    if (isAirborneState(nextState)) {
        setIrBeacon(true);
    } else if (nextState == TOUCHDOWN) {
        stopAllMotors();
        setIrBeacon(false);
    }
}

// callback_watchdog_500ms - otomatis pindah ke EMERGENCY_LAND jika paket rover putus > 500 ms
static void onCommsWatchdogTimeout(TimerHandle_t xTimer) {
    (void)xTimer;
    bool shouldEmergencyLand = false;

    taskENTER_CRITICAL(&g_stateMux);
    if (g_fcu.armed && isAirborneState(g_fcu.state) && g_fcu.state != EMERGENCY_LAND) {
        g_fcu.watchdogTripped = true;
        shouldEmergencyLand = true;
    }
    taskEXIT_CRITICAL(&g_stateMux);

    if (shouldEmergencyLand) {
        transitionMissionState(EMERGENCY_LAND);
    }
}

// callback_espnow_terima - terima perintah RoverToDronePacket dan reset watchdog 500 ms
static void onEspNowRecv(ESPNOW_RECV_CB_PARAMS) {
    const uint8_t *srcMac = ESPNOW_RECV_SRC_MAC;
    if (incomingData == nullptr || len != static_cast<int>(sizeof(RoverToDronePacket))) {
        return;
    }

    RoverToDronePacket rx;
    memcpy(&rx, incomingData, sizeof(rx));
    if (!validateRoverPacket(rx)) {
        return;
    }

    // simpan_mac_rover - kunci alamat MAC pengirim pertama agar balasan lebih efisien
    if (srcMac != nullptr && !g_fcu.roverPeerLocked) {
        bool peerReady = esp_now_is_peer_exist(srcMac);
        if (!peerReady) {
            esp_now_peer_info_t peerInfo = {};
            memcpy(peerInfo.peer_addr, srcMac, 6);
            peerInfo.channel = ESPNOW_WIFI_CHANNEL;
            peerInfo.encrypt = false;
            peerReady = (esp_now_add_peer(&peerInfo) == ESP_OK);
        }
        if (peerReady) {
            taskENTER_CRITICAL(&g_stateMux);
            memcpy(g_roverPeerMac, srcMac, 6);
            g_fcu.roverPeerLocked = true;
            taskEXIT_CRITICAL(&g_stateMux);
        }
    }

    // reset_timer_watchdog - paket valid masuk, perpanjang nyawa timer 500 ms
    if (g_commsWatchdogTmr != nullptr) {
        xTimerReset(g_commsWatchdogTmr, 0);
    }

    uint32_t nowMs = millis();
    MissionState curState;
    bool canLaunch = false;

    taskENTER_CRITICAL(&g_stateMux);
    g_fcu.lastRoverRxMs    = nowMs;
    g_fcu.lastRxSeq        = rx.seq;
    g_fcu.roverPitchCmdDeg = clampFloat(rx.pitch_cmd_deg, -COARSE_MAX_TILT_DEG, COARSE_MAX_TILT_DEG);
    g_fcu.roverRollCmdDeg  = clampFloat(rx.roll_cmd_deg,  -COARSE_MAX_TILT_DEG, COARSE_MAX_TILT_DEG);
    curState = g_fcu.state;
    canLaunch = (g_fcu.imuOk && g_fcu.tofOk && g_fcu.batOk);
    taskEXIT_CRITICAL(&g_stateMux);

    // cek_disarm_prioritas - matikan motor instan jika rover kirim CMD_FLAG_DISARM atau TOUCHDOWN
    if ((rx.cmd_flags & CMD_FLAG_DISARM) || (rx.state == TOUCHDOWN)) {
        triggerInstantDisarm();
        return;
    }

    // cek_abort_darurat - segera masuk EMERGENCY_LAND jika operator tekan ABORT
    if ((rx.cmd_flags & CMD_FLAG_ABORT) || (rx.state == EMERGENCY_LAND)) {
        if (isAirborneState(curState)) {
            transitionMissionState(EMERGENCY_LAND);
        } else {
            triggerInstantDisarm();
        }
        return;
    }

    // cek_perintah_ir_kalibrasi - nyalakan IR beacon saat mode kalibrasi di PRE_FLIGHT
    if (curState == PRE_FLIGHT) {
        if ((rx.cmd_flags & CMD_FLAG_IR_ON) || (rx.cmd_flags & CMD_FLAG_CAL_MODE)) {
            setIrBeacon(true);
        }
        if ((rx.cmd_flags & CMD_FLAG_LAUNCH) || (rx.state == TAKEOFF)) {
            if (canLaunch) {
                transitionMissionState(TAKEOFF);
            }
        }
        return;
    }

    // sinkronisasi_state_homing - ikuti perpindahan state homing, landing, dan reset pasca-touchdown dari rover
    MissionState reqState = static_cast<MissionState>(rx.state);
    if (curState == TOUCHDOWN && reqState == PRE_FLIGHT) {
        transitionMissionState(PRE_FLIGHT);
        if (canLaunch || (rx.cmd_flags & CMD_FLAG_IR_ON)) {
            setIrBeacon(true);
        }
    } else if (curState == TRANSIT && reqState == COARSE_HOMING) {
        transitionMissionState(COARSE_HOMING);
    } else if (curState == COARSE_HOMING && reqState == FINE_HOMING) {
        transitionMissionState(FINE_HOMING);
    } else if ((curState == COARSE_HOMING || curState == FINE_HOMING) && reqState == SOFT_LANDING) {
        transitionMissionState(SOFT_LANDING);
    }
}

// task_fcu_attitude - loop prioritas tertinggi 250 Hz: baca IMU, filter, inner PID, dan mixer Quad-X
static void Task_FCU_Attitude(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();

    float rollAngle  = 0.0f;
    float pitchAngle = 0.0f;
    float yawAngle   = 0.0f;

    float errRollInt = 0.0f,  prevRollErr  = 0.0f;
    float errPitchInt = 0.0f, prevPitchErr = 0.0f;
    float errYawInt = 0.0f,   prevYawErr   = 0.0f;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(ATTITUDE_PERIOD_MS));

        // baca_imu_mutex - ambil data MPU6050 dengan perlindungan mutex bus I2C bersama
        float ax = 0.0f, ay = 0.0f, az = 1.0f;
        float gx = 0.0f, gy = 0.0f, gz = 0.0f;
        bool readOk = false;

        if (xSemaphoreTake(g_i2cMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            readOk = readMpu6050Raw(ax, ay, az, gx, gy, gz);
            xSemaphoreGive(g_i2cMutex);
        }

        if (readOk) {
            float gxCorr = gx - g_imuCal.gxOffDps;
            float gyCorr = gy - g_imuCal.gyOffDps;
            float gzCorr = gz - g_imuCal.gzOffDps;

            float accelRoll  = (atan2f(ay, az) * RAD_TO_DEG_F) - g_imuCal.rollOffDeg;
            float accelPitch = (atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F) - g_imuCal.pitchOffDeg;

            // filter_komplementer - gabungkan gyro 98% dan akselerometer 2% agar bebas drift
            rollAngle  = 0.98f * (rollAngle  + gxCorr * ATTITUDE_DT_S) + 0.02f * accelRoll;
            pitchAngle = 0.98f * (pitchAngle + gyCorr * ATTITUDE_DT_S) + 0.02f * accelPitch;
            yawAngle  += gzCorr * ATTITUDE_DT_S;
        }

        // ambil_snapshot_state - salin setpoint dan status terbang terbaru secara atomik
        MissionState curState;
        bool armed;
        float altCm, baseThr;
        float roverPitch, roverRoll, targetYaw;
        float spPitch, spRoll;

        taskENTER_CRITICAL(&g_stateMux);
        g_fcu.imuOk    = readOk;
        g_fcu.rollDeg  = rollAngle;
        g_fcu.pitchDeg = pitchAngle;
        g_fcu.yawDeg   = yawAngle;

        curState   = g_fcu.state;
        armed      = g_fcu.armed;
        altCm      = g_fcu.altCm;
        baseThr    = g_fcu.baseThrottle;
        roverPitch = g_fcu.roverPitchCmdDeg;
        roverRoll  = g_fcu.roverRollCmdDeg;
        targetYaw  = g_fcu.targetYawDeg;
        spPitch    = g_fcu.activePitchSpDeg;
        spRoll     = g_fcu.activeRollSpDeg;
        taskEXIT_CRITICAL(&g_stateMux);

        // cek_disarmed - paksa motor mati total dan reset integral PID saat tidak terbang
        if (!armed || curState == PRE_FLIGHT || curState == TOUCHDOWN) {
            errRollInt  = 0.0f;
            errPitchInt = 0.0f;
            errYawInt   = 0.0f;
            prevRollErr  = 0.0f;
            prevPitchErr = 0.0f;
            prevYawErr   = 0.0f;
            stopAllMotors();
            continue;
        }

        // tentukan_setpoint_sikap - pilih target roll & pitch sesuai fase misi
        float desiredPitch = 0.0f;
        float desiredRoll  = 0.0f;

        if (curState == TAKEOFF) {
            desiredPitch = 0.0f;
            desiredRoll  = 0.0f;
        } else if (curState == TRANSIT) {
            desiredPitch = TRANSIT_PITCH_DEG;
            desiredRoll  = 0.0f;
        } else if (curState == COARSE_HOMING) {
            desiredPitch = clampFloat(roverPitch, -COARSE_MAX_TILT_DEG, COARSE_MAX_TILT_DEG);
            desiredRoll  = clampFloat(roverRoll,  -COARSE_MAX_TILT_DEG, COARSE_MAX_TILT_DEG);
        } else if (curState == FINE_HOMING) {
            desiredPitch = clampFloat(roverPitch, -FINE_MAX_TILT_DEG, FINE_MAX_TILT_DEG);
            desiredRoll  = clampFloat(roverRoll,  -FINE_MAX_TILT_DEG, FINE_MAX_TILT_DEG);
        } else if (curState == SOFT_LANDING || curState == EMERGENCY_LAND) {
            // proteksi_ground_effect - bekukan roll & pitch ke 0 derajat di bawah 15 cm
            if (altCm < GROUND_EFFECT_ALT_CM) {
                desiredPitch = 0.0f;
                desiredRoll  = 0.0f;
            } else if (curState == SOFT_LANDING) {
                desiredPitch = clampFloat(roverPitch, -FINE_MAX_TILT_DEG, FINE_MAX_TILT_DEG);
                desiredRoll  = clampFloat(roverRoll,  -FINE_MAX_TILT_DEG, FINE_MAX_TILT_DEG);
            } else {
                desiredPitch = 0.0f;
                desiredRoll  = 0.0f;
            }
        }

        // batasi_slew_sudut - haluskan perubahan setpoint maksimal 6 derajat per detik
        spPitch = applySlewRate(spPitch, desiredPitch, MAX_SLEW_RATE_DEG_S, ATTITUDE_DT_S);
        spRoll  = applySlewRate(spRoll,  desiredRoll,  MAX_SLEW_RATE_DEG_S, ATTITUDE_DT_S);

        taskENTER_CRITICAL(&g_stateMux);
        g_fcu.activePitchSpDeg = spPitch;
        g_fcu.activeRollSpDeg  = spRoll;
        taskEXIT_CRITICAL(&g_stateMux);

        // hitung_inner_pid - kendali PID untuk Roll, Pitch, dan Yaw pada 250 Hz
        float rollErr  = spRoll  - rollAngle;
        float pitchErr = spPitch - pitchAngle;
        float yawErr   = targetYaw - yawAngle;

        errRollInt  = clampFloat(errRollInt  + rollErr  * ATTITUDE_DT_S, -PID_ATT_I_LIMIT, PID_ATT_I_LIMIT);
        errPitchInt = clampFloat(errPitchInt + pitchErr * ATTITUDE_DT_S, -PID_ATT_I_LIMIT, PID_ATT_I_LIMIT);
        errYawInt   = clampFloat(errYawInt   + yawErr   * ATTITUDE_DT_S, -PID_ATT_I_LIMIT, PID_ATT_I_LIMIT);

        float dRoll  = (rollErr  - prevRollErr)  / ATTITUDE_DT_S;
        float dPitch = (pitchErr - prevPitchErr) / ATTITUDE_DT_S;
        float dYaw   = (yawErr   - prevYawErr)   / ATTITUDE_DT_S;

        prevRollErr  = rollErr;
        prevPitchErr = pitchErr;
        prevYawErr   = yawErr;

        float pidRoll  = clampFloat(KP_ROLL  * rollErr  + KI_ROLL  * errRollInt  + KD_ROLL  * dRoll,  -PID_ATT_OUT_LIMIT, PID_ATT_OUT_LIMIT);
        float pidPitch = clampFloat(KP_PITCH * pitchErr + KI_PITCH * errPitchInt + KD_PITCH * dPitch, -PID_ATT_OUT_LIMIT, PID_ATT_OUT_LIMIT);
        float pidYaw   = clampFloat(KP_YAW   * yawErr   + KI_YAW   * errYawInt   + KD_YAW   * dYaw,   -PID_ATT_OUT_LIMIT, PID_ATT_OUT_LIMIT);

        // mixer_quad_x - distribusikan throttle + PID ke 4 motor (FL=CW, FR=CCW, RL=CCW, RR=CW)
        float mFL = clampFloat(baseThr + pidPitch + pidRoll + pidYaw, 0.0f, static_cast<float>(MOTOR_PWM_MAX));
        float mFR = clampFloat(baseThr + pidPitch - pidRoll - pidYaw, 0.0f, static_cast<float>(MOTOR_PWM_MAX));
        float mRL = clampFloat(baseThr - pidPitch + pidRoll - pidYaw, 0.0f, static_cast<float>(MOTOR_PWM_MAX));
        float mRR = clampFloat(baseThr - pidPitch - pidRoll + pidYaw, 0.0f, static_cast<float>(MOTOR_PWM_MAX));

        // cek_ulang_armed - pastikan disarm kilat tidak tertimpa 1 siklus PWM motor
        bool stillArmed = false;
        taskENTER_CRITICAL(&g_stateMux);
        stillArmed = g_fcu.armed && isAirborneState(g_fcu.state);
        taskEXIT_CRITICAL(&g_stateMux);

        if (!stillArmed) {
            stopAllMotors();
            continue;
        }

        writeMotors(
            static_cast<uint32_t>(mFL + 0.5f),
            static_cast<uint32_t>(mFR + 0.5f),
            static_cast<uint32_t>(mRL + 0.5f),
            static_cast<uint32_t>(mRR + 0.5f)
        );
    }
}

// task_altitude_tof - loop 30 Hz: baca VL53L0X, cek Vbat, profil S-curve, dan PID ketinggian
static void Task_Altitude_ToF(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();

    float lastSafeAltCm    = 0.0f;
    float altErrInt        = 0.0f;
    float prevAltErr       = 0.0f;
    float vbatFilteredMv   = 3800.0f;
    uint32_t takeoffOkStartMs = 0;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(ALTITUDE_PERIOD_MS));
        uint32_t nowMs = millis();

        // baca_tof_mutex - ambil jarak VL53L0X dengan perlindungan mutex I2C bersama
        uint16_t rawMm = 0;
        bool tofValid = false;

        if (g_tofInitialized && xSemaphoreTake(g_i2cMutex, pdMS_TO_TICKS(8)) == pdTRUE) {
            rawMm = g_tofSensor.readRangeContinuousMillimeters();
            bool timedOut = g_tofSensor.timeoutOccurred();
            xSemaphoreGive(g_i2cMutex);

            if (!timedOut && rawMm > 0 && rawMm < 2000) {
                tofValid = true;
                float measuredCm = static_cast<float>(rawMm) * 0.1f;
                lastSafeAltCm = 0.7f * measuredCm + 0.3f * lastSafeAltCm;
            }
        }

        // baca_baterai_lipo - hitung tegangan baterai dengan filter halus dan catat rekor terendah
        uint16_t vbatRawMv = readVbatMilliVolts();
        vbatFilteredMv = 0.85f * vbatFilteredMv + 0.15f * static_cast<float>(vbatRawMv);
        uint16_t vbatMv = static_cast<uint16_t>(vbatFilteredMv + 0.5f);
        bool batOk = (vbatMv >= MIN_LAUNCH_VBAT_MV);

        // perbarui_sensor_state - simpan pembacaan ToF dan baterai ke struct bersama
        MissionState curState;
        bool armed;
        float targetAltCm;
        float rampStartAlt, rampEndAlt, rampDurSec;
        uint32_t rampStartMs, stateEnterMs;

        taskENTER_CRITICAL(&g_stateMux);
        g_fcu.tofOk  = tofValid;
        g_fcu.altCm  = lastSafeAltCm;
        g_fcu.vbatMv = vbatMv;
        g_fcu.batOk  = batOk;

        if (g_fcu.armed) {
            if (vbatMv > 0 && vbatMv < g_fcu.minVbatMv) {
                g_fcu.minVbatMv = vbatMv;
            }
            if (g_fcu.takeoffStartMs > 0) {
                g_fcu.flightTimeMs = nowMs - g_fcu.takeoffStartMs;
            }
        }

        curState     = g_fcu.state;
        armed        = g_fcu.armed;
        targetAltCm  = g_fcu.targetAltCm;
        rampStartAlt = g_fcu.rampStartAltCm;
        rampEndAlt   = g_fcu.rampEndAltCm;
        rampStartMs  = g_fcu.rampStartMs;
        rampDurSec   = g_fcu.rampDurationSec;
        stateEnterMs = g_fcu.stateEnterMs;
        taskEXIT_CRITICAL(&g_stateMux);

        // reset_pid_darat - nolkan integrator ketinggian saat drone belum terbang
        if (!armed || curState == PRE_FLIGHT || curState == TOUCHDOWN) {
            altErrInt = 0.0f;
            prevAltErr = 0.0f;
            takeoffOkStartMs = 0;
            continue;
        }

        // profil_ketinggian_state - atur target ketinggian otonom sesuai fase penerbangan
        if (curState == TAKEOFF) {
            float elapsedSec = static_cast<float>(nowMs - rampStartMs) * 0.001f;
            float s = evalSCurve(elapsedSec / rampDurSec);
            targetAltCm = rampStartAlt + (rampEndAlt - rampStartAlt) * s;

            // cek_selesai_takeoff - pindah ke TRANSIT jika stabil 75±5 cm selama 0.5 detik; abort jika timeout > 5 detik
            bool transitionedToTransit = false;
            if (fabsf(lastSafeAltCm - TARGET_TAKEOFF_ALT_CM) < 5.0f) {
                if (takeoffOkStartMs == 0) {
                    takeoffOkStartMs = nowMs;
                } else if ((nowMs - takeoffOkStartMs) >= TAKEOFF_HOLD_OK_MS) {
                    transitionMissionState(TRANSIT);
                    transitionedToTransit = true;
                }
            } else {
                takeoffOkStartMs = 0;
            }

            if (transitionedToTransit) {
                continue;
            }
            if ((nowMs - stateEnterMs) >= TAKEOFF_TIMEOUT_MS) {
                transitionMissionState(EMERGENCY_LAND);
                continue;
            }
        } else if (curState == FINE_HOMING) {
            float elapsedSec = static_cast<float>(nowMs - rampStartMs) * 0.001f;
            float s = evalSCurve(elapsedSec / rampDurSec);
            targetAltCm = rampStartAlt + (rampEndAlt - rampStartAlt) * s;
        } else if (curState == SOFT_LANDING || curState == EMERGENCY_LAND) {
            // turun_lembut_bertahap - 9 cm/s di atas 15 cm, melambat jadi 5 cm/s di bawah 15 cm
            float descentRateCms = (lastSafeAltCm < GROUND_EFFECT_ALT_CM) ? SOFT_LAND_SLOW_CMS : SOFT_LAND_FAST_CMS;
            targetAltCm -= descentRateCms * ALTITUDE_DT_S;
            if (targetAltCm < 0.0f) {
                targetAltCm = 0.0f;
            }

            // cek_disarm_otomatis - matikan motor instan jika <= 4 cm atau melebihi timeout 7 detik
            if ((tofValid && lastSafeAltCm <= DISARM_ALT_CM) ||
                ((nowMs - stateEnterMs) >= SOFT_LAND_TIMEOUT_MS)) {
                triggerInstantDisarm();
                continue;
            }
        }

        // hitung_pid_ketinggian - ubah error ketinggian jadi penyesuaian baseThrottle
        float altErr = targetAltCm - lastSafeAltCm;
        altErrInt = clampFloat(altErrInt + altErr * ALTITUDE_DT_S, -PID_ALT_I_LIM, PID_ALT_I_LIM);
        float dAlt = (altErr - prevAltErr) / ALTITUDE_DT_S;
        prevAltErr = altErr;

        float altOut = clampFloat(KP_ALT * altErr + KI_ALT * altErrInt + KD_ALT * dAlt, -PID_ALT_O_LIM, PID_ALT_O_LIM);
        float newBaseThrottle = clampFloat(HOVER_THROTTLE_BASE + altOut, MIN_AIR_THROTTLE, MAX_BASE_THROTTLE);

        // simpan_output_altitude - tulis hanya jika state belum berubah agar re-reference dek 14 cm & disarm tidak tertimpa
        taskENTER_CRITICAL(&g_stateMux);
        if (g_fcu.state == curState && g_fcu.armed) {
            g_fcu.targetAltCm  = targetAltCm;
            g_fcu.baseThrottle = newBaseThrottle;
        }
        taskEXIT_CRITICAL(&g_stateMux);
    }
}

// task_comms_watchdog - loop 50 Hz: kirim telemetri DroneToRoverPacket via ESP-NOW dan log Serial
static void Task_Comms_Watchdog(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint32_t lastLogMs = 0;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(COMMS_PERIOD_MS));

        DroneToRoverPacket tx = {};
        uint8_t peerMac[6];

        taskENTER_CRITICAL(&g_stateMux);
        g_fcu.txSeq++;
        tx.seq            = g_fcu.txSeq;
        tx.state          = static_cast<uint8_t>(g_fcu.state);
        tx.vbat_mv        = g_fcu.vbatMv;
        tx.alt_cm         = g_fcu.altCm;
        tx.flight_time_ms = g_fcu.flightTimeMs;
        tx.min_vbat_mv    = g_fcu.minVbatMv;
        memcpy(peerMac, g_roverPeerMac, 6);
        taskEXIT_CRITICAL(&g_stateMux);

        tx.health_flags = buildHealthFlags();
        finalizeDronePacket(tx);

        // kirim_paket_espnow - kirim telemetri 19 byte ke Rover ESP32 #2
        esp_now_send(peerMac, reinterpret_cast<const uint8_t *>(&tx), sizeof(tx));

        // log_serial_berkala - cetak ringkasan status setiap 500 ms biar mudah dipantau di lab
        uint32_t nowMs = millis();
        if ((nowMs - lastLogMs) >= 500) {
            lastLogMs = nowMs;
            Serial.printf(
                "[FCU] State=%s Alt=%.1fcm Vbat=%umV MinV=%umV Health=0x%02X\n",
                missionStateToString(static_cast<MissionState>(tx.state)),
                tx.alt_cm,
                tx.vbat_mv,
                tx.min_vbat_mv,
                tx.health_flags
            );
        }
    }
}

// init_espnow_drone - aktifkan Wi-Fi STA pada channel 1 dan daftarkan peer ESP-NOW
static bool initEspNowDrone() {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    // paksa_kanal_1 - samakan kanal radio ESP-NOW dengan Rover ESP32 #2
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    if (esp_now_init() != ESP_OK) {
        return false;
    }

    esp_now_register_recv_cb(onEspNowRecv);

    esp_now_peer_info_t broadcastPeer = {};
    memcpy(broadcastPeer.peer_addr, ESPNOW_BROADCAST_MAC, 6);
    broadcastPeer.channel = ESPNOW_WIFI_CHANNEL;
    broadcastPeer.encrypt = false;
    if (!esp_now_is_peer_exist(ESPNOW_BROADCAST_MAC)) {
        esp_now_add_peer(&broadcastPeer);
    }
    return true;
}

// setup_fcu - inisialisasi PWM, I2C, sensor MPU6050 & VL53L0X, ESP-NOW, dan task FreeRTOS
void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println("[FCU] Memulai Drone ESP32-C3 Super Mini FCU...");

    // setup_pwm_motor_ir - konfigurasi 4 motor Quad-X (38 kHz 10-bit) dan IR beacon (1 kHz 8-bit)
    ledcCompatSetup(PIN_MOTOR_FL,  CH_MOTOR_FL,  DRONE_MOTOR_PWM_FREQ_HZ,  DRONE_MOTOR_PWM_RES_BITS);
    ledcCompatSetup(PIN_MOTOR_FR,  CH_MOTOR_FR,  DRONE_MOTOR_PWM_FREQ_HZ,  DRONE_MOTOR_PWM_RES_BITS);
    ledcCompatSetup(PIN_MOTOR_RL,  CH_MOTOR_RL,  DRONE_MOTOR_PWM_FREQ_HZ,  DRONE_MOTOR_PWM_RES_BITS);
    ledcCompatSetup(PIN_MOTOR_RR,  CH_MOTOR_RR,  DRONE_MOTOR_PWM_FREQ_HZ,  DRONE_MOTOR_PWM_RES_BITS);
    stopAllMotors();

    ledcCompatSetup(PIN_IR_BEACON, CH_IR_BEACON, DRONE_IR_BEACON_FREQ_HZ, DRONE_IR_BEACON_RES_BITS);
    setIrBeacon(false);

    // setup_adc_baterai - konfigurasi resolusi 12-bit untuk membaca V_bat di GPIO 0
    analogReadResolution(12);
    pinMode(PIN_VBAT, INPUT);

    // setup_bus_i2c - inisialisasi Wire 400 kHz pada SDA=8, SCL=9 dan buat mutex I2C
    g_i2cMutex = xSemaphoreCreateMutex();
    if (g_i2cMutex == nullptr) {
        Serial.println("[FCU] FATAL: gagal membuat g_i2cMutex!");
        while (true) {
            delay(1000);
        }
    }
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(400000);

    // init_sensor_imu - nyalakan MPU6050 dan kalibrasi bias diam saat boot
    bool imuReady = initMpu6050();
    if (imuReady) {
        Serial.println("[FCU] MPU6050 OK, kalibrasi diam 500 sampel...");
        imuReady = calibrateMpu6050Startup();
    } else {
        Serial.println("[FCU] PERINGATAN: MPU6050 tidak terdeteksi!");
    }

    // init_sensor_tof - nyalakan VL53L0X continuous mode
    bool tofReady = initTofSensor();
    if (tofReady) {
        Serial.println("[FCU] VL53L0X OK (30 Hz continuous).");
    } else {
        Serial.println("[FCU] PERINGATAN: VL53L0X tidak terdeteksi!");
    }

    // cek_baterai_awal - simpan status sensor dan nyalakan IR beacon bila siap di PRE_FLIGHT
    uint16_t initVbat = readVbatMilliVolts();
    taskENTER_CRITICAL(&g_stateMux);
    g_fcu.imuOk     = imuReady;
    g_fcu.tofOk     = tofReady;
    g_fcu.vbatMv    = initVbat;
    g_fcu.minVbatMv = initVbat;
    g_fcu.batOk     = (initVbat >= MIN_LAUNCH_VBAT_MV);
    taskEXIT_CRITICAL(&g_stateMux);

    if (imuReady && tofReady) {
        setIrBeacon(true);
    }

    // init_radio_espnow - aktifkan ESP-NOW di Channel 1
    if (initEspNowDrone()) {
        Serial.println("[FCU] ESP-NOW siap di Channel 1.");
    } else {
        Serial.println("[FCU] GAGAL inisialisasi ESP-NOW!");
    }

    // buat_watchdog_timer - Software Timer 500 ms one-shot untuk deteksi putus sinyal Rover
    g_commsWatchdogTmr = xTimerCreate(
        "CommsWD",
        pdMS_TO_TICKS(COMMS_WATCHDOG_MS),
        pdFALSE,
        nullptr,
        onCommsWatchdogTimeout
    );

    // buat_task_freertos - pakai xTaskCreate (ESP32-C3 single-core, dilarang pin ke core 1)
    xTaskCreate(Task_FCU_Attitude,   "Task_FCU_Attitude",   4096, nullptr, 3, nullptr);
    xTaskCreate(Task_Altitude_ToF,   "Task_Altitude_ToF",   4096, nullptr, 2, nullptr);
    xTaskCreate(Task_Comms_Watchdog, "Task_Comms_Watchdog", 4096, nullptr, 2, nullptr);

    Serial.println("[FCU] Semua task FreeRTOS aktif. Siap menerima perintah Rover.");
}

// loop_utama - dibiarkan idle karena seluruh kendali berjalan di task FreeRTOS
void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
