// konfigurasi_blynk - definisi identitas template blynk sebelum include library
#define BLYNK_TEMPLATE_ID   "TMPL_MARS_ROVER_01"
#define BLYNK_TEMPLATE_NAME "Mars Rover Ingenuity"
#define BLYNK_AUTH_TOKEN    "ISI_TOKEN_BLYNK_DI_SINI"
#define BLYNK_PRINT         Serial

// library_utama - header bawaan esp32, blynk iot, dan freertos untuk multitask
#include <Arduino.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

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
const float SERVO_TRIM_DEG[4] = {0.0f, 0.0f, 0.0f, 0.0f};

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

// variabel_global - mutex pelindung state bersama dan buffer penerima uart2
static SemaphoreHandle_t xMissionMutex = nullptr;
static RoverSharedState  gState = {
    PRE_FLIGHT, false, DRIVE_STRAIGHT,
    0.0f, 0.0f, false,
    0.0f, 0.0f,
    0, 0.0f, 0, 0,
    0.0f, 0.0f, 0.0f, 0
};
static char   gUartRxBuf[160];
static size_t gUartRxLen = 0;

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

// tulis_servo_4ws - terapkan trim mekanik, clamp aman +-45 derajat, lalu kirim sinyal servo
static void writeSteeringServo(uint8_t pin, uint8_t ch, float targetDeg, float trimDeg) {
    float finalDeg = clampFloat(targetDeg + trimDeg, -ROVER_STEER_MAX_DEG, ROVER_STEER_MAX_DEG);
    ledcCompatServoWriteAngle(
        pin,
        ch,
        finalDeg,
        -90.0f,
        90.0f,
        500,
        2400,
        ROVER_SERVO_PWM_RES_BITS
    );
}

// atur_semua_steering - gerakkan keempat servo sudut 4ws sekaligus dengan aman
static void setAllSteeringAngles(float flDeg, float frDeg, float rlDeg, float rrDeg) {
    writeSteeringServo(PIN_SERVO_FL, CH_SERVO_FL, flDeg, SERVO_TRIM_DEG[0]);
    writeSteeringServo(PIN_SERVO_FR, CH_SERVO_FR, frDeg, SERVO_TRIM_DEG[1]);
    writeSteeringServo(PIN_SERVO_RL, CH_SERVO_RL, rlDeg, SERVO_TRIM_DEG[2]);
    writeSteeringServo(PIN_SERVO_RR, CH_SERVO_RR, rrDeg, SERVO_TRIM_DEG[3]);
}

// atur_mastcam - gerakkan servo pan dan tilt mastcam-z sesuai batas aman mekanik
static void setMastcamAngles(float panDeg, float tiltDeg) {
    float safePan  = clampFloat(panDeg, MASTCAM_PAN_MIN_DEG, MASTCAM_PAN_MAX_DEG);
    float safeTilt = clampFloat(tiltDeg, MASTCAM_TILT_MIN_DEG, MASTCAM_TILT_MAX_DEG);
    ledcCompatServoWriteAngle(PIN_SERVO_PAN, CH_SERVO_PAN, safePan, -90.0f, 90.0f, 500, 2400, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatServoWriteAngle(PIN_SERVO_TILT, CH_SERVO_TILT, safeTilt, -90.0f, 90.0f, 500, 2400, ROVER_SERVO_PWM_RES_BITS);
}

// kendali_satu_sisi_motor - atur arah pin IN dan pwm 8-bit untuk satu sisi l298n
static void driveMotorSide(uint8_t pinEn, uint8_t ch, uint8_t pinInA, uint8_t pinInB, float speedNorm) {
    float clamped = clampFloat(speedNorm, -1.0f, 1.0f);
    if (fabsf(clamped) < 0.02f) {
        digitalWrite(pinInA, LOW);
        digitalWrite(pinInB, LOW);
        ledcCompatWrite(pinEn, ch, 0);
        return;
    }

    if (clamped > 0.0f) {
        digitalWrite(pinInA, HIGH);
        digitalWrite(pinInB, LOW);
    } else {
        digitalWrite(pinInA, LOW);
        digitalWrite(pinInB, HIGH);
    }

    uint32_t duty = static_cast<uint32_t>(fabsf(clamped) * 255.0f + 0.5f);
    if (duty > 255) {
        duty = 255;
    }
    ledcCompatWrite(pinEn, ch, duty);
}

// atur_kecepatan_motor - kirim target kecepatan kiri dan kanan (-1.0..+1.0) ke l298n
static void setMotorSpeeds(float leftNorm, float rightNorm) {
    driveMotorSide(PIN_MOTOR_L_ENA, CH_MOTOR_L, PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, leftNorm);
    driveMotorSide(PIN_MOTOR_R_ENB, CH_MOTOR_R, PIN_MOTOR_R_IN3, PIN_MOTOR_R_IN4, rightNorm);
}

// kunci_roda_segera - hentikan semua motor dan luruskan roda secara langsung
static void lockWheelsImmediate() {
    setMotorSpeeds(0.0f, 0.0f);
    setAllSteeringAngles(0.0f, 0.0f, 0.0f, 0.0f);
}

// kirim_perintah_uart - kirim baris perintah ascii ke esp32 #2 lewat serial2
static void sendUartCommand(const char *cmd) {
    if (cmd == nullptr) {
        return;
    }
    Serial2.println(cmd);
}

// proses_baris_uart - parse status kunci roda dan telemetri drone dari esp32 #2
static void processUartLine(const char *line) {
    if (line == nullptr || line[0] == '\0') {
        return;
    }

    // cek_status_kunci - tangani pesan STAT:LOCKED atau STAT:UNLOCKED
    if (strcmp(line, UART_STAT_LOCKED) == 0) {
        if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
            gState.wheelLocked = true;
            gState.activeMode = DRIVE_LANDING_LOCK;
            xSemaphoreGive(xMissionMutex);
        }
        return;
    }

    if (strcmp(line, UART_STAT_UNLOCKED) == 0) {
        if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
            gState.wheelLocked = false;
            xSemaphoreGive(xMissionMutex);
        }
        return;
    }

    // parse_telemetri - ekstrak 9 field dari baris TEL:<state>,<vbat>,<alt>,<time>,<minv>,<ir>,<ex>,<ey>,<hex>
    if (strncmp(line, UART_TEL_PREFIX, strlen(UART_TEL_PREFIX)) == 0) {
        int      stateInt     = 0;
        unsigned vbatMv       = 0;
        float    altCm        = 0.0f;
        unsigned long fltMs   = 0;
        unsigned minVbatMv    = 0;
        float    irSum        = 0.0f;
        float    irEx         = 0.0f;
        float    irEy         = 0.0f;
        unsigned healthHex    = 0;

        int parsed = sscanf(
            line + strlen(UART_TEL_PREFIX),
            "%d,%u,%f,%lu,%u,%f,%f,%f,%x",
            &stateInt,
            &vbatMv,
            &altCm,
            &fltMs,
            &minVbatMv,
            &irSum,
            &irEx,
            &irEy,
            &healthHex
        );

        if (parsed >= 5) {
            MissionState newState = (stateInt >= PRE_FLIGHT && stateInt <= EMERGENCY_LAND)
                                        ? static_cast<MissionState>(stateInt)
                                        : PRE_FLIGHT;

            if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
                gState.missionState = newState;
                gState.vbatMv       = static_cast<uint16_t>(vbatMv);
                gState.altCm        = altCm;
                gState.flightTimeMs = static_cast<uint32_t>(fltMs);
                gState.minVbatMv    = static_cast<uint16_t>(minVbatMv);
                if (parsed >= 9) {
                    gState.irSum       = irSum;
                    gState.irEx        = irEx;
                    gState.irEy        = irEy;
                    gState.healthFlags = static_cast<uint8_t>(healthHex & 0xFFU);
                }
                // kunci_otomatis - selama misi aktif di udara roda tetap terkunci, bebas lagi di PRE_FLIGHT/TOUCHDOWN
                if (newState != PRE_FLIGHT && newState != TOUCHDOWN) {
                    gState.wheelLocked = true;
                }
                xSemaphoreGive(xMissionMutex);
            }
        }
    }
}

// baca_uart2_nonblocking - kumpulkan karakter serial2 sampai ketemu newline lalu parse
static void pollUart2Incoming() {
    while (Serial2.available() > 0) {
        char c = static_cast<char>(Serial2.read());
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            gUartRxBuf[gUartRxLen] = '\0';
            processUartLine(gUartRxBuf);
            gUartRxLen = 0;
        } else if (gUartRxLen < (sizeof(gUartRxBuf) - 1)) {
            gUartRxBuf[gUartRxLen++] = c;
        } else {
            // reset_buffer - buang baris kepanjangan agar tidak overflow
            gUartRxLen = 0;
        }
    }
}

// blynk_v0 - baca sumbu X joystick untuk arah belok (-100..+100)
BLYNK_WRITE(V0) {
    float steer = normalizeJoystick(param.asInt());
    if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
        gState.steerNorm = steer;
        xSemaphoreGive(xMissionMutex);
    }
}

// blynk_v1 - baca sumbu Y joystick untuk kecepatan maju/mundur (-100..+100)
BLYNK_WRITE(V1) {
    float throttle = normalizeJoystick(param.asInt());
    if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
        gState.throttleNorm = throttle;
        xSemaphoreGive(xMissionMutex);
    }
}

// blynk_v2 - baca saklar mode Point-Turn (0 = Normal/Ackermann, 1 = Point-Turn)
BLYNK_WRITE(V2) {
    bool ptMode = (param.asInt() != 0);
    if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
        gState.pointTurnEnabled = ptMode;
        xSemaphoreGive(xMissionMutex);
    }
}

// blynk_v3 - baca slider sudut Pan Mastcam-Z (-90..+90 derajat)
BLYNK_WRITE(V3) {
    float pan = clampFloat(param.asFloat(), MASTCAM_PAN_MIN_DEG, MASTCAM_PAN_MAX_DEG);
    if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
        gState.panDeg = pan;
        xSemaphoreGive(xMissionMutex);
    }
}

// blynk_v4 - baca slider sudut Tilt Mastcam-Z (-30..+45 derajat)
BLYNK_WRITE(V4) {
    float tilt = clampFloat(param.asFloat(), MASTCAM_TILT_MIN_DEG, MASTCAM_TILT_MAX_DEG);
    if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
        gState.tiltDeg = tilt;
        xSemaphoreGive(xMissionMutex);
    }
}

// blynk_v5 - tombol LAUNCH cek rover diam dulu, kunci roda, lalu kirim CMD:LAUNCH ke esp32 #2
BLYNK_WRITE(V5) {
    if (param.asInt() != 1) {
        return;
    }

    // cek_rover_diam - tolak perintah LAUNCH jika joystick masih digerakkan operator
    bool isMoving = false;
    bool lockedOk = false;
    if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
        isMoving = (fabsf(gState.throttleNorm) >= JOY_DEADZONE) ||
                   (fabsf(gState.steerNorm) >= JOY_DEADZONE);
        if (!isMoving) {
            // kunci_roda - nolkan semua motor dan luruskan servo sebelum drone terbang
            gState.wheelLocked  = true;
            gState.activeMode   = DRIVE_LANDING_LOCK;
            gState.throttleNorm = 0.0f;
            gState.steerNorm    = 0.0f;
            lockedOk = true;
        }
        xSemaphoreGive(xMissionMutex);
    }

    if (isMoving) {
        Serial.println("[ROVER-1] LAUNCH ditolak -> hentikan rover dulu (lepas joystick)!");
        return;
    }

    if (!lockedOk) {
        Serial.println("[ROVER-1] LAUNCH ditolak -> gagal mengambil xMissionMutex!");
        return;
    }

    sendUartCommand(UART_CMD_LAUNCH);
    Serial.println("[ROVER-1] LAUNCH ditekan -> roda dikunci & CMD:LAUNCH dikirim");
}

// blynk_v6 - tombol ABORT kirim perintah darurat ke esp32 #2
BLYNK_WRITE(V6) {
    if (param.asInt() != 1) {
        return;
    }
    sendUartCommand(UART_CMD_ABORT);
    Serial.println("[ROVER-1] ABORT ditekan -> CMD:ABORT dikirim");
}

// task_drive_control - loop real-time 50 hz untuk kendali motor 6wd, 4ws, dan mastcam
static void Task_Drive_Control(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(DRIVE_LOOP_PERIOD_MS);

    for (;;) {
        RoverSharedState snap;
        bool gotState = false;

        // salin_state - ambil salinan data bersama secepat mungkin agar bebas deadlock
        if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            snap = gState;
            gotState = true;
            xSemaphoreGive(xMissionMutex);
        }

        if (gotState) {
            // update_mastcam - kamera pan/tilt tetap bisa digerakkan operator saat misi jalan
            setMastcamAngles(snap.panDeg, snap.tiltDeg);

            // cek_landing_lock - jika roda terkunci atau misi aktif di udara, paksa motor 0 dan sudut 0
            if (snap.wheelLocked || (snap.missionState != PRE_FLIGHT && snap.missionState != TOUCHDOWN)) {
                lockWheelsImmediate();
            } else if (snap.pointTurnEnabled) {
                // mode_point_turn - 4 sudut miring +-42 derajat dan motor kiri-kanan berlawanan
                setAllSteeringAngles(
                    +ROVER_POINT_TURN_DEG,
                    -ROVER_POINT_TURN_DEG,
                    -ROVER_POINT_TURN_DEG,
                    +ROVER_POINT_TURN_DEG
                );
                float turnCmd = (fabsf(snap.steerNorm) >= JOY_DEADZONE)
                                    ? snap.steerNorm
                                    : snap.throttleNorm;
                setMotorSpeeds(turnCmd, -turnCmd);
            } else if (fabsf(snap.steerNorm) < JOY_DEADZONE) {
                // mode_straight - semua roda lurus 0 derajat dan kecepatan kiri sama dengan kanan
                setAllSteeringAngles(0.0f, 0.0f, 0.0f, 0.0f);
                setMotorSpeeds(snap.throttleNorm, snap.throttleNorm);
            } else {
                // mode_ackermann - depan dan belakang berlawanan sudut + diferensial kecepatan luar
                float mag      = fabsf(snap.steerNorm);
                float thetaIn  = mag * ROVER_STEER_MAX_DEG;
                float thetaOut = thetaIn * ACKERMANN_OUTER_GAIN;
                float diff     = mag * ACKERMANN_DIFF_GAIN;

                float flDeg = 0.0f;
                float frDeg = 0.0f;
                float rlDeg = 0.0f;
                float rrDeg = 0.0f;
                float leftSpd  = snap.throttleNorm;
                float rightSpd = snap.throttleNorm;

                if (snap.steerNorm > 0.0f) {
                    // belok_kanan - roda kanan sisi dalam, roda kiri sisi luar sedikit lebih cepat
                    flDeg = +thetaOut;
                    frDeg = +thetaIn;
                    rlDeg = -thetaOut;
                    rrDeg = -thetaIn;
                    leftSpd  = clampFloat(snap.throttleNorm * (1.0f + diff), -1.0f, 1.0f);
                    rightSpd = clampFloat(snap.throttleNorm * (1.0f - diff), -1.0f, 1.0f);
                } else {
                    // belok_kiri - roda kiri sisi dalam, roda kanan sisi luar sedikit lebih cepat
                    flDeg = -thetaIn;
                    frDeg = -thetaOut;
                    rlDeg = +thetaIn;
                    rrDeg = +thetaOut;
                    leftSpd  = clampFloat(snap.throttleNorm * (1.0f - diff), -1.0f, 1.0f);
                    rightSpd = clampFloat(snap.throttleNorm * (1.0f + diff), -1.0f, 1.0f);
                }

                setAllSteeringAngles(flDeg, frDeg, rlDeg, rrDeg);
                setMotorSpeeds(leftSpd, rightSpd);
            }
        }

        // jeda_presisi - tunggu tepat 20 ms (50 hz) tanpa blocking delay
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

// task_rover_blynk - jalankan koneksi blynk, baca uart2, dan kirim telemetri 2 hz ke ui
static void Task_Rover_Blynk(void *pvParameters) {
    (void)pvParameters;
    uint32_t lastTelemMs = millis();

    for (;;) {
        // proses_blynk - jaga koneksi wifi dan tangani event virtual pin masuk
        Blynk.run();

        // baca_uart - terima paket STAT: dan TEL: dari esp32 #2 tanpa blocking
        pollUart2Incoming();

        // kirim_telemetri - perbarui tampilan V7..V11 di blynk tiap 500 ms (2 hz)
        uint32_t nowMs = millis();
        if ((nowMs - lastTelemMs) >= BLYNK_TELEM_PERIOD_MS) {
            lastTelemMs = nowMs;

            RoverSharedState snap;
            bool gotState = false;
            if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
                snap = gState;
                gotState = true;
                xSemaphoreGive(xMissionMutex);
            }

            if (gotState && Blynk.connected()) {
                float vbatVolt    = static_cast<float>(snap.vbatMv) / 1000.0f;
                float minVbatVolt = static_cast<float>(snap.minVbatMv) / 1000.0f;
                float flightSec   = static_cast<float>(snap.flightTimeMs) / 1000.0f;

                Blynk.virtualWrite(V7, missionStateToString(snap.missionState));
                Blynk.virtualWrite(V8, vbatVolt);
                Blynk.virtualWrite(V9, snap.altCm);
                Blynk.virtualWrite(V10, minVbatVolt);
                Blynk.virtualWrite(V11, flightSec);
            }
        }

        // beri_napas_cpu - jeda singkat 10 ms agar watchdog idle task tetap aman
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// inisialisasi_aktuator - setup pin arah l298n dan seluruh kanal pwm lewat helper portabel
static void initActuators() {
    pinMode(PIN_MOTOR_L_IN1, OUTPUT);
    pinMode(PIN_MOTOR_L_IN2, OUTPUT);
    pinMode(PIN_MOTOR_R_IN3, OUTPUT);
    pinMode(PIN_MOTOR_R_IN4, OUTPUT);

    ledcCompatSetup(PIN_MOTOR_L_ENA, CH_MOTOR_L, ROVER_MOTOR_PWM_FREQ_HZ, ROVER_MOTOR_PWM_RES_BITS);
    ledcCompatSetup(PIN_MOTOR_R_ENB, CH_MOTOR_R, ROVER_MOTOR_PWM_FREQ_HZ, ROVER_MOTOR_PWM_RES_BITS);

    ledcCompatSetup(PIN_SERVO_FL,   CH_SERVO_FL,   ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatSetup(PIN_SERVO_FR,   CH_SERVO_FR,   ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatSetup(PIN_SERVO_RL,   CH_SERVO_RL,   ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatSetup(PIN_SERVO_RR,   CH_SERVO_RR,   ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatSetup(PIN_SERVO_PAN,  CH_SERVO_PAN,  ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatSetup(PIN_SERVO_TILT, CH_SERVO_TILT, ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);

    // posisi_aman_awal - pastikan semua motor berhenti dan semua servo di posisi tengah
    lockWheelsImmediate();
    setMastcamAngles(0.0f, 0.0f);
}

// setup_sistem - inisialisasi serial, aktuator, mutex, blynk, dan jalankan dua task freertos
void setup() {
    Serial.begin(115200);
    Serial2.begin(UART_INTER_ESP_BAUD, SERIAL_8N1, PIN_UART2_RX, PIN_UART2_TX);

    initActuators();

    // buat_mutex - siapkan mutex pelindung state sebelum task mulai berjalan
    xMissionMutex = xSemaphoreCreateMutex();
    if (xMissionMutex == nullptr) {
        Serial.println("[ROVER-1] Gagal membuat xMissionMutex!");
        while (true) {
            delay(1000);
        }
    }

    // mulai_blynk - hubungkan esp32 #1 ke wifi dan server blynk iot
    Blynk.config(BLYNK_AUTH_TOKEN);
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);

    // buat_task_freertos - pisahkan task kendali 50 hz (prioritas tinggi) dan blynk (prioritas sedang)
    xTaskCreatePinnedToCore(
        Task_Drive_Control,
        "Task_Drive_Control",
        4096,
        nullptr,
        2,
        nullptr,
        1
    );

    xTaskCreatePinnedToCore(
        Task_Rover_Blynk,
        "Task_Rover_Blynk",
        8192,
        nullptr,
        1,
        nullptr,
        0
    );

    Serial.println("[ROVER-1] Sistem Drive 6WD/4WS + Blynk siap jalan.");
}

// loop_utama - dibiarkan kosong karena seluruh logika sudah dijalankan oleh task freertos
void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
