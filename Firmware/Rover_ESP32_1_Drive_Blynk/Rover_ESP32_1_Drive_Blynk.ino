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

// modul_internal - muat modul konfigurasi, kontrol motor/servo, dan jembatan uart2
#include "RoverDriveConfig.h"
#include "MotorSteeringControl.h"
#include "UartMissionBridge.h"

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
            applyDriveState(snap);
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
