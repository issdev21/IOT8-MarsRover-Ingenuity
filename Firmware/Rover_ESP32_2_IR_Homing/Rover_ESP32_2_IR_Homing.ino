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

// library_sistem - muat library bawaan ESP32 untuk Wi-Fi, ESP-NOW, NVS, dan FreeRTOS
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

// peta_pin_hardware - definisi pin ADC1 fotodioda IR, switch touchdown, dan UART2 ke ESP32 #1
static constexpr uint8_t PIN_IR_F        = 34; // kanal_depan - ADC1_CH6 fotodioda depan
static constexpr uint8_t PIN_IR_B        = 35; // kanal_belakang - ADC1_CH7 fotodioda belakang
static constexpr uint8_t PIN_IR_L        = 36; // kanal_kiri - ADC1_CH0 fotodioda kiri (VP)
static constexpr uint8_t PIN_IR_R        = 39; // kanal_kanan - ADC1_CH3 fotodioda kanan (VN)
static constexpr uint8_t PIN_TOUCHDOWN   = 25; // pin_switch - micro-switch KW11-3Z aktif LOW
static constexpr int     PIN_UART2_RX    = 23; // uart_rx - terima perintah dari ESP32 #1 TX (GPIO 23)
static constexpr int     PIN_UART2_TX    = 13; // uart_tx - kirim status/telemetri ke ESP32 #1 RX (GPIO 13)

// array_pin_ir - urutan kanal IR [0=F, 1=B, 2=L, 3=R] untuk loop sampling
static constexpr uint8_t IR_PINS[4] = { PIN_IR_F, PIN_IR_B, PIN_IR_L, PIN_IR_R };

// parameter_freertos_timing - periode loop guidance 50 Hz, debounce switch, dan interval telemetri
static constexpr uint32_t GUIDANCE_PERIOD_MS       = 20;    // siklus_50hz - 20 ms per iterasi
static constexpr float    GUIDANCE_DT_SEC          = 0.02f; // delta_waktu - 0.02 detik untuk turunan PD
static constexpr uint32_t SAMPLE_INTERVAL_US       = 250;   // interval_4khz - 1.000.000 / 4000 Hz = 250 us
static constexpr uint64_t TOUCHDOWN_DEBOUNCE_US    = 50000; // debounce_switch - 50 ms dalam mikrodetik
static constexpr uint32_t TELEMETRY_UART_PERIOD_MS = 150;   // kirim_telemetri - ~6.6 Hz ke ESP32 #1
static constexpr uint32_t DRONE_TEL_STALE_MS       = 1500;  // batas_telemetri - anggap drone offline jika > 1.5 s

// parameter_homing_pd - gain PD Face-to-Face (ki = 0), filter turunan, dan ambang deteksi IR
static constexpr float HOMING_KP_COARSE        = 4.5f;   // gain_p_coarse - respons proporsional saat homing kasar
static constexpr float HOMING_KD_COARSE        = 1.2f;   // gain_d_coarse - virtual braking saat homing kasar
static constexpr float HOMING_KP_FINE          = 3.5f;   // gain_p_fine - respons proporsional halus di atas dek
static constexpr float HOMING_KD_FINE          = 1.5f;   // gain_d_fine - virtual braking lebih kuat saat fine homing
static constexpr float DERIVATIVE_LPF_ALPHA    = 0.30f;  // filter_turunan - LPF untuk redam noise de/dt
static constexpr float IR_DETECT_THRESH        = 0.60f;  // ambang_deteksi - IR_sum ternormalisasi untuk mulai homing
static constexpr float IR_LOST_THRESH          = 0.25f;  // ambang_hilang - IR_sum dianggap hilang sinyal
static constexpr uint32_t COARSE_LOCK_HOLD_MS  = 400;    // tahan_coarse - durasi stabil sebelum turun ke FINE_HOMING
static constexpr uint32_t FINE_LOCK_HOLD_MS    = 600;    // tahan_fine - durasi stabil sebelum masuk SOFT_LANDING
static constexpr float FINE_ALT_TOLERANCE_CM   = 5.0f;   // toleransi_tinggi - batas atas ketinggian masuk FINE_HOMING

// alamat_mac_drone - pakai broadcast saat pairing/bench test, bisa diganti MAC spesifik drone
static uint8_t gDronePeerMac[6] = {
    ESPNOW_BROADCAST_MAC[0], ESPNOW_BROADCAST_MAC[1], ESPNOW_BROADCAST_MAC[2],
    ESPNOW_BROADCAST_MAC[3], ESPNOW_BROADCAST_MAC[4], ESPNOW_BROADCAST_MAC[5]
};

// objek_freertos - semaphore ISR touchdown, queue perintah drone, dan mutex data bersama
static SemaphoreHandle_t xTouchdownSem = nullptr;
static QueueHandle_t     xDroneCmdQueue = nullptr;
static portMUX_TYPE      gSharedMux = portMUX_INITIALIZER_UNLOCKED;

// variabel_isr_touchdown - simpan waktu trigger terakhir untuk debounce 50 ms di IRAM
static volatile uint64_t gLastTouchdownUs = 0;

// data_kalibrasi_nvs - objek Preferences dan faktor normalisasi 4 kanal IR
static Preferences gPrefs;
static float gIrCal[4] = { 1.0f, 1.0f, 1.0f, 1.0f };

// status_telemetri_drone - salinan paket terbaru dari drone ESP32-C3
static DroneToRoverPacket gLastDroneTel = {};
static uint32_t gLastDroneTelMs = 0;
static bool gHasDroneTel = false;

// permintaan_perintah_uart - bendera perintah dari ESP32 #1 atau Serial monitor
static volatile bool gReqLaunch      = false;
static volatile bool gReqAbort       = false;
static volatile bool gReqCalibrate   = false;
static volatile bool gForceTouchdown = false;
static volatile bool gForceUnlockUart = false;

// status_misi_bersama - data terkini hasil pengolahan Task_IR_Guidance untuk dikirim via UART
struct GuidanceSnapshot {
    MissionState state;
    float irSum;
    float ex;
    float ey;
    float ambientAvg;
    bool wheelLocked;
    bool isCalibrating;
};

static GuidanceSnapshot gGuidanceSnap = {
    PRE_FLIGHT, 0.0f, 0.0f, 0.0f, 0.0f, false, false
};

// isr_touchdown - tangani interrupt jatuh (FALLING) dari micro-switch GPIO 25 dengan debounce 50 ms
void IRAM_ATTR onTouchdownISR() {
    uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());
    if ((nowUs - gLastTouchdownUs) >= TOUCHDOWN_DEBOUNCE_US) {
        gLastTouchdownUs = nowUs;
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        if (xTouchdownSem != nullptr) {
            xSemaphoreGiveFromISR(xTouchdownSem, &xHigherPriorityTaskWoken);
        }
        if (xHigherPriorityTaskWoken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

// callback_espnow - terima paket telemetri dari drone, kompatibel Core v2 dan v3
void onEspNowRecv(ESPNOW_RECV_CB_PARAMS) {
    const uint8_t *srcMac = ESPNOW_RECV_SRC_MAC;
    (void)srcMac;

    if (len != static_cast<int>(sizeof(DroneToRoverPacket))) {
        return;
    }

    DroneToRoverPacket rx;
    memcpy(&rx, incomingData, sizeof(rx));

    // validasi_paket - pastikan magic header 0x5AA5 dan checksum XOR cocok
    if (!validateDronePacket(rx)) {
        return;
    }

    // simpan_telemetri - salin data terbaru ke variabel global secara atomik
    portENTER_CRITICAL_ISR(&gSharedMux);
    gLastDroneTel = rx;
    gLastDroneTelMs = millis();
    gHasDroneTel = true;
    portEXIT_CRITICAL_ISR(&gSharedMux);
}

// muat_kalibrasi_nvs - baca nilai kalibrasi 4 kanal IR dari NVS saat boot (fallback 1.0f)
static void loadCalibrationFromNvs() {
    gPrefs.begin(IR_CAL_NVS_NAMESPACE, true);
    float fVal = gPrefs.getFloat(IR_CAL_KEY_F, 1.0f);
    float bVal = gPrefs.getFloat(IR_CAL_KEY_B, 1.0f);
    float lVal = gPrefs.getFloat(IR_CAL_KEY_L, 1.0f);
    float rVal = gPrefs.getFloat(IR_CAL_KEY_R, 1.0f);
    gPrefs.end();

    gIrCal[0] = (fVal > 0.01f) ? fVal : 1.0f;
    gIrCal[1] = (bVal > 0.01f) ? bVal : 1.0f;
    gIrCal[2] = (lVal > 0.01f) ? lVal : 1.0f;
    gIrCal[3] = (rVal > 0.01f) ? rVal : 1.0f;

    Serial.printf("[IR] Kalibrasi NVS dimuat: F=%.2f B=%.2f L=%.2f R=%.2f\n",
                  gIrCal[0], gIrCal[1], gIrCal[2], gIrCal[3]);
}

// simpan_kalibrasi_nvs - simpan hasil kalibrasi center 10 detik ke NVS Preferences
static void saveCalibrationToNvs(const float cal[4]) {
    gPrefs.begin(IR_CAL_NVS_NAMESPACE, false);
    gPrefs.putFloat(IR_CAL_KEY_F, cal[0]);
    gPrefs.putFloat(IR_CAL_KEY_B, cal[1]);
    gPrefs.putFloat(IR_CAL_KEY_L, cal[2]);
    gPrefs.putFloat(IR_CAL_KEY_R, cal[3]);
    gPrefs.end();

    for (int i = 0; i < 4; ++i) {
        gIrCal[i] = cal[i];
    }

    Serial.printf("[IR] Kalibrasi disimpan ke NVS: F=%.2f B=%.2f L=%.2f R=%.2f\n",
                  gIrCal[0], gIrCal[1], gIrCal[2], gIrCal[3]);
}

// sampling_goertzel_1khz - ambil 40 sampel di 4 kHz (10 ms) lalu hitung magnitude 1 kHz tiap kanal
static void sampleIrGoertzel1kHz(float outMag[4], float &outAmbientAvg) {
    // inisialisasi_goertzel - karena k = 10 dan N = 40, omega = pi/2 sehingga coeff = 2*cos(pi/2) = 0.0f
    float s1[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    float s2[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    uint32_t adcSumAll = 0;

    uint32_t nextSampleUs = micros();

    for (uint16_t n = 0; n < IR_GOERTZEL_N; ++n) {
        // tunggu_interval_250us - jaga timing tepat 4000 Hz per sampel
        while (static_cast<int32_t>(micros() - nextSampleUs) < 0) {
            // tunggu_singkat - busy-wait presisi mikrodetik
        }
        nextSampleUs += SAMPLE_INTERVAL_US;

        for (int c = 0; c < 4; ++c) {
            uint16_t raw = static_cast<uint16_t>(analogRead(IR_PINS[c]));
            adcSumAll += raw;

            // iterasi_goertzel - s0 = x[n] + 0.0f * s1 - s2 = x[n] - s2
            float s0 = static_cast<float>(raw) - s2[c];
            s2[c] = s1[c];
            s1[c] = s0;
        }
    }

    // hitung_magnitude - skala dibagi (N/2) agar angka mudah dibaca dan bersih dari DC/harmonik 50 Hz
    const float scaleInv = 2.0f / static_cast<float>(IR_GOERTZEL_N);
    for (int c = 0; c < 4; ++c) {
        outMag[c] = sqrtf(s1[c] * s1[c] + s2[c] * s2[c]) * scaleInv;
    }

    // hitung_ambient - rata-rata ADC mentah 4 kanal untuk cek batas saturasi ruangan (< 1800)
    outAmbientAvg = static_cast<float>(adcSumAll) / static_cast<float>(IR_GOERTZEL_N * 4);
}

// batasi_nilai - clamp nilai float di antara batas minimum dan maksimum
static inline float clampFloat(float val, float minVal, float maxVal) {
    if (val < minVal) return minVal;
    if (val > maxVal) return maxVal;
    return val;
}

// slew_rate_limit - batasi perubahan sudut per siklus agar drone tidak mengayun (<= 6 deg/s)
static inline float applySlewRate(float currentVal, float targetVal, float maxDelta) {
    float diff = targetVal - currentVal;
    if (diff > maxDelta) {
        return currentVal + maxDelta;
    }
    if (diff < -maxDelta) {
        return currentVal - maxDelta;
    }
    return targetVal;
}

// kirim_status_uart - kirim STAT:LOCKED atau STAT:UNLOCKED ke ESP32 #1
static void sendWheelLockStatus(bool locked) {
    Serial2.println(locked ? UART_STAT_LOCKED : UART_STAT_UNLOCKED);
    Serial.printf("[UART2 TX] %s\n", locked ? UART_STAT_LOCKED : UART_STAT_UNLOCKED);
}

// proses_baris_uart - parsing perintah teks dari ESP32 #1 (CMD:LAUNCH, CMD:ABORT, CMD:CAL_IR)
static void handleIncomingCommandLine(const char *line) {
    if (line == nullptr || line[0] == '\0') {
        return;
    }

    if (strcmp(line, UART_CMD_LAUNCH) == 0) {
        Serial.println("[CMD] Terima CMD:LAUNCH dari ESP32 #1");
        gReqLaunch = true;
    } else if (strcmp(line, UART_CMD_ABORT) == 0) {
        Serial.println("[CMD] Terima CMD:ABORT dari ESP32 #1");
        gReqAbort = true;
    } else if (strcmp(line, UART_CMD_CAL_IR) == 0 || strcmp(line, "CAL") == 0) {
        Serial.println("[CMD] Terima perintah kalibrasi IR 10 detik");
        gReqCalibrate = true;
    }
}

// task_ir_guidance - loop 50 Hz untuk sampling 4 kHz, Goertzel 1 kHz, state machine, dan PD homing
static void Task_IR_Guidance(void *pvParameters) {
    (void)pvParameters;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriodTicks = pdMS_TO_TICKS(GUIDANCE_PERIOD_MS);

    // state_internal_guidance - variabel state machine, timer transisi, dan memori PD
    MissionState state = PRE_FLIGHT;
    uint32_t stateEnterMs = millis();
    uint32_t takeoffAltHoldStartMs = 0;
    uint32_t coarseStableStartMs = 0;
    uint32_t fineStableStartMs = 0;
    uint32_t irLostStartMs = 0;

    float prevExEff = 0.0f;
    float prevEyEff = 0.0f;
    float dexFilt = 0.0f;
    float deyFilt = 0.0f;
    float pitchCmdOut = 0.0f;
    float rollCmdOut = 0.0f;
    uint16_t txSeq = 0;

    // variabel_kalibrasi - akumulator rata-rata Goertzel selama 10 detik
    bool calibrating = false;
    uint32_t calStartMs = 0;
    uint32_t calSamples = 0;
    double calAccum[4] = { 0.0, 0.0, 0.0, 0.0 };

    const float maxSlewStep = MAX_SLEW_RATE_DEG_S * GUIDANCE_DT_SEC; // batas_slew - 0.12 derajat per siklus 20 ms

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriodTicks);
        uint32_t nowMs = millis();

        // akuisisi_ir - baca 4 kanal ADC1 pada 4 kHz (40 sampel) dan hitung Goertzel 1 kHz
        float irRaw[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        float ambientAvg = 0.0f;
        sampleIrGoertzel1kHz(irRaw, ambientAvg);

        // salin_telemetri_drone - ambil snapshot telemetri drone secara aman
        DroneToRoverPacket droneTel;
        uint32_t droneTelAgeMs = UINT32_MAX;
        bool hasTel = false;

        portENTER_CRITICAL(&gSharedMux);
        droneTel = gLastDroneTel;
        hasTel = gHasDroneTel;
        if (hasTel) {
            droneTelAgeMs = nowMs - gLastDroneTelMs;
        }
        portEXIT_CRITICAL(&gSharedMux);

        bool droneOnline = hasTel && (droneTelAgeMs <= DRONE_TEL_STALE_MS);

        // cek_kalibrasi_10s - jalankan kalibrasi center 10 detik jika diminta saat PRE_FLIGHT
        if (gReqCalibrate) {
            gReqCalibrate = false;
            if (state == PRE_FLIGHT && !calibrating) {
                calibrating = true;
                calStartMs = nowMs;
                calSamples = 0;
                for (int i = 0; i < 4; ++i) {
                    calAccum[i] = 0.0;
                }
                Serial.println("[IR] Mulai kalibrasi center 10 detik... posisikan drone ~40 cm di tengah pad");
            }
        }

        if (calibrating) {
            for (int i = 0; i < 4; ++i) {
                calAccum[i] += static_cast<double>(irRaw[i]);
            }
            calSamples++;

            if ((nowMs - calStartMs) >= IR_CAL_DURATION_MS) {
                float newCal[4];
                for (int i = 0; i < 4; ++i) {
                    float avg = (calSamples > 0) ? static_cast<float>(calAccum[i] / calSamples) : 1.0f;
                    newCal[i] = (avg > 1.0f) ? avg : 1.0f;
                }
                saveCalibrationToNvs(newCal);
                calibrating = false;
            }
        }

        // normalisasi_ir - bagi magnitude Goertzel dengan faktor kalibrasi NVS
        float irNorm[4];
        float irSum = 0.0f;
        for (int i = 0; i < 4; ++i) {
            irNorm[i] = irRaw[i] / gIrCal[i];
            irSum += irNorm[i];
        }

        // hitung_error_posisi - hitung e_x (F-B)/sum dan e_y (L-R)/sum dengan proteksi bagi nol
        float ex = 0.0f;
        float ey = 0.0f;
        if (irSum > 0.05f) {
            ex = (irNorm[0] - irNorm[1]) / irSum;
            ey = (irNorm[2] - irNorm[3]) / irSum;
        }

        // cek_touchdown_paksa - prioritas tertinggi jika micro-switch GPIO 25 tertekan
        if (gForceTouchdown) {
            gForceTouchdown = false;
            if (state != PRE_FLIGHT && state != TOUCHDOWN) {
                state = TOUCHDOWN;
                stateEnterMs = nowMs;
                Serial.println("[MISI] TOUCHDOWN terdeteksi oleh Hardware Switch GPIO 25!");
            }
        }

        // cek_abort_operator - segera pindah ke EMERGENCY_LAND jika operator tekan ABORT
        if (gReqAbort) {
            gReqAbort = false;
            if (state != PRE_FLIGHT && state != TOUCHDOWN) {
                state = EMERGENCY_LAND;
                stateEnterMs = nowMs;
                Serial.println("[MISI] ABORT diterima -> EMERGENCY_LAND!");
            }
        }

        // sinkron_darurat_drone - ikuti status EMERGENCY_LAND atau TOUCHDOWN dari drone agar tidak desync
        if (droneOnline && state != PRE_FLIGHT && state != TOUCHDOWN) {
            if (droneTel.state == TOUCHDOWN) {
                state = TOUCHDOWN;
                stateEnterMs = nowMs;
                Serial.println("[MISI] Sinkron TOUCHDOWN dari telemetri drone");
            } else if (droneTel.state == EMERGENCY_LAND && state != EMERGENCY_LAND) {
                state = EMERGENCY_LAND;
                stateEnterMs = nowMs;
                Serial.println("[MISI] Sinkron EMERGENCY_LAND dari telemetri drone (watchdog/timeout)");
            }
        }

        // state_machine_rover - atur transisi misi dan target pitch/roll
        uint8_t cmdFlags = CMD_FLAG_NONE;
        float pitchTarget = 0.0f;
        float rollTarget = 0.0f;

        if (calibrating) {
            cmdFlags |= (CMD_FLAG_CAL_MODE | CMD_FLAG_IR_ON);
        }

        switch (state) {
            case PRE_FLIGHT: {
                pitchCmdOut = 0.0f;
                rollCmdOut = 0.0f;
                dexFilt = 0.0f;
                deyFilt = 0.0f;
                prevExEff = 0.0f;
                prevEyEff = 0.0f;

                if (gReqLaunch) {
                    gReqLaunch = false;
                    bool ambientOk = (ambientAvg < static_cast<float>(IR_AMBIENT_MAX_ADC));
                    bool batOk = droneOnline && (droneTel.vbat_mv >= MIN_LAUNCH_VBAT_MV);
                    bool sensorOk = droneOnline &&
                                    ((droneTel.health_flags & HEALTH_FLAG_IMU_OK) != 0) &&
                                    ((droneTel.health_flags & HEALTH_FLAG_TOF_OK) != 0);

                    if (!calibrating && ambientOk && batOk && sensorOk) {
                        state = TAKEOFF;
                        stateEnterMs = nowMs;
                        takeoffAltHoldStartMs = 0;
                        cmdFlags |= (CMD_FLAG_LAUNCH | CMD_FLAG_IR_ON);
                        Serial.println("[MISI] Pre-flight OK -> TAKEOFF dimulai!");
                    } else {
                        gForceUnlockUart = true;
                        Serial.printf("[MISI] LAUNCH ditolak! ambient=%.0f (<%u), online=%d, vbat=%u, health=0x%02X\n",
                                      ambientAvg, IR_AMBIENT_MAX_ADC, droneOnline ? 1 : 0,
                                      droneTel.vbat_mv, droneTel.health_flags);
                    }
                }
                break;
            }

            case TAKEOFF: {
                cmdFlags |= (CMD_FLAG_LAUNCH | CMD_FLAG_IR_ON);
                pitchTarget = 0.0f;
                rollTarget = 0.0f;

                // transisi_transit - ikuti laporan TRANSIT dari drone atau saat 75+-5 cm stabil 500 ms
                bool droneInTransit = droneOnline && (droneTel.state == TRANSIT);
                bool altInBand = droneOnline && (fabsf(droneTel.alt_cm - TARGET_TAKEOFF_ALT_CM) < 5.0f);
                bool altStable = false;
                if (altInBand) {
                    if (takeoffAltHoldStartMs == 0) {
                        takeoffAltHoldStartMs = nowMs;
                    } else if ((nowMs - takeoffAltHoldStartMs) >= 500) {
                        altStable = true;
                    }
                } else {
                    takeoffAltHoldStartMs = 0;
                }

                if (droneInTransit || altStable) {
                    state = TRANSIT;
                    stateEnterMs = nowMs;
                    takeoffAltHoldStartMs = 0;
                    Serial.println("[MISI] Ketinggian tercapai -> TRANSIT menuju rover");
                } else if ((nowMs - stateEnterMs) > TAKEOFF_TIMEOUT_MS) {
                    state = EMERGENCY_LAND;
                    stateEnterMs = nowMs;
                    takeoffAltHoldStartMs = 0;
                    Serial.println("[MISI] Timeout TAKEOFF -> EMERGENCY_LAND");
                }
                break;
            }

            case TRANSIT: {
                cmdFlags |= CMD_FLAG_IR_ON;
                pitchTarget = 0.0f;
                rollTarget = 0.0f;

                // deteksi_ir_transit - masuk COARSE_HOMING begitu sinyal beacon 1 kHz tertangkap
                if (irSum > IR_DETECT_THRESH) {
                    state = COARSE_HOMING;
                    stateEnterMs = nowMs;
                    coarseStableStartMs = 0;
                    irLostStartMs = 0;
                    Serial.printf("[MISI] Sinyal IR terdeteksi (sum=%.2f) -> COARSE_HOMING\n", irSum);
                } else if ((nowMs - stateEnterMs) > TRANSIT_TIMEOUT_MS) {
                    state = EMERGENCY_LAND;
                    stateEnterMs = nowMs;
                    Serial.println("[MISI] Timeout TRANSIT tanpa IR -> EMERGENCY_LAND");
                }
                break;
            }

            case COARSE_HOMING:
            case FINE_HOMING: {
                cmdFlags |= CMD_FLAG_IR_ON;

                // cek_kehilangan_ir - tahan posisi 0 deg selama 500 ms, abort jika hilang > 1500 ms
                if (irSum < IR_LOST_THRESH) {
                    if (irLostStartMs == 0) {
                        irLostStartMs = nowMs;
                    }
                    uint32_t lostDurMs = nowMs - irLostStartMs;
                    pitchTarget = 0.0f;
                    rollTarget = 0.0f;
                    coarseStableStartMs = 0;
                    fineStableStartMs = 0;

                    if (lostDurMs >= IR_LOST_ABORT_MS) {
                        state = EMERGENCY_LAND;
                        stateEnterMs = nowMs;
                        Serial.println("[MISI] Sinyal IR hilang > 1.5 s -> EMERGENCY_LAND");
                    } else if (lostDurMs >= IR_LOST_HOVER_MS) {
                        // tahan_hover - tetap 0 derajat sambil menunggu sinyal kembali
                        pitchTarget = 0.0f;
                        rollTarget = 0.0f;
                    }
                    break;
                } else {
                    irLostStartMs = 0;
                }

                // terapkan_deadband - abaikan error kecil di bawah +-0.08 agar tidak jitter
                float exEff = (fabsf(ex) < HOMING_DEADBAND) ? 0.0f : ex;
                float eyEff = (fabsf(ey) < HOMING_DEADBAND) ? 0.0f : ey;

                // hitung_turunan_lpf - turunan terfilter untuk Face-to-Face PD Virtual Braking (ki = 0)
                float dexRaw = (exEff - prevExEff) / GUIDANCE_DT_SEC;
                float deyRaw = (eyEff - prevEyEff) / GUIDANCE_DT_SEC;
                dexFilt = DERIVATIVE_LPF_ALPHA * dexRaw + (1.0f - DERIVATIVE_LPF_ALPHA) * dexFilt;
                deyFilt = DERIVATIVE_LPF_ALPHA * deyRaw + (1.0f - DERIVATIVE_LPF_ALPHA) * deyFilt;
                prevExEff = exEff;
                prevEyEff = eyEff;

                // hitung_output_pd - rumus tanda Face-to-Face: pitch = +kp*ex + kd*dex, roll = +kp*ey + kd*dey
                float kp = (state == COARSE_HOMING) ? HOMING_KP_COARSE : HOMING_KP_FINE;
                float kd = (state == COARSE_HOMING) ? HOMING_KD_COARSE : HOMING_KD_FINE;
                float maxTilt = (state == COARSE_HOMING) ? COARSE_MAX_TILT_DEG : FINE_MAX_TILT_DEG;

                pitchTarget = clampFloat((+kp * exEff) + (kd * dexFilt), -maxTilt, maxTilt);
                rollTarget  = clampFloat((+kp * eyEff) + (kd * deyFilt), -maxTilt, maxTilt);

                // cek_transisi_homing - pindah dari COARSE ke FINE lalu tunggu drone turun ke ~38 cm sebelum SOFT_LANDING
                if (state == COARSE_HOMING) {
                    bool errOk = (fabsf(ex) < COARSE_LOCK_ERR) && (fabsf(ey) < COARSE_LOCK_ERR);
                    if (errOk) {
                        if (coarseStableStartMs == 0) {
                            coarseStableStartMs = nowMs;
                        } else if ((nowMs - coarseStableStartMs) >= COARSE_LOCK_HOLD_MS) {
                            state = FINE_HOMING;
                            stateEnterMs = nowMs;
                            fineStableStartMs = 0;
                            Serial.println("[MISI] Center coarse terkunci -> FINE_HOMING (turun ke 38 cm)");
                        }
                    } else {
                        coarseStableStartMs = 0;
                    }
                } else {
                    bool errFineOk = (fabsf(ex) < FINE_LOCK_ERR) && (fabsf(ey) < FINE_LOCK_ERR);
                    bool altFineOk = !droneOnline || (droneTel.alt_cm <= (FINE_DECK_ALT_CM + FINE_ALT_TOLERANCE_CM));
                    if (errFineOk && altFineOk) {
                        if (fineStableStartMs == 0) {
                            fineStableStartMs = nowMs;
                        } else if ((nowMs - fineStableStartMs) >= FINE_LOCK_HOLD_MS) {
                            state = SOFT_LANDING;
                            stateEnterMs = nowMs;
                            Serial.println("[MISI] Center fine terkunci di 38 cm -> SOFT_LANDING");
                        }
                    } else {
                        fineStableStartMs = 0;
                    }
                }
                break;
            }

            case SOFT_LANDING: {
                cmdFlags |= CMD_FLAG_IR_ON;

                // koreksi_soft_landing - bantu centering halus di atas 15 cm, bekukan 0 deg di zona ground effect
                bool aboveGroundEffect = droneOnline && (droneTel.alt_cm >= GROUND_EFFECT_ALT_CM);
                if (aboveGroundEffect && irSum >= IR_LOST_THRESH) {
                    float exEff = (fabsf(ex) < HOMING_DEADBAND) ? 0.0f : ex;
                    float eyEff = (fabsf(ey) < HOMING_DEADBAND) ? 0.0f : ey;
                    pitchTarget = clampFloat(+0.5f * HOMING_KP_FINE * exEff, -FINE_MAX_TILT_DEG, FINE_MAX_TILT_DEG);
                    rollTarget  = clampFloat(+0.5f * HOMING_KP_FINE * eyEff, -FINE_MAX_TILT_DEG, FINE_MAX_TILT_DEG);
                } else {
                    pitchTarget = 0.0f;
                    rollTarget = 0.0f;
                }

                // cek_selesai_mendarat - cek laporan drone atau timeout 7 detik
                bool droneTouchdown = droneOnline && (droneTel.state == TOUCHDOWN);
                if (droneTouchdown || ((nowMs - stateEnterMs) > SOFT_LAND_TIMEOUT_MS)) {
                    state = TOUCHDOWN;
                    stateEnterMs = nowMs;
                    Serial.println("[MISI] SOFT_LANDING selesai -> TOUCHDOWN");
                }
                break;
            }

            case EMERGENCY_LAND: {
                cmdFlags |= CMD_FLAG_ABORT;
                pitchTarget = 0.0f;
                rollTarget = 0.0f;

                bool droneTouchdown = droneOnline && (droneTel.state == TOUCHDOWN);
                if (droneTouchdown || ((nowMs - stateEnterMs) > SOFT_LAND_TIMEOUT_MS)) {
                    state = TOUCHDOWN;
                    stateEnterMs = nowMs;
                    Serial.println("[MISI] EMERGENCY_LAND selesai -> TOUCHDOWN");
                }
                break;
            }

            case TOUCHDOWN: {
                cmdFlags |= CMD_FLAG_DISARM;
                pitchTarget = 0.0f;
                rollTarget = 0.0f;

                // reset_siap_terbang - jika ada perintah LAUNCH baru setelah mendarat, reset ke PRE_FLIGHT dulu
                if (gReqLaunch) {
                    gReqLaunch = false;
                    gForceUnlockUart = true;
                    state = PRE_FLIGHT;
                    stateEnterMs = nowMs;
                    Serial.println("[MISI] Reset dari TOUCHDOWN ke PRE_FLIGHT (tekan LAUNCH lagi untuk terbang)");
                }
                break;
            }
        }

        // terapkan_slew_rate - haluskan perubahan pitch/roll maksimal 6 deg/s
        pitchCmdOut = applySlewRate(pitchCmdOut, pitchTarget, maxSlewStep);
        rollCmdOut  = applySlewRate(rollCmdOut, rollTarget, maxSlewStep);

        // perbarui_snapshot - simpan data terbaru agar Task_Drone_Comms bisa lapor ke ESP32 #1
        bool locked = (state != PRE_FLIGHT && state != TOUCHDOWN);
        portENTER_CRITICAL(&gSharedMux);
        gGuidanceSnap.state = state;
        gGuidanceSnap.irSum = irSum;
        gGuidanceSnap.ex = ex;
        gGuidanceSnap.ey = ey;
        gGuidanceSnap.ambientAvg = ambientAvg;
        gGuidanceSnap.wheelLocked = locked;
        gGuidanceSnap.isCalibrating = calibrating;
        portEXIT_CRITICAL(&gSharedMux);

        // susun_paket_espnow - kemas setpoint ke struct RoverToDronePacket dan kirim ke Queue
        RoverToDronePacket txPkt = {};
        txPkt.seq = ++txSeq;
        txPkt.state = static_cast<uint8_t>(state);
        txPkt.cmd_flags = cmdFlags;
        txPkt.pitch_cmd_deg = pitchCmdOut;
        txPkt.roll_cmd_deg = rollCmdOut;

        if (xDroneCmdQueue != nullptr) {
            if (xQueueSend(xDroneCmdQueue, &txPkt, 0) != pdTRUE) {
                // timpa_antrean_penuh - buang paket terlama agar drone selalu dapat perintah paling segar
                RoverToDronePacket dummy;
                xQueueReceive(xDroneCmdQueue, &dummy, 0);
                xQueueSend(xDroneCmdQueue, &txPkt, 0);
            }
        }
    }
}

// task_drone_comms - kelola semaphore touchdown, kirim ESP-NOW, dan jembatan UART2 ke ESP32 #1
static void Task_Drone_Comms(void *pvParameters) {
    (void)pvParameters;

    char uartBuf[96];
    size_t uartIdx = 0;
    char usbBuf[64];
    size_t usbIdx = 0;

    uint32_t lastTelTxMs = 0;
    bool lastSentLock = false;
    uint16_t emergencySeq = 50000;

    // kirim_status_awal - beritahu ESP32 #1 bahwa rover bebas dikendarai saat boot
    sendWheelLockStatus(false);

    for (;;) {
        // cek_semaphore_touchdown - tangani interrupt micro-switch GPIO 25 hanya saat misi sedang di udara
        if (xTouchdownSem != nullptr && xSemaphoreTake(xTouchdownSem, 0) == pdTRUE) {
            MissionState curMissionState;
            portENTER_CRITICAL(&gSharedMux);
            curMissionState = gGuidanceSnap.state;
            portEXIT_CRITICAL(&gSharedMux);

            if (curMissionState != PRE_FLIGHT && curMissionState != TOUCHDOWN) {
                gForceTouchdown = true;

                // kirim_disarm_kilat - langsung kirim paket TOUCHDOWN + DISARM ke drone tanpa tunggu siklus
                RoverToDronePacket disarmPkt = {};
                disarmPkt.seq = ++emergencySeq;
                disarmPkt.state = static_cast<uint8_t>(TOUCHDOWN);
                disarmPkt.cmd_flags = CMD_FLAG_DISARM;
                disarmPkt.pitch_cmd_deg = 0.0f;
                disarmPkt.roll_cmd_deg = 0.0f;
                finalizeRoverPacket(disarmPkt);
                esp_now_send(gDronePeerMac, reinterpret_cast<const uint8_t *>(&disarmPkt), sizeof(disarmPkt));
            }
        }

        // kirim_paket_dari_queue - ambil setpoint dari Task_IR_Guidance dan kirim via ESP-NOW
        RoverToDronePacket txPkt;
        if (xDroneCmdQueue != nullptr && xQueueReceive(xDroneCmdQueue, &txPkt, pdMS_TO_TICKS(5)) == pdTRUE) {
            finalizeRoverPacket(txPkt);
            esp_now_send(gDronePeerMac, reinterpret_cast<const uint8_t *>(&txPkt), sizeof(txPkt));
        }

        // baca_uart2_esp1 - terima baris perintah CMD:LAUNCH / CMD:ABORT / CMD:CAL_IR dari ESP32 #1
        while (Serial2.available() > 0) {
            char ch = static_cast<char>(Serial2.read());
            if (ch == '\r') {
                continue;
            }
            if (ch == '\n') {
                uartBuf[uartIdx] = '\0';
                handleIncomingCommandLine(uartBuf);
                uartIdx = 0;
            } else if (uartIdx < (sizeof(uartBuf) - 1)) {
                uartBuf[uartIdx++] = ch;
            }
        }

        // baca_usb_serial - dukung perintah debug cepat dari Serial Monitor (CAL, LAUNCH, ABORT)
        while (Serial.available() > 0) {
            char ch = static_cast<char>(Serial.read());
            if (ch == '\r') {
                continue;
            }
            if (ch == '\n') {
                usbBuf[usbIdx] = '\0';
                handleIncomingCommandLine(usbBuf);
                usbIdx = 0;
            } else if (usbIdx < (sizeof(usbBuf) - 1)) {
                usbBuf[usbIdx++] = ch;
            }
        }

        // sinkron_status_roda - kirim STAT:LOCKED / STAT:UNLOCKED ke ESP32 #1 setiap kali berubah
        GuidanceSnapshot snap;
        DroneToRoverPacket droneTel;
        portENTER_CRITICAL(&gSharedMux);
        snap = gGuidanceSnap;
        droneTel = gLastDroneTel;
        portEXIT_CRITICAL(&gSharedMux);

        if (snap.wheelLocked != lastSentLock) {
            lastSentLock = snap.wheelLocked;
            sendWheelLockStatus(lastSentLock);
        } else if (gForceUnlockUart) {
            gForceUnlockUart = false;
            lastSentLock = false;
            sendWheelLockStatus(false);
        }

        // kirim_telemetri_uart - kirim baris TEL:... ~6.6 Hz ke ESP32 #1 untuk diteruskan ke Blynk
        uint32_t nowMs = millis();
        if ((nowMs - lastTelTxMs) >= TELEMETRY_UART_PERIOD_MS) {
            lastTelTxMs = nowMs;
            char telLine[128];
            snprintf(
                telLine,
                sizeof(telLine),
                "%s%u,%u,%.1f,%lu,%u,%.2f,%.3f,%.3f,%02X",
                UART_TEL_PREFIX,
                static_cast<unsigned int>(snap.state),
                static_cast<unsigned int>(droneTel.vbat_mv),
                droneTel.alt_cm,
                static_cast<unsigned long>(droneTel.flight_time_ms),
                static_cast<unsigned int>(droneTel.min_vbat_mv),
                snap.irSum,
                snap.ex,
                snap.ey,
                static_cast<unsigned int>(droneTel.health_flags)
            );
            Serial2.println(telLine);
        }
    }
}

// inisialisasi_espnow - atur Wi-Fi STA pada Channel 1 dan daftarkan peer drone
static bool initEspNowChannel1() {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    // paksa_kanal_1 - samakan kanal radio ESP-NOW dengan Drone ESP32-C3
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ESPNOW] Gagal inisialisasi ESP-NOW!");
        return false;
    }

    esp_now_register_recv_cb(onEspNowRecv);

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, gDronePeerMac, 6);
    peerInfo.channel = ESPNOW_WIFI_CHANNEL;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        Serial.println("[ESPNOW] Gagal menambahkan peer drone!");
        return false;
    }

    Serial.printf("[ESPNOW] Siap di Channel %u, MAC Rover #2: %s\n",
                  ESPNOW_WIFI_CHANNEL, WiFi.macAddress().c_str());
    return true;
}

// setup_sistem - inisialisasi Serial, ADC1, ISR GPIO 25, NVS, ESP-NOW, dan task FreeRTOS
void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println("\n=== Rover ESP32 #2: IR Homing & ESP-NOW Bridge ===");

    // setup_uart2 - buka komunikasi 115200 baud ke ESP32 #1 (RX=23, TX=13)
    Serial2.begin(UART_INTER_ESP_BAUD, SERIAL_8N1, PIN_UART2_RX, PIN_UART2_TX);

    // setup_adc1 - atur resolusi 12-bit (0..4095) untuk 4 kanal fotodioda IR di ADC1
    analogReadResolution(12);
    for (int i = 0; i < 4; ++i) {
        pinMode(IR_PINS[i], INPUT);
    }

    // muat_kalibrasi - ambil data kalibrasi center terakhir dari NVS
    loadCalibrationFromNvs();

    // buat_objek_freertos - siapkan Binary Semaphore ISR dan Queue perintah 50 Hz
    xTouchdownSem = xSemaphoreCreateBinary();
    xDroneCmdQueue = xQueueCreate(4, sizeof(RoverToDronePacket));

    // setup_isr_touchdown - pasang interrupt FALLING pada GPIO 25 dengan pull-up internal
    pinMode(PIN_TOUCHDOWN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_TOUCHDOWN), onTouchdownISR, FALLING);

    // setup_espnow - aktifkan komunikasi biner latensi rendah di Channel 1
    initEspNowChannel1();

    // jalankan_task_freertos - jalankan Task_IR_Guidance (50 Hz) dan Task_Drone_Comms
    xTaskCreatePinnedToCore(
        Task_IR_Guidance,
        "Task_IR_Guidance",
        4096,
        nullptr,
        2,
        nullptr,
        1
    );

    xTaskCreatePinnedToCore(
        Task_Drone_Comms,
        "Task_Drone_Comms",
        4096,
        nullptr,
        2,
        nullptr,
        0
    );

    Serial.println("[SISTEM] Semua task FreeRTOS berjalan. Siap menerima perintah!");
}

// loop_utama - kosong karena seluruh kerja real-time sudah ditangani task FreeRTOS
void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
