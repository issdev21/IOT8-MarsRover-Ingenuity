#ifndef ALTITUDE_TOF_CONTROLLER_H
#define ALTITUDE_TOF_CONTROLLER_H

// library_tof - library VL53L0X dan state FCU drone
#include <VL53L0X.h>
#include <freertos/task.h>
#include "DroneConfigAndState.h"

// objek_tof - instance sensor VL53L0X pada bus I2C bersama
static VL53L0X g_tofSensor;
static bool    g_tofInitialized = false;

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
    float    vbat  = static_cast<float>(adcMv) * VBAT_DIVIDER_SCALE;
    return static_cast<uint16_t>(vbat + 0.5f);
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

    g_fcu.state        = nextState;
    g_fcu.stateEnterMs = nowMs;

    switch (nextState) {
        case PRE_FLIGHT:
            g_fcu.armed           = false;
            g_fcu.baseThrottle    = 0.0f;
            g_fcu.targetAltCm     = 0.0f;
            g_fcu.watchdogTripped = false;
            g_fcu.deckDetected    = false;
            break;

        case TAKEOFF:
            g_fcu.armed           = true;
            g_fcu.watchdogTripped = false;
            g_fcu.deckDetected    = false;
            g_fcu.takeoffStartMs  = nowMs;
            g_fcu.flightTimeMs    = 0;
            g_fcu.minVbatMv       = (g_fcu.vbatMv > 0) ? g_fcu.vbatMv : 4200;
            g_fcu.targetYawDeg    = g_fcu.yawDeg;
            g_fcu.rampStartAltCm  = g_fcu.altCm;
            g_fcu.rampEndAltCm    = TARGET_TAKEOFF_ALT_CM;
            g_fcu.rampStartMs     = nowMs;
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
                g_fcu.targetAltCm   = clampFloat(shiftedTarget, COARSE_DECK_ALT_CM, TARGET_TAKEOFF_ALT_CM);
            } else {
                g_fcu.targetAltCm = COARSE_DECK_ALT_CM;
            }
            break;

        case FINE_HOMING:
            // turun_bertahap_fine - ramp S-curve halus dari ketinggian saat ini ke 38 cm di atas dek
            g_fcu.deckDetected    = true;
            g_fcu.rampStartAltCm  = g_fcu.altCm;
            g_fcu.rampEndAltCm    = FINE_DECK_ALT_CM;
            g_fcu.rampStartMs     = nowMs;
            g_fcu.rampDurationSec = FINE_RAMP_SEC;
            break;

        case SOFT_LANDING:
        case EMERGENCY_LAND:
            g_fcu.targetAltCm = g_fcu.altCm;
            break;

        case TOUCHDOWN:
            g_fcu.armed        = false;
            g_fcu.baseThrottle = 0.0f;
            g_fcu.targetAltCm  = 0.0f;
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

// task_altitude_tof - loop 30 Hz: baca VL53L0X, cek Vbat, profil S-curve, dan PID ketinggian
static void Task_Altitude_ToF(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();

    float    lastSafeAltCm    = 0.0f;
    float    altErrInt        = 0.0f;
    float    prevAltErr       = 0.0f;
    float    vbatFilteredMv   = 3800.0f;
    uint32_t takeoffOkStartMs = 0;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(ALTITUDE_PERIOD_MS));
        uint32_t nowMs = millis();

        // baca_tof_mutex - ambil jarak VL53L0X dengan perlindungan mutex I2C bersama
        uint16_t rawMm    = 0;
        bool     tofValid = false;

        if (g_tofInitialized && xSemaphoreTake(g_i2cMutex, pdMS_TO_TICKS(8)) == pdTRUE) {
            rawMm         = g_tofSensor.readRangeContinuousMillimeters();
            bool timedOut = g_tofSensor.timeoutOccurred();
            xSemaphoreGive(g_i2cMutex);

            if (!timedOut && rawMm > 0 && rawMm < 2000) {
                tofValid         = true;
                float measuredCm = static_cast<float>(rawMm) * 0.1f;
                lastSafeAltCm    = 0.7f * measuredCm + 0.3f * lastSafeAltCm;
            }
        }

        // baca_baterai_lipo - hitung tegangan baterai dengan filter halus dan catat rekor terendah
        uint16_t vbatRawMv = readVbatMilliVolts();
        vbatFilteredMv     = 0.85f * vbatFilteredMv + 0.15f * static_cast<float>(vbatRawMv);
        uint16_t vbatMv    = static_cast<uint16_t>(vbatFilteredMv + 0.5f);
        bool     batOk     = (vbatMv >= MIN_LAUNCH_VBAT_MV);

        // perbarui_sensor_state - simpan pembacaan ToF dan baterai ke struct bersama
        MissionState curState;
        bool         armed;
        float        targetAltCm;
        float        rampStartAlt, rampEndAlt, rampDurSec;
        uint32_t     rampStartMs, stateEnterMs;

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
            altErrInt        = 0.0f;
            prevAltErr       = 0.0f;
            takeoffOkStartMs = 0;
            continue;
        }

        // profil_ketinggian_state - atur target ketinggian otonom sesuai fase penerbangan
        if (curState == TAKEOFF) {
            float elapsedSec = static_cast<float>(nowMs - rampStartMs) * 0.001f;
            float s          = evalSCurve(elapsedSec / rampDurSec);
            targetAltCm      = rampStartAlt + (rampEndAlt - rampStartAlt) * s;

            // cek_selesai_takeoff - pindah ke TRANSIT jika stabil 75+-5 cm selama 0.5 detik; abort jika timeout > 5 detik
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
            float s          = evalSCurve(elapsedSec / rampDurSec);
            targetAltCm      = rampStartAlt + (rampEndAlt - rampStartAlt) * s;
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
        altErrInt    = clampFloat(altErrInt + altErr * ALTITUDE_DT_S, -PID_ALT_I_LIM, PID_ALT_I_LIM);
        float dAlt   = (altErr - prevAltErr) / ALTITUDE_DT_S;
        prevAltErr   = altErr;

        float altOut          = clampFloat(KP_ALT * altErr + KI_ALT * altErrInt + KD_ALT * dAlt, -PID_ALT_O_LIM, PID_ALT_O_LIM);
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

#endif // ALTITUDE_TOF_CONTROLLER_H
