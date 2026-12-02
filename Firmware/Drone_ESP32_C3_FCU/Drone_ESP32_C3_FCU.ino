// library_radio_fcu - header Wi-Fi, ESP-NOW, dan string untuk komunikasi rover
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

// modul_internal - muat konfigurasi FCU, driver MPU6050, dan kontroler ketinggian VL53L0X
#include "DroneConfigAndState.h"
#include "ImuMpu6050Driver.h"
#include "AltitudeTofController.h"

// callback_watchdog_500ms - otomatis pindah ke EMERGENCY_LAND jika paket rover putus > 500 ms
static void onCommsWatchdogTimeout(TimerHandle_t xTimer) {
    (void)xTimer;
    bool shouldEmergencyLand = false;

    taskENTER_CRITICAL(&g_stateMux);
    if (g_fcu.armed && isAirborneState(g_fcu.state) && g_fcu.state != EMERGENCY_LAND) {
        g_fcu.watchdogTripped = true;
        shouldEmergencyLand   = true;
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

    uint32_t     nowMs     = millis();
    MissionState curState;
    bool         canLaunch = false;

    taskENTER_CRITICAL(&g_stateMux);
    g_fcu.lastRoverRxMs    = nowMs;
    g_fcu.lastRxSeq        = rx.seq;
    g_fcu.roverPitchCmdDeg = clampFloat(rx.pitch_cmd_deg, -COARSE_MAX_TILT_DEG, COARSE_MAX_TILT_DEG);
    g_fcu.roverRollCmdDeg  = clampFloat(rx.roll_cmd_deg,  -COARSE_MAX_TILT_DEG, COARSE_MAX_TILT_DEG);
    curState               = g_fcu.state;
    canLaunch              = (g_fcu.imuOk && g_fcu.tofOk && g_fcu.batOk);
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

    float rollAngle   = 0.0f;
    float pitchAngle  = 0.0f;
    float yawAngle    = 0.0f;
    float errRollInt  = 0.0f, prevRollErr  = 0.0f;
    float errPitchInt = 0.0f, prevPitchErr = 0.0f;
    float errYawInt   = 0.0f, prevYawErr   = 0.0f;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(ATTITUDE_PERIOD_MS));

        // baca_imu_mutex - ambil data MPU6050 dengan perlindungan mutex bus I2C bersama
        float ax = 0.0f, ay = 0.0f, az = 1.0f;
        float gx = 0.0f, gy = 0.0f, gz = 0.0f;
        bool  readOk = false;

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
        bool         armed;
        float        altCm, baseThr;
        float        roverPitch, roverRoll, targetYaw;
        float        spPitch, spRoll;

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
            errRollInt   = 0.0f;
            errPitchInt  = 0.0f;
            errYawInt    = 0.0f;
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

// task_comms_watchdog - loop 50 Hz: kirim telemetri DroneToRoverPacket via ESP-NOW dan log Serial
static void Task_Comms_Watchdog(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint32_t   lastLogMs     = 0;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(COMMS_PERIOD_MS));

        DroneToRoverPacket tx = {};
        uint8_t            peerMac[6];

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
