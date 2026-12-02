#ifndef TOUCHDOWN_AND_ESPNOW_H
#define TOUCHDOWN_AND_ESPNOW_H

// library_komunikasi - header Wi-Fi, ESP-NOW, FreeRTOS, dan string
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "PdHomingController.h"

// peta_pin_comms - pin micro-switch touchdown dan UART2 silang ke ESP32 #1
static constexpr uint8_t  PIN_TOUCHDOWN            = 25;    // pin_switch - micro-switch KW11-3Z aktif LOW
static constexpr int      PIN_UART2_RX             = 23;    // uart_rx - terima perintah dari ESP32 #1 TX (GPIO 23)
static constexpr int      PIN_UART2_TX             = 13;    // uart_tx - kirim status/telemetri ke ESP32 #1 RX (GPIO 13)
static constexpr uint64_t TOUCHDOWN_DEBOUNCE_US    = 50000; // debounce_switch - 50 ms dalam mikrodetik
static constexpr uint32_t TELEMETRY_UART_PERIOD_MS = 150;   // kirim_telemetri - ~6.6 Hz ke ESP32 #1
static constexpr uint32_t DRONE_TEL_STALE_MS       = 1500;  // batas_telemetri - anggap drone offline jika > 1.5 s

// alamat_mac_drone - pakai broadcast saat pairing/bench test, bisa diganti MAC spesifik drone
static uint8_t gDronePeerMac[6] = {
    ESPNOW_BROADCAST_MAC[0], ESPNOW_BROADCAST_MAC[1], ESPNOW_BROADCAST_MAC[2],
    ESPNOW_BROADCAST_MAC[3], ESPNOW_BROADCAST_MAC[4], ESPNOW_BROADCAST_MAC[5]
};

// objek_freertos - semaphore ISR touchdown, queue perintah drone, dan spinlock data bersama
static SemaphoreHandle_t xTouchdownSem  = nullptr;
static QueueHandle_t     xDroneCmdQueue = nullptr;
static portMUX_TYPE      gSharedMux     = portMUX_INITIALIZER_UNLOCKED;

// variabel_isr_touchdown - simpan waktu trigger terakhir untuk debounce 50 ms di IRAM
static volatile uint64_t gLastTouchdownUs = 0;

// status_telemetri_drone - salinan paket terbaru dari drone ESP32-C3
static DroneToRoverPacket gLastDroneTel   = {};
static uint32_t           gLastDroneTelMs = 0;
static bool               gHasDroneTel    = false;

// permintaan_perintah_uart - bendera perintah dari ESP32 #1 atau Serial monitor
static volatile bool gReqLaunch       = false;
static volatile bool gReqAbort        = false;
static volatile bool gReqCalibrate    = false;
static volatile bool gForceTouchdown  = false;
static volatile bool gForceUnlockUart = false;

// status_misi_bersama - data terkini hasil pengolahan Task_IR_Guidance untuk dikirim via UART
struct GuidanceSnapshot {
    MissionState state;
    float        irSum;
    float        ex;
    float        ey;
    float        ambientAvg;
    bool         wheelLocked;
    bool         isCalibrating;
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
    gLastDroneTel   = rx;
    gLastDroneTelMs = millis();
    gHasDroneTel    = true;
    portEXIT_CRITICAL_ISR(&gSharedMux);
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

#endif // TOUCHDOWN_AND_ESPNOW_H
