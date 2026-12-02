// library_utama - header FreeRTOS dan modul internal Mastcam-Z
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// modul_internal - muat konfigurasi pin kamera OV2640 dan server MJPEG
#include "CamPinConfig.h"
#include "MjpegHttpServer.h"

// task_health_led - kedipkan LED status GPIO 33 (aktif LOW) sesuai status jaringan & stream
static void Task_Cam_Health_LED(void *pvParameters) {
    (void)pvParameters;
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, HIGH);

    bool ledOn = false;
    for (;;) {
        uint32_t periodMs = 200;
        if (g_netState == CAM_NET_CONNECTING) {
            // kedip_cepat - menandakan sedang mencari koneksi Wi-Fi
            periodMs = 150;
        } else if (g_netState == CAM_NET_AP_FALLBACK && !g_streamBusy) {
            // kedip_sedang - menandakan mode SoftAP standby
            periodMs = 300;
        } else {
            // kedip_pelan - menandakan Wi-Fi tersambung atau stream sedang aktif
            periodMs = 1000;
        }

        ledOn = !ledOn;
        // tulis_aktif_low - LOW menyalakan LED merah onboard ESP32-CAM
        digitalWrite(PIN_STATUS_LED, ledOn ? LOW : HIGH);
        vTaskDelay(pdMS_TO_TICKS(periodMs));
    }
}

// setup_utama - inisialisasi Serial, LED, Task Health LED, Kamera OV2640, Wi-Fi, dan HTTP Server
void setup() {
    Serial.begin(UART_INTER_ESP_BAUD);
    delay(300);
    Serial.println("\n=== Mars Rover Mastcam-Z (AI-Thinker ESP32-CAM) ===");

    pinMode(PIN_FLASH_LED, OUTPUT);
    setFlashLed(false);

    // buat_task_led - jalankan heartbeat LED secara independen di FreeRTOS
    xTaskCreate(
        Task_Cam_Health_LED,
        "Task_Cam_Health_LED",
        2048,
        nullptr,
        1,
        nullptr
    );

    if (!initCamera()) {
        Serial.println("[CAM] Berhenti: periksa kabel fleksibel OV2640 dan suplai 5.00 V!");
        return;
    }

    connectWiFiOrFallbackAP();
    startCameraServers();
}

// loop_utama - seluruh kerja ditangani oleh task FreeRTOS dan HTTP server
void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
