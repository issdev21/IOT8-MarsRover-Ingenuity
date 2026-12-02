#ifndef CAM_PIN_CONFIG_H
#define CAM_PIN_CONFIG_H

// library_kamera - header Wi-Fi dan driver kamera OV2640 bawaan ESP32
#include <Arduino.h>
#include <WiFi.h>
#include <esp_camera.h>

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

// kredensial_wifi - ubah SSID dan password sesuai hotspot atau Wi-Fi lab praktikum
static const char        *WIFI_STA_SSID       = "Lab_IoT_WiFi";
static const char        *WIFI_STA_PASS       = "praktikum123";
static const char        *WIFI_AP_SSID        = "MarsRover-Mastcam";
static const char        *WIFI_AP_PASS        = "marsrover123";
static constexpr uint32_t WIFI_STA_TIMEOUT_MS = 10000;

// pin_kamera_ai_thinker - peta pin standar modul AI-Thinker ESP32-CAM OV2640
static constexpr int CAM_PIN_PWDN  = 32;
static constexpr int CAM_PIN_RESET = -1;
static constexpr int CAM_PIN_XCLK  = 0;
static constexpr int CAM_PIN_SIOD  = 26;
static constexpr int CAM_PIN_SIOC  = 27;
static constexpr int CAM_PIN_Y9    = 35;
static constexpr int CAM_PIN_Y8    = 34;
static constexpr int CAM_PIN_Y7    = 39;
static constexpr int CAM_PIN_Y6    = 36;
static constexpr int CAM_PIN_Y5    = 21;
static constexpr int CAM_PIN_Y4    = 19;
static constexpr int CAM_PIN_Y3    = 18;
static constexpr int CAM_PIN_Y2    = 5;
static constexpr int CAM_PIN_VSYNC = 25;
static constexpr int CAM_PIN_HREF  = 23;
static constexpr int CAM_PIN_PCLK  = 22;

// pin_led_indikator - GPIO 4 untuk flash LED (aktif HIGH) dan GPIO 33 untuk status LED (aktif LOW)
static constexpr uint8_t PIN_FLASH_LED  = 4;
static constexpr uint8_t PIN_STATUS_LED = 33;

// status_sistem_kamera - variabel global untuk koordinasi mode Wi-Fi, stream, dan flash LED
enum CamNetState : uint8_t {
    CAM_NET_CONNECTING  = 0,
    CAM_NET_STA_OK      = 1,
    CAM_NET_AP_FALLBACK = 2
};

static volatile CamNetState g_netState   = CAM_NET_CONNECTING;
static volatile bool        g_streamBusy = false;
static volatile bool        g_flashOn    = false;

// atur_flash_led - nyalakan atau matikan flash LED GPIO 4 (aktif HIGH)
static void setFlashLed(bool on) {
    g_flashOn = on;
    digitalWrite(PIN_FLASH_LED, on ? HIGH : LOW);
}

// inisialisasi_kamera - konfigurasi pin AI-Thinker OV2640 dengan auto-deteksi PSRAM
static bool initCamera() {
    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = CAM_PIN_Y2;
    config.pin_d1       = CAM_PIN_Y3;
    config.pin_d2       = CAM_PIN_Y4;
    config.pin_d3       = CAM_PIN_Y5;
    config.pin_d4       = CAM_PIN_Y6;
    config.pin_d5       = CAM_PIN_Y7;
    config.pin_d6       = CAM_PIN_Y8;
    config.pin_d7       = CAM_PIN_Y9;
    config.pin_xclk     = CAM_PIN_XCLK;
    config.pin_pclk     = CAM_PIN_PCLK;
    config.pin_vsync    = CAM_PIN_VSYNC;
    config.pin_href     = CAM_PIN_HREF;
    config.pin_sccb_sda = CAM_PIN_SIOD;
    config.pin_sccb_scl = CAM_PIN_SIOC;
    config.pin_pwdn     = CAM_PIN_PWDN;
    config.pin_reset    = CAM_PIN_RESET;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;

    // pilih_resolusi_psram - pakai VGA + double buffer kalau PSRAM tersedia, kalau tidak QVGA
    if (psramFound()) {
        config.frame_size   = FRAMESIZE_VGA;
        config.jpeg_quality = 12;
        config.fb_count     = 2;
    } else {
        config.frame_size   = FRAMESIZE_QVGA;
        config.jpeg_quality = 12;
        config.fb_count     = 1;
    }

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("[CAM] Init kamera gagal, kode error: 0x%x\n", err);
        return false;
    }

    // setel_sensor_awal - atur kecerahan ringan agar gambar jelas di dalam ruangan
    sensor_t *s = esp_camera_sensor_get();
    if (s != nullptr) {
        s->set_brightness(s, 0);
        s->set_saturation(s, 0);
    }
    return true;
}

// koneksi_wifi_fallback - coba sambung STA selama 10 detik, jika gagal otomatis buka SoftAP
static void connectWiFiOrFallbackAP() {
    g_netState = CAM_NET_CONNECTING;
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASS);

    Serial.printf("[WIFI] Menyambung ke '%s' (timeout %lu ms)...\n",
                  WIFI_STA_SSID, static_cast<unsigned long>(WIFI_STA_TIMEOUT_MS));

    uint32_t startMs = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - startMs) < WIFI_STA_TIMEOUT_MS) {
        delay(250);
        Serial.print(".");
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        g_netState = CAM_NET_STA_OK;
        Serial.print("[WIFI] Tersambung STA! IP: ");
        Serial.println(WiFi.localIP());
        Serial.printf("[CAM] Buka viewer: http://%s/ | Stream: http://%s:81/stream\n",
                      WiFi.localIP().toString().c_str(),
                      WiFi.localIP().toString().c_str());
    } else {
        // aktifkan_softap - fallback agar kamera tetap bisa dipakai demo tanpa router lab
        WiFi.disconnect(true);
        WiFi.mode(WIFI_AP);
        WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
        g_netState = CAM_NET_AP_FALLBACK;
        Serial.printf("[WIFI] STA gagal, pindah ke SoftAP '%s' (pass: %s)\n",
                      WIFI_AP_SSID, WIFI_AP_PASS);
        Serial.print("[WIFI] IP SoftAP: ");
        Serial.println(WiFi.softAPIP());
        Serial.printf("[CAM] Buka viewer: http://%s/ | Stream: http://%s:81/stream\n",
                      WiFi.softAPIP().toString().c_str(),
                      WiFi.softAPIP().toString().c_str());
    }
}

#endif // CAM_PIN_CONFIG_H
