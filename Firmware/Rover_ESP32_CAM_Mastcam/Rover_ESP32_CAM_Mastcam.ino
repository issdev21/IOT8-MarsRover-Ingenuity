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

// library_utama - library bawaan ESP32 untuk Wi-Fi, kamera OV2640, HTTP server, dan FreeRTOS
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// kredensial_wifi - ubah SSID dan password sesuai hotspot atau Wi-Fi lab praktikum
static const char *WIFI_STA_SSID     = "Lab_IoT_WiFi";
static const char *WIFI_STA_PASS     = "praktikum123";
static const char *WIFI_AP_SSID      = "MarsRover-Mastcam";
static const char *WIFI_AP_PASS      = "marsrover123";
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
    CAM_NET_CONNECTING = 0,
    CAM_NET_STA_OK     = 1,
    CAM_NET_AP_FALLBACK = 2
};

static volatile CamNetState g_netState   = CAM_NET_CONNECTING;
static volatile bool        g_streamBusy = false;
static volatile bool        g_flashOn    = false;

// handle_server_http - dua server terpisah: port 80 untuk UI/kontrol dan port 81 untuk MJPEG stream
static httpd_handle_t g_webServer    = nullptr;
static httpd_handle_t g_streamServer = nullptr;

// konstanta_mjpeg - header batas frame multipart/x-mixed-replace untuk streaming browser
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=123456789000000000000987654321";
static const char *STREAM_BOUNDARY     = "\r\n--123456789000000000000987654321\r\n";
static const char *STREAM_PART_HDR     = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

// halaman_html_viewer - tampilan web sederhana di endpoint '/' dengan tombol kontrol flash LED
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="id">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>Mars Rover Mastcam-Z</title>
  <style>
    body{font-family:Arial,sans-serif;background:#111;color:#eee;text-align:center;margin:0;padding:16px;}
    h2{margin:8px 0 12px;}
    img{max-width:100%;border:2px solid #444;border-radius:8px;background:#000;}
    .bar{margin-top:12px;display:flex;justify-content:center;gap:10px;flex-wrap:wrap;}
    button{padding:10px 18px;font-size:15px;border:none;border-radius:6px;cursor:pointer;background:#1e88e5;color:#fff;}
    button:hover{background:#1565c0;}
  </style>
</head>
<body>
  <h2>Mars Rover Mastcam-Z Live</h2>
  <img id="stream" alt="Mastcam Stream">
  <div class="bar">
    <button onclick="setLed(1)">Flash ON</button>
    <button onclick="setLed(0)">Flash OFF</button>
    <button onclick="toggleLed()">Toggle Flash</button>
  </div>
  <p id="status">Memuat stream...</p>
  <script>
    const host = window.location.hostname;
    document.getElementById('stream').src = 'http://' + host + ':81/stream';
    document.getElementById('status').innerText = 'Stream aktif di http://' + host + ':81/stream';
    function setLed(v){ fetch('/led?state=' + v).then(r=>r.text()).then(t=>document.getElementById('status').innerText=t); }
    function toggleLed(){ fetch('/led').then(r=>r.text()).then(t=>document.getElementById('status').innerText=t); }
  </script>
</body>
</html>
)rawliteral";

// atur_flash_led - nyalakan atau matikan flash LED GPIO 4 (aktif HIGH)
static void setFlashLed(bool on) {
    g_flashOn = on;
    digitalWrite(PIN_FLASH_LED, on ? HIGH : LOW);
}

// handler_halaman_utama - kirim halaman HTML viewer saat browser mengakses '/'
static esp_err_t indexHandler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, strlen(INDEX_HTML));
}

// handler_kontrol_led - terima '/led?state=1', '/led?state=0', atau '/led' untuk toggle flash
static esp_err_t ledHandler(httpd_req_t *req) {
    char query[32] = {0};
    char val[8]    = {0};

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "state", val, sizeof(val)) == ESP_OK) {
        setFlashLed(atoi(val) != 0);
    } else {
        setFlashLed(!g_flashOn);
    }

    const char *msg = g_flashOn ? "Flash LED: ON" : "Flash LED: OFF";
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_send(req, msg, strlen(msg));
}

// handler_stream_mjpeg - kirim frame JPEG terus-menerus di port 81 endpoint '/stream'
static esp_err_t streamHandler(httpd_req_t *req) {
    camera_fb_t *fb = nullptr;
    esp_err_t res   = ESP_OK;
    char partBuf[64];

    res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    if (res != ESP_OK) {
        return res;
    }

    // izinkan_cors - agar halaman port 80 atau widget Blynk bisa akses stream port 81
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    g_streamBusy = true;

    while (true) {
        fb = esp_camera_fb_get();
        if (fb == nullptr) {
            Serial.println("[CAM] Gagal ambil frame dari OV2640");
            res = ESP_FAIL;
            break;
        }

        size_t hdrLen = snprintf(partBuf, sizeof(partBuf), STREAM_PART_HDR, static_cast<unsigned int>(fb->len));
        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, partBuf, hdrLen);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, reinterpret_cast<const char *>(fb->buf), fb->len);
        }

        esp_camera_fb_return(fb);
        if (res != ESP_OK) {
            break;
        }
    }

    g_streamBusy = false;
    return res;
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

// mulai_server_http - aktifkan server web (port 80) dan server MJPEG (port 81)
static void startCameraServers() {
    httpd_config_t webCfg = HTTPD_DEFAULT_CONFIG();
    webCfg.server_port    = 80;

    httpd_uri_t indexUri = {};
    indexUri.uri         = "/";
    indexUri.method      = HTTP_GET;
    indexUri.handler     = indexHandler;

    httpd_uri_t ledUri = {};
    ledUri.uri         = "/led";
    ledUri.method      = HTTP_GET;
    ledUri.handler     = ledHandler;

    if (httpd_start(&g_webServer, &webCfg) == ESP_OK) {
        httpd_register_uri_handler(g_webServer, &indexUri);
        httpd_register_uri_handler(g_webServer, &ledUri);
    } else {
        Serial.println("[HTTP] Gagal menjalankan web server port 80");
    }

    httpd_config_t streamCfg = HTTPD_DEFAULT_CONFIG();
    streamCfg.server_port    = 81;
    streamCfg.ctrl_port      = webCfg.ctrl_port + 1;

    httpd_uri_t streamUri = {};
    streamUri.uri         = "/stream";
    streamUri.method      = HTTP_GET;
    streamUri.handler     = streamHandler;

    if (httpd_start(&g_streamServer, &streamCfg) == ESP_OK) {
        httpd_register_uri_handler(g_streamServer, &streamUri);
    } else {
        Serial.println("[HTTP] Gagal menjalankan stream server port 81");
    }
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
