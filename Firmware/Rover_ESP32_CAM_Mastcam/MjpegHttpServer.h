#ifndef MJPEG_HTTP_SERVER_H
#define MJPEG_HTTP_SERVER_H

// library_http_server - header HTTP server ESP-IDF dan konfigurasi kamera
#include <esp_http_server.h>
#include "CamPinConfig.h"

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

#endif // MJPEG_HTTP_SERVER_H
