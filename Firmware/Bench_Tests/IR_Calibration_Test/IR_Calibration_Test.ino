// include_protokol - muat file protokol bersama dari folder Shared (otomatis resolve ../../Shared)
#if defined(__has_include)
  #if __has_include("../Shared/MissionProtocol.h")
    #include "../Shared/MissionProtocol.h"
  #elif __has_include("../../Shared/MissionProtocol.h")
    #include "../../Shared/MissionProtocol.h"
  #else
    #include "MissionProtocol.h"
  #endif
#else
  #include "../../Shared/MissionProtocol.h"
#endif

// library_utama - Preferences untuk simpan kalibrasi ke NVS dan math.h untuk akar Goertzel
#include <Preferences.h>
#include <math.h>

// pin_sensor_esp32_2 - 4 kanal ADC1 untuk fotodioda IR dan GPIO 25 untuk micro-switch touchdown
static constexpr uint8_t PIN_IR_F        = 34;
static constexpr uint8_t PIN_IR_B        = 35;
static constexpr uint8_t PIN_IR_L        = 36;
static constexpr uint8_t PIN_IR_R        = 39;
static constexpr uint8_t PIN_TOUCHDOWN   = 25;

static constexpr uint8_t IR_PINS[4]      = {PIN_IR_F, PIN_IR_B, PIN_IR_L, PIN_IR_R};
static const char       *IR_NAMES[4]     = {"F(34)", "B(35)", "L(36)", "R(39)"};

// konstanta_sampling - interval 250 us untuk 4 kHz (N=40 -> k=10 -> cos(pi/2)=0)
static constexpr uint32_t SAMPLE_PERIOD_US = 1000000UL / IR_SAMPLE_RATE_HZ;
static constexpr float    EPSILON_DIV      = 1e-3f;

// objek_nvs_dan_kalibrasi - simpan faktor normalisasi tiap kanal fotodioda
static Preferences g_prefs;
static float       g_cal[4] = {1.0f, 1.0f, 1.0f, 1.0f};

// muat_kalibrasi_nvs - baca nilai kalibrasi terakhir dari NVS (fallback 1.0 jika belum ada)
static void loadCalibrationFromNvs() {
    g_prefs.begin(IR_CAL_NVS_NAMESPACE, true);
    g_cal[0] = g_prefs.getFloat(IR_CAL_KEY_F, 1.0f);
    g_cal[1] = g_prefs.getFloat(IR_CAL_KEY_B, 1.0f);
    g_cal[2] = g_prefs.getFloat(IR_CAL_KEY_L, 1.0f);
    g_cal[3] = g_prefs.getFloat(IR_CAL_KEY_R, 1.0f);
    g_prefs.end();

    for (int i = 0; i < 4; ++i) {
        if (g_cal[i] < 1.0f) {
            g_cal[i] = 1.0f;
        }
    }
}

// simpan_kalibrasi_nvs - tulis hasil kalibrasi center 10 detik ke NVS agar dipakai ESP32 #2
static void saveCalibrationToNvs(const float cal[4]) {
    g_prefs.begin(IR_CAL_NVS_NAMESPACE, false);
    g_prefs.putFloat(IR_CAL_KEY_F, cal[0]);
    g_prefs.putFloat(IR_CAL_KEY_B, cal[1]);
    g_prefs.putFloat(IR_CAL_KEY_L, cal[2]);
    g_prefs.putFloat(IR_CAL_KEY_R, cal[3]);
    g_prefs.end();
}

// ukur_goertzel_1khz - ambil N=40 sampel 4 kHz pada 4 kanal ADC1 dan hitung magnitude 1 kHz
static void sampleGoertzel1kHz(float magOut[4]) {
    float s1[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float s2[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    uint32_t nextTickUs = micros();
    for (uint16_t n = 0; n < IR_GOERTZEL_N; ++n) {
        while (static_cast<int32_t>(micros() - nextTickUs) < 0) {
            // tunggu_interval - jaga perioda sampling tepat 250 us
        }
        nextTickUs += SAMPLE_PERIOD_US;

        for (int ch = 0; ch < 4; ++ch) {
            float x = static_cast<float>(analogRead(IR_PINS[ch]));
            // koefisien_nol - karena k=10 dan N=40, coeff = 2*cos(pi/2) = 0 sehingga s0 = x - s2
            float s0 = x - s2[ch];
            s2[ch] = s1[ch];
            s1[ch] = s0;
        }
    }

    // skala_goertzel - bagi (N/2) agar sama persis dengan Rover_ESP32_2_IR_Homing.ino
    const float scaleInv = 2.0f / static_cast<float>(IR_GOERTZEL_N);
    for (int ch = 0; ch < 4; ++ch) {
        magOut[ch] = sqrtf(s1[ch] * s1[ch] + s2[ch] * s2[ch]) * scaleInv;
    }
}

// uji_ambient_ruangan - cek apakah cahaya ruangan (LED drone OFF) di bawah batas 1800 ADC
static void runAmbientCheck() {
    Serial.println("\n--- [1] AMBIENT CHECK (Pastikan LED IR Drone OFF!) ---");
    uint32_t sum[4] = {0, 0, 0, 0};
    constexpr int NUM_AVG = 64;

    for (int i = 0; i < NUM_AVG; ++i) {
        for (int ch = 0; ch < 4; ++ch) {
            sum[ch] += analogRead(IR_PINS[ch]);
        }
        delay(2);
    }

    bool allPass = true;
    for (int ch = 0; ch < 4; ++ch) {
        uint16_t avg = static_cast<uint16_t>(sum[ch] / NUM_AVG);
        bool pass = (avg < IR_AMBIENT_MAX_ADC);
        if (!pass) {
            allPass = false;
        }
        Serial.printf("  %s : ADC = %4u  [%s] (batas < %u)\n",
                      IR_NAMES[ch], avg, pass ? "PASS" : "FAIL", IR_AMBIENT_MAX_ADC);
    }

    if (allPass) {
        Serial.println("Hasil: PASS! R_load aman untuk kondisi cahaya ruangan ini.");
    } else {
        Serial.println("Hasil: FAIL! Turunkan nilai R_load (misal 4.7k -> 2.2k) atau kurangi cahaya matahari.");
    }
}

// kalibrasi_center_10s - rekam rata-rata Goertzel 1 kHz selama 10 detik dan simpan ke NVS
static void runCenterCalibration10s() {
    Serial.println("\n--- [2] KALIBRASI CENTER 10 DETIK ---");
    Serial.println("Posisikan drone (IR Beacon 1 kHz ON) tepat di tengah ~40 cm di atas helipad.");
    Serial.println("Mulai dalam 2 detik...");
    delay(2000);

    double acc[4] = {0.0, 0.0, 0.0, 0.0};
    uint32_t count = 0;
    uint32_t startMs = millis();
    uint32_t lastPrintMs = startMs;

    while ((millis() - startMs) < IR_CAL_DURATION_MS) {
        float mag[4];
        sampleGoertzel1kHz(mag);
        for (int ch = 0; ch < 4; ++ch) {
            acc[ch] += static_cast<double>(mag[ch]);
        }
        ++count;

        if ((millis() - lastPrintMs) >= 1000) {
            lastPrintMs = millis();
            uint32_t sisa = (IR_CAL_DURATION_MS - (millis() - startMs)) / 1000;
            Serial.printf("  Mengukur... sisa %lu dtk | F=%.0f B=%.0f L=%.0f R=%.0f\n",
                          static_cast<unsigned long>(sisa), mag[0], mag[1], mag[2], mag[3]);
        }
    }

    if (count == 0) {
        Serial.println("Gagal: tidak ada sampel terkumpul.");
        return;
    }

    for (int ch = 0; ch < 4; ++ch) {
        float avgMag = static_cast<float>(acc[ch] / static_cast<double>(count));
        g_cal[ch] = (avgMag > 1.0f) ? avgMag : 1.0f;
    }

    saveCalibrationToNvs(g_cal);
    Serial.printf("Kalibrasi selesai (%lu blok sampel) & tersimpan ke NVS '%s':\n",
                  static_cast<unsigned long>(count), IR_CAL_NVS_NAMESPACE);
    Serial.printf("  cal[F]=%.2f  cal[B]=%.2f  cal[L]=%.2f  cal[R]=%.2f\n",
                  g_cal[0], g_cal[1], g_cal[2], g_cal[3]);
}

// monitor_live_homing - tampilkan IR_norm, IR_sum, e_x, e_y, dan status switch GPIO 25 real-time
static void runLiveMonitor() {
    Serial.println("\n--- [3] LIVE HOMING & TOUCHDOWN SWITCH MONITOR ---");
    Serial.println("Ketik 'q' lalu Enter untuk kembali ke menu utama.");
    Serial.println("Format: IR_F IR_B IR_L IR_R | SUM | ex ey | SW(GPIO25)");

    while (true) {
        if (Serial.available() > 0) {
            char c = static_cast<char>(Serial.read());
            if (c == 'q' || c == 'Q' || c == '0') {
                while (Serial.available() > 0) {
                    Serial.read();
                }
                break;
            }
        }

        float mag[4];
        sampleGoertzel1kHz(mag);

        float norm[4];
        float irSum = 0.0f;
        for (int ch = 0; ch < 4; ++ch) {
            norm[ch] = mag[ch] / g_cal[ch];
            irSum += norm[ch];
        }

        float denom = (irSum > EPSILON_DIV) ? irSum : EPSILON_DIV;
        float ex = (norm[0] - norm[1]) / denom;
        float ey = (norm[2] - norm[3]) / denom;

        // baca_switch - INPUT_PULLUP berarti LOW saat micro-switch tertekan (TOUCHDOWN)
        bool swPressed = (digitalRead(PIN_TOUCHDOWN) == LOW);

        Serial.printf("F:%.2f B:%.2f L:%.2f R:%.2f | SUM:%.2f | ex:%+.3f ey:%+.3f | SW:%s\n",
                      norm[0], norm[1], norm[2], norm[3],
                      irSum, ex, ey,
                      swPressed ? "PRESSED(TOUCHDOWN)" : "OPEN");
        delay(80);
    }
}

// tampilkan_menu - cetak daftar opsi bench test di Serial Monitor
static void printMenu() {
    Serial.println("\n==========================================");
    Serial.println("  BENCH TEST: IR CALIBRATION & SWITCH");
    Serial.println("  (Jalankan di Rover ESP32 #2)");
    Serial.println("==========================================");
    Serial.printf("NVS aktif (%s): F=%.2f B=%.2f L=%.2f R=%.2f\n",
                  IR_CAL_NVS_NAMESPACE, g_cal[0], g_cal[1], g_cal[2], g_cal[3]);
    Serial.println("[1] Ambient Check (LED Drone OFF, wajib < 1800)");
    Serial.println("[2] Kalibrasi Center 10 Detik -> Simpan ke NVS");
    Serial.println("[3] Live Homing (Goertzel 1 kHz) & Touchdown Switch");
    Serial.println("[4] Reset Kalibrasi NVS ke 1.0");
    Serial.print("Pilih menu (1-4): ");
}

// setup_utama - inisialisasi Serial, ADC1 12-bit, switch GPIO 25, dan muat kalibrasi NVS
void setup() {
    Serial.begin(UART_INTER_ESP_BAUD);
    delay(300);

    analogReadResolution(12);
    for (int ch = 0; ch < 4; ++ch) {
        pinMode(IR_PINS[ch], INPUT);
    }
    pinMode(PIN_TOUCHDOWN, INPUT_PULLUP);

    loadCalibrationFromNvs();
    printMenu();
}

// loop_utama - baca input menu dari Serial Monitor dan jalankan pengujian pilihan
void loop() {
    if (Serial.available() > 0) {
        char cmd = static_cast<char>(Serial.read());
        while (Serial.available() > 0) {
            Serial.read();
        }

        if (cmd == '1') {
            runAmbientCheck();
            printMenu();
        } else if (cmd == '2') {
            runCenterCalibration10s();
            printMenu();
        } else if (cmd == '3') {
            runLiveMonitor();
            printMenu();
        } else if (cmd == '4') {
            for (int ch = 0; ch < 4; ++ch) {
                g_cal[ch] = 1.0f;
            }
            saveCalibrationToNvs(g_cal);
            Serial.println("\nKalibrasi NVS di-reset ke 1.0 untuk semua kanal.");
            printMenu();
        }
    }
    delay(20);
}
