#ifndef IR_GOERTZEL_SENSOR_H
#define IR_GOERTZEL_SENSOR_H

// library_sensor_ir - header dasar, matematika, dan penyimpanan kalibrasi nvs
#include <Arduino.h>
#include <Preferences.h>
#include <math.h>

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

// peta_pin_ir_adc1 - 4 kanal fotodioda IR 940 nm khusus di ADC1 agar aman bareng Wi-Fi
static constexpr uint8_t PIN_IR_F           = 34; // kanal_depan - ADC1_CH6 fotodioda depan
static constexpr uint8_t PIN_IR_B           = 35; // kanal_belakang - ADC1_CH7 fotodioda belakang
static constexpr uint8_t PIN_IR_L           = 36; // kanal_kiri - ADC1_CH0 fotodioda kiri (VP)
static constexpr uint8_t PIN_IR_R           = 39; // kanal_kanan - ADC1_CH3 fotodioda kanan (VN)
static constexpr uint32_t SAMPLE_INTERVAL_US = 250; // interval_4khz - 1.000.000 / 4000 Hz = 250 us

// array_pin_ir - urutan kanal IR [0=F, 1=B, 2=L, 3=R] untuk loop sampling
static constexpr uint8_t IR_PINS[4] = { PIN_IR_F, PIN_IR_B, PIN_IR_L, PIN_IR_R };

// data_kalibrasi_nvs - objek Preferences dan faktor normalisasi 4 kanal IR
static Preferences gPrefs;
static float gIrCal[4] = { 1.0f, 1.0f, 1.0f, 1.0f };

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

#endif // IR_GOERTZEL_SENSOR_H
