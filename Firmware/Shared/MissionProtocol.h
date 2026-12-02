#ifndef MISSION_PROTOCOL_H
#define MISSION_PROTOCOL_H

// header_dasar - library standar arduino dan tipe data integer ukuran tetap
#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>

// cek_versi_core - deteksi versi arduino-esp32 agar kompatibel core v2 dan v3
#if defined(__has_include)
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#endif

// konstanta_radio - magic header paket esp-now dan kanal wifi bersama
static constexpr uint16_t PROTO_MAGIC_R2D = 0xA55A;
static constexpr uint16_t PROTO_MAGIC_D2R = 0x5AA5;
static constexpr uint8_t ESPNOW_WIFI_CHANNEL = 1;
static constexpr uint8_t ESPNOW_BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static constexpr uint32_t UART_INTER_ESP_BAUD = 115200;

// state_misi - daftar status penerbangan otonom dari siap terbang sampai mendarat
enum MissionState : uint8_t {
    PRE_FLIGHT     = 0,
    TAKEOFF        = 1,
    TRANSIT        = 2,
    COARSE_HOMING  = 3,
    FINE_HOMING    = 4,
    SOFT_LANDING   = 5,
    TOUCHDOWN      = 6,
    EMERGENCY_LAND = 7
};

// konversi_state_teks - ubah enum status misi jadi string buat serial monitor dan blynk
inline const char *missionStateToString(MissionState state) {
    switch (state) {
        case PRE_FLIGHT:     return "PRE_FLIGHT";
        case TAKEOFF:        return "TAKEOFF";
        case TRANSIT:        return "TRANSIT";
        case COARSE_HOMING:  return "COARSE_HOMING";
        case FINE_HOMING:    return "FINE_HOMING";
        case SOFT_LANDING:   return "SOFT_LANDING";
        case TOUCHDOWN:      return "TOUCHDOWN";
        case EMERGENCY_LAND: return "EMERGENCY_LAND";
        default:             return "UNKNOWN";
    }
}

// flag_perintah - bitmask perintah rover ke drone lewat field cmd_flags
static constexpr uint8_t CMD_FLAG_NONE     = 0x00;
static constexpr uint8_t CMD_FLAG_LAUNCH   = 0x01;
static constexpr uint8_t CMD_FLAG_ABORT    = 0x02;
static constexpr uint8_t CMD_FLAG_DISARM   = 0x04;
static constexpr uint8_t CMD_FLAG_IR_ON    = 0x08;
static constexpr uint8_t CMD_FLAG_CAL_MODE = 0x10;

// flag_kesehatan - bitmask kondisi sensor dan aktuator drone ke rover
static constexpr uint8_t HEALTH_FLAG_NONE          = 0x00;
static constexpr uint8_t HEALTH_FLAG_IMU_OK        = 0x01;
static constexpr uint8_t HEALTH_FLAG_TOF_OK        = 0x02;
static constexpr uint8_t HEALTH_FLAG_BAT_OK        = 0x04;
static constexpr uint8_t HEALTH_FLAG_ARMED         = 0x08;
static constexpr uint8_t HEALTH_FLAG_IR_BEACON_ON  = 0x10;
static constexpr uint8_t HEALTH_FLAG_WATCHDOG_TRIP = 0x20;
static constexpr uint8_t HEALTH_FLAG_DECK_DETECTED = 0x40;

// paket_rover_ke_drone - struct biner ter-pack 15 byte dari esp32 #2 ke drone esp32-c3
struct __attribute__((packed)) RoverToDronePacket {
    uint16_t magic;         // penanda_awal - harus berisi PROTO_MAGIC_R2D (0xA55A)
    uint16_t seq;           // nomor_urut - counter paket naik tiap kirim untuk deteksi drop
    uint8_t  state;         // status_misi - nilai dari enum MissionState
    uint8_t  cmd_flags;     // bendera_aksi - kombinasi bitmask CMD_FLAG_*
    float    pitch_cmd_deg; // perintah_pitch - sudut maju/mundur dalam derajat (+ maju ke rover)
    float    roll_cmd_deg;  // perintah_roll - sudut geser kiri/kanan dalam derajat
    uint8_t  checksum;      // cek_xor - hasil XOR semua byte sebelum field checksum
};
static_assert(sizeof(RoverToDronePacket) == 15, "Ukuran RoverToDronePacket wajib tepat 15 byte");

// paket_drone_ke_rover - struct biner ter-pack 19 byte dari drone esp32-c3 ke esp32 #2
struct __attribute__((packed)) DroneToRoverPacket {
    uint16_t magic;          // penanda_awal - harus berisi PROTO_MAGIC_D2R (0x5AA5)
    uint16_t seq;            // nomor_urut - counter paket balasan dari drone
    uint8_t  state;          // status_aktual - state misi yang sedang dijalankan FCU drone
    uint16_t vbat_mv;        // tegangan_baterai - tegangan LiPo 1S saat ini dalam milivolt
    float    alt_cm;         // tinggi_tof - pembacaan ketinggian VL53L0X dalam cm
    uint8_t  health_flags;   // status_sensor - kombinasi bitmask HEALTH_FLAG_*
    uint32_t flight_time_ms; // durasi_terbang - total waktu terbang sejak takeoff dalam ms
    uint16_t min_vbat_mv;    // tegangan_terendah - rekor drop tegangan terendah selama terbang (mV)
    uint8_t  checksum;       // cek_xor - hasil XOR semua byte sebelum field checksum
};
static_assert(sizeof(DroneToRoverPacket) == 19, "Ukuran DroneToRoverPacket wajib tepat 19 byte");

// hitung_checksum_xor - hitung XOR seluruh byte buffer untuk validasi integritas paket
inline uint8_t calcXorChecksum(const uint8_t *data, size_t len) {
    if (data == nullptr) {
        return 0;
    }
    uint8_t xorAcc = 0;
    for (size_t i = 0; i < len; ++i) {
        xorAcc ^= data[i];
    }
    return xorAcc;
}

// finalisasi_paket_rover - isi magic dan checksum otomatis sebelum dikirim via esp-now
inline void finalizeRoverPacket(RoverToDronePacket &pkt) {
    pkt.magic = PROTO_MAGIC_R2D;
    pkt.checksum = calcXorChecksum(
        reinterpret_cast<const uint8_t *>(&pkt),
        sizeof(RoverToDronePacket) - 1
    );
}

// validasi_paket_rover - cek apakah magic header dan checksum paket rover cocok
inline bool validateRoverPacket(const RoverToDronePacket &pkt) {
    if (pkt.magic != PROTO_MAGIC_R2D) {
        return false;
    }
    uint8_t expected = calcXorChecksum(
        reinterpret_cast<const uint8_t *>(&pkt),
        sizeof(RoverToDronePacket) - 1
    );
    return pkt.checksum == expected;
}

// finalisasi_paket_drone - isi magic dan checksum otomatis sebelum drone kirim telemetri
inline void finalizeDronePacket(DroneToRoverPacket &pkt) {
    pkt.magic = PROTO_MAGIC_D2R;
    pkt.checksum = calcXorChecksum(
        reinterpret_cast<const uint8_t *>(&pkt),
        sizeof(DroneToRoverPacket) - 1
    );
}

// validasi_paket_drone - cek apakah magic header dan checksum paket drone cocok
inline bool validateDronePacket(const DroneToRoverPacket &pkt) {
    if (pkt.magic != PROTO_MAGIC_D2R) {
        return false;
    }
    uint8_t expected = calcXorChecksum(
        reinterpret_cast<const uint8_t *>(&pkt),
        sizeof(DroneToRoverPacket) - 1
    );
    return pkt.checksum == expected;
}

// protokol_uart_ascii - perintah teks baris-per-baris (akhiri '\n') antara esp32 #1 dan esp32 #2
static constexpr const char *UART_CMD_LAUNCH    = "CMD:LAUNCH";
static constexpr const char *UART_CMD_ABORT     = "CMD:ABORT";
static constexpr const char *UART_CMD_CAL_IR    = "CMD:CAL_IR";
static constexpr const char *UART_STAT_LOCKED   = "STAT:LOCKED";
static constexpr const char *UART_STAT_UNLOCKED = "STAT:UNLOCKED";
static constexpr const char *UART_TEL_PREFIX    = "TEL:";
// format_baris_telemetri - TEL:<state_int>,<vbat_mv>,<alt_cm>,<flight_time_ms>,<min_vbat_mv>,<ir_sum>,<ex>,<ey>,<health_hex>

// parameter_profil_terbang - target ketinggian dan kecepatan turun otonom sesuai spesifikasi
static constexpr float TARGET_TAKEOFF_ALT_CM  = 75.0f;
static constexpr float HELIPAD_DECK_HEIGHT_CM = 14.0f;
static constexpr float COARSE_DECK_ALT_CM     = 61.0f;
static constexpr float FINE_DECK_ALT_CM       = 38.0f;
static constexpr float GROUND_EFFECT_ALT_CM   = 15.0f;
static constexpr float DISARM_ALT_CM          = 4.0f;
static constexpr float SOFT_LAND_FAST_CMS     = 9.0f;
static constexpr float SOFT_LAND_SLOW_CMS     = 5.0f;

// parameter_safety_timing - batas waktu watchdog, tegangan baterai minimum, dan timeout tiap state
static constexpr uint32_t COMMS_WATCHDOG_MS    = 500;
static constexpr uint16_t MIN_LAUNCH_VBAT_MV   = 3600;
static constexpr uint32_t TAKEOFF_TIMEOUT_MS   = 5000;
static constexpr uint32_t TRANSIT_TIMEOUT_MS   = 4000;
static constexpr uint32_t SOFT_LAND_TIMEOUT_MS = 7000;
static constexpr uint32_t IR_LOST_HOVER_MS     = 500;
static constexpr uint32_t IR_LOST_ABORT_MS     = 1500;

// parameter_ir_homing - konstanta sampling ADC1 4 kHz, filter Goertzel 1 kHz, dan kontrol PD
static constexpr uint16_t IR_AMBIENT_MAX_ADC   = 1800;
static constexpr uint16_t IR_SAMPLE_RATE_HZ    = 4000;
static constexpr uint16_t IR_GOERTZEL_TARGET_HZ = 1000;
static constexpr uint16_t IR_GOERTZEL_N        = 40;
static constexpr uint32_t IR_CAL_DURATION_MS   = 10000;
static constexpr float    HOMING_DEADBAND      = 0.08f;
static constexpr float    COARSE_MAX_TILT_DEG  = 3.0f;
static constexpr float    FINE_MAX_TILT_DEG    = 2.5f;
static constexpr float    MAX_SLEW_RATE_DEG_S  = 6.0f;
static constexpr float    COARSE_LOCK_ERR      = 0.25f;
static constexpr float    FINE_LOCK_ERR        = 0.10f;

// parameter_pwm_aktuator - frekuensi dan resolusi PWM untuk rover L298N/SG90 serta motor/IR drone
static constexpr uint32_t ROVER_MOTOR_PWM_FREQ_HZ   = 300;
static constexpr uint8_t  ROVER_MOTOR_PWM_RES_BITS  = 8;
static constexpr uint32_t ROVER_SERVO_PWM_FREQ_HZ   = 50;
static constexpr uint8_t  ROVER_SERVO_PWM_RES_BITS  = 14;
static constexpr float    ROVER_STEER_MAX_DEG       = 45.0f;
static constexpr float    ROVER_POINT_TURN_DEG      = 42.0f;
static constexpr uint32_t DRONE_MOTOR_PWM_FREQ_HZ   = 38000;
static constexpr uint8_t  DRONE_MOTOR_PWM_RES_BITS  = 10;
static constexpr uint32_t DRONE_IR_BEACON_FREQ_HZ   = 1000;
static constexpr uint8_t  DRONE_IR_BEACON_RES_BITS  = 8;
static constexpr uint32_t DRONE_IR_BEACON_DUTY_50   = 128;

// penyimpanan_kalibrasi_nvs - namespace dan key Preferences agar Anggota 2 dan 4 berbagi hasil kalibrasi
static constexpr const char *IR_CAL_NVS_NAMESPACE = "ir_cal";
static constexpr const char *IR_CAL_KEY_F         = "cal_f";
static constexpr const char *IR_CAL_KEY_B         = "cal_b";
static constexpr const char *IR_CAL_KEY_L         = "cal_l";
static constexpr const char *IR_CAL_KEY_R         = "cal_r";

// kompatibilitas_ledc - helper PWM LEDC agar kode jalan mulus di Arduino-ESP32 Core v2.x maupun v3.x
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)

// setup_pwm_v3 - Core v3 pakai ledcAttach langsung ke pin tanpa nomor kanal manual
inline bool ledcCompatSetup(uint8_t pin, uint8_t channel, uint32_t freqHz, uint8_t resBits) {
    (void)channel;
    return ledcAttach(pin, freqHz, resBits);
}

// tulis_pwm_v3 - Core v3 menulis duty cycle langsung lewat nomor pin
inline void ledcCompatWrite(uint8_t pin, uint8_t channel, uint32_t duty) {
    (void)channel;
    ledcWrite(pin, duty);
}

#else

// setup_pwm_v2 - Core v2 wajib setup kanal dulu baru attach pin ke kanal tersebut
inline bool ledcCompatSetup(uint8_t pin, uint8_t channel, uint32_t freqHz, uint8_t resBits) {
    ledcSetup(channel, freqHz, resBits);
    ledcAttachPin(pin, channel);
    return true;
}

// tulis_pwm_v2 - Core v2 menulis duty cycle lewat nomor kanal LEDC
inline void ledcCompatWrite(uint8_t pin, uint8_t channel, uint32_t duty) {
    (void)pin;
    ledcWrite(channel, duty);
}

#endif

// konversi_us_ke_duty - hitung nilai duty LEDC dari lebar pulsa mikrodetik agar presisi di semua resolusi
inline uint32_t ledcCompatUsToDuty(uint16_t pulseUs, uint32_t freqHz = 50, uint8_t resBits = 14) {
    if (freqHz == 0 || resBits == 0 || resBits > 20) {
        return 0;
    }
    uint64_t periodUs = 1000000ULL / static_cast<uint64_t>(freqHz);
    if (periodUs == 0) {
        return 0;
    }
    uint64_t maxDuty = (1ULL << resBits) - 1ULL;
    uint64_t duty = (static_cast<uint64_t>(pulseUs) * maxDuty) / periodUs;
    if (duty > maxDuty) {
        duty = maxDuty;
    }
    return static_cast<uint32_t>(duty);
}

// gerak_servo_us - kirim sinyal servo dalam satuan mikrodetik (standar 50 Hz)
inline void ledcCompatServoWriteUs(uint8_t pin, uint8_t channel, uint16_t pulseUs, uint8_t resBits = 14) {
    uint32_t duty = ledcCompatUsToDuty(pulseUs, ROVER_SERVO_PWM_FREQ_HZ, resBits);
    ledcCompatWrite(pin, channel, duty);
}

// gerak_servo_sudut - batasi sudut servo agar aman dari mentok mekanik lalu petakan ke pulsa us
inline void ledcCompatServoWriteAngle(
    uint8_t pin,
    uint8_t channel,
    float angleDeg,
    float minAngleDeg = -90.0f,
    float maxAngleDeg = 90.0f,
    uint16_t minUs = 500,
    uint16_t maxUs = 2400,
    uint8_t resBits = 14
) {
    if (angleDeg < minAngleDeg) {
        angleDeg = minAngleDeg;
    } else if (angleDeg > maxAngleDeg) {
        angleDeg = maxAngleDeg;
    }
    float spanDeg = maxAngleDeg - minAngleDeg;
    if (spanDeg <= 0.0f) {
        return;
    }
    float ratio = (angleDeg - minAngleDeg) / spanDeg;
    float pulseF = static_cast<float>(minUs) + ratio * static_cast<float>(maxUs - minUs);
    uint16_t pulseUs = static_cast<uint16_t>(pulseF + 0.5f);
    ledcCompatServoWriteUs(pin, channel, pulseUs, resBits);
}

// makro_callback_espnow - samakan signature fungsi OnDataRecv antara Core v2 dan v3
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
#define ESPNOW_RECV_CB_PARAMS const esp_now_recv_info_t *info, const uint8_t *incomingData, int len
#define ESPNOW_RECV_SRC_MAC   (info != nullptr ? info->src_addr : nullptr)
#else
#define ESPNOW_RECV_CB_PARAMS const uint8_t *macAddr, const uint8_t *incomingData, int len
#define ESPNOW_RECV_SRC_MAC   (macAddr)
#endif

#endif // akhir_guard - penutup include guard MissionProtocol.h
