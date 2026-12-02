#ifndef PD_HOMING_CONTROLLER_H
#define PD_HOMING_CONTROLLER_H

// include_pd_homing - muat definisi sensor ir dan protokol misi
#include "IrGoertzelSensor.h"

// parameter_loop_guidance - periode loop 50 Hz dan delta waktu turunan PD
static constexpr uint32_t GUIDANCE_PERIOD_MS     = 20;    // siklus_50hz - 20 ms per iterasi
static constexpr float    GUIDANCE_DT_SEC        = 0.02f; // delta_waktu - 0.02 detik untuk turunan PD

// parameter_homing_pd - gain PD Face-to-Face (ki = 0), filter turunan, dan ambang deteksi IR
static constexpr float    HOMING_KP_COARSE       = 4.5f;  // gain_p_coarse - respons proporsional saat homing kasar
static constexpr float    HOMING_KD_COARSE       = 1.2f;  // gain_d_coarse - virtual braking saat homing kasar
static constexpr float    HOMING_KP_FINE         = 3.5f;  // gain_p_fine - respons proporsional halus di atas dek
static constexpr float    HOMING_KD_FINE         = 1.5f;  // gain_d_fine - virtual braking lebih kuat saat fine homing
static constexpr float    DERIVATIVE_LPF_ALPHA   = 0.30f; // filter_turunan - LPF untuk redam noise de/dt
static constexpr float    IR_DETECT_THRESH       = 0.60f; // ambang_deteksi - IR_sum ternormalisasi untuk mulai homing
static constexpr float    IR_LOST_THRESH         = 0.25f; // ambang_hilang - IR_sum dianggap hilang sinyal
static constexpr uint32_t COARSE_LOCK_HOLD_MS    = 400;   // tahan_coarse - durasi stabil sebelum turun ke FINE_HOMING
static constexpr uint32_t FINE_LOCK_HOLD_MS      = 600;   // tahan_fine - durasi stabil sebelum masuk SOFT_LANDING
static constexpr float    FINE_ALT_TOLERANCE_CM  = 5.0f;  // toleransi_tinggi - batas atas ketinggian masuk FINE_HOMING

// memori_pd_homing - simpan state turunan terfilter untuk virtual braking
struct PdHomingMemory {
    float prevExEff; // error_x_sebelum - error X efektif siklus sebelumnya
    float prevEyEff; // error_y_sebelum - error Y efektif siklus sebelumnya
    float dexFilt;   // turunan_x_lpf - turunan error X yang sudah difilter
    float deyFilt;   // turunan_y_lpf - turunan error Y yang sudah difilter
};

// batasi_nilai - clamp nilai float di antara batas minimum dan maksimum
static inline float clampFloat(float val, float minVal, float maxVal) {
    if (val < minVal) return minVal;
    if (val > maxVal) return maxVal;
    return val;
}

// slew_rate_limit - batasi perubahan sudut per siklus agar drone tidak mengayun (<= 6 deg/s)
static inline float applySlewRate(float currentVal, float targetVal, float maxDelta) {
    float diff = targetVal - currentVal;
    if (diff > maxDelta) {
        return currentVal + maxDelta;
    }
    if (diff < -maxDelta) {
        return currentVal - maxDelta;
    }
    return targetVal;
}

// reset_memori_pd - nolkan state turunan saat PRE_FLIGHT atau setelah mendarat
static inline void resetPdMemory(PdHomingMemory &mem) {
    mem.prevExEff = 0.0f;
    mem.prevEyEff = 0.0f;
    mem.dexFilt   = 0.0f;
    mem.deyFilt   = 0.0f;
}

// hitung_pd_homing - hitung sudut pitch dan roll Face-to-Face dengan deadband dan virtual braking
static inline void computePdHomingOutput(
    MissionState state,
    float ex,
    float ey,
    PdHomingMemory &mem,
    float &outPitchDeg,
    float &outRollDeg
) {
    // terapkan_deadband - abaikan error kecil di bawah +-0.08 agar tidak jitter
    float exEff = (fabsf(ex) < HOMING_DEADBAND) ? 0.0f : ex;
    float eyEff = (fabsf(ey) < HOMING_DEADBAND) ? 0.0f : ey;

    // hitung_turunan_lpf - turunan terfilter untuk Face-to-Face PD Virtual Braking (ki = 0)
    float dexRaw = (exEff - mem.prevExEff) / GUIDANCE_DT_SEC;
    float deyRaw = (eyEff - mem.prevEyEff) / GUIDANCE_DT_SEC;
    mem.dexFilt   = DERIVATIVE_LPF_ALPHA * dexRaw + (1.0f - DERIVATIVE_LPF_ALPHA) * mem.dexFilt;
    mem.deyFilt   = DERIVATIVE_LPF_ALPHA * deyRaw + (1.0f - DERIVATIVE_LPF_ALPHA) * mem.deyFilt;
    mem.prevExEff = exEff;
    mem.prevEyEff = eyEff;

    // hitung_output_pd - rumus tanda Face-to-Face: pitch = +kp*ex + kd*dex, roll = +kp*ey + kd*dey
    float kp      = (state == COARSE_HOMING) ? HOMING_KP_COARSE : HOMING_KP_FINE;
    float kd      = (state == COARSE_HOMING) ? HOMING_KD_COARSE : HOMING_KD_FINE;
    float maxTilt = (state == COARSE_HOMING) ? COARSE_MAX_TILT_DEG : FINE_MAX_TILT_DEG;

    outPitchDeg = clampFloat((+kp * exEff) + (kd * mem.dexFilt), -maxTilt, maxTilt);
    outRollDeg  = clampFloat((+kp * eyEff) + (kd * mem.deyFilt), -maxTilt, maxTilt);
}

#endif // PD_HOMING_CONTROLLER_H
