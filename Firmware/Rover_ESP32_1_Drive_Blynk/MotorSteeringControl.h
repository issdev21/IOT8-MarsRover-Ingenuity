#ifndef MOTOR_STEERING_CONTROL_H
#define MOTOR_STEERING_CONTROL_H

// include_konfigurasi - muat definisi pinout, kanal ledc, dan state rover
#include "RoverDriveConfig.h"

// tulis_servo_4ws - terapkan trim mekanik, clamp aman +-45 derajat, lalu kirim sinyal servo
static void writeSteeringServo(uint8_t pin, uint8_t ch, float targetDeg, float trimDeg) {
    float finalDeg = clampFloat(targetDeg + trimDeg, -ROVER_STEER_MAX_DEG, ROVER_STEER_MAX_DEG);
    ledcCompatServoWriteAngle(
        pin,
        ch,
        finalDeg,
        -90.0f,
        90.0f,
        500,
        2400,
        ROVER_SERVO_PWM_RES_BITS
    );
}

// atur_semua_steering - gerakkan keempat servo sudut 4ws sekaligus dengan aman
static void setAllSteeringAngles(float flDeg, float frDeg, float rlDeg, float rrDeg) {
    writeSteeringServo(PIN_SERVO_FL, CH_SERVO_FL, flDeg, SERVO_TRIM_DEG[0]);
    writeSteeringServo(PIN_SERVO_FR, CH_SERVO_FR, frDeg, SERVO_TRIM_DEG[1]);
    writeSteeringServo(PIN_SERVO_RL, CH_SERVO_RL, rlDeg, SERVO_TRIM_DEG[2]);
    writeSteeringServo(PIN_SERVO_RR, CH_SERVO_RR, rrDeg, SERVO_TRIM_DEG[3]);
}

// atur_mastcam - gerakkan servo pan dan tilt mastcam-z sesuai batas aman mekanik
static void setMastcamAngles(float panDeg, float tiltDeg) {
    float safePan  = clampFloat(panDeg, MASTCAM_PAN_MIN_DEG, MASTCAM_PAN_MAX_DEG);
    float safeTilt = clampFloat(tiltDeg, MASTCAM_TILT_MIN_DEG, MASTCAM_TILT_MAX_DEG);
    ledcCompatServoWriteAngle(PIN_SERVO_PAN, CH_SERVO_PAN, safePan, -90.0f, 90.0f, 500, 2400, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatServoWriteAngle(PIN_SERVO_TILT, CH_SERVO_TILT, safeTilt, -90.0f, 90.0f, 500, 2400, ROVER_SERVO_PWM_RES_BITS);
}

// kendali_satu_sisi_motor - atur arah pin IN dan pwm 8-bit untuk satu sisi l298n
static void driveMotorSide(uint8_t pinEn, uint8_t ch, uint8_t pinInA, uint8_t pinInB, float speedNorm) {
    float clamped = clampFloat(speedNorm, -1.0f, 1.0f);
    if (fabsf(clamped) < 0.02f) {
        digitalWrite(pinInA, LOW);
        digitalWrite(pinInB, LOW);
        ledcCompatWrite(pinEn, ch, 0);
        return;
    }

    if (clamped > 0.0f) {
        digitalWrite(pinInA, HIGH);
        digitalWrite(pinInB, LOW);
    } else {
        digitalWrite(pinInA, LOW);
        digitalWrite(pinInB, HIGH);
    }

    uint32_t duty = static_cast<uint32_t>(fabsf(clamped) * 255.0f + 0.5f);
    if (duty > 255) {
        duty = 255;
    }
    ledcCompatWrite(pinEn, ch, duty);
}

// atur_kecepatan_motor - kirim target kecepatan kiri dan kanan (-1.0..+1.0) ke l298n
static void setMotorSpeeds(float leftNorm, float rightNorm) {
    driveMotorSide(PIN_MOTOR_L_ENA, CH_MOTOR_L, PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, leftNorm);
    driveMotorSide(PIN_MOTOR_R_ENB, CH_MOTOR_R, PIN_MOTOR_R_IN3, PIN_MOTOR_R_IN4, rightNorm);
}

// kunci_roda_segera - hentikan semua motor dan luruskan roda secara langsung
static void lockWheelsImmediate() {
    setMotorSpeeds(0.0f, 0.0f);
    setAllSteeringAngles(0.0f, 0.0f, 0.0f, 0.0f);
}

// eksekusi_mode_gerak - terapkan output 6wd, 4ws, dan mastcam sesuai snapshot state terkini
static void applyDriveState(const RoverSharedState &snap) {
    // update_mastcam - kamera pan/tilt tetap bisa digerakkan operator saat misi jalan
    setMastcamAngles(snap.panDeg, snap.tiltDeg);

    // cek_landing_lock - jika roda terkunci atau misi aktif di udara, paksa motor 0 dan sudut 0
    if (snap.wheelLocked || (snap.missionState != PRE_FLIGHT && snap.missionState != TOUCHDOWN)) {
        lockWheelsImmediate();
        return;
    }

    if (snap.pointTurnEnabled) {
        // mode_point_turn - 4 sudut miring +-42 derajat dan motor kiri-kanan berlawanan
        setAllSteeringAngles(
            +ROVER_POINT_TURN_DEG,
            -ROVER_POINT_TURN_DEG,
            -ROVER_POINT_TURN_DEG,
            +ROVER_POINT_TURN_DEG
        );
        float turnCmd = (fabsf(snap.steerNorm) >= JOY_DEADZONE)
                            ? snap.steerNorm
                            : snap.throttleNorm;
        setMotorSpeeds(turnCmd, -turnCmd);
        return;
    }

    if (fabsf(snap.steerNorm) < JOY_DEADZONE) {
        // mode_straight - semua roda lurus 0 derajat dan kecepatan kiri sama dengan kanan
        setAllSteeringAngles(0.0f, 0.0f, 0.0f, 0.0f);
        setMotorSpeeds(snap.throttleNorm, snap.throttleNorm);
        return;
    }

    // mode_ackermann - depan dan belakang berlawanan sudut + diferensial kecepatan luar
    float mag      = fabsf(snap.steerNorm);
    float thetaIn  = mag * ROVER_STEER_MAX_DEG;
    float thetaOut = thetaIn * ACKERMANN_OUTER_GAIN;
    float diff     = mag * ACKERMANN_DIFF_GAIN;

    float flDeg    = 0.0f;
    float frDeg    = 0.0f;
    float rlDeg    = 0.0f;
    float rrDeg    = 0.0f;
    float leftSpd  = snap.throttleNorm;
    float rightSpd = snap.throttleNorm;

    if (snap.steerNorm > 0.0f) {
        // belok_kanan - roda kanan sisi dalam, roda kiri sisi luar sedikit lebih cepat
        flDeg    = +thetaOut;
        frDeg    = +thetaIn;
        rlDeg    = -thetaOut;
        rrDeg    = -thetaIn;
        leftSpd  = clampFloat(snap.throttleNorm * (1.0f + diff), -1.0f, 1.0f);
        rightSpd = clampFloat(snap.throttleNorm * (1.0f - diff), -1.0f, 1.0f);
    } else {
        // belok_kiri - roda kiri sisi dalam, roda kanan sisi luar sedikit lebih cepat
        flDeg    = -thetaIn;
        frDeg    = -thetaOut;
        rlDeg    = +thetaIn;
        rrDeg    = +thetaOut;
        leftSpd  = clampFloat(snap.throttleNorm * (1.0f - diff), -1.0f, 1.0f);
        rightSpd = clampFloat(snap.throttleNorm * (1.0f + diff), -1.0f, 1.0f);
    }

    setAllSteeringAngles(flDeg, frDeg, rlDeg, rrDeg);
    setMotorSpeeds(leftSpd, rightSpd);
}

// inisialisasi_aktuator - setup pin arah l298n dan seluruh kanal pwm lewat helper portabel
static void initActuators() {
    pinMode(PIN_MOTOR_L_IN1, OUTPUT);
    pinMode(PIN_MOTOR_L_IN2, OUTPUT);
    pinMode(PIN_MOTOR_R_IN3, OUTPUT);
    pinMode(PIN_MOTOR_R_IN4, OUTPUT);

    ledcCompatSetup(PIN_MOTOR_L_ENA, CH_MOTOR_L, ROVER_MOTOR_PWM_FREQ_HZ, ROVER_MOTOR_PWM_RES_BITS);
    ledcCompatSetup(PIN_MOTOR_R_ENB, CH_MOTOR_R, ROVER_MOTOR_PWM_FREQ_HZ, ROVER_MOTOR_PWM_RES_BITS);

    ledcCompatSetup(PIN_SERVO_FL,   CH_SERVO_FL,   ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatSetup(PIN_SERVO_FR,   CH_SERVO_FR,   ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatSetup(PIN_SERVO_RL,   CH_SERVO_RL,   ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatSetup(PIN_SERVO_RR,   CH_SERVO_RR,   ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatSetup(PIN_SERVO_PAN,  CH_SERVO_PAN,  ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatSetup(PIN_SERVO_TILT, CH_SERVO_TILT, ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);

    // posisi_aman_awal - pastikan semua motor berhenti dan semua servo di posisi tengah
    lockWheelsImmediate();
    setMastcamAngles(0.0f, 0.0f);
}

#endif // MOTOR_STEERING_CONTROL_H
