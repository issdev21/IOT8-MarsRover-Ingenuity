#ifndef IMU_MPU6050_DRIVER_H
#define IMU_MPU6050_DRIVER_H

// library_imu - header I2C Wire dan konfigurasi FCU drone
#include <Wire.h>
#include "DroneConfigAndState.h"

// konstanta_mpu6050 - alamat dan register dasar IMU untuk baca langsung via Wire.h
static constexpr uint8_t MPU6050_ADDR         = 0x68;
static constexpr uint8_t MPU6050_REG_SMPLRT   = 0x19;
static constexpr uint8_t MPU6050_REG_CONFIG   = 0x1A;
static constexpr uint8_t MPU6050_REG_GYRO_CFG = 0x1B;
static constexpr uint8_t MPU6050_REG_ACC_CFG  = 0x1C;
static constexpr uint8_t MPU6050_REG_ACC_XH   = 0x3B;
static constexpr uint8_t MPU6050_REG_PWR_MGMT = 0x6B;
static constexpr uint8_t MPU6050_REG_WHO_AM_I = 0x75;
static constexpr float   MPU6050_ACCEL_LSB_G  = 4096.0f;    // skala_accel - sensitivitas +-8g
static constexpr float   MPU6050_GYRO_LSB_DPS = 65.5f;      // skala_gyro - sensitivitas +-500 dps
static constexpr float   RAD_TO_DEG_F         = 57.2957795f;

// kalibrasi_imu - offset gyro dan sudut awal accel hasil kalibrasi saat boot
struct ImuCalibration {
    float gxOffDps;
    float gyOffDps;
    float gzOffDps;
    float rollOffDeg;
    float pitchOffDeg;
};
static ImuCalibration g_imuCal = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

// tulis_reg_mpu6050 - tulis 1 byte konfigurasi ke register MPU6050 lewat Wire
static bool mpuWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return (Wire.endTransmission(true) == 0);
}

// baca_reg_mpu6050 - baca sejumlah byte berurutan dari register MPU6050
static bool mpuReadRegs(uint8_t startReg, uint8_t *buf, size_t len) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(startReg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    size_t got = Wire.requestFrom(static_cast<int>(MPU6050_ADDR), static_cast<int>(len), static_cast<int>(true));
    if (got != len) {
        return false;
    }
    for (size_t i = 0; i < len; ++i) {
        buf[i] = static_cast<uint8_t>(Wire.read());
    }
    return true;
}

// init_mpu6050 - cek WHO_AM_I lalu setel sample rate, DLPF, range +-8g dan +-500 dps
static bool initMpu6050() {
    uint8_t whoAmI = 0;
    if (!mpuReadRegs(MPU6050_REG_WHO_AM_I, &whoAmI, 1)) {
        return false;
    }
    if (whoAmI != 0x68 && whoAmI != 0x70 && whoAmI != 0x98) {
        return false;
    }
    if (!mpuWriteReg(MPU6050_REG_PWR_MGMT, 0x01)) return false; // clock_pll - pakai PLL X-gyro
    delay(50);
    if (!mpuWriteReg(MPU6050_REG_SMPLRT,   0x03)) return false; // rate_250hz - 1 kHz / (1 + 3) = 250 Hz
    if (!mpuWriteReg(MPU6050_REG_CONFIG,   0x03)) return false; // dlpf_44hz - filter getaran motor
    if (!mpuWriteReg(MPU6050_REG_GYRO_CFG, 0x08)) return false; // range_gyro - +-500 dps
    if (!mpuWriteReg(MPU6050_REG_ACC_CFG,  0x10)) return false; // range_accel - +-8g
    return true;
}

// baca_data_mpu6050 - ambil 14 byte accel + temp + gyro mentah lalu konversi ke g dan dps
static bool readMpu6050Raw(float &axG, float &ayG, float &azG, float &gxDps, float &gyDps, float &gzDps) {
    uint8_t raw[14];
    if (!mpuReadRegs(MPU6050_REG_ACC_XH, raw, sizeof(raw))) {
        return false;
    }
    int16_t ax = static_cast<int16_t>((raw[0] << 8) | raw[1]);
    int16_t ay = static_cast<int16_t>((raw[2] << 8) | raw[3]);
    int16_t az = static_cast<int16_t>((raw[4] << 8) | raw[5]);
    int16_t gx = static_cast<int16_t>((raw[8] << 8) | raw[9]);
    int16_t gy = static_cast<int16_t>((raw[10] << 8) | raw[11]);
    int16_t gz = static_cast<int16_t>((raw[12] << 8) | raw[13]);

    axG   = static_cast<float>(ax) / MPU6050_ACCEL_LSB_G;
    ayG   = static_cast<float>(ay) / MPU6050_ACCEL_LSB_G;
    azG   = static_cast<float>(az) / MPU6050_ACCEL_LSB_G;
    gxDps = static_cast<float>(gx) / MPU6050_GYRO_LSB_DPS;
    gyDps = static_cast<float>(gy) / MPU6050_GYRO_LSB_DPS;
    gzDps = static_cast<float>(gz) / MPU6050_GYRO_LSB_DPS;
    return true;
}

// kalibrasi_startup_mpu - ambil 500 sampel diam saat boot untuk cari bias gyro dan tilt awal
static bool calibrateMpu6050Startup() {
    constexpr int SAMPLES = 500;
    double sumGx = 0.0, sumGy = 0.0, sumGz = 0.0;
    double sumRoll = 0.0, sumPitch = 0.0;
    int validCount = 0;

    for (int i = 0; i < SAMPLES; ++i) {
        float ax, ay, az, gx, gy, gz;
        if (readMpu6050Raw(ax, ay, az, gx, gy, gz)) {
            sumGx    += gx;
            sumGy    += gy;
            sumGz    += gz;
            sumRoll  += atan2f(ay, az) * RAD_TO_DEG_F;
            sumPitch += atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F;
            validCount++;
        }
        delay(2);
    }

    if (validCount < 100) {
        return false;
    }

    g_imuCal.gxOffDps    = static_cast<float>(sumGx / validCount);
    g_imuCal.gyOffDps    = static_cast<float>(sumGy / validCount);
    g_imuCal.gzOffDps    = static_cast<float>(sumGz / validCount);
    g_imuCal.rollOffDeg  = static_cast<float>(sumRoll / validCount);
    g_imuCal.pitchOffDeg = static_cast<float>(sumPitch / validCount);
    return true;
}

#endif // IMU_MPU6050_DRIVER_H
