#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <cmath>
#include "config.h"

struct ImuSample {
    float ax = 0.0f; // g
    float ay = 0.0f; // g
    float az = 0.0f; // g
    float gx = 0.0f; // deg/s
    float gy = 0.0f; // deg/s
    float gz = 0.0f; // deg/s
};

namespace ImuReg {
static constexpr uint8_t SMPLRT_DIV     = 0x19;
static constexpr uint8_t CONFIG         = 0x1A;
static constexpr uint8_t GYRO_CONFIG    = 0x1B;
static constexpr uint8_t ACCEL_CONFIG   = 0x1C;
static constexpr uint8_t ACCEL_CONFIG_2 = 0x1D;
static constexpr uint8_t ACCEL_XOUT_H   = 0x3B;
static constexpr uint8_t PWR_MGMT_1     = 0x6B;
static constexpr uint8_t WHO_AM_I       = 0x75;
} // namespace ImuReg

static uint8_t g_imuAddr = 0x68;
static uint8_t g_imuWhoAmI = 0x00;

inline bool imuWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(g_imuAddr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

inline bool imuReadReg(uint8_t reg, uint8_t &val) {
    Wire.beginTransmission(g_imuAddr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom(g_imuAddr, static_cast<uint8_t>(1)) != 1) {
        return false;
    }
    val = Wire.read();
    return true;
}

// Modul 3: Inisialisasi MPU6500 / GY-6500 (auto-probe 0x68 / 0x69) + hardware DLPF
inline bool imuInit(uint8_t &outWhoAmI) {
    Wire.begin(PIN_IMU_SDA, PIN_IMU_SCL);
    Wire.setClock(IMU_I2C_FREQ);
    delay(20);

    const uint8_t candidates[2] = {0x68, 0x69};
    bool found = false;
    for (uint8_t addr : candidates) {
        g_imuAddr = addr;
        uint8_t id = 0;
        if (imuReadReg(ImuReg::WHO_AM_I, id) && (id == 0x70 || id == 0x68 || id == 0x71 || id == 0x73)) {
            g_imuWhoAmI = id;
            found = true;
            break;
        }
    }
    if (!found) {
        // Coba tetap baca 0x68 bila kloning memakai WHO_AM_I berbeda
        g_imuAddr = 0x68;
        if (!imuReadReg(ImuReg::WHO_AM_I, g_imuWhoAmI)) {
            outWhoAmI = 0;
            return false;
        }
    }

    imuWriteReg(ImuReg::PWR_MGMT_1, 0x80); // Reset device
    delay(50);
    if (!imuWriteReg(ImuReg::PWR_MGMT_1, 0x01)) { // Clock PLL X-gyro
        outWhoAmI = g_imuWhoAmI;
        return false;
    }
    delay(10);

    imuWriteReg(ImuReg::SMPLRT_DIV, 0x00);   // 1 kHz internal sample rate
    imuWriteReg(ImuReg::CONFIG, 0x03);       // Gyro DLPF ~41 Hz (delay rendah 5.9 ms agar Kd responsif)
    imuWriteReg(ImuReg::GYRO_CONFIG, 0x08);  // +-500 dps -> 65.5 LSB/dps
    imuWriteReg(ImuReg::ACCEL_CONFIG, 0x08); // +-4g -> 8192 LSB/g

    if (g_imuWhoAmI != 0x68) {
        // Register khusus MPU6500/MPU9250 untuk filter low-pass akselerometer (~21.2 Hz)
        imuWriteReg(ImuReg::ACCEL_CONFIG_2, 0x04);
    }

    outWhoAmI = g_imuWhoAmI;
    return true;
}

inline uint8_t imuGetAddress() { return g_imuAddr; }
inline uint8_t imuGetWhoAmI() { return g_imuWhoAmI; }

inline bool imuRead(ImuSample &out) {
    Wire.beginTransmission(g_imuAddr);
    Wire.write(ImuReg::ACCEL_XOUT_H);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom(g_imuAddr, static_cast<uint8_t>(14)) != 14) {
        return false;
    }

    auto read16 = []() -> int16_t {
        uint8_t hi = Wire.read();
        uint8_t lo = Wire.read();
        return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
    };

    int16_t rawAx = read16();
    int16_t rawAy = read16();
    int16_t rawAz = read16();
    (void)read16(); // Temperatur dilewati
    int16_t rawGx = read16();
    int16_t rawGy = read16();
    int16_t rawGz = read16();

    constexpr float ACC_SCALE = 1.0f / 8192.0f;
    constexpr float GYRO_SCALE = 1.0f / 65.5f;

    out.ax = static_cast<float>(rawAx) * ACC_SCALE;
    out.ay = static_cast<float>(rawAy) * ACC_SCALE;
    out.az = static_cast<float>(rawAz) * ACC_SCALE;
    out.gx = static_cast<float>(rawGx) * GYRO_SCALE;
    out.gy = static_cast<float>(rawGy) * GYRO_SCALE;
    out.gz = static_cast<float>(rawGz) * GYRO_SCALE;
    return true;
}

inline void imuExtractPitch(
    const ImuSample &s,
    const TuningConfig &cfg,
    float &accelAngleDeg,
    float &gyroRateDps
) {
    float gx = s.gx - cfg.gyroBiasX;
    float gy = s.gy - cfg.gyroBiasY;

    if (!cfg.useAxisX) {
        accelAngleDeg = std::atan2(-s.ax, s.az) * RAD_TO_DEG;
        gyroRateDps = gy;
    } else {
        accelAngleDeg = std::atan2(s.ay, s.az) * RAD_TO_DEG;
        gyroRateDps = gx;
    }

    if (cfg.invertImu) {
        accelAngleDeg = -accelAngleDeg;
        gyroRateDps = -gyroRateDps;
    }
}

// Kalibrasi bias gyro saat start; jika robot goyang >15 dps saat dinyalakan, pertahankan bias NVS
inline bool imuCalibrateGyro(TuningConfig &cfg, uint16_t samples = 300) {
    double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
    float minX = 1e6f, maxX = -1e6f;
    float minY = 1e6f, maxY = -1e6f;
    uint16_t valid = 0;

    for (uint16_t i = 0; i < samples; ++i) {
        ImuSample s;
        if (imuRead(s)) {
            sumX += s.gx;
            sumY += s.gy;
            sumZ += s.gz;
            if (s.gx < minX) minX = s.gx;
            if (s.gx > maxX) maxX = s.gx;
            if (s.gy < minY) minY = s.gy;
            if (s.gy > maxY) maxY = s.gy;
            ++valid;
        }
        delay(2);
    }

    if (valid < samples / 2) {
        return false;
    }

    float spread = std::fmax(maxX - minX, maxY - minY);
    bool hasSavedBias = (std::fabs(cfg.gyroBiasX) > 1e-4f || std::fabs(cfg.gyroBiasY) > 1e-4f);
    if (spread > 15.0f && hasSavedBias) {
        return false;
    }

    cfg.gyroBiasX = static_cast<float>(sumX / valid);
    cfg.gyroBiasY = static_cast<float>(sumY / valid);
    cfg.gyroBiasZ = static_cast<float>(sumZ / valid);
    return true;
}
