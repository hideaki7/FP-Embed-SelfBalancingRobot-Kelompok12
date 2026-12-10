#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "imu.h"

// Uji terpisah (Modul 3): Cek koneksi I2C, WHO_AM_I, offset gyro/accel, & Serial Plotter
static TuningConfig g_cfg;
static float g_filteredPitch = 0.0f;

void setup() {
    Serial.begin(115200);
    delay(800);
    Serial.println("=== TEST IMU OFFSET (MPU6500 / GY-6500) ===");

    uint8_t who = 0;
    if (!imuInit(who)) {
        Serial.println("GAGAL: IMU tidak ditemukan di SDA=GPIO8, SCL=GPIO9!");
        Serial.printf("Level pin I2C (harus 1/HIGH saat idle): SDA=%d, SCL=%d\n",
                      digitalRead(PIN_IMU_SDA), digitalRead(PIN_IMU_SCL));
        Serial.println("Scanning I2C (0x01..0x7E)...");
        uint8_t found = 0;
        for (uint8_t addr = 1; addr < 127; ++addr) {
            Wire.beginTransmission(addr);
            if (Wire.endTransmission() == 0) {
                Serial.printf("  -> Terdeteksi device di 0x%02X\n", addr);
                ++found;
            }
        }
        if (found == 0) {
            Serial.println("  -> Tidak ada device I2C sama sekali. Cek VCC 3.3V, GND, SDA(8), SCL(9).");
        }
        while (true) {
            delay(1000);
        }
    }
    Serial.printf("IMU ditemukan di I2C 0x%02X, WHO_AM_I=0x%02X\n", imuGetAddress(), who);
    Serial.println("Tahan robot tegak & diam selama 2 detik untuk sampling 500 data...");

    double sumAx = 0, sumAy = 0, sumAz = 0, sumGx = 0, sumGy = 0, sumGz = 0;
    uint16_t ok = 0;
    for (uint16_t i = 0; i < 500; ++i) {
        ImuSample s;
        if (imuRead(s)) {
            sumAx += s.ax;
            sumAy += s.ay;
            sumAz += s.az;
            sumGx += s.gx;
            sumGy += s.gy;
            sumGz += s.gz;
            ++ok;
        }
        delay(3);
    }

    if (ok > 0) {
        g_cfg.gyroBiasX = static_cast<float>(sumGx / ok);
        g_cfg.gyroBiasY = static_cast<float>(sumGy / ok);
        g_cfg.gyroBiasZ = static_cast<float>(sumGz / ok);
        float avgAx = static_cast<float>(sumAx / ok);
        float avgAy = static_cast<float>(sumAy / ok);
        float avgAz = static_cast<float>(sumAz / ok);
        float pitchY = std::atan2(-avgAx, avgAz) * RAD_TO_DEG;
        float pitchX = std::atan2(avgAy, avgAz) * RAD_TO_DEG;
        Serial.printf("Sampel valid: %u/500\n", ok);
        Serial.printf("Gyro Bias (dps): X=%.3f Y=%.3f Z=%.3f\n",
                      g_cfg.gyroBiasX, g_cfg.gyroBiasY, g_cfg.gyroBiasZ);
        Serial.printf("Sudut Diam: PitchY=%.2f deg | PitchX=%.2f deg\n", pitchY, pitchX);
        g_filteredPitch = pitchY;
    }
}

void loop() {
    static uint32_t lastUs = micros();
    uint32_t nowUs = micros();
    if (nowUs - lastUs < 10000) { // 100 Hz
        return;
    }
    float dt = static_cast<float>(nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;

    ImuSample s;
    if (!imuRead(s)) {
        return;
    }
    float rawPitch = 0.0f, gyroRate = 0.0f;
    imuExtractPitch(s, g_cfg, rawPitch, gyroRate);
    g_filteredPitch = 0.98f * (g_filteredPitch + gyroRate * dt) + 0.02f * rawPitch;

    Serial.printf("raw:%.2f,filtered:%.2f,gyro:%.2f\n", rawPitch, g_filteredPitch, gyroRate);
}
