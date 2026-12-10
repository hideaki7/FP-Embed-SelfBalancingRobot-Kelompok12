#pragma once
#include <stdint.h>

// Wi-Fi SoftAP untuk tuning & remote control via browser HP/Laptop
static constexpr const char *WIFI_AP_SSID = "kelompok12";
static constexpr const char *WIFI_AP_PASS = "robothebat12";

// Modul 3: I2C MPU6500 / GY-6500
static constexpr uint8_t PIN_IMU_SDA = 16;
static constexpr uint8_t PIN_IMU_SCL = 17;
static constexpr uint32_t IMU_I2C_FREQ = 400000;

// Modul 1 & 2: TB6612FNG Dual H-Bridge (sesuai wiring PCB Kelompok 12)
static constexpr uint8_t PIN_PWMA = 9;
static constexpr uint8_t PIN_AIN2 = 10;
static constexpr uint8_t PIN_AIN1 = 11;
static constexpr uint8_t PIN_STBY = 12;
static constexpr uint8_t PIN_BIN1 = 13;
static constexpr uint8_t PIN_BIN2 = 14;
static constexpr uint8_t PIN_PWMB = 8;

// Tombol BOOT onboard ESP32-S3 (active LOW) untuk arm/disarm cepat di meja uji
static constexpr uint8_t PIN_BOOT_BTN = 0;

// Modul 2: 20 kHz LEDC PWM 8-bit agar motor N20 halus & bebas bunyi dengung
static constexpr uint32_t PWM_FREQ_HZ = 20000;
static constexpr uint8_t PWM_RES_BITS = 8;

// Modul 4: Penjadwalan deterministik 200 Hz (dt = 5 ms) + watchdog & failsafe remote
static constexpr uint32_t CONTROL_FREQ_HZ = 200;
static constexpr uint32_t CONTROL_PERIOD_US = 1000000UL / CONTROL_FREQ_HZ;
static constexpr float CONTROL_DT = 1.0f / static_cast<float>(CONTROL_FREQ_HZ);
static constexpr uint32_t REMOTE_TIMEOUT_MS = 500;
static constexpr uint32_t SERIAL_TELEM_MS = 50;

// Parameter tuning yang dapat diubah live via web/serial & disimpan ke NVS
struct TuningConfig {
    float kp = 24.0f;
    float ki = 15.0f;
    float kd = 0.65f;
    float setpoint = 0.0f;       // Sudut keseimbangan mekanis (derajat)
    float alpha = 0.980f;        // Bobot gyro Complementary Filter
    int16_t minPwm = 28;         // Kompensasi deadzone gesekan motor N20
    int16_t maxPwm = 200;        // Batas aman motor 6V pada baterai 2S (7.4V-8.4V)
    float trimLeft = 1.00f;      // Pengali keseimbangan motor kiri
    float trimRight = 1.00f;     // Pengali keseimbangan motor kanan
    float fallLimit = 40.0f;     // Cut-off motor jika miring melebihi batas (derajat)
    float integralLimit = 45.0f;
    float maxMoveAngle = 1.5f;   // Offset sudut saat maju/mundur via remote (derajat)
    float maxTurnPwm = 45.0f;    // Selisih PWM diferensial saat belok
    bool useAxisX = false;       // false = pitch sumbu Y (atan2(-ax, az)), true = sumbu X
    bool invertImu = false;      // Balik tanda sudut & gyro sesuai arah pasang GY-6500
    bool invertLeft = false;
    bool invertRight = false;
    bool armed = true;
    float gyroBiasX = 0.0f;
    float gyroBiasY = 0.0f;
    float gyroBiasZ = 0.0f;
};
