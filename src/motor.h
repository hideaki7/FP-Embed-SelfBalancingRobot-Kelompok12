#pragma once
#include <Arduino.h>
#include "config.h"

// Modul 1 & 2: Driver TB6612FNG Dual H-Bridge via GPIO & LEDC PWM 20 kHz (Arduino-ESP32 3.x)
inline void motorInit() {
    const uint8_t dirPins[5] = {PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2, PIN_STBY};
    for (uint8_t pin : dirPins) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    ledcAttach(PIN_PWMA, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttach(PIN_PWMB, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcWrite(PIN_PWMA, 0);
    ledcWrite(PIN_PWMB, 0);
}

inline void motorEnable(bool enable) {
    digitalWrite(PIN_STBY, enable ? HIGH : LOW);
}

inline void motorSetChannel(uint8_t pinIn1, uint8_t pinIn2, uint8_t pinPwm, int16_t pwm) {
    if (pwm == 0) {
        digitalWrite(pinIn1, HIGH);
        digitalWrite(pinIn2, HIGH); // Short brake
        ledcWrite(pinPwm, 0);
        return;
    }
    bool forward = (pwm > 0);
    digitalWrite(pinIn1, forward ? HIGH : LOW);
    digitalWrite(pinIn2, forward ? LOW : HIGH);
    uint32_t duty = static_cast<uint32_t>(forward ? pwm : -pwm);
    if (duty > 255) {
        duty = 255;
    }
    ledcWrite(pinPwm, duty);
}

inline void motorWrite(int16_t pwmLeft, int16_t pwmRight, bool invertLeft, bool invertRight) {
    int16_t left = invertLeft ? -pwmLeft : pwmLeft;
    int16_t right = invertRight ? -pwmRight : pwmRight;
    motorSetChannel(PIN_AIN1, PIN_AIN2, PIN_PWMA, left);
    motorSetChannel(PIN_BIN1, PIN_BIN2, PIN_PWMB, right);
}

inline void motorStop() {
    motorEnable(false);
    ledcWrite(PIN_PWMA, 0);
    ledcWrite(PIN_PWMB, 0);
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
}
