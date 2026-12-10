#pragma once
#include <Preferences.h>
#include "config.h"

static constexpr const char *NVS_NAMESPACE = "sbr12";

inline void loadConfig(TuningConfig &cfg) {
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, true)) {
        return;
    }
    if (prefs.isKey("kp")) {
        cfg.kp            = prefs.getFloat("kp", cfg.kp);
        cfg.ki            = prefs.getFloat("ki", cfg.ki);
        cfg.kd            = prefs.getFloat("kd", cfg.kd);
        cfg.setpoint      = prefs.getFloat("setpoint", cfg.setpoint);
        cfg.alpha         = prefs.getFloat("alpha", cfg.alpha);
        cfg.minPwm        = prefs.getShort("minPwm", cfg.minPwm);
        cfg.maxPwm        = prefs.getShort("maxPwm", cfg.maxPwm);
        cfg.trimLeft      = prefs.getFloat("trimL", cfg.trimLeft);
        cfg.trimRight     = prefs.getFloat("trimR", cfg.trimRight);
        cfg.fallLimit     = prefs.getFloat("fallLim", cfg.fallLimit);
        cfg.integralLimit = prefs.getFloat("intLim", cfg.integralLimit);
        cfg.maxMoveAngle  = prefs.getFloat("maxMove", cfg.maxMoveAngle);
        cfg.maxTurnPwm    = prefs.getFloat("maxTurn", cfg.maxTurnPwm);
        cfg.useAxisX      = prefs.getBool("axisX", cfg.useAxisX);
        cfg.invertImu     = prefs.getBool("invImu", cfg.invertImu);
        cfg.invertLeft    = prefs.getBool("invL", cfg.invertLeft);
        cfg.invertRight   = prefs.getBool("invR", cfg.invertRight);
        cfg.armed         = prefs.getBool("armed", cfg.armed);
        cfg.gyroBiasX     = prefs.getFloat("biasX", cfg.gyroBiasX);
        cfg.gyroBiasY     = prefs.getFloat("biasY", cfg.gyroBiasY);
        cfg.gyroBiasZ     = prefs.getFloat("biasZ", cfg.gyroBiasZ);
    }
    prefs.end();
}

inline bool saveConfig(const TuningConfig &cfg) {
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, false)) {
        return false;
    }
    prefs.putFloat("kp", cfg.kp);
    prefs.putFloat("ki", cfg.ki);
    prefs.putFloat("kd", cfg.kd);
    prefs.putFloat("setpoint", cfg.setpoint);
    prefs.putFloat("alpha", cfg.alpha);
    prefs.putShort("minPwm", cfg.minPwm);
    prefs.putShort("maxPwm", cfg.maxPwm);
    prefs.putFloat("trimL", cfg.trimLeft);
    prefs.putFloat("trimR", cfg.trimRight);
    prefs.putFloat("fallLim", cfg.fallLimit);
    prefs.putFloat("intLim", cfg.integralLimit);
    prefs.putFloat("maxMove", cfg.maxMoveAngle);
    prefs.putFloat("maxTurn", cfg.maxTurnPwm);
    prefs.putBool("axisX", cfg.useAxisX);
    prefs.putBool("invImu", cfg.invertImu);
    prefs.putBool("invL", cfg.invertLeft);
    prefs.putBool("invR", cfg.invertRight);
    prefs.putBool("armed", cfg.armed);
    prefs.putFloat("biasX", cfg.gyroBiasX);
    prefs.putFloat("biasY", cfg.gyroBiasY);
    prefs.putFloat("biasZ", cfg.gyroBiasZ);
    prefs.end();
    return true;
}

inline void resetConfig(TuningConfig &cfg) {
    cfg = TuningConfig{};
    Preferences prefs;
    if (prefs.begin(NVS_NAMESPACE, false)) {
        prefs.clear();
        prefs.end();
    }
}
