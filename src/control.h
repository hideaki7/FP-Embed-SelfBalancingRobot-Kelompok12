#pragma once
#include <cmath>
#include <stdint.h>
#include "config.h"

struct ControlState {
    float filteredAngle = 0.0f;
    float rawAngle = 0.0f;
    float gyroRate = 0.0f;
    float targetAngle = 0.0f;
    float smoothedMove = 0.0f;
    float integral = 0.0f;
    float pidOut = 0.0f;
    int16_t pwmLeft = 0;
    int16_t pwmRight = 0;
    bool fallen = false;
    bool initialized = false;
};

struct RemoteInput {
    float move = 0.0f;          // -1.0 (mundur) .. +1.0 (maju)
    float turn = 0.0f;          // -1.0 (kiri)   .. +1.0 (kanan)
    uint32_t lastUpdateMs = 0;
};

inline float clampFloat(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline void controlReset(ControlState &st) {
    st.smoothedMove = 0.0f;
    st.integral = 0.0f;
    st.pidOut = 0.0f;
    st.pwmLeft = 0;
    st.pwmRight = 0;
}

// Modul 2: Kompensasi deadzone halus (soft ramp lebar) agar tidak menyentak sasis di dekat 0 deg
inline int16_t applyDeadzoneAndClamp(float cmd, float trim, int16_t minPwm, int16_t maxPwm) {
    float val = cmd * trim;
    float absVal = std::fabs(val);
    if (absVal < 1.5f) {
        return 0;
    }
    int16_t limit = (maxPwm < 0) ? 0 : (maxPwm > 255 ? 255 : maxPwm);
    int16_t dz = (minPwm < 0) ? 0 : (minPwm > limit ? limit : minPwm);
    // Ramp kompensasi deadzone secara linear di rentang |val| = 1.5..21.5 untuk redam limit-cycle
    float ramp = clampFloat((absVal - 1.5f) / 20.0f, 0.0f, 1.0f);
    float mag = absVal + ramp * static_cast<float>(dz);
    float out = (val > 0.0f) ? mag : -mag;
    out = clampFloat(out, static_cast<float>(-limit), static_cast<float>(limit));
    return static_cast<int16_t>(std::lround(out));
}

// Modul 5: Complementary Filter + PID (derivative on measurement) + proteksi jatuh
inline void controlStep(
    ControlState &st,
    const TuningConfig &cfg,
    float accelAngleDeg,
    float gyroRateDps,
    float cmdMove,
    float cmdTurn,
    float dt
) {
    st.rawAngle = accelAngleDeg;
    st.gyroRate = gyroRateDps;

    if (!st.initialized) {
        st.filteredAngle = accelAngleDeg;
        st.initialized = true;
    } else {
        st.filteredAngle = cfg.alpha * (st.filteredAngle + gyroRateDps * dt) +
                           (1.0f - cfg.alpha) * accelAngleDeg;
    }

    float tiltFromBase = std::fabs(st.filteredAngle - cfg.setpoint);

    if (!cfg.armed) {
        st.fallen = false;
        st.targetAngle = cfg.setpoint;
        controlReset(st);
        return;
    }

    if (st.fallen) {
        // Auto-recovery saat robot didirikan kembali mendekati vertikal
        if (tiltFromBase < 5.0f) {
            st.fallen = false;
            controlReset(st);
        } else {
            st.targetAngle = cfg.setpoint;
            controlReset(st);
            return;
        }
    }

    if (tiltFromBase > cfg.fallLimit) {
        st.fallen = true;
        st.targetAngle = cfg.setpoint;
        controlReset(st);
        return;
    }

    float clampedMove = clampFloat(cmdMove, -1.0f, 1.0f);
    float clampedTurn = clampFloat(cmdTurn, -1.0f, 1.0f);

    // Slew smoothing agar target sudut maju/mundur bergeser halus tanpa menyentak
    st.smoothedMove += 0.05f * (clampedMove * cfg.maxMoveAngle - st.smoothedMove);
    st.targetAngle = cfg.setpoint + st.smoothedMove;

    float err = st.filteredAngle - st.targetAngle;

    // Anti-windup kondisional + decay ringan mencegah robot terus melesat maju setelah miring
    st.integral *= 0.996f;
    float rawPd = cfg.kp * err + st.integral + cfg.kd * gyroRateDps;
    if (std::fabs(rawPd) < static_cast<float>(cfg.maxPwm)) {
        st.integral = clampFloat(st.integral + cfg.ki * err * dt, -cfg.integralLimit, cfg.integralLimit);
    }

    // Derivative-on-measurement langsung pakai gyroRateDps (DLPF 41 Hz) agar bebas phase lag
    st.pidOut = cfg.kp * err + st.integral + cfg.kd * gyroRateDps;

    float turnPwm = -clampedTurn * cfg.maxTurnPwm;
    st.pwmLeft = applyDeadzoneAndClamp(st.pidOut + turnPwm, cfg.trimLeft, cfg.minPwm, cfg.maxPwm);
    st.pwmRight = applyDeadzoneAndClamp(st.pidOut - turnPwm, cfg.trimRight, cfg.minPwm, cfg.maxPwm);
}
