#include <cassert>
#include <cmath>
#include <iostream>
#include "control.h"

int main() {
    TuningConfig cfg;
    ControlState st;

    // 1. Complementary filter seeds on first sample & blends accel + gyro
    controlStep(st, cfg, 10.0f, 0.0f, 0.0f, 0.0f, CONTROL_DT);
    assert(std::fabs(st.filteredAngle - 10.0f) < 1e-4f);
    assert(st.pwmLeft > 0 && st.pwmRight > 0); // Forward lean -> forward PWM

    // 2. Soft deadzone ramp & maxPwm cap
    assert(applyDeadzoneAndClamp(1.2f, 1.0f, 28, 200) == 0);
    assert(applyDeadzoneAndClamp(11.5f, 1.0f, 28, 200) == 26); // 11.5 + 0.5 * 28 = 25.5 -> 26
    assert(applyDeadzoneAndClamp(25.0f, 1.0f, 28, 200) == 53);
    assert(applyDeadzoneAndClamp(-25.0f, 1.0f, 28, 200) == -53);
    assert(applyDeadzoneAndClamp(500.0f, 1.0f, 28, 200) == 200);
    assert(applyDeadzoneAndClamp(-500.0f, 1.0f, 28, 200) == -200);

    // 3. Integral anti-windup clamp
    for (int i = 0; i < 400; ++i) {
        controlStep(st, cfg, 25.0f, 0.0f, 0.0f, 0.0f, CONTROL_DT);
    }
    assert(st.integral <= cfg.integralLimit + 1e-4f);

    // 4. Fall protection cuts motors above fallLimit (40 deg) and auto-recovers below 5 deg
    controlStep(st, cfg, 50.0f, 0.0f, 0.0f, 0.0f, CONTROL_DT);
    // Feed enough steps for complementary filter to cross 40 deg
    for (int i = 0; i < 300; ++i) {
        controlStep(st, cfg, 50.0f, 0.0f, 0.0f, 0.0f, CONTROL_DT);
    }
    assert(st.fallen);
    assert(st.pwmLeft == 0 && st.pwmRight == 0);
    assert(st.integral == 0.0f);

    // Still fallen at 10 deg (must be < 5 deg to recover)
    st.filteredAngle = 10.0f;
    controlStep(st, cfg, 10.0f, 0.0f, 0.0f, 0.0f, CONTROL_DT);
    assert(st.fallen);
    assert(st.pwmLeft == 0 && st.pwmRight == 0);

    // Upright < 5 deg clears fallen state
    st.filteredAngle = 1.0f;
    controlStep(st, cfg, 1.0f, 0.0f, 0.0f, 0.0f, CONTROL_DT);
    assert(!st.fallen);

    // 5. Differential steering: positive turn (KANAN) decreases left PWM relative to right PWM
    ControlState stTurn;
    controlStep(stTurn, cfg, 0.0f, 0.0f, 0.0f, 1.0f, CONTROL_DT);
    assert(stTurn.pwmLeft < stTurn.pwmRight);

    // 6. Disarmed state zeros outputs regardless of angle
    TuningConfig disarmedCfg = cfg;
    disarmedCfg.armed = false;
    controlStep(stTurn, disarmedCfg, 15.0f, 5.0f, 1.0f, 1.0f, CONTROL_DT);
    assert(stTurn.pwmLeft == 0 && stTurn.pwmRight == 0);

    // 7. Stationary setpoint consistency: targetAngle stays locked to setpoint when cmdMove == 0
    ControlState stFixed;
    for (int i = 0; i < 100; ++i) {
        controlStep(stFixed, cfg, 5.0f, 0.0f, 0.0f, 0.0f, CONTROL_DT);
        assert(std::fabs(stFixed.targetAngle - cfg.setpoint) < 1e-6f);
    }

    // 8. Remote forward/reverse smoothly shifts targetAngle toward setpoint +- maxMoveAngle and returns on release
    ControlState stDrive;
    for (int i = 0; i < 60; ++i) {
        controlStep(stDrive, cfg, 0.0f, 0.0f, 1.0f, 0.0f, CONTROL_DT);
    }
    assert(stDrive.targetAngle > cfg.setpoint + 0.8f * cfg.maxMoveAngle);
    for (int i = 0; i < 120; ++i) {
        controlStep(stDrive, cfg, 0.0f, 0.0f, 0.0f, 0.0f, CONTROL_DT);
    }
    assert(std::fabs(stDrive.targetAngle - cfg.setpoint) < 0.05f);

    std::cout << "ALL CONTROL SELF-CHECKS PASSED\n";
    return 0;
}
