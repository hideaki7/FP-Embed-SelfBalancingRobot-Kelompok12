#include <Arduino.h>
#include "config.h"
#include "motor.h"

// Uji terpisah (Modul 2): Cek polaritas arah motor L/R dan cari nilai deadzone (minPwm)
static void printHelp() {
    Serial.println("\n=== TEST PWM MOTOR TB6612FNG (N20 6V) ===");
    Serial.println("Perintah Serial (115200 baud):");
    Serial.println("  L+       : Motor kiri maju  (PWM +100)");
    Serial.println("  L-       : Motor kiri mundur(PWM -100)");
    Serial.println("  R+       : Motor kanan maju (PWM +100)");
    Serial.println("  R-       : Motor kanan mundur(PWM -100)");
    Serial.println("  DEADZONE : Sapu PWM 10..80 step 5 untuk cek ambang gerak roda");
    Serial.println("  STOP     : Hentikan kedua motor");
}

void setup() {
    Serial.begin(115200);
    delay(800);
    motorInit();
    motorStop();
    printHelp();
}

void runDeadzoneSweep() {
    Serial.println("Memulai sweep deadzone kedua motor maju (PWM 10 -> 80)...");
    motorEnable(true);
    for (int16_t pwm = 10; pwm <= 80; pwm += 5) {
        Serial.printf("PWM = %d (amati apakah kedua roda mulai berputar lancar)\n", pwm);
        motorWrite(pwm, pwm, false, false);
        delay(800);
        if (Serial.available() > 0) {
            break;
        }
    }
    motorStop();
    Serial.println("Sweep selesai, motor dihentikan.");
}

void loop() {
    if (!Serial.available()) {
        delay(20);
        return;
    }
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "L+") {
        motorEnable(true);
        motorWrite(100, 0, false, false);
        Serial.println("Motor Kiri MAJU (PWM 100)");
    } else if (cmd == "L-") {
        motorEnable(true);
        motorWrite(-100, 0, false, false);
        Serial.println("Motor Kiri MUNDUR (PWM -100)");
    } else if (cmd == "R+") {
        motorEnable(true);
        motorWrite(0, 100, false, false);
        Serial.println("Motor Kanan MAJU (PWM 100)");
    } else if (cmd == "R-") {
        motorEnable(true);
        motorWrite(0, -100, false, false);
        Serial.println("Motor Kanan MUNDUR (PWM -100)");
    } else if (cmd == "DEADZONE") {
        runDeadzoneSweep();
    } else if (cmd == "STOP") {
        motorStop();
        Serial.println("STOP (STBY LOW)");
    } else if (cmd.length() > 0) {
        printHelp();
    }
}
