#include <Arduino.h>
#include <esp_task_wdt.h>
#include "config.h"
#include "control.h"
#include "imu.h"
#include "motor.h"
#include "storage.h"
#include "web_comm.h"

static SharedContext g_ctx;
static TaskHandle_t g_controlTaskHandle = nullptr;
static hw_timer_t *g_loopTimer = nullptr;

// Modul 4: Hardware timer ISR pada 200 Hz membangunkan task kendali Core 1 secara deterministik
void ARDUINO_ISR_ATTR onControlTimer() {
    BaseType_t woken = pdFALSE;
    if (g_controlTaskHandle != nullptr) {
        vTaskNotifyGiveFromISR(g_controlTaskHandle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void initControlWatchdog() {
    esp_task_wdt_config_t twdtCfg = {
        .timeout_ms = 1500,
        .idle_core_mask = 0,
        .trigger_panic = true
    };
    if (esp_task_wdt_status(NULL) == ESP_ERR_INVALID_STATE) {
        esp_task_wdt_init(&twdtCfg);
    } else {
        esp_task_wdt_reconfigure(&twdtCfg);
    }
    esp_task_wdt_add(NULL);
}

// Modul 4 & 5: Control loop 200 Hz di Core 1 dengan proteksi Task Watchdog
void controlTask(void * /*pv*/) {
    initControlWatchdog();

    ControlState localState;
    uint32_t tickCount = 0;
    uint32_t lastHzMs = millis();

    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        esp_task_wdt_reset();

        // Tangani request NVS / Kalibrasi dengan motor dimatikan sejenak agar aman dari flash stall
        if (g_ctx.reqSaveNvs) {
            g_ctx.reqSaveNvs = false;
            motorStop();
            TuningConfig cfgSnap;
            portENTER_CRITICAL(&g_ctx.mux);
            cfgSnap = g_ctx.cfg;
            portEXIT_CRITICAL(&g_ctx.mux);
            saveConfig(cfgSnap);
            esp_task_wdt_reset();
        }
        if (g_ctx.reqResetNvs) {
            g_ctx.reqResetNvs = false;
            motorStop();
            TuningConfig fresh;
            resetConfig(fresh);
            portENTER_CRITICAL(&g_ctx.mux);
            g_ctx.cfg = fresh;
            portEXIT_CRITICAL(&g_ctx.mux);
            controlReset(localState);
            esp_task_wdt_reset();
        }
        if (g_ctx.reqCalGyro) {
            g_ctx.reqCalGyro = false;
            motorStop();
            TuningConfig cfgSnap;
            portENTER_CRITICAL(&g_ctx.mux);
            cfgSnap = g_ctx.cfg;
            portEXIT_CRITICAL(&g_ctx.mux);
            esp_task_wdt_reset();
            if (imuCalibrateGyro(cfgSnap, 150)) {
                esp_task_wdt_reset();
                portENTER_CRITICAL(&g_ctx.mux);
                g_ctx.cfg.gyroBiasX = cfgSnap.gyroBiasX;
                g_ctx.cfg.gyroBiasY = cfgSnap.gyroBiasY;
                g_ctx.cfg.gyroBiasZ = cfgSnap.gyroBiasZ;
                portEXIT_CRITICAL(&g_ctx.mux);
                saveConfig(cfgSnap);
            }
            esp_task_wdt_reset();
            continue;
        }

        ImuSample sample;
        if (!imuRead(sample)) {
            motorStop();
            continue;
        }

        TuningConfig cfgSnap;
        RemoteInput remSnap;
        portENTER_CRITICAL(&g_ctx.mux);
        cfgSnap = g_ctx.cfg;
        remSnap = g_ctx.remote;
        portEXIT_CRITICAL(&g_ctx.mux);

        // Failsafe remote: nolkan perintah jika tidak ada update > 500 ms
        float cmdMove = 0.0f;
        float cmdTurn = 0.0f;
        if (millis() - remSnap.lastUpdateMs <= REMOTE_TIMEOUT_MS) {
            cmdMove = remSnap.move;
            cmdTurn = remSnap.turn;
        }

        float accelAngle = 0.0f;
        float gyroRate = 0.0f;
        imuExtractPitch(sample, cfgSnap, accelAngle, gyroRate);

        controlStep(localState, cfgSnap, accelAngle, gyroRate, cmdMove, cmdTurn, CONTROL_DT);

        if (!cfgSnap.armed || localState.fallen) {
            motorStop();
        } else {
            motorEnable(true);
            motorWrite(localState.pwmLeft, localState.pwmRight, cfgSnap.invertLeft, cfgSnap.invertRight);
        }

        ++tickCount;
        uint32_t nowMs = millis();
        uint32_t newHz = 0;
        if (nowMs - lastHzMs >= 1000) {
            newHz = tickCount;
            tickCount = 0;
            lastHzMs = nowMs;
        }

        portENTER_CRITICAL(&g_ctx.mux);
        g_ctx.state = localState;
        if (newHz > 0) {
            g_ctx.loopHz = newHz;
        }
        portEXIT_CRITICAL(&g_ctx.mux);
    }
}

// Modul 1 & 3: Komunikasi Wi-Fi WebServer, Serial, dan tombol BOOT (Core 0)
void commTask(void * /*pv*/) {
    webCommInit(g_ctx);
    pinMode(PIN_BOOT_BTN, INPUT_PULLUP);
    bool lastBtn = HIGH;
    uint32_t lastDebounceMs = 0;

    while (true) {
        webCommTick(g_ctx);

        bool btn = digitalRead(PIN_BOOT_BTN);
        if (btn == LOW && lastBtn == HIGH && (millis() - lastDebounceMs > 250)) {
            lastDebounceMs = millis();
            portENTER_CRITICAL(&g_ctx.mux);
            g_ctx.cfg.armed = !g_ctx.cfg.armed;
            portEXIT_CRITICAL(&g_ctx.mux);
        }
        lastBtn = btn;

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);

    motorInit();
    motorStop();

    loadConfig(g_ctx.cfg);

    uint8_t whoAmI = 0;
    if (!imuInit(whoAmI)) {
        Serial.println("ERROR: IMU MPU6500 tidak terdeteksi di I2C (GPIO 8/9). Periksa wiring!");
    } else {
        Serial.printf("IMU siap. Addr=0x%02X WHO_AM_I=0x%02X\n", imuGetAddress(), whoAmI);
        if (imuCalibrateGyro(g_ctx.cfg, 300)) {
            Serial.printf("Kalibrasi gyro OK: biasX=%.2f biasY=%.2f\n",
                          g_ctx.cfg.gyroBiasX, g_ctx.cfg.gyroBiasY);
        } else {
            Serial.println("Robot bergerak saat start, memakai bias gyro tersimpan di NVS.");
        }
    }

    xTaskCreatePinnedToCore(commTask, "commTask", 8192, nullptr, 2, nullptr, 0);
    xTaskCreatePinnedToCore(controlTask, "controlTask", 4096, nullptr, 20, &g_controlTaskHandle, 1);

    // Timer 1 MHz dengan alarm autoreload tiap 5000 us = 200 Hz (API Arduino-ESP32 3.x)
    g_loopTimer = timerBegin(1000000);
    timerAttachInterrupt(g_loopTimer, &onControlTimer);
    timerAlarm(g_loopTimer, CONTROL_PERIOD_US, true, 0);
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
