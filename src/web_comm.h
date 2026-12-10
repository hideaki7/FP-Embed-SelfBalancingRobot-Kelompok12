#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "config.h"
#include "control.h"
#include "imu.h"
#include "web_ui.h"

struct SharedContext {
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    TuningConfig cfg;
    ControlState state;
    RemoteInput remote;
    uint32_t loopHz = 0;
    volatile bool reqSaveNvs = false;
    volatile bool reqResetNvs = false;
    volatile bool reqCalGyro = false;
};

static WebServer g_server(80);

inline bool applyTuningParam(TuningConfig &cfg, const String &k, const String &v) {
    float fv = v.toFloat();
    int iv = v.toInt();
    bool bv = (v == "1" || v == "true" || v == "TRUE");

    if      (k == "kp")           cfg.kp = clampFloat(fv, 0.0f, 200.0f);
    else if (k == "ki")           cfg.ki = clampFloat(fv, 0.0f, 1000.0f);
    else if (k == "kd")           cfg.kd = clampFloat(fv, 0.0f, 20.0f);
    else if (k == "setpoint")     cfg.setpoint = clampFloat(fv, -20.0f, 20.0f);
    else if (k == "alpha")        cfg.alpha = clampFloat(fv, 0.80f, 0.999f);
    else if (k == "minPwm")       cfg.minPwm = static_cast<int16_t>(clampFloat(static_cast<float>(iv), 0.0f, 120.0f));
    else if (k == "maxPwm")       cfg.maxPwm = static_cast<int16_t>(clampFloat(static_cast<float>(iv), 30.0f, 255.0f));
    else if (k == "trimLeft")     cfg.trimLeft = clampFloat(fv, 0.5f, 1.5f);
    else if (k == "trimRight")    cfg.trimRight = clampFloat(fv, 0.5f, 1.5f);
    else if (k == "fallLimit")    cfg.fallLimit = clampFloat(fv, 10.0f, 80.0f);
    else if (k == "maxMoveAngle") cfg.maxMoveAngle = clampFloat(fv, 0.05f, 10.0f);
    else if (k == "maxTurnPwm")   cfg.maxTurnPwm = clampFloat(fv, 5.0f, 150.0f);
    else if (k == "useAxisX")     cfg.useAxisX = bv;
    else if (k == "invertImu")    cfg.invertImu = bv;
    else if (k == "invertLeft")   cfg.invertLeft = bv;
    else if (k == "invertRight")  cfg.invertRight = bv;
    else if (k == "armed")        cfg.armed = bv;
    else return false;
    return true;
}

inline String buildStateJson(const TuningConfig &cfg, const ControlState &st, uint32_t loopHz) {
    char buf[512];
    snprintf(
        buf, sizeof(buf),
        "{\"raw\":%.2f,\"angle\":%.2f,\"gyro\":%.2f,\"target\":%.2f,"
        "\"pwmL\":%d,\"pwmR\":%d,\"fallen\":%s,\"armed\":%s,"
        "\"hz\":%lu,\"whoAmI\":%u,\"cfg\":{"
        "\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f,\"setpoint\":%.3f,\"alpha\":%.4f,"
        "\"minPwm\":%d,\"maxPwm\":%d,\"trimLeft\":%.3f,\"trimRight\":%.3f,"
        "\"fallLimit\":%.2f,\"maxMoveAngle\":%.2f,\"maxTurnPwm\":%.2f,"
        "\"useAxisX\":%s,\"invertImu\":%s,\"invertLeft\":%s,\"invertRight\":%s,\"armed\":%s}}",
        st.rawAngle, st.filteredAngle, st.gyroRate, st.targetAngle,
        static_cast<int>(st.pwmLeft), static_cast<int>(st.pwmRight),
        st.fallen ? "true" : "false", cfg.armed ? "true" : "false",
        static_cast<unsigned long>(loopHz), static_cast<unsigned>(imuGetWhoAmI()),
        cfg.kp, cfg.ki, cfg.kd, cfg.setpoint, cfg.alpha,
        static_cast<int>(cfg.minPwm), static_cast<int>(cfg.maxPwm),
        cfg.trimLeft, cfg.trimRight, cfg.fallLimit, cfg.maxMoveAngle, cfg.maxTurnPwm,
        cfg.useAxisX ? "true" : "false", cfg.invertImu ? "true" : "false",
        cfg.invertLeft ? "true" : "false", cfg.invertRight ? "true" : "false",
        cfg.armed ? "true" : "false"
    );
    return String(buf);
}

inline void handleActionOp(SharedContext &ctx, const String &op) {
    if (op == "save") {
        ctx.reqSaveNvs = true;
    } else if (op == "reset") {
        ctx.reqResetNvs = true;
    } else if (op == "cal_gyro") {
        ctx.reqCalGyro = true;
    } else if (op == "zero_setpoint") {
        portENTER_CRITICAL(&ctx.mux);
        ctx.cfg.setpoint = clampFloat(ctx.state.filteredAngle, -20.0f, 20.0f);
        portEXIT_CRITICAL(&ctx.mux);
    }
}

inline void webCommInit(SharedContext &ctx) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);

    g_server.enableCORS(true);

    g_server.on("/", HTTP_GET, []() {
        g_server.send_P(200, "text/html", WEB_UI_HTML);
    });

    g_server.on("/api/state", HTTP_GET, [&ctx]() {
        TuningConfig cfgSnap;
        ControlState stSnap;
        uint32_t hz = 0;
        portENTER_CRITICAL(&ctx.mux);
        cfgSnap = ctx.cfg;
        stSnap = ctx.state;
        hz = ctx.loopHz;
        portEXIT_CRITICAL(&ctx.mux);
        g_server.send(200, "application/json", buildStateJson(cfgSnap, stSnap, hz));
    });

    g_server.on("/api/tune", HTTP_POST, [&ctx]() {
        portENTER_CRITICAL(&ctx.mux);
        for (int i = 0; i < g_server.args(); ++i) {
            applyTuningParam(ctx.cfg, g_server.argName(i), g_server.arg(i));
        }
        portEXIT_CRITICAL(&ctx.mux);
        g_server.send(200, "application/json", "{\"ok\":true}");
    });

    g_server.on("/api/cmd", HTTP_POST, [&ctx]() {
        float m = g_server.hasArg("move") ? g_server.arg("move").toFloat() : 0.0f;
        float t = g_server.hasArg("turn") ? g_server.arg("turn").toFloat() : 0.0f;
        portENTER_CRITICAL(&ctx.mux);
        ctx.remote.move = clampFloat(m, -1.0f, 1.0f);
        ctx.remote.turn = clampFloat(t, -1.0f, 1.0f);
        ctx.remote.lastUpdateMs = millis();
        portEXIT_CRITICAL(&ctx.mux);
        g_server.send(200, "application/json", "{\"ok\":true}");
    });

    g_server.on("/api/action", HTTP_POST, [&ctx]() {
        String op = g_server.arg("op");
        handleActionOp(ctx, op);
        if (op == "reset") {
            delay(30); // Tunggu Core 1 reset struct cfg sebelum kirim balik
        }
        TuningConfig cfgSnap;
        ControlState stSnap;
        uint32_t hz = 0;
        portENTER_CRITICAL(&ctx.mux);
        cfgSnap = ctx.cfg;
        stSnap = ctx.state;
        hz = ctx.loopHz;
        portEXIT_CRITICAL(&ctx.mux);
        g_server.send(200, "application/json", buildStateJson(cfgSnap, stSnap, hz));
    });

    g_server.onNotFound([]() {
        if (g_server.method() == HTTP_OPTIONS) {
            g_server.sendHeader("Access-Control-Allow-Methods", "GET,POST,OPTIONS");
            g_server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
            g_server.send(204);
        } else {
            g_server.send(404, "text/plain", "Not Found");
        }
    });

    g_server.begin();
    Serial.printf("SoftAP aktif: SSID=%s PASS=%s IP=%s\n",
                  WIFI_AP_SSID, WIFI_AP_PASS, WiFi.softAPIP().toString().c_str());
}

inline void processSerialCommand(SharedContext &ctx, const String &line) {
    if (line == "GET") {
        TuningConfig cfgSnap;
        ControlState stSnap;
        uint32_t hz = 0;
        portENTER_CRITICAL(&ctx.mux);
        cfgSnap = ctx.cfg;
        stSnap = ctx.state;
        hz = ctx.loopHz;
        portEXIT_CRITICAL(&ctx.mux);
        Serial.print("@STATE:");
        Serial.println(buildStateJson(cfgSnap, stSnap, hz));
        return;
    }
    if (line.startsWith("SET ")) {
        String rest = line.substring(4);
        portENTER_CRITICAL(&ctx.mux);
        int pos = 0;
        while (pos < rest.length()) {
            int sp = rest.indexOf(' ', pos);
            String tok = (sp < 0) ? rest.substring(pos) : rest.substring(pos, sp);
            int eq = tok.indexOf('=');
            if (eq > 0) {
                applyTuningParam(ctx.cfg, tok.substring(0, eq), tok.substring(eq + 1));
            }
            if (sp < 0) break;
            pos = sp + 1;
        }
        portEXIT_CRITICAL(&ctx.mux);
        Serial.println("@MSG:Tuning diperbarui via Serial.");
        return;
    }
    if (line.startsWith("CMD ")) {
        float m = 0.0f, t = 0.0f;
        int mIdx = line.indexOf("move=");
        int tIdx = line.indexOf("turn=");
        if (mIdx >= 0) m = line.substring(mIdx + 5).toFloat();
        if (tIdx >= 0) t = line.substring(tIdx + 5).toFloat();
        portENTER_CRITICAL(&ctx.mux);
        ctx.remote.move = clampFloat(m, -1.0f, 1.0f);
        ctx.remote.turn = clampFloat(t, -1.0f, 1.0f);
        ctx.remote.lastUpdateMs = millis();
        portEXIT_CRITICAL(&ctx.mux);
        return;
    }
    if (line.startsWith("ACT ")) {
        String op = line.substring(4);
        op.trim();
        handleActionOp(ctx, op);
        Serial.print("@MSG:Aksi dijalankan -> ");
        Serial.println(op);
    }
}

inline void webCommTick(SharedContext &ctx) {
    g_server.handleClient();

    static String rxBuf;
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\n' || c == '\r') {
            rxBuf.trim();
            if (rxBuf.length() > 0) {
                processSerialCommand(ctx, rxBuf);
                rxBuf = "";
            }
        } else if (rxBuf.length() < 256) {
            rxBuf += c;
        }
    }

    static uint32_t lastTelemMs = 0;
    uint32_t now = millis();
    if (now - lastTelemMs >= SERIAL_TELEM_MS && Serial.availableForWrite() >= 64) {
        lastTelemMs = now;
        ControlState stSnap;
        portENTER_CRITICAL(&ctx.mux);
        stSnap = ctx.state;
        portEXIT_CRITICAL(&ctx.mux);
        float avgPwm = 0.5f * static_cast<float>(stSnap.pwmLeft + stSnap.pwmRight);
        Serial.printf("raw:%.2f,angle:%.2f,setpoint:%.2f,pwm:%.1f\n",
                      stSnap.rawAngle, stSnap.filteredAngle, stSnap.targetAngle, avgPwm);
    }
}
