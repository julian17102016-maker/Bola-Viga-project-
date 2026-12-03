#include "Comunicacion.h"
#include <math.h>
#include <string.h>

Comunicacion::Comunicacion(
    Supervisor& supervisor,
    DualVL53L0X& sensors,
    MotorStepper& motor,
    SemaphoreHandle_t stateMutex
)
    : supervisor_(supervisor),
      sensors_(sensors),
      motor_(motor),
      stateMutex_(stateMutex),
      rxIdx_(0) {}

void Comunicacion::begin() {
    Serial.begin(SafetyCfg::SERIAL_BAUD);
    uint32_t t0 = millis();
    while (!Serial && (millis() - t0 < 1500)) {
        delay(10);
    }
}

void Comunicacion::sendStartup() {
    JsonDocument doc;
    doc["type"]        = "startup";
    doc["firmware"]    = "BallAndBeam-ESP32-3Ctrl-v1.1";
    doc["s1_ready"]    = sensors_.isSensor1Ready();
    doc["s2_ready"]    = sensors_.isSensor2Ready();
    doc["ctrl_id"]     = static_cast<uint8_t>(supervisor_.activeControllerId());
    doc["sp_src"]      = (supervisor_.setpointSource() == SetpointSource::SENSOR_2) ? "sensor2" : "gui";
    doc["ref_mm"]      = supervisor_.guiSetpointMm();
    doc["ts_ms"]       = PlantModel::SAMPLE_PERIOD_MS;
    doc["min_deg"]     = motor_.minAngleDeg();
    doc["max_deg"]     = motor_.maxAngleDeg();
    doc["u_max_deg"]   = motor_.uMaxDeg();
    doc["neutral_deg"] = motor_.neutralAngleDeg();
    serializeJson(doc, Serial);
    Serial.println();
}

void Comunicacion::pollSerialRx() {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;

        if (c == '\n') {
            if (rxIdx_ > 0) {
                rxBuf_[rxIdx_] = '\0';
                rxIdx_ = 0;
                handleLine(rxBuf_);
            }
        } else if (rxIdx_ < RX_BUF_SIZE - 1) {
            rxBuf_[rxIdx_++] = c;
        } else {
            rxIdx_ = 0;
            sendError("RX buffer overflow");
        }
    }
}

void Comunicacion::handleLine(const char* line) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, line);
    if (err) {
        sendError("JSON parse error");
        return;
    }
    dispatchCommand(doc);
}

void Comunicacion::dispatchCommand(JsonDocument& doc) {
    const char* cmd = doc["cmd"];
    if (!cmd) {
        sendError("Missing cmd field");
        return;
    }

    // Parada de emergencia con maxima prioridad antes de cualquier otro comando
    if (strcmp(cmd, "EMERGENCY_STOP") == 0) {
        if (xSemaphoreTake(stateMutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
            supervisor_.triggerEmergencyStop("Parada de emergencia solicitada desde GUI");
            supervisor_.notifySerialActivity(millis());
            xSemaphoreGive(stateMutex_);
        } else {
            // Incluso si el mutex estuviera ocupado, detener el motor de inmediato
            motor_.emergencyStop();
        }
        sendAck(cmd, true, "emergency stop active");
        return;
    }

    if (xSemaphoreTake(stateMutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
        sendError("State mutex timeout");
        return;
    }

    supervisor_.notifySerialActivity(millis());

    if (strcmp(cmd, "PING") == 0) {
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, true, "pong");
        return;
    }

    if (strcmp(cmd, "START_CONTROL") == 0) {
        bool ok = supervisor_.startControl();
        const char* msg = ok ? "control started" : supervisor_.lastFaultReason();
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, ok, msg);
        return;
    }

    if (strcmp(cmd, "STOP_CONTROL") == 0) {
        supervisor_.stopControl();
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, true, "control stopped");
        return;
    }

    if (strcmp(cmd, "CLEAR_ESTOP") == 0) {
        bool ok = supervisor_.clearEmergencyStop();
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, ok, ok ? "estop cleared" : "hardware estop active");
        return;
    }

    if (strcmp(cmd, "RESET_TESTS") == 0) {
        supervisor_.resetTests();
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, true, "tests reset");
        return;
    }

    if (strcmp(cmd, "SELECT_CONTROLLER") == 0) {
        int id = doc["id"] | 0;
        bool ok = supervisor_.selectController(static_cast<ControllerId>(id));
        if (ok) supervisor_.savePersistentConfig();
        const char* cname = ok ? Supervisor::controllerIdToStr(static_cast<ControllerId>(id)) : "invalid";
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, ok, cname);
        return;
    }

    if (strcmp(cmd, "SET_SETPOINT") == 0) {
        if (!doc["ref_mm"].isNull()) {
            supervisor_.setGuiSetpointMm(doc["ref_mm"].as<float>());
        }
        if (!doc["source"].isNull()) {
            const char* src = doc["source"];
            if (src && strcmp(src, "sensor2") == 0) {
                supervisor_.setSetpointSource(SetpointSource::SENSOR_2);
            } else {
                supervisor_.setSetpointSource(SetpointSource::GUI);
            }
        }
        supervisor_.savePersistentConfig();
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, true, "setpoint updated");
        return;
    }

    if (strcmp(cmd, "SET_PARAMS") == 0) {
        int cid = doc["controller"] | static_cast<int>(supervisor_.activeControllerId());
        bool ok = true;
        if (cid == 1) {
            auto& pid = supervisor_.pid();
            pid.setParams(
                doc["kp"] | pid.kp(),
                doc["ki"] | pid.ki(),
                doc["kd"] | pid.kd(),
                doc["N"]  | pid.N(),
                doc["kt"] | pid.kt()
            );
        } else if (cid == 2) {
            auto& lqi = supervisor_.lqi();
            lqi.setParams(
                doc["kx"] | lqi.kx(),
                doc["kv"] | lqi.kv(),
                doc["ki"] | lqi.ki(),
                doc["l1"] | lqi.l1(),
                doc["l2"] | lqi.l2(),
                doc["kt"] | lqi.kt()
            );
        } else if (cid == 3) {
            auto& smc = supervisor_.smc();
            smc.setParams(
                doc["lambda1"] | smc.lambda1(),
                doc["lambda2"] | smc.lambda2(),
                doc["ks"]      | smc.ks(),
                doc["kp_s"]    | smc.kpS(),
                doc["phi"]     | smc.phi()
            );
        } else {
            ok = false;
        }
        if (ok) supervisor_.savePersistentConfig();
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, ok, ok ? "params updated" : "invalid controller");
        return;
    }

    if (strcmp(cmd, "RESET_PARAMS") == 0) {
        int cid = doc["controller"] | static_cast<int>(supervisor_.activeControllerId());
        if (cid == 1) supervisor_.pid().restoreDefaults();
        else if (cid == 2) supervisor_.lqi().restoreDefaults();
        else if (cid == 3) supervisor_.smc().restoreDefaults();
        supervisor_.savePersistentConfig();
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, true, "default params restored");
        return;
    }

    if (strcmp(cmd, "SET_LIMITS") == 0) {
        float mn   = doc["min_deg"]   | motor_.minAngleDeg();
        float mx   = doc["max_deg"]   | motor_.maxAngleDeg();
        float sf   = doc["safe_deg"]  | motor_.safeAngleDeg();
        float umax = doc["u_max_deg"] | motor_.uMaxDeg();
        motor_.setLimitsDeg(mn, mx, sf, umax);
        supervisor_.syncControllerLimits();
        supervisor_.savePersistentConfig();
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, true, "limits updated");
        return;
    }

    if (strcmp(cmd, "SET_ZERO") == 0) {
        float neutral = doc["angle"] | motor_.neutralAngleDeg();
        motor_.setZeroAngleDeg(neutral);
        supervisor_.syncControllerLimits();
        supervisor_.savePersistentConfig();
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, true, "horizontal zero set");
        return;
    }

    if (strcmp(cmd, "SET_MOTOR_ENABLE") == 0) {
        bool en = doc["enabled"] | true;
        if (!en) supervisor_.stopControl();
        motor_.setEnabled(en);
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, true, en ? "motor enabled" : "motor free");
        return;
    }

    if (strcmp(cmd, "SET_FILTER") == 0) {
        if (!doc["alpha_pos"].isNull()) sensors_.setFilterAlphaPos(doc["alpha_pos"].as<float>());
        if (!doc["alpha_sp"].isNull())  sensors_.setFilterAlphaSetpoint(doc["alpha_sp"].as<float>());
        xSemaphoreGive(stateMutex_);
        sendAck(cmd, true, "filter updated");
        return;
    }

    if (strcmp(cmd, "GET_STATUS") == 0) {
        sendStatus();
        xSemaphoreGive(stateMutex_);
        return;
    }

    xSemaphoreGive(stateMutex_);
    sendError("Unknown command");
}

void Comunicacion::sendTelemetry(const TelemetryPacket& pkt) {
    JsonDocument doc;
    doc["type"]        = "telemetry";
    doc["ts_ms"]       = pkt.timestampMs;
    doc["ctrl_id"]     = pkt.controllerId;
    doc["state"]       = Supervisor::stateToStr(static_cast<PlantState>(pkt.plantState));
    doc["sp_src"]      = (pkt.setpointSource == static_cast<uint8_t>(SetpointSource::SENSOR_2)) ? "sensor2" : "gui";
    doc["s1_mm"]       = roundf(pkt.s1RawMm * 10.0f) / 10.0f;
    doc["s2_mm"]       = roundf(pkt.s2RawMm * 10.0f) / 10.0f;
    doc["pos_mm"]      = roundf(pkt.posBallMm * 10.0f) / 10.0f;
    doc["ref_mm"]      = roundf(pkt.refMm * 10.0f) / 10.0f;
    doc["err_mm"]      = roundf(pkt.errorMm * 10.0f) / 10.0f;
    doc["u_rad"]       = roundf(pkt.uEffRad * 10000.0f) / 10000.0f;
    doc["u_deg"]       = roundf(pkt.uEffDeg * 100.0f) / 100.0f;
    doc["m_tgt_deg"]   = roundf(pkt.motorTargetDeg * 100.0f) / 100.0f;
    doc["m_act_deg"]   = roundf(pkt.motorActualDeg * 100.0f) / 100.0f;
    doc["step_hz"]     = roundf(pkt.stepFreqHz * 10.0f) / 10.0f;
    doc["dir"]         = pkt.motorDir;
    doc["s1_ok"]       = pkt.s1Valid;
    doc["s2_ok"]       = pkt.s2Valid;
    doc["m_en"]        = pkt.motorEnabled;
    doc["exec_us"]     = pkt.execTimeUs;
    doc["dt_ms"]       = roundf(pkt.samplePeriodMs * 10.0f) / 10.0f;

    serializeJson(doc, Serial);
    Serial.println();
}

void Comunicacion::sendAck(const char* cmd, bool ok, const char* msg) {
    JsonDocument doc;
    doc["type"] = "ack";
    doc["cmd"]  = cmd;
    doc["ok"]   = ok;
    if (msg && strlen(msg) > 0) doc["msg"] = msg;
    serializeJson(doc, Serial);
    Serial.println();
}

void Comunicacion::sendError(const char* msg) {
    JsonDocument doc;
    doc["type"]  = "error";
    doc["error"] = msg;
    serializeJson(doc, Serial);
    Serial.println();
}

void Comunicacion::sendStatus() {
    JsonDocument doc;
    doc["type"]       = "status";
    doc["state"]      = Supervisor::stateToStr(supervisor_.state());
    doc["ctrl_id"]    = static_cast<uint8_t>(supervisor_.activeControllerId());
    doc["sp_src"]     = (supervisor_.setpointSource() == SetpointSource::SENSOR_2) ? "sensor2" : "gui";
    doc["ref_mm"]     = supervisor_.guiSetpointMm();
    doc["s1_ready"]   = sensors_.isSensor1Ready();
    doc["s2_ready"]   = sensors_.isSensor2Ready();
    doc["min_deg"]     = motor_.minAngleDeg();
    doc["max_deg"]     = motor_.maxAngleDeg();
    doc["safe_deg"]    = motor_.safeAngleDeg();
    doc["u_max_deg"]   = motor_.uMaxDeg();
    doc["neutral_deg"] = motor_.neutralAngleDeg();
    doc["fault"]      = supervisor_.lastFaultReason();

    JsonObject pPid = doc["pid"].to<JsonObject>();
    pPid["kp"] = supervisor_.pid().kp();
    pPid["ki"] = supervisor_.pid().ki();
    pPid["kd"] = supervisor_.pid().kd();
    pPid["N"]  = supervisor_.pid().N();
    pPid["kt"] = supervisor_.pid().kt();

    JsonObject pLqi = doc["lqi"].to<JsonObject>();
    pLqi["kx"] = supervisor_.lqi().kx();
    pLqi["kv"] = supervisor_.lqi().kv();
    pLqi["ki"] = supervisor_.lqi().ki();
    pLqi["l1"] = supervisor_.lqi().l1();
    pLqi["l2"] = supervisor_.lqi().l2();
    pLqi["kt"] = supervisor_.lqi().kt();

    JsonObject pSmc = doc["smc"].to<JsonObject>();
    pSmc["lambda1"] = supervisor_.smc().lambda1();
    pSmc["lambda2"] = supervisor_.smc().lambda2();
    pSmc["ks"]      = supervisor_.smc().ks();
    pSmc["kp_s"]    = supervisor_.smc().kpS();
    pSmc["phi"]     = supervisor_.smc().phi();

    serializeJson(doc, Serial);
    Serial.println();
}
