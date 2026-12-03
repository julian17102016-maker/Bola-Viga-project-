#include "Supervisor.h"
#include <Preferences.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>

Supervisor::Supervisor(
    DualVL53L0X& sensors,
    MotorStepper& motor,
    ControladorPID& pid,
    ControladorLQI& lqi,
    ControladorSMC& smc
)
    : sensors_(sensors),
      motor_(motor),
      pid_(pid),
      lqi_(lqi),
      smc_(smc),
      activeId_(static_cast<ControllerId>(CONTROLADOR_SELECCIONADO)),
      spSource_(SetpointSource::GUI),
      state_(PlantState::IDLE),
      guiSetpointMm_(SensorCfg::DEFAULT_REF_MM),
      activeRefMm_(SensorCfg::DEFAULT_REF_MM),
      lastUEffCmdRad_(0.0f),
      lastLoopUs_(0),
      lastSerialMs_(0),
      commWatchdogEnabled_(true) {
    lastFaultReason_[0] = '\0';
}

void Supervisor::begin() {
    pinMode(Pins::ESTOP_BTN, INPUT_PULLUP);
    lastLoopUs_   = static_cast<uint32_t>(esp_timer_get_time());
    lastSerialMs_ = millis();

    // Recuperar ultima configuracion guardada en memoria NVS tras reinicio del ESP32
    loadPersistentConfig();
    syncControllerLimits();

    if (activeId_ != ControllerId::PID && activeId_ != ControllerId::LQI && activeId_ != ControllerId::SMC) {
        activeId_ = ControllerId::PID;
    }
}

void Supervisor::syncControllerLimits() {
    float uMin = motor_.effectiveUMinRad();
    float uMax = motor_.effectiveUMaxRad();
    pid_.setControlLimitsRad(uMin, uMax);
    lqi_.setControlLimitsRad(uMin, uMax);
    smc_.setControlLimitsRad(uMin, uMax);
}

void Supervisor::savePersistentConfig() {
    Preferences prefs;
    if (!prefs.begin("bb_cfg", false)) {
        return;
    }
    prefs.putUChar("ctrl_id", static_cast<uint8_t>(activeId_));
    prefs.putUChar("sp_src",  static_cast<uint8_t>(spSource_));
    prefs.putFloat("ref_mm",  guiSetpointMm_);
    prefs.putFloat("min_deg", motor_.minAngleDeg());
    prefs.putFloat("max_deg", motor_.maxAngleDeg());
    prefs.putFloat("sf_deg",  motor_.safeAngleDeg());
    prefs.putFloat("umax_dg", motor_.uMaxDeg());

    prefs.putFloat("pid_kp",  pid_.kp());
    prefs.putFloat("pid_ki",  pid_.ki());
    prefs.putFloat("pid_kd",  pid_.kd());
    prefs.putFloat("pid_N",   pid_.N());
    prefs.putFloat("pid_kt",  pid_.kt());

    prefs.putFloat("lqi_kx",  lqi_.kx());
    prefs.putFloat("lqi_kv",  lqi_.kv());
    prefs.putFloat("lqi_ki",  lqi_.ki());
    prefs.putFloat("lqi_l1",  lqi_.l1());
    prefs.putFloat("lqi_l2",  lqi_.l2());
    prefs.putFloat("lqi_kt",  lqi_.kt());

    prefs.putFloat("smc_l1",  smc_.lambda1());
    prefs.putFloat("smc_l2",  smc_.lambda2());
    prefs.putFloat("smc_ks",  smc_.ks());
    prefs.putFloat("smc_kps", smc_.kpS());
    prefs.putFloat("smc_phi", smc_.phi());
    prefs.end();
}

void Supervisor::loadPersistentConfig() {
    Preferences prefs;
    if (!prefs.begin("bb_cfg", true)) {
        return;
    }
    uint8_t cid = prefs.getUChar("ctrl_id", static_cast<uint8_t>(activeId_));
    if (cid >= 1 && cid <= 3) {
        activeId_ = static_cast<ControllerId>(cid);
    }
    uint8_t src = prefs.getUChar("sp_src", static_cast<uint8_t>(spSource_));
    spSource_ = (src == static_cast<uint8_t>(SetpointSource::SENSOR_2))
                    ? SetpointSource::SENSOR_2
                    : SetpointSource::GUI;

    guiSetpointMm_ = constrain(
        prefs.getFloat("ref_mm", guiSetpointMm_),
        SensorCfg::REF_SAFE_MIN_MM,
        SensorCfg::REF_SAFE_MAX_MM
    );
    activeRefMm_ = guiSetpointMm_;

    float mn   = prefs.getFloat("min_deg", motor_.minAngleDeg());
    float mx   = prefs.getFloat("max_deg", motor_.maxAngleDeg());
    float sf   = prefs.getFloat("sf_deg",  motor_.safeAngleDeg());
    float umax = prefs.getFloat("umax_dg", motor_.uMaxDeg());
    motor_.setLimitsDeg(mn, mx, sf, umax);

    pid_.setParams(
        prefs.getFloat("pid_kp", pid_.kp()),
        prefs.getFloat("pid_ki", pid_.ki()),
        prefs.getFloat("pid_kd", pid_.kd()),
        prefs.getFloat("pid_N",  pid_.N()),
        prefs.getFloat("pid_kt", pid_.kt())
    );
    lqi_.setParams(
        prefs.getFloat("lqi_kx", lqi_.kx()),
        prefs.getFloat("lqi_kv", lqi_.kv()),
        prefs.getFloat("lqi_ki", lqi_.ki()),
        prefs.getFloat("lqi_l1", lqi_.l1()),
        prefs.getFloat("lqi_l2", lqi_.l2()),
        prefs.getFloat("lqi_kt", lqi_.kt())
    );
    smc_.setParams(
        prefs.getFloat("smc_l1",  smc_.lambda1()),
        prefs.getFloat("smc_l2",  smc_.lambda2()),
        prefs.getFloat("smc_ks",  smc_.ks()),
        prefs.getFloat("smc_kps", smc_.kpS()),
        prefs.getFloat("smc_phi", smc_.phi())
    );
    prefs.end();
}

bool Supervisor::checkHardwareEstop() const {
    // Boton fisico NC/NO opcional a GND (INPUT_PULLUP: LOW = emergencia)
    return digitalRead(Pins::ESTOP_BTN) == LOW;
}

void Supervisor::setFaultReason(const char* reason) {
    if (reason != nullptr) {
        strncpy(lastFaultReason_, reason, sizeof(lastFaultReason_) - 1);
        lastFaultReason_[sizeof(lastFaultReason_) - 1] = '\0';
    }
}

ControladorBase* Supervisor::activeController() {
    switch (activeId_) {
        case ControllerId::PID: return &pid_;
        case ControllerId::LQI: return &lqi_;
        case ControllerId::SMC: return &smc_;
        default:                return &pid_;
    }
}

bool Supervisor::startControl() {
    if (state_ == PlantState::EMERGENCY_STOP) {
        return false;
    }
    if (!sensors_.isSensor1Ready() || !sensors_.data().s1Valid) {
        state_ = PlantState::FAULT_SENSOR;
        setFaultReason("Sensor 1 (posicion bola) invalido o desconectado");
        return false;
    }

    motor_.setEnabled(true);
    float x0_m = sensors_.data().ballPosM;
    float r0_m = activeRefMm_ * 0.001f;
    float uCur = motor_.getCurrentUEffRad();

    // Transferencia sin saltos al arrancar el control
    activeController()->reset(x0_m, uCur, r0_m);
    state_ = PlantState::RUNNING;
    lastFaultReason_[0] = '\0';
    return true;
}

void Supervisor::stopControl() {
    if (state_ != PlantState::EMERGENCY_STOP) {
        state_ = PlantState::IDLE;
    }
    lastUEffCmdRad_ = 0.0f;
    motor_.goToSafeHorizontal();
}

void Supervisor::triggerEmergencyStop(const char* reason) {
    state_ = PlantState::EMERGENCY_STOP;
    lastUEffCmdRad_ = 0.0f;
    motor_.emergencyStop();
    setFaultReason(reason != nullptr ? reason : "Parada de emergencia activada");
}

bool Supervisor::clearEmergencyStop() {
    if (checkHardwareEstop()) {
        return false; // No liberar si el boton fisico sigue presionado
    }
    state_ = PlantState::IDLE;
    lastFaultReason_[0] = '\0';
    motor_.setEnabled(true);
    motor_.goToSafeHorizontal();
    return true;
}

void Supervisor::resetTests() {
    stopControl();
    sensors_.resetFilters();
    float x0 = sensors_.data().s1Valid ? sensors_.data().ballPosM : (SensorCfg::DEFAULT_REF_MM * 0.001f);
    float r0 = activeRefMm_ * 0.001f;
    pid_.reset(x0, 0.0f, r0);
    lqi_.reset(x0, 0.0f, r0);
    smc_.reset(x0, 0.0f, r0);
}

bool Supervisor::selectController(ControllerId id) {
    if (id != ControllerId::PID && id != ControllerId::LQI && id != ControllerId::SMC) {
        return false;
    }
    if (id == activeId_) {
        return true;
    }
    activeId_ = id;

    // Cambio seguro sin saltos bruscos (bumpless transfer):
    // Se inicializan estados internos del nuevo controlador usando u_actual del motor.
    float x0_m = sensors_.data().s1Valid ? sensors_.data().ballPosM : (SensorCfg::DEFAULT_REF_MM * 0.001f);
    float r0_m = activeRefMm_ * 0.001f;
    float uCur = motor_.getCurrentUEffRad();
    activeController()->reset(x0_m, uCur, r0_m);
    return true;
}

void Supervisor::setSetpointSource(SetpointSource src) {
    spSource_ = src;
}

void Supervisor::setGuiSetpointMm(float refMm) {
    if (isfinite(refMm)) {
        guiSetpointMm_ = constrain(refMm, SensorCfg::REF_SAFE_MIN_MM, SensorCfg::REF_SAFE_MAX_MM);
    }
}

void Supervisor::notifySerialActivity(uint32_t nowMs) {
    lastSerialMs_ = nowMs;
}

void Supervisor::setCommWatchdogEnabled(bool enabled) {
    commWatchdogEnabled_ = enabled;
}

TelemetryPacket Supervisor::stepControl(uint32_t nowMs) {
    uint64_t tStartUs = esp_timer_get_time();
    float measuredPeriodMs = (tStartUs > lastLoopUs_)
        ? static_cast<float>(tStartUs - lastLoopUs_) * 0.001f
        : static_cast<float>(PlantModel::SAMPLE_PERIOD_MS);
    lastLoopUs_ = static_cast<uint32_t>(tStartUs);

    // 1. Proteccion local prioritaria: boton fisico E-STOP
    if (checkHardwareEstop() && state_ != PlantState::EMERGENCY_STOP) {
        triggerEmergencyStop("Boton fisico E-STOP activado");
    }

    // 2. Adquisicion y filtrado no bloqueante de ambos VL53L0X
    sensors_.update(nowMs);
    const DualSensorData& sd = sensors_.data();

    // 3. Seleccion de referencia (Sensor 2 fisico vs GUI)
    if (spSource_ == SetpointSource::SENSOR_2 && sd.s2Valid) {
        activeRefMm_ = constrain(sd.setpointFromS2Mm, SensorCfg::REF_SAFE_MIN_MM, SensorCfg::REF_SAFE_MAX_MM);
    } else {
        activeRefMm_ = guiSetpointMm_;
    }

    // 4. Supervision de fallos locales en modo RUNNING
    if (state_ == PlantState::RUNNING) {
        if (!sd.s1Valid) {
            state_ = PlantState::FAULT_SENSOR;
            lastUEffCmdRad_ = 0.0f;
            motor_.goToSafeHorizontal();
            setFaultReason("Perdida de lecturas validas del Sensor 1 (>400 ms)");
        } else if (
            commWatchdogEnabled_ &&
            spSource_ == SetpointSource::GUI &&
            (nowMs - lastSerialMs_ > SafetyCfg::COMM_WATCHDOG_MS)
        ) {
            // Perdida de comunicacion con la interfaz en modo supervisado por GUI -> estado seguro
            state_ = PlantState::IDLE;
            lastUEffCmdRad_ = 0.0f;
            motor_.goToSafeHorizontal();
            setFaultReason("Watchdog serial: perdida de comunicacion con GUI");
        }
    }

    // 5. Ejecucion del controlador activo
    StepperTelemetry stBefore = motor_.getTelemetry();
    float uActualRad = (motor_.neutralAngleDeg() - stBefore.currentAngleDeg) * DEG_TO_RAD;
    float uCmdRad = 0.0f;

    if (state_ == PlantState::RUNNING && sd.s1Valid) {
        float refM = activeRefMm_ * 0.001f;
        uCmdRad = activeController()->compute(refM, sd.ballPosM, uActualRad, stBefore.currentVelRadS);

        if (!isfinite(uCmdRad)) {
            triggerEmergencyStop("Salida de control NaN/Inf detectada");
            uCmdRad = 0.0f;
        } else {
            uCmdRad = constrain(uCmdRad, motor_.effectiveUMinRad(), motor_.effectiveUMaxRad());
            lastUEffCmdRad_ = uCmdRad;
            motor_.setTargetUEffRad(uCmdRad);
        }
    }

    uint32_t execUs = static_cast<uint32_t>(esp_timer_get_time() - tStartUs);
    StepperTelemetry st = motor_.getTelemetry();

    TelemetryPacket pkt{};
    pkt.timestampMs    = nowMs;
    pkt.controllerId   = static_cast<uint8_t>(activeId_);
    pkt.plantState     = static_cast<uint8_t>(state_);
    pkt.setpointSource = static_cast<uint8_t>(spSource_);
    pkt.s1RawMm        = sd.s1RawMm;
    pkt.s2RawMm        = sd.s2RawMm;
    pkt.posBallMm      = sd.s1FilteredMm;
    pkt.refMm          = activeRefMm_;
    pkt.errorMm        = activeRefMm_ - sd.s1FilteredMm;
    pkt.uEffRad        = (state_ == PlantState::RUNNING) ? lastUEffCmdRad_ : 0.0f;
    pkt.uEffDeg        = pkt.uEffRad * RAD_TO_DEG;
    pkt.motorTargetDeg = st.targetAngleDeg;
    pkt.motorActualDeg = st.currentAngleDeg;
    pkt.stepFreqHz     = st.stepFreqHz;
    pkt.motorDir       = st.direction;
    pkt.s1Valid        = sd.s1Valid;
    pkt.s2Valid        = sd.s2Valid;
    pkt.motorEnabled   = st.enabled;
    pkt.execTimeUs     = execUs;
    pkt.samplePeriodMs = measuredPeriodMs;
    return pkt;
}

const char* Supervisor::stateToStr(PlantState st) {
    switch (st) {
        case PlantState::IDLE:           return "idle";
        case PlantState::RUNNING:        return "running";
        case PlantState::EMERGENCY_STOP: return "emergency_stop";
        case PlantState::FAULT_SENSOR:   return "fault_sensor";
        default:                         return "unknown";
    }
}

const char* Supervisor::controllerIdToStr(ControllerId id) {
    switch (id) {
        case ControllerId::PID: return "PID";
        case ControllerId::LQI: return "LQI";
        case ControllerId::SMC: return "SMC";
        default:                return "PID";
    }
}
