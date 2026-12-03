#pragma once

#include <Arduino.h>
#include "Config.h"
#include "SensorVL53L0X.h"
#include "MotorStepper.h"
#include "ControladorBase.h"
#include "ControladorPID.h"
#include "ControladorLQI.h"
#include "ControladorSMC.h"

struct TelemetryPacket {
    uint32_t timestampMs;
    uint8_t  controllerId;
    uint8_t  plantState;
    uint8_t  setpointSource;
    float    s1RawMm;
    float    s2RawMm;
    float    posBallMm;
    float    refMm;
    float    errorMm;
    float    uEffRad;
    float    uEffDeg;
    float    motorTargetDeg;
    float    motorActualDeg;
    float    stepFreqHz;
    int8_t   motorDir;
    bool     s1Valid;
    bool     s2Valid;
    bool     motorEnabled;
    uint32_t execTimeUs;
    float    samplePeriodMs;
};

class Supervisor {
public:
    Supervisor(
        DualVL53L0X& sensors,
        MotorStepper& motor,
        ControladorPID& pid,
        ControladorLQI& lqi,
        ControladorSMC& smc
    );

    void begin();

    // Ciclo deterministico ejecutado a 25 Hz (Ts = 40 ms) en Core 1
    TelemetryPacket stepControl(uint32_t nowMs);

    // Comandos de operacion (invocados bajo mutex desde Comunicacion)
    bool startControl();
    void stopControl();
    void triggerEmergencyStop(const char* reason);
    bool clearEmergencyStop();
    void resetTests();

    bool selectController(ControllerId id);
    void setSetpointSource(SetpointSource src);
    void setGuiSetpointMm(float refMm);
    void syncControllerLimits();
    void savePersistentConfig();
    void loadPersistentConfig();
    void notifySerialActivity(uint32_t nowMs);
    void setCommWatchdogEnabled(bool enabled);

    // Acceso a controladores y estado
    ControladorPID& pid() { return pid_; }
    ControladorLQI& lqi() { return lqi_; }
    ControladorSMC& smc() { return smc_; }
    ControladorBase* activeController();

    ControllerId   activeControllerId() const { return activeId_; }
    SetpointSource setpointSource() const { return spSource_; }
    PlantState     state() const { return state_; }
    float          guiSetpointMm() const { return guiSetpointMm_; }
    const char*    lastFaultReason() const { return lastFaultReason_; }
    static const char* stateToStr(PlantState st);
    static const char* controllerIdToStr(ControllerId id);

private:
    DualVL53L0X&    sensors_;
    MotorStepper&   motor_;
    ControladorPID& pid_;
    ControladorLQI& lqi_;
    ControladorSMC& smc_;

    ControllerId    activeId_;
    SetpointSource  spSource_;
    PlantState      state_;
    float           guiSetpointMm_;
    float           activeRefMm_;
    float           lastUEffCmdRad_;
    uint32_t        lastLoopUs_;
    uint32_t        lastSerialMs_;
    bool            commWatchdogEnabled_;
    char            lastFaultReason_[64];

    bool checkHardwareEstop() const;
    void setFaultReason(const char* reason);
};
