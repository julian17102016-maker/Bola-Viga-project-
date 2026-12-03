#pragma once

#include <Arduino.h>
#include <esp_timer.h>
#include "Config.h"

struct StepperTelemetry {
    float   currentAngleDeg;
    float   targetAngleDeg;
    float   currentVelRadS;
    float   stepFreqHz;
    int8_t  direction;      // -1, 0, +1
    int32_t currentSteps;
    int32_t targetSteps;
    bool    enabled;
};

class MotorStepper {
public:
    MotorStepper();

    // Inicializa pines A4988 y temporizador no bloqueante esp_timer a 5 kHz
    bool begin();

    // Comandos de movimiento y seguridad
    void setTargetAngleDeg(float angleDeg);
    void setTargetUEffRad(float uEffRad);
    void goToSafeHorizontal();
    void emergencyStop();
    void setEnabled(bool enable);

    // Calibracion del cero horizontal (asigna el paso 0 a la posicion fisica actual)
    void setZeroAngleDeg(float neutralDeg);
    void setLimitsDeg(float minDeg, float maxDeg, float safeDeg, float uMaxDeg = -1.0f);
    void setMotionConfig(uint32_t fullStepsRev, uint32_t microsteps, float maxSpeedDegS, float accelDegS2, bool invertDir);

    // Lecturas atomicas en tiempo real
    float getCurrentAngleDeg() const;
    float getCurrentUEffRad() const;
    float getCurrentVelRadS() const;
    StepperTelemetry getTelemetry() const;

    float minAngleDeg() const { return minDeg_; }
    float maxAngleDeg() const { return maxDeg_; }
    float safeAngleDeg() const { return safeDeg_; }
    float neutralAngleDeg() const { return neutralDeg_; }
    float uMaxDeg() const { return uMaxDeg_; }
    float effectiveUMinRad() const;
    float effectiveUMaxRad() const;

private:
    static void IRAM_ATTR timerCallbackStatic(void* arg);
    void onTimerTick();
    void recalcScale();

    mutable portMUX_TYPE mux_;
    esp_timer_handle_t timerHandle_;

    uint32_t fullStepsRev_;
    uint32_t microsteps_;
    float    stepsPerDeg_;
    float    maxSpeedDegS_;
    float    accelDegS2_;
    bool     invertDir_;

    float    minDeg_;
    float    maxDeg_;
    float    safeDeg_;
    float    neutralDeg_;
    float    uMaxDeg_;
    float    targetDeg_;

    volatile int32_t currentSteps_;
    volatile int32_t targetSteps_;
    volatile bool    enabled_;
    volatile float   currentVelSteps_;
    volatile int8_t  lastStepDir_;
    float            stepAccum_;
    int              lastDirPinVal_;
};
