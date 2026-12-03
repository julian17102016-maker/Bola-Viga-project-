#pragma once

#include <Arduino.h>
#include "Config.h"

// Interfaz comun para los 3 controladores discretos (Ts = 0.04 s)
class ControladorBase {
public:
    virtual ~ControladorBase() = default;

    // Reinicio con transferencia sin saltos (bumpless transfer)
    virtual void reset(float x0_m, float uInit_rad, float r0_m) = 0;

    // Calcula u_eff [rad] = -(alpha - alpha0) acotado en [-u_max, +u_max]
    virtual float compute(
        float ref_m,
        float xMeas_m,
        float uActualPrev_rad,
        float alphaDot_rad_s
    ) = 0;

    // Limites dinamicos de saturacion de u_eff [rad] coherentes con el actuador
    virtual void setControlLimitsRad(float uMinRad, float uMaxRad) = 0;

    virtual void restoreDefaults() = 0;
    virtual const char* name() const = 0;
    virtual ControllerId id() const = 0;
};
