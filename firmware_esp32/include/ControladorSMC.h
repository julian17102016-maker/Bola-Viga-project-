#pragma once

#include "ControladorBase.h"
#include "Filtro.h"

// Controlador 3: Modos Deslizantes Integral Suavizado (SMC) con capa limite tanh
// y compensacion explicita de la dinamica no lineal experimental.
class ControladorSMC : public ControladorBase {
public:
    ControladorSMC();

    void reset(float x0_m, float uInit_rad, float r0_m) override;
    float compute(float ref_m, float xMeas_m, float uActualPrev_rad, float alphaDot_rad_s) override;
    void setControlLimitsRad(float uMinRad, float uMaxRad) override;
    void restoreDefaults() override;
    const char* name() const override { return "SMC"; }
    ControllerId id() const override { return ControllerId::SMC; }

    void setParams(float lambda1, float lambda2, float ks, float kp_s, float phi);
    float lambda1() const { return lambda1_; }
    float lambda2() const { return lambda2_; }
    float ks()      const { return ks_; }
    float kpS()     const { return kpS_; }
    float phi()     const { return phi_; }
    float surface() const { return lastSurface_; }

private:
    float lambda1_;
    float lambda2_;
    float ks_;
    float kpS_;
    float phi_;
    float ts_;
    float uMin_;
    float uMax_;

    LuenbergerObserver observer_;
    float eInt_;
    float lastSurface_;
};
