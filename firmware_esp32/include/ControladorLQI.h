#pragma once

#include "ControladorBase.h"
#include "Filtro.h"

// Controlador 2: LQI Discreto (LQR con accion integral) + Observador de Luenberger
class ControladorLQI : public ControladorBase {
public:
    ControladorLQI();

    void reset(float x0_m, float uInit_rad, float r0_m) override;
    float compute(float ref_m, float xMeas_m, float uActualPrev_rad, float alphaDot_rad_s) override;
    void setControlLimitsRad(float uMinRad, float uMaxRad) override;
    void restoreDefaults() override;
    const char* name() const override { return "LQI"; }
    ControllerId id() const override { return ControllerId::LQI; }

    void setParams(float kx, float kv, float ki, float l1, float l2, float kt);
    float kx() const { return kx_; }
    float kv() const { return kv_; }
    float ki() const { return ki_; }
    float l1() const { return observer_.l1(); }
    float l2() const { return observer_.l2(); }
    float kt() const { return kt_; }
    float xHat() const { return observer_.xHat(); }
    float vHat() const { return observer_.vHat(); }

private:
    float kx_;
    float kv_;
    float ki_;
    float kt_;
    float ts_;
    float uMin_;
    float uMax_;

    LuenbergerObserver observer_;
    float zInt_;
};
