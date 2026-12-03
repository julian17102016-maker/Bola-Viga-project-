#pragma once

#include "ControladorBase.h"

// Controlador 1: PID Discreto 2-DOF (derivada filtrada en medicion + anti-windup back-calculation)
class ControladorPID : public ControladorBase {
public:
    ControladorPID();

    void reset(float x0_m, float uInit_rad, float r0_m) override;
    float compute(float ref_m, float xMeas_m, float uActualPrev_rad, float alphaDot_rad_s) override;
    void setControlLimitsRad(float uMinRad, float uMaxRad) override;
    void restoreDefaults() override;
    const char* name() const override { return "PID"; }
    ControllerId id() const override { return ControllerId::PID; }

    void setParams(float kp, float ki, float kd, float N, float kt);
    float kp() const { return kp_; }
    float ki() const { return ki_; }
    float kd() const { return kd_; }
    float N()  const { return N_; }
    float kt() const { return kt_; }

private:
    float kp_;
    float ki_;
    float kd_;
    float N_;
    float kt_;
    float ts_;
    float uMin_;
    float uMax_;

    float integral_;
    float dState_;
    float xPrev_;
};
