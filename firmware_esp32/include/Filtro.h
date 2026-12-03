#pragma once

#include <Arduino.h>
#include "Config.h"

// Filtro digital compuesto: rechazo de picos (mediana de 3 muestras) + EMA
class SignalFilter {
public:
    explicit SignalFilter(float alpha = 0.65f, float spikeThresholdMm = SensorCfg::SPIKE_THRESH_MM);

    void reset();
    void setAlpha(float alpha);
    float getAlpha() const { return alpha_; }

    // Procesa una nueva muestra valida y retorna el valor filtrado en mm
    float update(float rawMm);
    float value() const { return emaVal_; }
    bool  isInitialized() const { return initialized_; }

private:
    float alpha_;
    float spikeThresh_;
    float win_[3];
    uint8_t count_;
    uint8_t idx_;
    float emaVal_;
    bool  initialized_;

    static float median3(float a, float b, float c);
};

// Observador de estado discreto de Luenberger (compartido por LQI y SMC)
class LuenbergerObserver {
public:
    LuenbergerObserver(float l1 = DefaultGains::OBS_L1, float l2 = DefaultGains::OBS_L2);

    void reset(float x0_m, float v0_m_s = 0.0f);
    void setGains(float l1, float l2);
    void update(float yMeas_m, float uActualPrev_rad);

    float xHat() const { return xHat_; }
    float vHat() const { return vHat_; }
    float l1() const { return l1_; }
    float l2() const { return l2_; }

private:
    float l1_;
    float l2_;
    float xHat_;
    float vHat_;
};
