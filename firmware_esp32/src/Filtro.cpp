#include "Filtro.h"
#include <math.h>

SignalFilter::SignalFilter(float alpha, float spikeThresholdMm)
    : alpha_(constrain(alpha, 0.05f, 1.0f)),
      spikeThresh_(spikeThresholdMm),
      win_{0.0f, 0.0f, 0.0f},
      count_(0),
      idx_(0),
      emaVal_(0.0f),
      initialized_(false) {}

void SignalFilter::reset() {
    count_ = 0;
    idx_ = 0;
    emaVal_ = 0.0f;
    initialized_ = false;
}

void SignalFilter::setAlpha(float alpha) {
    alpha_ = constrain(alpha, 0.05f, 1.0f);
}

float SignalFilter::median3(float a, float b, float c) {
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    return b;
}

float SignalFilter::update(float rawMm) {
    win_[idx_] = rawMm;
    idx_ = (idx_ + 1) % 3;
    if (count_ < 3) {
        count_++;
    }

    float cleanMm = rawMm;
    if (count_ == 3) {
        float med = median3(win_[0], win_[1], win_[2]);
        if (fabsf(rawMm - med) > spikeThresh_) {
            cleanMm = med;
        }
    }

    if (!initialized_) {
        emaVal_ = cleanMm;
        initialized_ = true;
    } else {
        emaVal_ = alpha_ * cleanMm + (1.0f - alpha_) * emaVal_;
    }
    return emaVal_;
}

// =============================================================================
// Observador de Luenberger discreto (modelo ZOH Ts = 0.04 s)
// =============================================================================
LuenbergerObserver::LuenbergerObserver(float l1, float l2)
    : l1_(l1), l2_(l2), xHat_(0.20f), vHat_(0.0f) {}

void LuenbergerObserver::reset(float x0_m, float v0_m_s) {
    xHat_ = x0_m;
    vHat_ = v0_m_s;
}

void LuenbergerObserver::setGains(float l1, float l2) {
    l1_ = constrain(l1, 0.01f, 0.99f);
    l2_ = constrain(l2, 0.01f, 25.0f);
}

void LuenbergerObserver::update(float yMeas_m, float uActualPrev_rad) {
    // Prediccion: x_pred = Ad * x_hat + Bd * u_actual_prev
    float xPred = xHat_ + PlantModel::AD_01 * vHat_ + PlantModel::BD_0 * uActualPrev_rad;
    float vPred = PlantModel::AD_11 * vHat_ + PlantModel::BD_1 * uActualPrev_rad;

    // Innovacion y correccion
    float innov = yMeas_m - xPred;
    xHat_ = xPred + l1_ * innov;
    vHat_ = vPred + l2_ * innov;
}
