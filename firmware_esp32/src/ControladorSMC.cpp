#include "ControladorSMC.h"
#include <math.h>

ControladorSMC::ControladorSMC()
    : lambda1_(DefaultGains::SMC_L1),
      lambda2_(DefaultGains::SMC_L2),
      ks_(DefaultGains::SMC_KS),
      kpS_(DefaultGains::SMC_KPS),
      phi_(DefaultGains::SMC_PHI),
      ts_(PlantModel::TS_S),
      uMin_(-ActuatorCfg::U_MAX_RAD),
      uMax_(ActuatorCfg::U_MAX_RAD),
      observer_(DefaultGains::OBS_L1, DefaultGains::OBS_L2),
      eInt_(0.0f),
      lastSurface_(0.0f) {}

void ControladorSMC::setControlLimitsRad(float uMinRad, float uMaxRad) {
    if (isfinite(uMinRad) && isfinite(uMaxRad) && uMinRad < uMaxRad) {
        uMin_ = constrain(uMinRad, -0.60f, -0.02f);
        uMax_ = constrain(uMaxRad, 0.02f, 0.60f);
    }
}

void ControladorSMC::restoreDefaults() {
    lambda1_ = DefaultGains::SMC_L1;
    lambda2_ = DefaultGains::SMC_L2;
    ks_      = DefaultGains::SMC_KS;
    kpS_     = DefaultGains::SMC_KPS;
    phi_     = DefaultGains::SMC_PHI;
    observer_.setGains(DefaultGains::OBS_L1, DefaultGains::OBS_L2);
}

void ControladorSMC::setParams(float lambda1, float lambda2, float ks, float kp_s, float phi) {
    if (isfinite(lambda1)) lambda1_ = constrain(lambda1, 0.2f, 12.0f);
    if (isfinite(lambda2)) lambda2_ = constrain(lambda2, 0.0f, 8.0f);
    if (isfinite(ks))      ks_      = constrain(ks,      0.0f, 1.5f);
    if (isfinite(kp_s))    kpS_     = constrain(kp_s,    0.0f, 5.0f);
    if (isfinite(phi))     phi_     = constrain(phi,     0.02f, 1.0f);
}

void ControladorSMC::reset(float x0_m, float /*uInit_rad*/, float /*r0_m*/) {
    observer_.reset(x0_m, 0.0f);
    eInt_        = 0.0f;
    lastSurface_ = 0.0f;
}

float ControladorSMC::compute(float ref_m, float xMeas_m, float uActualPrev_rad, float alphaDot_rad_s) {
    if (!isfinite(ref_m) || !isfinite(xMeas_m) || !isfinite(uActualPrev_rad)) {
        return 0.0f;
    }

    // 1. Estimacion limpia de posicion y velocidad mediante observador de Luenberger
    observer_.update(xMeas_m, uActualPrev_rad);
    float xHat = observer_.xHat();
    float vHat = observer_.vHat();

    float e    = ref_m - xHat;
    float eDot = -vHat; // Derivada sobre salida para evitar picos por escalon de referencia

    // 2. Superficie deslizante integral: s = e_dot + lambda1*e + lambda2*e_int
    float s = eDot + lambda1_ * e + lambda2_ * eInt_;
    lastSurface_ = s;

    // 3. Control equivalente (dinamica no lineal experimental) + ley de alcance suavizada
    float uEqAcc = PlantModel::THETA3 * vHat
                 - PlantModel::THETA1 * xHat * (alphaDot_rad_s * alphaDot_rad_s)
                 + lambda1_ * eDot
                 + lambda2_ * e;
    float uSwAcc = ks_ * tanhf(s / phi_) + kpS_ * s;

    float sinUUnsat = (uEqAcc + uSwAcc) / PlantModel::KG;
    float sinMin    = sinf(uMin_);
    float sinMax    = sinf(uMax_);
    float sinUSat   = constrain(sinUUnsat, sinMin, sinMax);
    float uSat      = asinf(sinUSat);

    // 4. Integracion condicional (separacion integral |e| < 60 mm + anti-windup clamping)
    bool satHigh = (sinUUnsat >= sinMax) && (e > 0.0f);
    bool satLow  = (sinUUnsat <= sinMin) && (e < 0.0f);
    if (!satHigh && !satLow && fabsf(e) < DefaultGains::SMC_INT_ZONE_M) {
        eInt_ += ts_ * e;
        eInt_  = constrain(eInt_, -0.15f, 0.15f);
    }

    return uSat;
}
