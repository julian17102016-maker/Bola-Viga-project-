#include "ControladorLQI.h"
#include <math.h>

ControladorLQI::ControladorLQI()
    : kx_(DefaultGains::LQI_KX),
      kv_(DefaultGains::LQI_KV),
      ki_(DefaultGains::LQI_KI),
      kt_(DefaultGains::LQI_KT),
      ts_(PlantModel::TS_S),
      uMin_(-ActuatorCfg::U_MAX_RAD),
      uMax_(ActuatorCfg::U_MAX_RAD),
      observer_(DefaultGains::OBS_L1, DefaultGains::OBS_L2),
      zInt_(0.0f) {}

void ControladorLQI::setControlLimitsRad(float uMinRad, float uMaxRad) {
    if (isfinite(uMinRad) && isfinite(uMaxRad) && uMinRad < uMaxRad) {
        uMin_ = constrain(uMinRad, -0.60f, -0.02f);
        uMax_ = constrain(uMaxRad, 0.02f, 0.60f);
    }
}

void ControladorLQI::restoreDefaults() {
    kx_ = DefaultGains::LQI_KX;
    kv_ = DefaultGains::LQI_KV;
    ki_ = DefaultGains::LQI_KI;
    kt_ = DefaultGains::LQI_KT;
    observer_.setGains(DefaultGains::OBS_L1, DefaultGains::OBS_L2);
}

void ControladorLQI::setParams(float kx, float kv, float ki, float l1, float l2, float kt) {
    if (isfinite(kx)) kx_ = constrain(kx, 0.0f, 30.0f);
    if (isfinite(kv)) kv_ = constrain(kv, 0.0f, 20.0f);
    if (isfinite(ki)) ki_ = constrain(ki, 0.0f, 15.0f);
    if (isfinite(kt)) kt_ = constrain(kt, 0.0f, 10.0f);
    if (isfinite(l1) && isfinite(l2)) {
        observer_.setGains(l1, l2);
    }
}

void ControladorLQI::reset(float x0_m, float uInit_rad, float r0_m) {
    observer_.reset(x0_m, 0.0f);
    // Transferencia sin saltos: Ki * z[0] = u_prev - Kx*(r0 - x0)
    if (ki_ > 1e-4f) {
        zInt_ = constrain((uInit_rad - kx_ * (r0_m - x0_m)) / ki_, uMin_ / ki_, uMax_ / ki_);
    } else {
        zInt_ = 0.0f;
    }
}

float ControladorLQI::compute(float ref_m, float xMeas_m, float uActualPrev_rad, float /*alphaDot_rad_s*/) {
    if (!isfinite(ref_m) || !isfinite(xMeas_m) || !isfinite(uActualPrev_rad)) {
        return 0.0f;
    }

    // 1. Actualizacion del observador de Luenberger con el angulo real del stepper
    observer_.update(xMeas_m, uActualPrev_rad);
    float xHat = observer_.xHat();
    float vHat = observer_.vHat();

    // 2. Ley LQI en coordenadas de error:
    //    u_eff[k] = Kx * (r[k] - x_hat[k]) - Kv * v_hat[k] + Ki * z[k]
    float e      = ref_m - xMeas_m;
    float eHat   = ref_m - xHat;
    float uUnsat = kx_ * eHat - kv_ * vHat + ki_ * zInt_;
    float uSat   = constrain(uUnsat, uMin_, uMax_);

    // 3. Integracion del error con anti-windup back-calculation
    float kiSafe = fmaxf(ki_, 1e-4f);
    float awCorr = (kt_ / kiSafe) * (uSat - uUnsat);
    zInt_ += ts_ * (e + awCorr);
    zInt_ = constrain(zInt_, uMin_ / kiSafe, uMax_ / kiSafe);

    return uSat;
}
