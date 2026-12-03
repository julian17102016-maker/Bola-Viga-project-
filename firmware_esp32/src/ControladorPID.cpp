#include "ControladorPID.h"
#include <math.h>

ControladorPID::ControladorPID()
    : kp_(DefaultGains::PID_KP),
      ki_(DefaultGains::PID_KI),
      kd_(DefaultGains::PID_KD),
      N_(DefaultGains::PID_N),
      kt_(DefaultGains::PID_KT),
      ts_(PlantModel::TS_S),
      uMin_(-ActuatorCfg::U_MAX_RAD),
      uMax_(ActuatorCfg::U_MAX_RAD),
      integral_(0.0f),
      dState_(0.0f),
      xPrev_(0.20f) {}

void ControladorPID::setControlLimitsRad(float uMinRad, float uMaxRad) {
    if (isfinite(uMinRad) && isfinite(uMaxRad) && uMinRad < uMaxRad) {
        uMin_ = constrain(uMinRad, -0.60f, -0.02f);
        uMax_ = constrain(uMaxRad, 0.02f, 0.60f);
        integral_ = constrain(integral_, uMin_, uMax_);
    }
}

void ControladorPID::restoreDefaults() {
    kp_ = DefaultGains::PID_KP;
    ki_ = DefaultGains::PID_KI;
    kd_ = DefaultGains::PID_KD;
    N_  = DefaultGains::PID_N;
    kt_ = DefaultGains::PID_KT;
}

void ControladorPID::setParams(float kp, float ki, float kd, float N, float kt) {
    if (isfinite(kp)) kp_ = constrain(kp, 0.0f, 30.0f);
    if (isfinite(ki)) ki_ = constrain(ki, 0.0f, 15.0f);
    if (isfinite(kd)) kd_ = constrain(kd, 0.0f, 20.0f);
    if (isfinite(N))  N_  = constrain(N,  1.0f, 40.0f);
    if (isfinite(kt)) kt_ = constrain(kt, 0.0f, 10.0f);
}

void ControladorPID::reset(float x0_m, float uInit_rad, float r0_m) {
    // Transferencia sin saltos (bumpless transfer): I[0] = u_prev - Kp*(r - x)
    float e0 = r0_m - x0_m;
    integral_ = constrain(uInit_rad - kp_ * e0, uMin_, uMax_);
    dState_   = 0.0f;
    xPrev_    = x0_m;
}

float ControladorPID::compute(float ref_m, float xMeas_m, float /*uActualPrev_rad*/, float /*alphaDot_rad_s*/) {
    if (!isfinite(ref_m) || !isfinite(xMeas_m)) {
        return 0.0f;
    }

    // Error de posicion e[k] = r[k] - x[k] [m]
    float e = ref_m - xMeas_m;

    // Accion proporcional
    float pTerm = kp_ * e;

    // Accion derivativa filtrada sobre la medicion (-x) discretizada por Tustin:
    // D(s) = -Kd * (N*s)/(s + N) * X(s)
    // d[k] = ((2 - N*Ts)/(2 + N*Ts))*d[k-1] - ((2*Kd*N)/(2 + N*Ts))*(x[k] - x[k-1])
    float denom = 2.0f + N_ * ts_;
    float aD    = (2.0f - N_ * ts_) / denom;
    float bD    = (2.0f * kd_ * N_) / denom;
    dState_     = aD * dState_ - bD * (xMeas_m - xPrev_);
    xPrev_      = xMeas_m;

    // Salida no saturada y saturacion fisica del actuador
    float uUnsat = pTerm + integral_ + dState_;
    float uSat   = constrain(uUnsat, uMin_, uMax_);

    // Actualizacion integral con anti-windup por back-calculation
    integral_ += ts_ * (ki_ * e + kt_ * (uSat - uUnsat));
    integral_  = constrain(integral_, uMin_, uMax_);

    return uSat;
}
