#include "MotorStepper.h"
#include <math.h>

MotorStepper::MotorStepper()
    : mux_(portMUX_INITIALIZER_UNLOCKED),
      timerHandle_(nullptr),
      fullStepsRev_(ActuatorCfg::FULL_STEPS_REV),
      microsteps_(ActuatorCfg::MICROSTEPS),
      stepsPerDeg_((static_cast<float>(ActuatorCfg::FULL_STEPS_REV) * ActuatorCfg::MICROSTEPS) / 360.0f),
      maxSpeedDegS_(ActuatorCfg::MAX_SPEED_DEG_S),
      accelDegS2_(ActuatorCfg::ACCEL_DEG_S2),
      invertDir_(ActuatorCfg::INVERT_DIR),
      minDeg_(ActuatorCfg::MIN_ANGLE_DEG),
      maxDeg_(ActuatorCfg::MAX_ANGLE_DEG),
      safeDeg_(ActuatorCfg::SAFE_ANGLE_DEG),
      neutralDeg_(PlantModel::NEUTRAL_ANGLE_DEG),
      uMaxDeg_(ActuatorCfg::U_MAX_DEG),
      targetDeg_(ActuatorCfg::SAFE_ANGLE_DEG),
      currentSteps_(0),
      targetSteps_(0),
      enabled_(true),
      currentVelSteps_(0.0f),
      lastStepDir_(0),
      stepAccum_(0.0f),
      lastDirPinVal_(-1) {}

bool MotorStepper::begin() {
    pinMode(Pins::STEPPER_STEP, OUTPUT);
    pinMode(Pins::STEPPER_DIR, OUTPUT);
    pinMode(Pins::STEPPER_EN, OUTPUT);

    digitalWrite(Pins::STEPPER_STEP, LOW);
    digitalWrite(Pins::STEPPER_DIR, LOW);
    recalcScale();

    portENTER_CRITICAL(&mux_);
    currentSteps_    = 0;
    targetSteps_     = 0;
    currentVelSteps_ = 0.0f;
    stepAccum_       = 0.0f;
    lastStepDir_     = 0;
    portEXIT_CRITICAL(&mux_);

    setEnabled(true);

    esp_timer_create_args_t args = {};
    args.callback        = &MotorStepper::timerCallbackStatic;
    args.arg             = this;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name            = "stepper_a4988";

    if (esp_timer_create(&args, &timerHandle_) != ESP_OK) {
        return false;
    }
    return esp_timer_start_periodic(timerHandle_, ActuatorCfg::STEPPER_TICK_US) == ESP_OK;
}

void MotorStepper::timerCallbackStatic(void* arg) {
    auto* self = static_cast<MotorStepper*>(arg);
    if (self != nullptr) {
        self->onTimerTick();
    }
}

void MotorStepper::onTimerTick() {
    constexpr float dtS = ActuatorCfg::STEPPER_TICK_US * 1e-6f;
    constexpr float maxTickRate = (1.0f / dtS) * 0.85f; // 4250 pasos/s max a 5 kHz

    portENTER_CRITICAL(&mux_);
    bool  en   = enabled_;
    int32_t cur = currentSteps_;
    int32_t tgt = targetSteps_;
    float maxV = maxSpeedDegS_ * stepsPerDeg_;
    float acc  = accelDegS2_ * stepsPerDeg_;
    bool  inv  = invertDir_;
    portEXIT_CRITICAL(&mux_);

    if (!en) {
        portENTER_CRITICAL(&mux_);
        currentVelSteps_ = 0.0f;
        lastStepDir_     = 0;
        portEXIT_CRITICAL(&mux_);
        stepAccum_ = 0.0f;
        return;
    }

    if (maxV > maxTickRate) maxV = maxTickRate;
    if (acc < 10.0f) acc = 10.0f;

    float vel = currentVelSteps_;
    int32_t dist = tgt - cur;
    float dv = acc * dtS;

    if (dist == 0 && fabsf(vel) <= dv * 1.5f) {
        portENTER_CRITICAL(&mux_);
        currentVelSteps_ = 0.0f;
        lastStepDir_     = 0;
        portEXIT_CRITICAL(&mux_);
        stepAccum_ = 0.0f;
        return;
    }

    float stopDist = (vel * vel) / (2.0f * acc);

    // Perfil trapezoidal de velocidad (aceleracion, crucero, desaceleracion)
    if (dist > 0) {
        if (vel < 0.0f) {
            vel += dv;
        } else if (static_cast<float>(dist) <= stopDist) {
            vel = fmaxf(0.0f, vel - dv);
        } else {
            vel = fminf(maxV, vel + dv);
        }
    } else if (dist < 0) {
        if (vel > 0.0f) {
            vel -= dv;
        } else if (static_cast<float>(-dist) <= stopDist) {
            vel = fminf(0.0f, vel + dv);
        } else {
            vel = fmaxf(-maxV, vel - dv);
        }
    } else {
        vel = (vel > 0.0f) ? fmaxf(0.0f, vel - dv) : fminf(0.0f, vel + dv);
    }

    // Evitar estancamiento a velocidad casi nula a <= 2 micropasos del objetivo
    if (dist != 0 && fabsf(vel) < 20.0f && abs(dist) <= 2) {
        vel = (dist > 0) ? 40.0f : -40.0f;
    }

    stepAccum_ += vel * dtS;

    int8_t stepDir = 0;
    if (stepAccum_ >= 1.0f) {
        stepDir = 1;
        stepAccum_ -= 1.0f;
    } else if (stepAccum_ <= -1.0f) {
        stepDir = -1;
        stepAccum_ += 1.0f;
    }

    if (stepDir != 0) {
        int dirPinVal = ((stepDir > 0) ^ inv) ? HIGH : LOW;
        if (dirPinVal != lastDirPinVal_) {
            digitalWrite(Pins::STEPPER_DIR, dirPinVal);
            lastDirPinVal_ = dirPinVal;
            delayMicroseconds(2); // Setup time >= 200 ns requerido por A4988
        }

        // Pulso STEP (>= 1 us requerido por hoja de datos Allegro A4988)
        digitalWrite(Pins::STEPPER_STEP, HIGH);
        delayMicroseconds(3);
        digitalWrite(Pins::STEPPER_STEP, LOW);

        portENTER_CRITICAL(&mux_);
        currentSteps_ += stepDir;
        currentVelSteps_ = vel;
        lastStepDir_ = stepDir;
        portEXIT_CRITICAL(&mux_);
    } else {
        portENTER_CRITICAL(&mux_);
        currentVelSteps_ = vel;
        if (fabsf(vel) < 1.0f) lastStepDir_ = 0;
        portEXIT_CRITICAL(&mux_);
    }
}

void MotorStepper::recalcScale() {
    portENTER_CRITICAL(&mux_);
    stepsPerDeg_ = (static_cast<float>(fullStepsRev_) * static_cast<float>(microsteps_)) / 360.0f;
    portEXIT_CRITICAL(&mux_);
}

void MotorStepper::setEnabled(bool enable) {
    portENTER_CRITICAL(&mux_);
    enabled_ = enable;
    if (!enable) {
        currentVelSteps_ = 0.0f;
        lastStepDir_     = 0;
        targetSteps_     = currentSteps_;
    }
    portEXIT_CRITICAL(&mux_);
    stepAccum_ = 0.0f;
    // A4988 ENABLE es activo en LOW
    digitalWrite(Pins::STEPPER_EN, enable ? LOW : HIGH);
}

void MotorStepper::setTargetAngleDeg(float angleDeg) {
    if (!isfinite(angleDeg)) return;
    float clamped = constrain(angleDeg, minDeg_, maxDeg_);
    targetDeg_ = clamped;

    portENTER_CRITICAL(&mux_);
    targetSteps_ = static_cast<int32_t>(lroundf((clamped - neutralDeg_) * stepsPerDeg_));
    portEXIT_CRITICAL(&mux_);
}

float MotorStepper::effectiveUMinRad() const {
    // u_eff < 0 mueve hacia el extremo cercano (motorDeg = neutralDeg - u_eff_deg <= maxDeg)
    float maxNegDeg = fminf(uMaxDeg_, fmaxf(2.0f, maxDeg_ - neutralDeg_));
    return -maxNegDeg * DEG_TO_RAD;
}

float MotorStepper::effectiveUMaxRad() const {
    // u_eff > 0 mueve hacia el extremo lejano (motorDeg = neutralDeg - u_eff_deg >= minDeg)
    float maxPosDeg = fminf(uMaxDeg_, fmaxf(2.0f, neutralDeg_ - minDeg_));
    return maxPosDeg * DEG_TO_RAD;
}

void MotorStepper::setTargetUEffRad(float uEffRad) {
    if (!isfinite(uEffRad)) return;
    float uClamped = constrain(uEffRad, effectiveUMinRad(), effectiveUMaxRad());
    // Convencion verificada en BOLA_VIGA: u_eff = -(alpha - alpha0)
    // alpha_motor = neutral_deg - rad2deg(u_eff)
    float motorDeg = neutralDeg_ - (uClamped * RAD_TO_DEG);
    setTargetAngleDeg(motorDeg);
}

void MotorStepper::goToSafeHorizontal() {
    setTargetAngleDeg(safeDeg_);
}

void MotorStepper::emergencyStop() {
    // Detencion inmediata: frena pulsos al instante y sostiene/libera segun estado seguro.
    // Llevar primero la velocidad a 0 y congelar objetivo en posicion actual (o retornar a horizontal).
    portENTER_CRITICAL(&mux_);
    currentVelSteps_ = 0.0f;
    lastStepDir_     = 0;
    targetSteps_     = currentSteps_;
    portEXIT_CRITICAL(&mux_);
    stepAccum_ = 0.0f;
    // Se mantiene energizado con torque de retencion para que la viga no caiga por gravedad,
    // salvo que el usuario libere explicitamente el motor o dispare proteccion termica.
}

void MotorStepper::setZeroAngleDeg(float neutralDeg) {
    neutralDeg_ = constrain(neutralDeg, minDeg_, maxDeg_);
    safeDeg_    = neutralDeg_;
    targetDeg_  = neutralDeg_;
    portENTER_CRITICAL(&mux_);
    currentSteps_    = 0;
    targetSteps_     = 0;
    currentVelSteps_ = 0.0f;
    lastStepDir_     = 0;
    portEXIT_CRITICAL(&mux_);
    stepAccum_ = 0.0f;
}

void MotorStepper::setLimitsDeg(float minDeg, float maxDeg, float safeDeg, float uMaxDeg) {
    if (minDeg >= 30.0f && maxDeg <= 150.0f && minDeg < maxDeg) {
        minDeg_  = minDeg;
        maxDeg_  = maxDeg;
        safeDeg_ = constrain(safeDeg, minDeg_, maxDeg_);
        if (uMaxDeg > 0.0f && isfinite(uMaxDeg)) {
            uMaxDeg_ = constrain(uMaxDeg, 4.0f, 35.0f);
        }
        setTargetAngleDeg(constrain(targetDeg_, minDeg_, maxDeg_));
    }
}

void MotorStepper::setMotionConfig(
    uint32_t fullStepsRev,
    uint32_t microsteps,
    float maxSpeedDegS,
    float accelDegS2,
    bool invertDir
) {
    float curAngleBefore = getCurrentAngleDeg();
    if (fullStepsRev >= 48 && fullStepsRev <= 800) fullStepsRev_ = fullStepsRev;
    if (microsteps == 1 || microsteps == 2 || microsteps == 4 || microsteps == 8 || microsteps == 16) {
        microsteps_ = microsteps;
    }
    maxSpeedDegS_ = constrain(maxSpeedDegS, 10.0f, 300.0f);
    accelDegS2_   = constrain(accelDegS2, 50.0f, 2500.0f);
    invertDir_    = invertDir;

    recalcScale();
    portENTER_CRITICAL(&mux_);
    currentSteps_ = static_cast<int32_t>(lroundf((curAngleBefore - neutralDeg_) * stepsPerDeg_));
    targetSteps_  = static_cast<int32_t>(lroundf((targetDeg_ - neutralDeg_) * stepsPerDeg_));
    portEXIT_CRITICAL(&mux_);
}

float MotorStepper::getCurrentAngleDeg() const {
    portENTER_CRITICAL(&mux_);
    int32_t cur = currentSteps_;
    float   spd = stepsPerDeg_;
    portEXIT_CRITICAL(&mux_);
    return neutralDeg_ + (static_cast<float>(cur) / spd);
}

float MotorStepper::getCurrentUEffRad() const {
    return (neutralDeg_ - getCurrentAngleDeg()) * DEG_TO_RAD;
}

float MotorStepper::getCurrentVelRadS() const {
    portENTER_CRITICAL(&mux_);
    float vel = currentVelSteps_;
    float spd = stepsPerDeg_;
    portEXIT_CRITICAL(&mux_);
    return (vel / spd) * DEG_TO_RAD;
}

StepperTelemetry MotorStepper::getTelemetry() const {
    StepperTelemetry st{};
    portENTER_CRITICAL(&mux_);
    st.currentSteps    = currentSteps_;
    st.targetSteps     = targetSteps_;
    st.enabled         = enabled_;
    float vel          = currentVelSteps_;
    float spd          = stepsPerDeg_;
    st.direction       = lastStepDir_;
    portEXIT_CRITICAL(&mux_);

    st.currentAngleDeg = neutralDeg_ + (static_cast<float>(st.currentSteps) / spd);
    st.targetAngleDeg  = targetDeg_;
    st.currentVelRadS  = (vel / spd) * DEG_TO_RAD;
    st.stepFreqHz      = fabsf(vel);
    return st;
}
