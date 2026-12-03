#include "SensorVL53L0X.h"
#include <math.h>

DualVL53L0X::DualVL53L0X()
    : filter1_(SensorCfg::EMA_ALPHA_POS, SensorCfg::SPIKE_THRESH_MM),
      filter2_(SensorCfg::EMA_ALPHA_SETPOINT, SensorCfg::SPIKE_THRESH_MM),
      s1Present_(false),
      s2Present_(false),
      s1Scale_(SensorCfg::S1_SCALE),
      s1OffsetMm_(SensorCfg::S1_OFFSET_MM),
      s2InMinMm_(SensorCfg::S2_IN_MIN_MM),
      s2InMaxMm_(SensorCfg::S2_IN_MAX_MM),
      s2OutMinMm_(SensorCfg::REF_SAFE_MIN_MM),
      s2OutMaxMm_(SensorCfg::REF_SAFE_MAX_MM),
      lastStableSetpointMm_(SensorCfg::DEFAULT_REF_MM),
      data_{} {
    data_.setpointFromS2Mm = SensorCfg::DEFAULT_REF_MM;
}

bool DualVL53L0X::begin() {
    pinMode(Pins::VL53_XSHUT_1, OUTPUT);
    pinMode(Pins::VL53_XSHUT_2, OUTPUT);

    // Paso 1: Mantener ambos sensores en apagado hardware (XSHUT = LOW)
    digitalWrite(Pins::VL53_XSHUT_1, LOW);
    digitalWrite(Pins::VL53_XSHUT_2, LOW);
    delay(20);

    Wire.begin(Pins::I2C_SDA, Pins::I2C_SCL);
    Wire.setClock(SensorCfg::I2C_FREQ_HZ);
    delay(20);

    // Paso 2: Habilitar unicamente Sensor 1 (posicion de la bola) y reasignar a 0x30
    digitalWrite(Pins::VL53_XSHUT_1, HIGH);
    delay(20);
    if (sensor1_.begin(SensorCfg::ADDR_POS_BALL, false, &Wire)) {
        sensor1_.setMeasurementTimingBudgetMicroSeconds(SensorCfg::TIMING_BUDGET_US);
        sensor1_.startRangeContinuous(SensorCfg::CONTINUOUS_MS);
        s1Present_ = true;
    } else {
        s1Present_ = false;
    }

    // Paso 3: Habilitar Sensor 2 (setpoint fisico) y reasignar a 0x31
    digitalWrite(Pins::VL53_XSHUT_2, HIGH);
    delay(20);
    if (sensor2_.begin(SensorCfg::ADDR_SETPOINT, false, &Wire)) {
        sensor2_.setMeasurementTimingBudgetMicroSeconds(SensorCfg::TIMING_BUDGET_US);
        sensor2_.startRangeContinuous(SensorCfg::CONTINUOUS_MS);
        s2Present_ = true;
    } else {
        s2Present_ = false;
    }

    resetFilters();
    uint32_t now = millis();
    data_.s1LastValidMs = now;
    data_.s2LastValidMs = now;

    // Sensor 1 es critico para control; Sensor 2 es opcional si se opera con setpoint GUI
    return s1Present_;
}

float DualVL53L0X::readSingleNonBlocking(Adafruit_VL53L0X& dev, bool present) {
    if (!present) {
        return -1.0f;
    }
    if (!dev.isRangeComplete()) {
        return -2.0f; // Aun no hay nueva medicion lista (no bloqueante)
    }

    VL53L0X_RangingMeasurementData_t measure;
    VL53L0X_Error status = dev.getRangingMeasurement(&measure, false);
    dev.clearInterruptMask(false);

    if (status != VL53L0X_ERROR_NONE || measure.RangeStatus == 4) {
        return -1.0f;
    }
    float mm = static_cast<float>(measure.RangeMilliMeter);
    if (mm < SensorCfg::RAW_MIN_MM || mm > SensorCfg::RAW_MAX_MM) {
        return -1.0f;
    }
    return mm;
}

float DualVL53L0X::mapSetpointFromS2(float d2FilteredMm) {
    float spanIn = s2InMaxMm_ - s2InMinMm_;
    if (fabsf(spanIn) < 1.0f) {
        return lastStableSetpointMm_;
    }
    float norm = (d2FilteredMm - s2InMinMm_) / spanIn;
    norm = constrain(norm, 0.0f, 1.0f);
    float mapped = s2OutMinMm_ + norm * (s2OutMaxMm_ - s2OutMinMm_);

    // Zona muerta para evitar micro-oscilaciones de referencia por ruido ToF
    if (fabsf(mapped - lastStableSetpointMm_) >= SensorCfg::S2_DEADBAND_MM) {
        lastStableSetpointMm_ = mapped;
    }
    return lastStableSetpointMm_;
}

void DualVL53L0X::update(uint32_t nowMs) {
    // --- Sensor 1: Posicion real de la bola ---
    float r1 = readSingleNonBlocking(sensor1_, s1Present_);
    if (r1 > 0.0f) {
        float calMm = s1Scale_ * r1 + s1OffsetMm_;
        data_.s1RawMm = calMm;
        data_.s1FilteredMm = constrain(filter1_.update(calMm), SensorCfg::BALL_MIN_MM, SensorCfg::BALL_MAX_MM);
        data_.ballPosM = data_.s1FilteredMm * 0.001f;
        data_.s1Valid = true;
        data_.s1LastValidMs = nowMs;
    } else if (r1 == -2.0f) {
        // Mantiene ultimo valor valido si no supera timeout de seguridad
        data_.s1Valid = filter1_.isInitialized() && ((nowMs - data_.s1LastValidMs) <= SafetyCfg::SENSOR_TIMEOUT_MS);
    } else {
        data_.s1Valid = false;
    }

    // --- Sensor 2: Setpoint fisico ---
    float r2 = readSingleNonBlocking(sensor2_, s2Present_);
    if (r2 > 0.0f) {
        data_.s2RawMm = r2;
        data_.s2FilteredMm = filter2_.update(r2);
        data_.setpointFromS2Mm = mapSetpointFromS2(data_.s2FilteredMm);
        data_.s2Valid = true;
        data_.s2LastValidMs = nowMs;
    } else if (r2 == -2.0f) {
        data_.s2Valid = filter2_.isInitialized() && ((nowMs - data_.s2LastValidMs) <= SafetyCfg::SENSOR_TIMEOUT_MS);
    } else {
        data_.s2Valid = false;
    }
}

void DualVL53L0X::setFilterAlphaPos(float alpha) {
    filter1_.setAlpha(alpha);
}

void DualVL53L0X::setFilterAlphaSetpoint(float alpha) {
    filter2_.setAlpha(alpha);
}

void DualVL53L0X::setS1Calibration(float scale, float offsetMm) {
    if (scale > 0.2f && scale < 5.0f) {
        s1Scale_ = scale;
        s1OffsetMm_ = constrain(offsetMm, -100.0f, 100.0f);
    }
}

void DualVL53L0X::setS2Mapping(float inMinMm, float inMaxMm, float outMinMm, float outMaxMm) {
    if (inMaxMm > inMinMm + 10.0f && outMaxMm > outMinMm + 10.0f) {
        s2InMinMm_ = inMinMm;
        s2InMaxMm_ = inMaxMm;
        s2OutMinMm_ = constrain(outMinMm, SensorCfg::BALL_MIN_MM, SensorCfg::BALL_MAX_MM);
        s2OutMaxMm_ = constrain(outMaxMm, SensorCfg::BALL_MIN_MM, SensorCfg::BALL_MAX_MM);
    }
}

void DualVL53L0X::resetFilters() {
    filter1_.reset();
    filter2_.reset();
}
