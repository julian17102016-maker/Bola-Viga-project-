#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include "Config.h"
#include "Filtro.h"

struct DualSensorData {
    // Sensor 1: Posicion real de la bola sobre la viga
    float s1RawMm;
    float s1FilteredMm;
    float ballPosM;
    bool  s1Valid;
    uint32_t s1LastValidMs;

    // Sensor 2: Setpoint fisico (referencia)
    float s2RawMm;
    float s2FilteredMm;
    float setpointFromS2Mm;
    bool  s2Valid;
    uint32_t s2LastValidMs;
};

class DualVL53L0X {
public:
    DualVL53L0X();

    // Inicializa ambos sensores resolviendo conflicto I2C 0x29 mediante XSHUT
    bool begin();

    // Lectura no bloqueante de ambos sensores y actualizacion de filtros
    void update(uint32_t nowMs);

    const DualSensorData& data() const { return data_; }
    bool isSensor1Ready() const { return s1Present_; }
    bool isSensor2Ready() const { return s2Present_; }

    void setFilterAlphaPos(float alpha);
    void setFilterAlphaSetpoint(float alpha);
    void setS1Calibration(float scale, float offsetMm);
    void setS2Mapping(float inMinMm, float inMaxMm, float outMinMm, float outMaxMm);
    void resetFilters();

private:
    Adafruit_VL53L0X sensor1_; // 0x30 - Posicion de la bola
    Adafruit_VL53L0X sensor2_; // 0x31 - Setpoint fisico
    SignalFilter filter1_;
    SignalFilter filter2_;

    bool s1Present_;
    bool s2Present_;
    float s1Scale_;
    float s1OffsetMm_;
    float s2InMinMm_;
    float s2InMaxMm_;
    float s2OutMinMm_;
    float s2OutMaxMm_;
    float lastStableSetpointMm_;

    DualSensorData data_;

    float readSingleNonBlocking(Adafruit_VL53L0X& dev, bool present);
    float mapSetpointFromS2(float d2FilteredMm);
};
