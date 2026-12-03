#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "Config.h"
#include "Supervisor.h"

class Comunicacion {
public:
    Comunicacion(
        Supervisor& supervisor,
        DualVL53L0X& sensors,
        MotorStepper& motor,
        SemaphoreHandle_t stateMutex
    );

    void begin();
    void sendStartup();
    void pollSerialRx();
    void sendTelemetry(const TelemetryPacket& pkt);

private:
    Supervisor&       supervisor_;
    DualVL53L0X&      sensors_;
    MotorStepper&     motor_;
    SemaphoreHandle_t stateMutex_;

    static constexpr size_t RX_BUF_SIZE = 512;
    char   rxBuf_[RX_BUF_SIZE];
    size_t rxIdx_;

    void handleLine(const char* line);
    void dispatchCommand(JsonDocument& doc);
    void sendAck(const char* cmd, bool ok, const char* msg = "");
    void sendError(const char* msg);
    void sendStatus();
};
