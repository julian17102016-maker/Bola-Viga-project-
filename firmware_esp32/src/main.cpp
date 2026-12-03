#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

#include "Config.h"
#include "SensorVL53L0X.h"
#include "MotorStepper.h"
#include "ControladorPID.h"
#include "ControladorLQI.h"
#include "ControladorSMC.h"
#include "Supervisor.h"
#include "Comunicacion.h"

// =============================================================================
// Arquitectura FreeRTOS Dual-Core (ESP32 DevKit V1)
//   - Core 1 (Prioridad 3): TaskControl -> 25 Hz estrictos (vTaskDelayUntil 40 ms)
//                           Adquisicion VL53L0X #1/#2 + Filtrado + Control + Seguridad
//   - Core 0 (Prioridad 1): TaskComms   -> Comunicacion JSON asincrona por USB Serial
//   - esp_timer (5 kHz):    Generacion de pulsos STEP/DIR A4988 no bloqueante
// =============================================================================

static DualVL53L0X    gSensors;
static MotorStepper   gMotor;
static ControladorPID gPid;
static ControladorLQI gLqi;
static ControladorSMC gSmc;
static Supervisor     gSupervisor(gSensors, gMotor, gPid, gLqi, gSmc);

static SemaphoreHandle_t gStateMutex     = nullptr;
static QueueHandle_t     gTelemetryQueue = nullptr;
static Comunicacion*     gComms          = nullptr;

// Tarea deterministica de control en Core 1 (25 Hz, Ts = 40 ms)
static void taskControl(void* /*pvParameters*/) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(PlantModel::SAMPLE_PERIOD_MS);

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        TelemetryPacket pkt{};
        if (xSemaphoreTake(gStateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            pkt = gSupervisor.stepControl(millis());
            xSemaphoreGive(gStateMutex);

            // Envio no bloqueante hacia la tarea de comunicacion (si la cola esta llena,
            // descarta el paquete mas antiguo para no retrasar jamas el ciclo de control)
            if (xQueueSend(gTelemetryQueue, &pkt, 0) != pdTRUE) {
                TelemetryPacket discarded;
                xQueueReceive(gTelemetryQueue, &discarded, 0);
                xQueueSend(gTelemetryQueue, &pkt, 0);
            }
        }
    }
}

// Tarea asincrona de comunicacion serial JSON en Core 0
static void taskComms(void* /*pvParameters*/) {
    TelemetryPacket pkt{};
    for (;;) {
        if (gComms != nullptr) {
            gComms->pollSerialRx();
            while (xQueueReceive(gTelemetryQueue, &pkt, 0) == pdTRUE) {
                gComms->sendTelemetry(pkt);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void setup() {
    gStateMutex     = xSemaphoreCreateMutex();
    gTelemetryQueue = xQueueCreate(4, sizeof(TelemetryPacket));

    gComms = new Comunicacion(gSupervisor, gSensors, gMotor, gStateMutex);
    gComms->begin();

    // 1. Inicializacion de driver A4988 y temporizador 5 kHz (motor horizontal seguro)
    gMotor.begin();

    // 2. Inicializacion dual VL53L0X (XSHUT1=25 -> 0x30 pos, XSHUT2=26 -> 0x31 setpoint)
    gSensors.begin();

    // 3. Inicializacion del supervisor y seguridad local
    gSupervisor.begin();
    gComms->sendStartup();

    // 4. Creacion de tareas FreeRTOS en nucleos dedicados
    xTaskCreatePinnedToCore(
        taskControl,
        "TaskControl",
        4096,
        nullptr,
        3,       // Prioridad alta para tiempo de muestreo constante
        nullptr,
        1        // Core 1 (dedicado a adquisicion, filtrado y ley de control)
    );

    xTaskCreatePinnedToCore(
        taskComms,
        "TaskComms",
        4096,
        nullptr,
        1,       // Prioridad baja: nunca bloquea ni retrasa el lazo de control
        nullptr,
        0        // Core 0 (USB Serial + JSON)
    );
}

void loop() {
    // El trabajo lo ejecutan las tareas FreeRTOS; suspendemos loop() para liberar CPU
    vTaskDelay(pdMS_TO_TICKS(1000));
}
