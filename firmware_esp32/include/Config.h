#pragma once

#include <Arduino.h>

// =============================================================================
// Config.h - Configuracion global de hardware, modelo experimental y control
// Proyecto: Ball & Beam (ESP32 DevKit V1 + 2x VL53L0X + A4988 + NEMA 17)
// =============================================================================

// Controlador activo al arranque (1 = PID 2-DOF, 2 = LQI + Observador, 3 = SMC)
// Tambien puede cambiarse en tiempo real desde la interfaz grafica sin reflashear.
#ifndef CONTROLADOR_SELECCIONADO
#define CONTROLADOR_SELECCIONADO 1
#endif

// ===================== PINOUT ESP32 DEVKIT V1 ================================
namespace Pins {
    // Bus I2C compartido para los 2 sensores VL53L0X
    constexpr uint8_t I2C_SDA       = 21;
    constexpr uint8_t I2C_SCL       = 22;

    // Pines XSHUT para resolucion de conflicto de direccion I2C (0x29 -> 0x30 / 0x31)
    constexpr uint8_t VL53_XSHUT_1  = 25; // Sensor 1: Posicion real de la bola
    constexpr uint8_t VL53_XSHUT_2  = 26; // Sensor 2: Setpoint fisico (referencia)

    // Driver A4988 (NEMA 17) - identicos al montaje verificado en BOLA_VIGA
    constexpr uint8_t STEPPER_STEP  = 18;
    constexpr uint8_t STEPPER_DIR   = 19;
    constexpr uint8_t STEPPER_EN    = 23; // Activo en LOW (LOW = energizado, HIGH = libre)

    // Boton fisico opcional de parada de emergencia local (INPUT_PULLUP, activo en LOW)
    constexpr uint8_t ESTOP_BTN     = 27;
}

// ===================== SENSORES VL53L0X ======================================
namespace SensorCfg {
    constexpr uint8_t  ADDR_POS_BALL   = 0x30;    // Sensor 1 (posicion de la bola)
    constexpr uint8_t  ADDR_SETPOINT   = 0x31;    // Sensor 2 (setpoint fisico)
    constexpr uint32_t I2C_FREQ_HZ     = 400000;  // I2C Fast Mode 400 kHz
    constexpr uint32_t TIMING_BUDGET_US = 20000;  // 20 ms presupuesto ToF (apto para 25 Hz)
    constexpr uint16_t CONTINUOUS_MS   = 30;      // Periodo interno de adquisicion continua

    // Limites de lectura cruda valida del VL53L0X (mm)
    constexpr float RAW_MIN_MM         = 10.0f;
    constexpr float RAW_MAX_MM         = 1200.0f;
    constexpr float SPIKE_THRESH_MM    = 45.0f;   // Rechazo de picos (igual que BOLA_VIGA)

    // Geometria calibrable de la viga (rango validado experimentalmente: 26..398 mm)
    constexpr float BEAM_LENGTH_MM     = 420.0f;  // Longitud fisica parametrizable
    constexpr float BALL_MIN_MM        = 26.0f;   // Minimo validado en BOLA_VIGA
    constexpr float BALL_MAX_MM        = 398.0f;  // Maximo validado en BOLA_VIGA
    constexpr float REF_SAFE_MIN_MM    = 60.0f;   // Margen de seguridad para setpoint
    constexpr float REF_SAFE_MAX_MM    = 360.0f;
    constexpr float DEFAULT_REF_MM     = 210.0f;  // Centro aproximado de la viga

    // Calibracion lineal Sensor 1 (x_mm = S1_SCALE * d1_mm + S1_OFFSET)
    constexpr float S1_SCALE           = 1.0f;
    constexpr float S1_OFFSET_MM       = 0.0f;

    // Mapeo lineal Sensor 2 (distancia en mm -> setpoint fisico en mm)
    constexpr float S2_IN_MIN_MM       = 50.0f;
    constexpr float S2_IN_MAX_MM       = 350.0f;
    constexpr float S2_DEADBAND_MM     = 3.0f;    // Evita temblor del setpoint por ruido ToF

    // Filtros EMA
    constexpr float EMA_ALPHA_POS      = 0.65f;   // Baja latencia para control de bola
    constexpr float EMA_ALPHA_SETPOINT = 0.25f;   // Suavizado mayor para setpoint fisico
}

// ===================== MODELO EXPERIMENTAL IDENTIFICADO (BOLA_VIGA) ==========
namespace PlantModel {
    // x_ddot = THETA1 * x * alpha_dot^2 - THETA2 * G * sin(alpha - ALPHA0) - THETA3 * x_dot
    constexpr float THETA1             = 0.0495322f;
    constexpr float THETA2             = 0.0869213f;
    constexpr float THETA3             = 0.6462225f; // [1/s]
    constexpr float GRAVITY            = 9.81f;      // [m/s^2]
    constexpr float KG                 = THETA2 * GRAVITY; // 0.8526975 [m/(s^2*rad)]
    constexpr float ALPHA0_DEG         = -3.5824324f;
    constexpr float NEUTRAL_ANGLE_DEG  = 86.4175676f; // 90.0 + ALPHA0_DEG

    // Periodo de muestreo nominal (25 Hz -> Ts = 0.04 s)
    constexpr uint32_t SAMPLE_RATE_HZ  = 25;
    constexpr uint32_t SAMPLE_PERIOD_MS = 40;
    constexpr float    TS_S            = 0.04f;

    // Modelo discreto ZOH exacto para Ts = 0.04 s:
    // Ad = [[1, AD_01], [0, AD_11]], Bd = [BD_0, BD_1]^T
    constexpr float AD_01              = 0.03948745f;
    constexpr float AD_11              = 0.97448232f;
    constexpr float BD_0               = 0.00067632f;
    constexpr float BD_1               = 0.03367085f;
}

// ===================== ACTUADOR NEMA 17 + A4988 ==============================
namespace ActuatorCfg {
    constexpr uint32_t STEPPER_TICK_US   = 200;     // 5 kHz esp_timer para pulsos suaves
    constexpr uint32_t FULL_STEPS_REV    = 200;     // NEMA 17 estandar 1.8 deg/paso
    constexpr uint32_t MICROSTEPS        = 16;      // MS1=MS2=MS3=3.3V -> 3200 pasos/rev
    constexpr float    MAX_SPEED_DEG_S   = 180.0f;  // Velocidad angular maxima [deg/s]
    constexpr float    ACCEL_DEG_S2      = 800.0f;  // Aceleracion angular [deg/s^2]
    constexpr bool     INVERT_DIR        = false;

    // Limites angulares configurables (ampliables desde GUI; se guardan en NVS)
    // Menor angulo del motor -> viga baja mas hacia el extremo lejano del Sensor 1
    constexpr float    MIN_ANGLE_DEG     = 60.0f;
    constexpr float    MAX_ANGLE_DEG     = 120.0f;
    constexpr float    SAFE_ANGLE_DEG    = PlantModel::NEUTRAL_ANGLE_DEG;

    // Saturacion por defecto de u_eff [deg] (editable en vivo desde la GUI)
    constexpr float    U_MAX_DEG         = 18.0f;
    constexpr float    U_MAX_RAD         = U_MAX_DEG * DEG_TO_RAD;

    // Constantes electricas documentales (NO inventadas: ajustar segun ficha tecnica real)
    // Formula A4988: Vref = 8 * I_max * R_s  (tipicamente I_trip = 0.7 * I_nom)
    constexpr float    MOTOR_I_NOM_A     = 0.0f;    // 0.0 = pendiente de ficha tecnica NEMA 17
    constexpr float    A4988_RS_OHM      = 0.0f;    // 0.0 = verificar resistor R_s en el modulo
    constexpr float    GEAR_RATIO        = 1.0f;    // Relacion absorbida en THETA2 = 0.0869
}

// ===================== GANANCIAS VERIFICADAS DE CONTROL ======================
namespace DefaultGains {
    // Controlador 1: PID 2-DOF (wn=1.50, zeta=0.88, p3=0.35, N=8.0)
    constexpr float PID_KP  = 3.72230f;
    constexpr float PID_KI  = 0.92354f;
    constexpr float PID_KD  = 2.74866f;
    constexpr float PID_N   = 8.00000f;
    constexpr float PID_KT  = 0.57965f;

    // Controlador 2: LQI discreto + Observador de Luenberger (DARE)
    constexpr float LQI_KX  = 4.25711f;
    constexpr float LQI_KV  = 2.69804f;
    constexpr float LQI_KI  = 1.27452f;
    constexpr float LQI_KT  = 2.50000f;
    constexpr float OBS_L1  = 0.50125f;
    constexpr float OBS_L2  = 4.08043f;

    // Controlador 3: SMC Integral Suavizado (capa limite tanh)
    constexpr float SMC_L1  = 2.60000f;
    constexpr float SMC_L2  = 1.20000f;
    constexpr float SMC_KS  = 0.16000f;
    constexpr float SMC_KPS = 0.85000f;
    constexpr float SMC_PHI = 0.12000f;
    constexpr float SMC_INT_ZONE_M = 0.060f;
}

// ===================== SEGURIDAD Y COMUNICACION ==============================
namespace SafetyCfg {
    constexpr uint32_t SERIAL_BAUD          = 115200;
    constexpr uint32_t SENSOR_TIMEOUT_MS    = 400;   // Falla sensor 1 -> parada segura
    constexpr uint32_t COMM_WATCHDOG_MS     = 5000;  // Watchdog opcional cuando GUI controla
    constexpr float    BALL_HARD_MIN_MM     = 15.0f; // Lectura absurda debajo de tope
    constexpr float    BALL_HARD_MAX_MM     = 415.0f;
}

enum class ControllerId : uint8_t {
    PID = 1,
    LQI = 2,
    SMC = 3
};

enum class SetpointSource : uint8_t {
    GUI      = 0, // Referencia enviada desde la interfaz Python
    SENSOR_2 = 1  // Referencia fisica medida por el VL53L0X #2
};

enum class PlantState : uint8_t {
    IDLE = 0,
    RUNNING = 1,
    EMERGENCY_STOP = 2,
    FAULT_SENSOR = 3
};
