# Planta Ball & Beam — Control PID, LQI y SMC en ESP32 con GUI en Tiempo Real

Sistema integral de modelado, simulación no lineal, firmware embebido en **ESP32 DevKit V1** (PlatformIO + FreeRTOS dual-core) e interfaz gráfica de supervisión (**PySide6 + PyQtGraph + PySerial + Pandas**), construido sobre el modelo experimental identificado en `BOLA_VIGA`.

---

## Modelo experimental base (`BOLA_VIGA`)

$$\ddot{x} = 0.049532\, x\, \dot{\alpha}^2 - 0.086921 \cdot 9.81 \cdot \sin(\alpha - 3.5824^\circ) - 0.646222\,\dot{x}$$

| Parámetro | Valor | Descripción |
|---|---|---|
| Frecuencia de muestreo | `25 Hz` (`Ts = 0.04 s`) | Ciclo determinístico en Core 1 (`TaskControl`) |
| Longitud parametrizada de viga | `420.0 mm` | Rango validado de bola: `26.0 .. 398.0 mm` |
| Rango seguro de setpoint | `60.0 .. 360.0 mm` | Setpoint inicial por defecto: `210.0 mm` |
| Ángulo neutro horizontal | `86.42°` (`ALPHA0 = -3.5824°`) | Rango angular configurable: `60.0° .. 120.0°` |
| Límites duros de seguridad | `[15.0, 415.0] mm` | Timeout de Sensor 1: `400 ms` |

---

## Mapa del proyecto

```mermaid
flowchart LR
    Root["Repositorio Control_2"]

    Root --> Docs["documentacion/"]
    Root --> Sim["simulacion/"]
    Root --> Fw["firmware_esp32/"]
    Root --> Gui["gui_python/"]
    Root --> Ana["analisis/"]
    Root --> Files["README.md / requirements.txt / .gitignore"]

    Docs --> D1["01_estudio_tecnico_controladores.md"]
    Docs --> D2["02_software_gui_validacion_seguridad.md"]

    Sim --> S1["modelo_experimental.py"]
    Sim --> S2["controladores_sim.py"]
    Sim --> S3["simular_y_comparar.py"]
    Sim --> S4["resultados/ (CSV, PNG y resumen_simulaciones.json)"]

    Fw --> F1["platformio.ini"]
    Fw --> F2["include/ (Config, Sensores, Motor, Controladores, Supervisor, Comms)"]
    Fw --> F3["src/ (main.cpp FreeRTOS dual-core + implementaciones C++)"]

    Gui --> G1["main.py (--port / --sim)"]
    Gui --> G2["app_window.py / widgets_paneles.py"]
    Gui --> G3["serial_worker.py / data_logger.py"]

    Ana --> A1["comparar_controladores.py"]
    Ana --> A2["comparacion_escenario1 (.csv, .md, .png)"]
```

---

## Arquitectura del sistema (Hardware + FreeRTOS + GUI)

```mermaid
flowchart LR
    subgraph HW["Hardware de Planta"]
        S1["VL53L0X #1 (0x30, Posición)"]
        S2["VL53L0X #2 (0x31, Setpoint físico)"]
        BTN["Botón E-STOP (GPIO 27)"]
        DRV["Driver A4988 (1/16 micropasos)"]
        MOT["Motor NEMA 17 (3200 pasos/rev)"]
        DRV --> MOT
    end

    subgraph ESP32["ESP32 DevKit V1 (FreeRTOS Dual-Core)"]
        subgraph C1["Core 1 - Prioridad 3 (25 Hz / 40 ms)"]
            ACQ["Adquisición I2C 400 kHz + Filtro EMA"]
            CTRL["Controlador activo (PID / LQI / SMC)"]
            SUP["Supervisor de seguridad y límites"]
            ACQ --> CTRL --> SUP
        end

        TIMER["esp_timer 5 kHz (STEP / DIR / EN)"]

        subgraph C0["Core 0 - Prioridad 1"]
            COM["TaskComms (JSON USB Serial 115200 baud)"]
        end

        SUP -->|"Cola telemetría (4)"| COM
        SUP -->|"Ángulo objetivo"| TIMER
    end

    subgraph PC["PC - Interfaz Gráfica Python"]
        SER["serial_worker.py (USB Serial o --sim)"]
        UI["app_window.py + widgets_paneles.py"]
        LOG["data_logger.py (Exportación CSV Pandas)"]
        SER <--> UI --> LOG
    end

    S1 -->|"SDA 21 / SCL 22 / XSHUT 25"| ACQ
    S2 -->|"SDA 21 / SCL 22 / XSHUT 26"| ACQ
    BTN --> SUP
    TIMER -->|"GPIO 18 / 19 / 23"| DRV
    COM <-->|"JSON Telemetría y Comandos"| SER
```

---

## Controladores implementados

Los tres controladores comparten saturación angular simétrica (`U_MAX_DEG = 18.0°` por defecto en firmware, editable en vivo desde la GUI; `10.0°` en la batería de simulación) y se pueden conmutar en caliente sin reflashear el ESP32:

| ID | Controlador | Arquitectura | Parámetros nominales (`Config.h`) |
|---:|---|---|---|
| `1` | **PID 2-DOF** | Derivada filtrada + anti-windup back-calculation | `Kp=3.72230`, `Ki=0.92354`, `Kd=2.74866`, `N=8.0`, `Kt=0.57965` |
| `2` | **LQI Discreto** | Realimentación de estados + integrador + Observador de Luenberger (ZOH `Ts=0.04 s`) | `Kx=4.25711`, `Kv=2.69804`, `Ki=1.27452`, `Kt=2.50000`, `L1=0.50125`, `L2=4.08043` |
| `3` | **SMC Integral** | Superficie deslizante integral suavizada con capa límite `tanh` | `L1=2.60`, `L2=1.20`, `Ks=0.16`, `Kps=0.85`, `Phi=0.12`, `zona_int=0.060 m` |

---

## Máquina de estados y seguridad (`Supervisor`)

```mermaid
stateDiagram-v2
    [*] --> IDLE : Arranque (motor en ángulo neutro 86.42°)

    IDLE --> RUNNING : Comando START (Sensor 1 válido y sin E-STOP)
    RUNNING --> IDLE : Comando STOP o Watchdog serial (> 5000 ms en modo GUI)

    IDLE --> EMERGENCY_STOP : Botón E-STOP (GPIO 27) o comando GUI
    RUNNING --> EMERGENCY_STOP : Botón E-STOP / comando GUI / salida NaN o Inf

    RUNNING --> FAULT_SENSOR : Timeout Sensor 1 (> 400 ms)
    IDLE --> FAULT_SENSOR : Falla Sensor 1 al intentar iniciar

    EMERGENCY_STOP --> IDLE : Rearme (CLEAR_ESTOP) con E-STOP físico liberado
    FAULT_SENSOR --> IDLE : Comando STOP o RESET_TESTS
```

---

## Resultados de simulación y comparación

La batería automatizada en [`simulacion/simular_y_comparar.py`](simulacion/simular_y_comparar.py) evalúa los tres controladores en **4 escenarios**:
1. **Escenario 1:** Escalón nominal (`120 mm -> 280 mm`, sin ruido).
2. **Escenario 2:** Seguimiento multi-setpoint (`200 -> 300 -> 120 -> 220 mm`) con ruido realista ToF (`sigma = 2.0 mm`).
3. **Escenario 3:** Rechazo de perturbación impulsiva (`t = 7 s`) + error de horizontalidad (`+1.5°`).
4. **Escenario 4:** Robustez ante incertidumbre paramétrica (`theta2 -20%`, `theta3 +25%`, `alpha0 -1.0°`, ruido `2 mm`).

### Métricas en Escenario 1 ([`analisis/comparacion_escenario1.md`](analisis/comparacion_escenario1.md))

| Controlador | Error estacionario (`mm`) | Sobrepaso (`%`) | Tiempo de subida (`s`) | Tiempo de establecimiento (`s`) | `IAE (m·s)` | `u_rms (°)` |
|---|---:|---:|---:|---:|---:|---:|
| **PID** | `0.198` | `0.00` | `2.40` | `4.92` | `0.26085` | `3.028` |
| **LQI** | `0.661` | `0.00` | `1.88` | `4.60` | `0.24368` | `3.128` |
| **SMC** | `-0.363` | `4.58` | `1.40` | `5.52` | `0.22631` | `3.676` |

---

## Conexiones de hardware (ESP32 DevKit V1)

| Componente | Pin ESP32 | Notas de conexión |
|---|---|---|
| VL53L0X #1 y #2 `SDA` / `SCL` | `GPIO 21` / `GPIO 22` | Bus I²C compartido a `400 kHz` (`VCC = 3.3 V`) |
| VL53L0X #1 `XSHUT` | `GPIO 25` | Sensor de posición de bola, reasignado a `0x30` |
| VL53L0X #2 `XSHUT` | `GPIO 26` | Sensor de setpoint físico, reasignado a `0x31` |
| A4988 `STEP` / `DIR` / `ENABLE` | `GPIO 18` / `GPIO 19` / `GPIO 23` | `ENABLE` activo en `LOW`; `MS1=MS2=MS3=3.3 V` (`1/16`); `RESET` puenteado a `SLEEP` |
| A4988 `VMOT` / `GND` | Fuente externa `12 V` (`>= 2 A`) | Capacitor `100 µF / 25 V` en `VMOT–GND`; ajustar `Vref` según NEMA 17 |
| Botón físico E-STOP (opcional) | `GPIO 27` a `GND` | `INPUT_PULLUP`, activo en `LOW` |

---

## Instalación y ejecución rápida

### 1. Instalar dependencias de Python
```bash
pip install -r requirements.txt
```

### 2. Ejecutar la batería de simulaciones (4 escenarios)
```bash
python simulacion/simular_y_comparar.py
```

### 3. Comparar registros CSV (simulados o exportados desde la GUI)
```powershell
python analisis/comparar_controladores.py `
  --pid simulacion/resultados/sim_escenario1_escalon_pid.csv `
  --lqi simulacion/resultados/sim_escenario1_escalon_lqi.csv `
  --smc simulacion/resultados/sim_escenario1_escalon_smc.csv `
  --out analisis/comparacion_escenario1
```

### 4. Abrir la interfaz gráfica de escritorio
```bash
# Modo simulación local (sin ESP32 conectado)
python gui_python/main.py --sim

# Modo hardware real con ESP32 conectado por USB
python gui_python/main.py --port COM3
```

### 5. Compilar y flashear el firmware ESP32 (PlatformIO)
1. Abrir la carpeta `firmware_esp32/` en VS Code con la extensión **PlatformIO IDE**.
2. Compilar y cargar en la placa `esp32dev`:
   ```bash
   pio run -t upload
   ```
   *(Monitor serial configurado a `115200` baud y carga a `921600` baud en `platformio.ini`).*

---

## Documentación técnica adicional

- [Estudio técnico de controladores, modelado y simulación](documentacion/01_estudio_tecnico_controladores.md)
- [Arquitectura de software, GUI, validación y seguridad](documentacion/02_software_gui_validacion_seguridad.md)
