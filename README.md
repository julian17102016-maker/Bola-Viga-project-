# Planta Ball & Beam — Tres Controladores (PID, LQI, SMC), Firmware ESP32 (PlatformIO) e Interfaz Gráfica

Sistema completo de diseño, simulación no lineal, implementación embebida en **ESP32 DevKit V1** (PlatformIO + FreeRTOS dual-core) e interfaz gráfica de supervisión en tiempo real (**PySide6 + PyQtGraph + PySerial + Pandas**), construido directamente sobre el modelo experimental validado en `BOLA_VIGA`.

## Modelo experimental base (`BOLA_VIGA`)

$$\ddot{x} = 0.049532\, x\, \dot{\alpha}^2 - 0.086921 \cdot 9.81 \cdot \sin(\alpha + 3.5824^\circ) - 0.646222\,\dot{x}$$

- **Muestreo:** $25\text{ Hz}$ ($T_s = 0.04\text{ s}$).
- **Rango validado:** $x \in [26.0,\; 398.0]\text{ mm}$, $\alpha_{\text{motor}} \in [75.9^\circ,\; 105.0^\circ]$, neutro horizontal $\alpha_{\text{neutro}} = 86.42^\circ$.
- **Sensores 2 × VL53L0X:**
  - **Sensor 1 (`0x30`, `XSHUT1 = GPIO 25`):** Posición real de la bola sobre la viga.
  - **Sensor 2 (`0x31`, `XSHUT2 = GPIO 26`):** Setpoint físico (referencia), con conmutación en vivo hacia referencia por GUI.

## Mapa de entregables

```text
Controladores_Interfaz/
├── README.md
├── requirements.txt
├── documentacion/
│   ├── 01_estudio_tecnico_controladores.md     # Secciones 1–5 (selección, matemáticas, VL53L0X, A4988/NEMA17, simulación)
│   └── 02_software_gui_validacion_seguridad.md # Secciones 6–13 (PlatformIO, FreeRTOS, GUI, métricas, seguridad, bibliografía)
├── simulacion/
│   ├── modelo_experimental.py                  # Modelo no lineal + linealización ZOH + stepper NEMA 17 5 kHz
│   ├── controladores_sim.py                    # PID 2-DOF, LQI + Observador Luenberger, SMC integral suavizado
│   ├── simular_y_comparar.py                   # Batería de 4 escenarios, CSVs y gráficas PNG
│   └── resultados/                             # Gráficas PNG, CSVs y resumen_simulaciones.json
├── firmware_esp32/                             # Proyecto PlatformIO completo para ESP32 DevKit V1
│   ├── platformio.ini
│   ├── include/                                # Config, SensorVL53L0X, Filtro, MotorStepper, Controladores, Supervisor, Comunicacion
│   └── src/                                    # Implementaciones C++ y main.cpp con FreeRTOS dual-core
├── gui_python/                                 # Aplicación de escritorio PySide6 + PyQtGraph + PySerial
│   ├── main.py
│   ├── app_window.py
│   ├── widgets_paneles.py
│   ├── serial_worker.py                        # Serial USB + modo simulación local (--sim)
│   └── data_logger.py                          # Exportación CSV con Pandas
└── analisis/
    └── comparar_controladores.py               # Procesamiento de CSVs experimentales/simulados y tablas comparativas
```

## Conexiones de hardware (ESP32 DevKit V1)

| Componente | Pin destino ESP32 | Función / Notas |
|---|---|---|
| VL53L0X #1 y #2 `SDA` / `SCL` | `GPIO 21` / `GPIO 22` | Bus I²C compartido a 400 kHz (`VCC = 3.3 V`) |
| VL53L0X #1 `XSHUT` | `GPIO 25` | Sensor 1 (posición de la bola) $\to$ dirección `0x30` |
| VL53L0X #2 `XSHUT` | `GPIO 26` | Sensor 2 (setpoint físico) $\to$ dirección `0x31` |
| A4988 `STEP` / `DIR` / `ENABLE` | `GPIO 18` / `GPIO 19` / `GPIO 23` | `ENABLE` activo en `LOW`; `MS1=MS2=MS3=3.3V` (1/16); `RESET↔SLEEP` |
| A4988 `VMOT` / `GND` | Fuente externa `12 V` ($\ge 2\text{ A}$) | Capacitor `100 µF / 25 V` en `VMOT–GND`; ajustar `Vref` según ficha del NEMA 17 |
| Botón físico E-STOP (opcional) | `GPIO 27` a `GND` | `INPUT_PULLUP`, parada de emergencia local independiente de la GUI |

## Ejecución rápida

### 1. Instalar dependencias Python
```bash
pip install -r requirements.txt
```

### 2. Ejecutar simulaciones en lazo cerrado
```bash
python simulacion/simular_y_comparar.py
```

### 3. Comparar registros CSV (simulados o experimentales)
```bash
python analisis/comparar_controladores.py ^
  --pid simulacion/resultados/sim_escenario1_escalon_pid.csv ^
  --lqi simulacion/resultados/sim_escenario1_escalon_lqi.csv ^
  --smc simulacion/resultados/sim_escenario1_escalon_smc.csv ^
  --out analisis/comparacion_escenario1
```

### 4. Ejecutar interfaz gráfica de escritorio
```bash
# Modo simulacion local (sin ESP32 conectado)
python gui_python/main.py --sim

# Modo hardware real con ESP32
python gui_python/main.py --port COM3
```

### 5. Compilar y cargar firmware en ESP32 DevKit V1 (VS Code + PlatformIO)
1. Abrir `firmware_esp32/` en VS Code con la extensión **PlatformIO IDE**.
2. Compilar y cargar con `PlatformIO: Upload` (`pio run -t upload`).
