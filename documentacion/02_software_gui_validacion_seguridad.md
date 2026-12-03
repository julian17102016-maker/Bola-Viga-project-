# Software ESP32 (PlatformIO), Interfaz Gráfica, Validación Experimental, Seguridad y Conclusiones (Secciones 6 a 13)

---

## 6. Desarrollo del software con VS Code + PlatformIO

### 6.1. Configuración paso a paso del entorno

1. Instalar **Visual Studio Code** (https://code.visualstudio.com/).
2. En el panel de Extensiones (`Ctrl+Shift+X`), instalar **PlatformIO IDE** y reiniciar VS Code.
3. Abrir la carpeta `firmware_esp32/` desde *File → Open Folder*. PlatformIO detecta automáticamente `platformio.ini`, descarga el toolchain `espressif32`, el framework `arduino` y las bibliotecas `Adafruit_VL53L0X` y `ArduinoJson`.
4. Verificar `firmware_esp32/platformio.ini`: placa `esp32dev` (ESP32 DevKit V1), `monitor_speed = 115200`, bandera `-DCONTROLADOR_SELECCIONADO=1`.
5. Conectar el ESP32 por USB, compilar (`Ctrl+Alt+B` / `pio run`) y cargar (`Ctrl+Alt+U` / `pio run -t upload`).
6. Para depuración opcional, abrir el monitor serial (`pio device monitor -b 115200`) y cerrarlo antes de conectar la interfaz Python (Windows no permite abrir el mismo puerto `COMx` simultáneamente).

### 6.2. Arquitectura modular del firmware (`firmware_esp32/`)

| Archivo | Responsabilidad |
|---|---|
| `platformio.ini` | Configuración de placa `esp32dev`, dependencias y compilación. |
| `include/Config.h` | Pinout completo, parámetros del modelo experimental (`BOLA_VIGA`), ganancias verificadas y límites de seguridad. |
| `include/SensorVL53L0X.h`, `src/SensorVL53L0X.cpp` | Secuencia `XSHUT` (`GPIO 25/26` $\to$ `0x30/0x31`), lectura ToF continua no bloqueante, calibración S1 y mapeo con zona muerta de S2. |
| `include/Filtro.h`, `src/Filtro.cpp` | Filtro compuesto Mediana-3 + EMA (`SignalFilter`) y observador discreto de Luenberger (`LuenbergerObserver`). |
| `include/MotorStepper.h`, `src/MotorStepper.cpp` | Generador de pulsos `STEP`/`DIR`/`ENABLE` con `esp_timer` a 5 kHz, rampa trapezoidal, límites angulares y parada de emergencia. |
| `include/ControladorBase.h` | Interfaz polimórfica común (`compute`, `reset` sin saltos, `restoreDefaults`). |
| `include/ControladorPID.h`, `src/ControladorPID.cpp` | PID discreto 2-DOF (Tustin en derivada sobre $-x$ + anti-windup *back-calculation*). |
| `include/ControladorLQI.h`, `src/ControladorLQI.cpp` | LQI discreto con observador de Luenberger alimentado por el ángulo real del stepper. |
| `include/ControladorSMC.h`, `src/ControladorSMC.cpp` | SMC integral suavizado ($\tanh(s/\Phi)$) con compensación no lineal y separación integral. |
| `include/Supervisor.h`, `src/Supervisor.cpp` | Máquina de estados (`IDLE`, `RUNNING`, `EMERGENCY_STOP`, `FAULT_SENSOR`), cambio de controlador *bumpless*, botón físico E-STOP (`GPIO 27`) y watchdog. |
| `include/Comunicacion.h`, `src/Comunicacion.cpp` | Protocolo JSON-Lines bidireccional asíncrono y prioridad inmediata para `EMERGENCY_STOP`. |
| `src/main.cpp` | Orquestación FreeRTOS dual-core (`TaskControl` en Core 1 y `TaskComms` en Core 0). |

### 6.3. Evaluación técnica: Arduino convencional vs. FreeRTOS

| Aspecto | Alternativa A: `loop()` Arduino convencional | Alternativa B: FreeRTOS Dual-Core (Seleccionada) |
|---|---|---|
| **Determinismo de $T_s = 40\text{ ms}$** | Sensible a bloqueos de `Serial.println()` si el búfer TX USB se llena o al parsear JSON largos | **Estricto** mediante `vTaskDelayUntil` en Core 1 (prioridad 3), completamente aislado de `Serial` en Core 0 |
| **Uso de hardware ESP32** | Desaprovecha el segundo núcleo (Core 0 queda subutilizado) | Aprovecha ambos núcleos Xtensa LX6 a 240 MHz |
| **Complejidad de código** | Menor | Moderada y limpia (2 tareas, 1 mutex, 1 cola de longitud 4) |
| **Riesgo de jitter en pulsos `STEP`** | Bajo si usa `esp_timer`, pero el control puede retrasarse | Mínimo: `esp_timer` (5 kHz) + `TaskControl` (Core 1) + `TaskComms` (Core 0) |

**Justificación:** Como la planta transmite telemetría JSON detallada de 20 campos a 25 Hz ($\approx 280\text{ bytes/paquete} \approx 24\text{ ms}$ de tiempo de transmisión a 115200 bps si el búfer UART satura), **FreeRTOS dual-core ofrece una ventaja real y medible** al impedir que la serialización/envío de la GUI retrase el muestreo I²C o el cálculo del controlador.

```mermaid
flowchart LR
    T["esp_timer (5 kHz)"] -->|"STEP/DIR/EN"| M["Driver A4988 + NEMA 17"]
    C1["Core 1: TaskControl (Prio 3, Ts=40 ms)"] -->|"I2C 0x30/0x31"| S["2x VL53L0X"]
    C1 -->|"setTargetUEffRad (spinlock)"| M
    C1 -->|"xQueueSend (no bloqueante)"| Q["gTelemetryQueue (len=4)"]
    Q --> C0["Core 0: TaskComms (Prio 1, 5 ms)"]
    C0 <-->|"USB Serial 115200 JSON"| PC["GUI Python (PySide6)"]
    C0 -->|"gStateMutex (comandos/E-STOP)"| C1
```

- **Protección de variables compartidas:** `gStateMutex` protege cambios de parámetros/controlador y lectura del estado del `Supervisor`; `portMUX_TYPE` protege los contadores de pasos entre `TaskControl` y el callback `esp_timer`; `gTelemetryQueue` transfiere copias por valor sin bloqueo (descartando el paquete más viejo si la PC no lee).
- **Transferencia sin saltos (*Bumpless Transfer*):** Al recibir `SELECT_CONTROLLER`, el nuevo controlador invoca `reset(x_m, u_actual_rad, r_m)` inicializando su estado integral para igualar el ángulo real del motor antes de la primera iteración, evitando escalones bruscos en el NEMA 17.

---

## 7. Interfaz gráfica de supervisión y control (`gui_python/`)

### 7.1. Comparación tecnológica: Interfaz Web ESP32 vs. Escritorio Python

| Criterio | Alternativa A: Web alojada en ESP32 (Wi-Fi + WebSocket) | Alternativa B: Aplicación Python (PySide6 + PyQtGraph + PySerial) |
|---|---|---|
| **Estabilidad del lazo de control** | El stack Wi-Fi/TCP consume RAM e interrupciones en Core 0 | **Máxima**: comunicación USB-Serial liviana, cero overhead Wi-Fi |
| **Fluidez de gráficas en tiempo real** | Moderada (Chart.js sufre lag con 6 trazas a 25 Hz) | **Excelente** (PyQtGraph renderiza 6 curvas en tiempo real a >50 FPS) |
| **Registro y exportación CSV** | Limitado por memoria SPIFFS/LittleFS y descarga manual | **Nativo e ilimitado** con `Pandas` directo al disco del PC |
| **Reproducibilidad y análisis** | Requiere herramientas externas | Integración directa con `NumPy`, `SciPy` y `analisis/comparar_controladores.py` |

**Selección justificada:** **Aplicación de escritorio en Python (`PySide6` + `PyQtGraph` + `PySerial` + `NumPy` + `Pandas`)**, con modo simulación local integrado (`--sim`) para validar toda la interfaz sin necesidad de hardware conectado.

### 7.2. Protocolo de comunicación serial JSON-Lines (115200 bps, UTF-8)

- **Telemetría ESP32 $\to$ Python (25 Hz, asíncrona):**
  ```json
  {"type":"telemetry","ts_ms":12400,"ctrl_id":2,"state":"running","sp_src":"gui","s1_mm":209.0,"s2_mm":210.0,"pos_mm":209.4,"ref_mm":210.0,"err_mm":0.6,"u_rad":0.0042,"u_deg":0.24,"m_tgt_deg":86.18,"m_act_deg":86.20,"step_hz":12.5,"dir":0,"s1_ok":true,"s2_ok":true,"m_en":true,"exec_us":62,"dt_ms":40.0}
  ```
- **Comandos Python $\to$ ESP32 (con respuesta `ack` o `error`):**
  - `{"cmd":"EMERGENCY_STOP"}` *(máxima prioridad: vacía cola TX en PC y detiene motor sin esperar mutex si está ocupado)*
  - `{"cmd":"CLEAR_ESTOP"}`, `{"cmd":"START_CONTROL"}`, `{"cmd":"STOP_CONTROL"}`, `{"cmd":"RESET_TESTS"}`
  - `{"cmd":"SELECT_CONTROLLER","id":1|2|3}`
  - `{"cmd":"SET_SETPOINT","ref_mm":210.0,"source":"gui"|"sensor2"}`
  - `{"cmd":"SET_PARAMS","controller":1,"kp":3.72,"ki":0.92,"kd":2.75,"N":8.0,"kt":0.58}`
  - `{"cmd":"RESET_PARAMS","controller":1}`, `{"cmd":"SET_LIMITS","min_deg":75.9,"max_deg":105.0,"safe_deg":86.42}`
  - `{"cmd":"SET_ZERO","angle":86.42}`, `{"cmd":"SET_MOTOR_ENABLE","enabled":true|false}`, `{"cmd":"PING"}`, `{"cmd":"GET_STATUS"}`

### 7.3. Secuencia de funcionamiento integrado (pasos 1 a 13)

1. Encender fuente de 12 V (con $V_{\text{ref}}$ calibrado) y conectar USB del ESP32.
2. El firmware ejecuta la secuencia `XSHUT` e inicializa VL53L0X #1 (`0x30`) y #2 (`0x31`).
3. Se inicializa el driver A4988 y el `esp_timer` a 5 kHz con el motor en posición horizontal segura.
4. Verificar que el motor retiene el eje sin vibración ni calentamiento anómalo.
5. Ejecutar `python gui_python/main.py --port COM3` (o `--sim` para prueba sin hardware) y pulsar **Conectar**.
6. Comprobar en el Panel D que `S1: OK`, `S2: OK` y la posición de la bola en vivo coincide con su ubicación física.
7. Seleccionar Controlador 1 (PID), 2 (LQI) o 3 (SMC) en el Panel A y pulsar **Cambiar Controlador** (verificar confirmación `ACK`).
8. Configurar fuente de setpoint (`GUI` o `Sensor 2 VL53L0X`), referencia inicial y parámetros en el Panel B.
9. Pulsar **Iniciar Control** en el Panel E.
10. Supervisar las tres gráficas simultáneas (Panel C) y los indicadores de `step_hz`, `exec_us` y `dt_ms` (Panel D).
11. Ajustar parámetros en línea si se desea y pulsar **Aplicar Parámetros** (validación de rangos activa en el ESP32).
12. Pulsar **Detener Control** (la viga retorna suavemente a horizontal segura) o **PARADA DE EMERGENCIA** ante cualquier anomalía.
13. Pulsar **Guardar CSV** para exportar la prueba completa y compararla con `analisis/comparar_controladores.py`.

---

## 8. Evaluación y comparación cuantitativa del desempeño

Los tres controladores se evalúan bajo condiciones estrictamente idénticas: misma referencia escalonada (en modo `GUI` para repetibilidad exacta), mismas mediciones filtradas, mismo $T_s = 40\text{ ms}$, misma saturación $|u_{\text{eff}}| \le 10^\circ$ y misma posición inicial $x_0 = 120\text{ mm}$.

### 8.1. Indicadores de desempeño (definición, ecuación, cálculo discreto e interpretación)

1. **Error en estado estacionario ($e_{ss}$):** $e_{ss} = \lim_{t\to\infty}(r(t)-x(t))$. Cálculo: media de $e[k]$ en el último 15% del ensayo. Interpreta la capacidad de anular desnivel $\alpha_0$ y fricción estática.
2. **Tiempo de establecimiento ($t_s$):** primer instante tras el cual $|e(t)| \le \max(0.02|\Delta r|,\, 3\text{ mm})$ de forma permanente. Mide la rapidez efectiva de posicionamiento.
3. **Tiempo de respuesta / subida ($t_r$):** $t_r = t_{90\%} - t_{10\%}$ del escalón. Mide la agilidad inicial del sistema.
4. **Sobreimpulso ($M_p$):** $M_p = \frac{\max(x) - r}{\Delta r}\times 100\%$. Mide el riesgo de exceder el rango útil o golpear topes.
5. **IAE (*Integral of Absolute Error*):** $\text{IAE} = \int_0^T |e(t)|\,dt \approx \sum \frac{|e_k|+|e_{k-1}|}{2} T_s$. Penaliza errores acumulados independientemente de su signo.
6. **ISE (*Integral of Squared Error*):** $\text{ISE} = \int_0^T e(t)^2\,dt \approx \sum \frac{e_k^2+e_{k-1}^2}{2} T_s$. Penaliza severamente errores grandes iniciales.
7. **ITAE:** $\text{ITAE} = \int_0^T t|e(t)|\,dt$. Penaliza oscilaciones persistentes tardías.
8. **Rechazo de perturbaciones:** desviación pico $\max_{t\ge t_d} |e(t)|$ y tiempo de recuperación tras un impulso controlado sobre la bola.
9. **Estabilidad y oscilaciones en equilibrio:** desviación estándar $\sigma_{x,\text{ss}}$ de $x[k]$ en el último 15% del ensayo.
10. **Esfuerzo de control ($u_{\text{rms}}$ y variación total $\text{TV}(u)$):** $u_{\text{rms}} = \sqrt{\frac{1}{N}\sum u_k^2}$ y $\text{TV}(u) = \sum |u_k - u_{k-1}|$. Cuantifica el trabajo mecánico, calentamiento del A4988 y desgaste/riesgo de pérdida de pasos.
11. **Sensibilidad al ruido:** razón $\text{TV}(u)$ con bola estática en el setpoint.
12. **Tiempo de ejecución (`exec_us`) y regularidad de pulsos `STEP` (`step_hz`):** medidos directamente en el ESP32; se verifica `exec_us` $\ll 40000\,\mu\text{s}$ y `step_hz` $\le 1600\text{ Hz}$ sin saturar el timer de 5 kHz.

### 8.2. Protocolo de las 5 pruebas experimentales

- **Prueba 1 (Regulación constante):** mantener $r = 210\text{ mm}$ durante 15 s (mide $\sigma_{x,\text{ss}}$, $e_{ss}$ y sensibilidad al ruido).
- **Prueba 2 (Escalón único):** $120 \to 280\text{ mm}$ durante 10 s, 3 repeticiones por controlador (mide $t_r, t_s, M_p$, IAE, ISE).
- **Prueba 3 (Multi-setpoint):** secuencia $200 \to 280 \to 120 \to 300 \to 210\text{ mm}$ (valida desempeño en toda la viga y simetría izquierda/derecha).
- **Prueba 4 (Perturbación controlada):** desplazar la bola con un toque reproducible (o soltar un péndulo ligero) en $t = 7\text{ s}$ estando en equilibrio en $220\text{ mm}$.
- **Prueba 5 (Seguimiento interactivo con Sensor 2):** activar `source = sensor2` y mover un blanco físico frente al VL53L0X #2 verificando seguimiento suave sin *derivative kick*.

Procesamiento automatizado con Python:
```bash
python analisis/comparar_controladores.py --pid prueba_pid.csv --lqi prueba_lqi.csv --smc prueba_smc.csv --out analisis/reporte_exp
```

---

## 9. Seguridad y protección del sistema

El ESP32 mantiene protecciones locales autónomas (no depende exclusivamente de la GUI):

| Condición de riesgo | Mecanismo de detección (local en ESP32) | Estado seguro definido |
|---|---|---|
| **Límites físicos de la bola** | `constrain` de referencia en $[60, 360]\text{ mm}$ y validación en $[26, 398]\text{ mm}$ | Referencia acotada con margen $\ge 34\text{ mm}$ a los topes |
| **Límites angulares de la viga** | Saturación estricta en `MotorStepper::setTargetAngleDeg` ($[75.9^\circ, 105.0^\circ]$) | El stepper jamás supera el rango validado |
| **Velocidad y aceleración excesivas** | Rampa trapezoidal `esp_timer` ($\omega_{\max}=180^\circ/\text{s}$, $a_{\max}=800^\circ/\text{s}^2$, tope 85% timer) | Aceleración acotada; previene pérdida de pasos |
| **Lecturas inválidas / desconexión Sensor 1** | `RangeStatus == 4`, fuera de `[10, 1200] mm` o *timeout* $> 400\text{ ms}$ | Transición a `FAULT_SENSOR`, fin del control y retorno a horizontal segura ($86.42^\circ$) |
| **Desconexión Sensor 2 (setpoint)** | Flag `s2Valid = false` | Degradación segura automática hacia el último setpoint seguro de GUI |
| **Pérdida de comunicación con la GUI** | Watchdog serial (`5000 ms` sin `PING`/comandos en modo `GUI`) | Paso a `IDLE` y nivelación automática horizontal |
| **Parada de emergencia física o GUI** | Botón físico `GPIO 27` (`INPUT_PULLUP`, activo `LOW`) o comando prioritario `EMERGENCY_STOP` | Estado `EMERGENCY_STOP`, freno inmediato de pulsos `STEP` con retención (requiere rearme explícito `CLEAR_ESTOP`) |
| **Sobretemperatura del driver A4988** | Apagado térmico hardware interno del A4988 ($165^\circ\text{C}$) + disipador + botón `Motor libre` | Desenergizar `ENABLE = HIGH` al detener sesiones largas |
| **Saturación / valores `NaN`/`Inf`** | Anti-windup (*back-calculation* / *clamping*) y guardia `isfinite(uCmdRad)` | Saturación acotada sin *windup*; ante `NaN`, dispara `EMERGENCY_STOP` |

---

## 10. Recomendaciones y conclusiones

1. **Controlador más sencillo de diseñar e implementar:** **PID Discreto 2-DOF** (ecuaciones cerradas por ubicación de polos, 12 operaciones en punto flotante por ciclo, $0\%$ de sobreimpulso y $t_s = 4.92\text{ s}$ en simulación nominal).
2. **Controlador con mejor desempeño global:** **LQI Discreto + Observador de Luenberger**, al lograr el mejor tiempo de establecimiento nominal ($4.60\text{ s}$) y bajo incertidumbre ($4.12\text{ s}$), cero sobreimpulso, mejor rechazo a perturbaciones impulsivas ($35.4\text{ mm}$ de desviación máxima) y **40–45% menos esfuerzo/variación angular en el motor NEMA 17** bajo ruido del VL53L0X ($\text{TV}(u) = 273^\circ\text{–}330^\circ$ vs. $458^\circ\text{–}562^\circ$).
3. **Controlador con menor procesamiento computacional:** **PID Discreto 2-DOF** (~20 $\mu\text{s}$), aunque los tres consumen $< 0.25\%$ de un ciclo de $40\text{ ms}$ en el ESP32.
4. **Controlador con mayor robustez ante incertidumbre paramétrica y rapidez transitoria:** **SMC Integral Suavizado**, logrando el menor tiempo de subida ($1.40\text{ s}$ nominal, $1.72\text{ s}$ con $\theta_2 -20\%$) y el menor IAE/ISE y error estacionario bajo incertidumbre ($|e_{ss}| = 0.54\text{ mm}$), a costa de un mayor esfuerzo de control.
5. **Uso de FreeRTOS:** **Sí conviene** por la separación física en los dos núcleos del ESP32 (Core 1 para control a 25 Hz estrictos, Core 0 para telemetría JSON serial), complementado con `esp_timer` a 5 kHz para los pulsos `STEP`.
6. **Tecnología de interfaz gráfica:** **Python (`PySide6` + `PyQtGraph` + `PySerial` + `Pandas`)** sobre USB Serial, garantizando estabilidad del ESP32, gráficas fluidas y exportación CSV directa.
7. **Orden óptimo de ejecución del proyecto:**
   1) Verificar calibración física de los 2 VL53L0X (`0x30` y `0x31`) y ajuste $V_{\text{ref}}$ del A4988 $\to$
   2) Ejecutar simulaciones (`simulacion/simular_y_comparar.py`) y probar la GUI en modo `--sim` $\to$
   3) Cargar `firmware_esp32/` con PlatformIO y validar sensores + signo del motor sin bola $\to$
   4) Validar lazo cerrado empezando por PID 2-DOF, luego LQI y finalmente SMC $\to$
   5) Ejecutar el protocolo de 5 pruebas, exportar CSVs y generar tablas/gráficas con `analisis/comparar_controladores.py`.

---

## 11. Bibliografía técnica

1. Åström, K. J., & Hägglund, T. (2006). *Advanced PID Control*. ISA — The Instrumentation, Systems, and Automation Society. ISBN: 978-1-55617-942-6.
2. Åström, K. J., & Wittenmark, B. (2011). *Computer-Controlled Systems: Theory and Design* (3rd ed.). Dover Publications. ISBN: 978-0-486-48613-0.
3. Franklin, G. F., Powell, J. D., & Workman, M. L. (1998). *Digital Control of Dynamic Systems* (3rd ed.). Addison-Wesley. ISBN: 978-0-201-82054-6.
4. Ogata, K. (1995). *Discrete-Time Control Systems* (2nd ed.). Prentice Hall. ISBN: 978-0-13-034281-2.
5. Slotine, J.-J. E., & Li, W. (1991). *Applied Nonlinear Control*. Prentice Hall. ISBN: 978-0-13-040890-7.
6. Utkin, V., Guldner, J., & Shi, J. (2009). *Sliding Mode Control in Electro-Mechanical Systems* (2nd ed.). CRC Press. DOI: [10.1201/9781420065619](https://doi.org/10.1201/9781420065619).
7. Hauser, J., Sastry, S., & Kokotovic, P. (1992). Nonlinear control via approximate input-output linearization: The ball and beam example. *IEEE Transactions on Automatic Control*, 37(3), 392–398. DOI: [10.1109/9.119645](https://doi.org/10.1109/9.119645).
8. STMicroelectronics. (2018). *VL53L0X: World's smallest Time-of-Flight ranging and gesture detection sensor — Datasheet (DocID029104)*. https://www.st.com/resource/en/datasheet/vl53l0x.pdf
9. Allegro MicroSystems. (2014). *A4988: DMOS Microstepping Driver with Translator and Overcurrent Protection — Datasheet*. https://www.allegromicro.com/~/media/Files/Datasheets/A4988-Datasheet.ashx
10. Espressif Systems. (2024). *ESP32 Technical Reference Manual & ESP-IDF High Resolution Timer (`esp_timer`) / FreeRTOS SMP Documentation*. https://docs.espressif.com/projects/esp-idf/en/latest/esp32/
