# Diseño, simulación e implementación de tres controladores para una planta Ball & Beam utilizando ESP32 DevKit V1, PlatformIO y una interfaz gráfica de supervisión

## Contexto general del proyecto

Estoy desarrollando un proyecto de control automático sobre una planta experimental tipo **Ball & Beam (bola y viga)**. Recientemente he entrenado y obtenido un modelo matemático experimental de la planta, que deseo utilizar como punto de partida para diseñar, simular e implementar tres estrategias de control diferentes en un microcontrolador ESP32.

El objetivo es diseñar, simular e implementar los tres controladores sobre la misma planta experimental, compararlos mediante pruebas en tiempo real y desarrollar una interfaz gráfica que permita supervisar el sistema, seleccionar los controladores, modificar sus parámetros y visualizar la respuesta dinámica de la planta.

### Hardware disponible

La planta experimental utiliza los siguientes componentes:

| Componente            | Modelo          | Función                                                                   |
| --------------------- | --------------- | ------------------------------------------------------------------------- |
| Microcontrolador      | ESP32 DevKit V1 | Ejecución de los algoritmos de control y comunicación.                    |
| Sensores de distancia | 2 × VL53L0X     | Adquisición de la posición de la bola mediante medición de distancia ToF. |
| Driver de motor       | A4988           | Control del motor paso a paso mediante señales STEP y DIR.                |
| Motor                 | NEMA 17         | Accionamiento mecánico para modificar la inclinación de la viga.          |

Utiliza esta configuración de hardware como referencia para todas las propuestas matemáticas, electrónicas y de programación.

No propongas componentes diferentes sin justificar previamente por qué serían necesarios.

---

## 1. Selección de los controladores

Recomiéndame tres estrategias de control apropiadas para una planta Ball & Beam, considerando:

- Facilidad de diseño e implementación en el ESP32.
- Desempeño y estabilidad del sistema en lazo cerrado.
- Capacidad para controlar la posición de la bola.
- Robustez ante perturbaciones, ruido de sensores y variaciones del modelo.
- Complejidad computacional y cantidad de parámetros de ajuste.
- Compatibilidad con un modelo matemático obtenido experimentalmente.
- Viabilidad de implementación en tiempo discreto.
- Compatibilidad con un actuador basado en motor paso a paso y driver A4988.

Incluye una tabla comparativa que contemple ventajas, desventajas, complejidad matemática, requerimientos computacionales y dificultad de implementación.

Explica cuál recomendarías como primera opción y cuál permitiría realizar una comparación de desempeño más interesante desde el punto de vista académico y experimental.

Prioriza controladores que puedan ejecutarse eficientemente en el ESP32 sin requerir recursos computacionales excesivos.

## 2. Análisis del modelo experimental y desarrollo matemático

Utiliza como punto de partida el modelo matemático experimental previamente identificado.

Para cada controlador seleccionado:

1. Identifica las variables de entrada y salida del modelo.
2. Explica cómo se obtiene la función de transferencia o representación en espacio de estados.
3. Analiza las posibles simplificaciones del modelo.
4. Desarrolla matemáticamente el controlador.
5. Obtén la ecuación característica del sistema en lazo cerrado.
6. Desarrolla la ley de control.
7. Identifica los parámetros que deben calcularse o ajustarse.
8. Explica la influencia de cada parámetro en la respuesta dinámica.
9. Determina las condiciones necesarias para garantizar la estabilidad.
10. Obtén la representación discreta para su implementación en el ESP32.

Presenta las ecuaciones paso a paso, no solamente las expresiones finales.

Para cada controlador incluye:

- Modelo matemático utilizado.
- Función de transferencia o modelo en espacio de estados.
- Ecuaciones de diseño.
- Ecuación característica en lazo cerrado.
- Ley de control.
- Ecuación en tiempo discreto.
- Parámetros de ajuste.
- Condiciones de estabilidad.

Diferencia claramente el modelo experimental de la planta, el modelo del actuador y la dinámica completa del sistema.

No inventes parámetros ni resultados. Si falta información, indica qué dato adicional se necesita.

## 3. Análisis de sensores VL53L0X y adquisición de posición

La planta utiliza dos sensores de distancia VL53L0X conectados al ESP32 DevKit V1 mediante comunicación I²C.

Desarrolla un análisis técnico para determinar cómo aprovechar las dos mediciones y obtener la posición física de la bola sobre la viga.

### 3.1. Configuración de los sensores

Explica:

- Funcionamiento del sensor VL53L0X.
- Comunicación I²C con el ESP32.
- Pines SDA y SCL.
- Alimentación y compatibilidad eléctrica.
- Uso de los pines XSHUT.
- Inicialización individual de ambos sensores.
- Asignación de direcciones I²C diferentes.
- Secuencia de inicialización.
- Frecuencia de adquisición de datos.

Considera que ambos sensores VL53L0X tienen la misma dirección I²C predeterminada, por lo que debes explicar cómo resolver este conflicto mediante XSHUT y asignación de direcciones alternativas.

### 3.2. Obtención de la posición de la bola

Analiza la geometría y ubicación de los sensores para establecer la relación matemática entre las distancias medidas y la posición de la bola.

Desarrolla:

1. Definición de un sistema de coordenadas.
2. Identificación de las distancias medidas por cada sensor.
3. Relación entre las mediciones y la posición de la bola.
4. Conversión de distancia a unidades físicas.
5. Determinación del punto de referencia.
6. Calibración de los sensores.
7. Validación experimental de la posición calculada.

No asumas que el promedio de las dos mediciones representa la posición de la bola. Primero analiza la ubicación y orientación de los sensores.

Si la geometría real de montaje no está documentada, solicita las dimensiones, posiciones y orientaciones necesarias antes de establecer la ecuación definitiva.

### 3.3. Procesamiento digital de las mediciones

Evalúa técnicas de filtrado digital apropiadas para las lecturas de los VL53L0X.

Considera:

- Filtro de media móvil.
- Filtro exponencial.
- Filtro de Kalman, si está justificado.
- Detección de valores inválidos.
- Rechazo de mediciones atípicas.
- Tratamiento de pérdidas de comunicación.
- Compensación de ruido y variaciones de lectura.

Compara la complejidad computacional y el efecto de cada filtro sobre el retardo de medición.

Selecciona una alternativa adecuada para el ESP32 y explica cómo integrarla con los controladores.

## 4. Modelado del actuador: A4988 y motor NEMA 17

La inclinación de la viga se modifica mediante un motor paso a paso NEMA 17 controlado por un driver A4988.

Analiza el funcionamiento de este conjunto y desarrolla el modelo necesario para integrarlo con los controladores.

### 4.1. Funcionamiento del hardware

Explica:

- Funcionamiento del motor NEMA 17.
- Funcionamiento del driver A4988.
- Señales STEP, DIR y ENABLE.
- Configuración de micropasos mediante MS1, MS2 y MS3.
- Alimentación del motor y del driver.
- Configuración de corriente del A4988.
- Consideraciones térmicas y eléctricas.
- Conexión con el ESP32 DevKit V1.

No inventes la corriente nominal ni las características eléctricas del motor. Solicita su referencia o ficha técnica cuando sean necesarias.

### 4.2. Relación entre movimiento del motor e inclinación de la viga

Desarrolla la relación matemática entre:

- Número de pasos del motor.
- Posición angular del eje.
- Transmisión mecánica.
- Inclinación de la viga.
- Movimiento de la bola.

Considera que la transmisión mecánica debe conocerse para obtener una relación precisa entre los pasos del motor y el ángulo de inclinación.

Si se utilizan poleas, engranajes, tornillos u otro mecanismo, incluye su relación de transmisión en el modelo.

### 4.3. Conversión de la salida del controlador

Analiza cómo convertir la acción de control calculada por cada controlador en comandos compatibles con el A4988.

Diferencia:

- Salida matemática del controlador.
- Referencia de posición o velocidad del motor.
- Frecuencia de pulsos STEP.
- Sentido de giro mediante DIR.
- Habilitación del driver mediante ENABLE.
- Posición estimada del motor.

Determina si conviene que los controladores entreguen una referencia de posición angular, velocidad angular o alguna otra variable.

Justifica la selección a partir del modelo experimental y la dinámica del actuador.

### 4.4. Generación de pulsos y limitaciones físicas

Desarrolla una estrategia de generación de pulsos STEP que no bloquee la ejecución del ESP32.

Considera:

- Frecuencia de pulsos.
- Velocidad máxima.
- Aceleración y desaceleración.
- Límites mecánicos de movimiento.
- Configuración de micropasos.
- Prevención de pérdida de pasos.
- Arranque y detención controlados.
- Saturación de la referencia de movimiento.

Evalúa el uso de temporizadores o periféricos del ESP32 y bibliotecas apropiadas para el control del motor.

Explica cómo garantizar que la generación de pulsos no interfiera con la adquisición de los sensores ni con el periodo de muestreo del controlador.

### 4.5. Integración del modelo de la planta y el actuador

Determina cómo se relacionan matemáticamente el controlador, el motor paso a paso, el mecanismo de inclinación y la posición de la bola.

Establece si el modelo experimental disponible ya incorpora la dinámica del actuador o si es necesario modelar ambos subsistemas por separado.

Evita diseñar un controlador suponiendo una relación ideal e instantánea entre la señal de control y la inclinación de la viga cuando el actuador presenta retardos, límites de velocidad o aceleración.

## 5. Guía detallada de diseño, simulación y validación

Para cada controlador desarrolla las siguientes etapas.

### Etapa 1. Preparación del modelo experimental

- Identificación de variables de entrada y salida.
- Definición de unidades físicas.
- Análisis del comportamiento dinámico.
- Evaluación de la validez del modelo.
- Determinación del punto de operación.
- Identificación de limitaciones físicas.
- Selección del tiempo de muestreo.
- Análisis de la dinámica del actuador.

### Etapa 2. Diseño matemático

- Desarrollo de las ecuaciones.
- Cálculo de parámetros.
- Selección de valores iniciales.
- Análisis de estabilidad.
- Obtención del modelo en lazo cerrado.
- Conversión del controlador a tiempo discreto.
- Consideración de las limitaciones del motor.

### Etapa 3. Simulación

Explica cómo simular cada controlador antes de implementarlo físicamente.

Incluye:

- Configuración del modelo experimental.
- Implementación del controlador.
- Modelado del actuador.
- Generación de señales de referencia.
- Evaluación de la respuesta transitoria y permanente.
- Análisis de estabilidad.
- Incorporación de saturaciones y perturbaciones.
- Comparación entre el modelo y la respuesta controlada.

Indica si conviene utilizar MATLAB/Simulink o Python y proporciona ejemplos de simulación.

### Etapa 4. Implementación experimental

- Integración de sensores y actuadores.
- Calibración de los VL53L0X.
- Verificación del sentido de giro del motor.
- Configuración del A4988.
- Ajuste inicial de parámetros.
- Pruebas de funcionamiento.
- Validación en lazo cerrado.
- Comparación de resultados experimentales con simulaciones.

## 6. Desarrollo del software con VS Code + PlatformIO

Para cada controlador proporciona el código completo y funcional para implementar el algoritmo en el ESP32 DevKit V1 utilizando Visual Studio Code, PlatformIO IDE y framework Arduino.

### 6.1. Configuración del entorno

Explica paso a paso:

- Instalación de Visual Studio Code.
- Instalación de PlatformIO IDE.
- Creación del proyecto.
- Selección de la placa ESP32 DevKit V1.
- Configuración del framework Arduino.
- Configuración de `platformio.ini`.
- Instalación de bibliotecas.
- Compilación y carga del programa.
- Configuración del monitor serial.

Incluye el archivo `platformio.ini` completo.

### 6.2. Estructura modular

Propón una arquitectura organizada que separe adquisición de datos, procesamiento de señales, control, accionamiento del motor, comunicación y supervisión.

Utiliza como referencia:

```text
BallAndBeam/
│
├── platformio.ini
│
├── include/
│   ├── Config.h
│   ├── SensorVL53L0X.h
│   ├── Filtro.h
│   ├── MotorStepper.h
│   ├── ControladorPID.h
│   ├── Controlador2.h
│   ├── Controlador3.h
│   ├── Comunicacion.h
│   └── Supervisor.h
│
├── src/
│   ├── main.cpp
│   ├── SensorVL53L0X.cpp
│   ├── Filtro.cpp
│   ├── MotorStepper.cpp
│   ├── ControladorPID.cpp
│   ├── Controlador2.cpp
│   ├── Controlador3.cpp
│   ├── Comunicacion.cpp
│   └── Supervisor.cpp
│
└── lib/
```

Puedes modificar esta estructura si existe una arquitectura más apropiada.

Explica la responsabilidad de cada archivo.

### 6.3. Desarrollo de los controladores

Para cada controlador proporciona:

- Archivos `.h` y `.cpp` completos.
- Implementación de la ley de control en tiempo discreto.
- Parámetros configurables.
- Inicialización y actualización del controlador.
- Funciones independientes para calcular la acción de control.
- Comentarios que expliquen las operaciones matemáticas.
- Manejo de saturación.
- Reinicio de estados internos cuando sea necesario.
- Protección ante valores inválidos y lecturas erróneas.

La implementación debe corresponder exactamente con las ecuaciones matemáticas desarrolladas.

### 6.4. Ejecución en tiempo real

Implementa una ejecución periódica del algoritmo de control que garantice un tiempo de muestreo constante.

Considera:

- Uso de `micros()` o temporizadores.
- Evitar retardos bloqueantes mediante `delay()`.
- Separar adquisición, filtrado y control.
- Evitar operaciones innecesarias dentro del ciclo de control.
- Considerar la capacidad de procesamiento del ESP32.
- Evitar que la comunicación interfiera con el control.
- Garantizar que la generación de pulsos STEP no bloquee el sistema.

### 6.5. Evaluación de FreeRTOS

Analiza si conviene implementar FreeRTOS para organizar las tareas del ESP32.

No lo incorpores obligatoriamente si una arquitectura sencilla basada en el ciclo principal de Arduino ofrece un desempeño suficiente.

Compara:

**Alternativa A: Arduino convencional**

- Adquisición de sensores.
- Filtrado.
- Ejecución periódica del control.
- Generación de pulsos para el motor.
- Comunicación con la interfaz.
- Supervisión.

**Alternativa B: FreeRTOS**

- Tarea de adquisición de sensores.
- Tarea de filtrado y procesamiento.
- Tarea de control con prioridad adecuada.
- Tarea de generación o gestión del movimiento del motor.
- Tarea de comunicación con la interfaz gráfica.
- Tarea de supervisión y registro.

Si FreeRTOS representa una ventaja real, desarrolla:

1. Justificación de su utilización.
2. Diagrama de arquitectura de tareas.
3. Prioridades recomendadas.
4. Periodos de ejecución.
5. Uso de colas, semáforos y mutex cuando sean necesarios.
6. Mecanismos de comunicación entre tareas.
7. Protección de variables compartidas.
8. Consideraciones de sincronización y latencia.
9. Código completo.

La tarea de control debe tener prioridad sobre las tareas de supervisión y comunicación cuando el análisis temporal lo justifique.

La comunicación gráfica nunca debe bloquear ni alterar el periodo de muestreo del controlador.

### 6.6. Selección entre controladores

Diseña una estructura que permita seleccionar cualquiera de los tres algoritmos desde una variable de configuración o desde la interfaz gráfica.

Ejemplo:

```cpp
#define CONTROLADOR_SELECCIONADO 1
```

Cada valor representa una estrategia diferente.

El cambio de controlador debe realizarse sin modificar la adquisición de datos, el filtrado ni la configuración del hardware.

Implementa un mecanismo seguro para cambiar de controlador, evitando saltos bruscos en el movimiento del motor y reiniciando correctamente los estados internos del nuevo algoritmo.

Los tres controladores deben utilizar:

- La misma señal de referencia.
- Las mismas mediciones.
- El mismo periodo de muestreo.
- Los mismos límites de actuación.
- Las mismas condiciones experimentales.

## 7. Desarrollo de una interfaz gráfica de supervisión y control

Desarrolla una interfaz gráfica para interactuar con la planta Ball & Beam y visualizar su comportamiento durante la ejecución de cualquiera de los tres controladores.

Compara estas alternativas:

**Alternativa A: interfaz web alojada en el ESP32**

- Acceso desde navegador.
- Comunicación Wi-Fi.
- Visualización de variables.
- Cambio de controlador.
- Ajuste de parámetros.

**Alternativa B: aplicación de escritorio en Python**

- Ejecución desde un computador.
- Comunicación serial USB con el ESP32.
- Gráficas en tiempo real.
- Panel de configuración.
- Registro y exportación de datos.

Selecciona la alternativa más conveniente considerando estabilidad, rendimiento, facilidad de desarrollo y recursos disponibles.

### 7.1. Diseño de la interfaz

La interfaz debe incluir:

**A. Panel de selección**

- Selector del Controlador 1.
- Selector del Controlador 2.
- Selector del Controlador 3.
- Indicador del controlador activo.
- Confirmación de cambio.

**B. Panel de configuración**

- Posición de referencia de la bola.
- Parámetros ajustables de cada controlador.
- Botón para aplicar cambios.
- Botón para restablecer parámetros.
- Límites de operación.

**C. Panel de gráficas en tiempo real**

Mostrar simultáneamente:

1. Posición de referencia.
2. Posición real de la bola.
3. Error de seguimiento.
4. Señal de control calculada.
5. Referencia de movimiento del motor.
6. Movimiento estimado del motor, cuando sea posible.

**D. Panel de indicadores**

Mostrar:

- Controlador activo.
- Posición actual.
- Posición de referencia.
- Error instantáneo.
- Señal de control.
- Frecuencia de pulsos STEP.
- Sentido de giro.
- Tiempo de muestreo.
- Estado de comunicación.
- Estado de funcionamiento de la planta.

**E. Panel de operación**

Incluir:

- Iniciar control.
- Detener control.
- Parada de emergencia.
- Reiniciar pruebas.
- Conectar y desconectar el ESP32.
- Guardar datos experimentales.

La parada de emergencia debe tener prioridad sobre cualquier comando enviado desde la interfaz y llevar el actuador a un estado seguro definido según el hardware.

### 7.2. Comunicación entre interfaz y ESP32

Define un protocolo de comunicación que permita:

- Transmitir las mediciones de ambos sensores.
- Transmitir la posición calculada de la bola.
- Enviar la referencia de posición.
- Seleccionar controladores.
- Modificar parámetros.
- Iniciar y detener el control.
- Recibir la señal de control.
- Recibir el estado del motor.
- Confirmar la recepción de comandos.
- Detectar desconexiones y errores.

Si utilizas comunicación serial, define un protocolo estructurado y confiable.

Si utilizas Wi-Fi, analiza si conviene WebSocket, HTTP u otro protocolo.

La comunicación debe ser asíncrona respecto al ciclo de control.

### 7.3. Desarrollo de la interfaz

Si seleccionas Python, considera:

- PySide6 o PyQt para la interfaz.
- PyQtGraph para gráficas en tiempo real.
- PySerial para comunicación serial.
- NumPy para procesamiento de datos.
- Pandas para registro y exportación.

Si seleccionas interfaz web, considera:

- HTML.
- CSS.
- JavaScript.
- WebSocket.
- Chart.js.

Proporciona todos los archivos necesarios, código completo e instrucciones de ejecución.

### 7.4. Funcionamiento integrado

Explica paso a paso:

1. Encendido del ESP32.
2. Inicialización de los dos VL53L0X.
3. Inicialización del driver A4988.
4. Verificación del motor NEMA 17.
5. Establecimiento de comunicación con la interfaz.
6. Visualización de las mediciones.
7. Selección del controlador.
8. Configuración de referencia y parámetros.
9. Inicio del control.
10. Visualización de la respuesta en tiempo real.
11. Modificación de parámetros cuando sea seguro.
12. Detención de la prueba.
13. Exportación de los datos.

El cambio de controlador debe poder realizarse sin volver a cargar el firmware.

## 8. Evaluación y comparación del desempeño

Propón una metodología experimental para comparar los tres controladores bajo las mismas condiciones.

Considera:

- Error en estado estacionario.
- Tiempo de establecimiento.
- Tiempo de respuesta.
- Sobreimpulso.
- IAE.
- ISE.
- Rechazo de perturbaciones.
- Estabilidad y oscilaciones de la bola.
- Esfuerzo de control.
- Sensibilidad al ruido.
- Tiempo de ejecución del algoritmo.
- Frecuencia y regularidad de los pulsos STEP.

Para cada indicador presenta:

1. Definición.
2. Ecuación matemática.
3. Método de cálculo a partir de los datos experimentales.
4. Interpretación de los resultados.

Propón pruebas de:

- Seguimiento de referencias constantes.
- Cambios escalonados de posición.
- Seguimiento de diferentes posiciones.
- Perturbaciones controladas.
- Evaluación ante ruido de medición.

Explica cómo procesar los datos con Python o MATLAB y generar gráficas y tablas comparativas.

La interfaz debe permitir guardar los registros experimentales en archivos CSV.

## 9. Seguridad y protección del sistema

Desarrolla medidas de protección para:

- Límites físicos de desplazamiento de la bola.
- Límites angulares de la viga.
- Límites de velocidad y aceleración del motor.
- Pérdida de pasos del motor.
- Lecturas inválidas de los sensores.
- Pérdida de comunicación con la interfaz.
- Desconexión de sensores.
- Sobretemperatura del driver.
- Condiciones de saturación del controlador.

Define un estado seguro para cada situación.

No dependas exclusivamente de la interfaz gráfica para ejecutar una parada de emergencia. El ESP32 debe conservar mecanismos locales de protección.

## 10. Recomendación y conclusiones

Al finalizar el análisis, establece:

- Cuál de los tres controladores es más sencillo de diseñar e implementar.
- Cuál ofrece mejores posibilidades de desempeño.
- Cuál requiere menos procesamiento computacional.
- Cuál presenta mayor robustez.
- Si conviene utilizar FreeRTOS.
- Qué tecnología de interfaz gráfica es más conveniente.
- Cómo organizar la arquitectura completa.
- En qué orden desarrollar, simular e implementar el proyecto.

Justifica las recomendaciones matemáticamente y mediante criterios técnicos.

## 11. Consideraciones técnicas y restricciones

1. Utiliza el modelo matemático experimental previamente identificado.
2. No asumas directamente el modelo teórico ideal de Ball & Beam.
3. No inventes parámetros, resultados ni características del hardware.
4. Diferencia valores calculados, parámetros ajustables y datos experimentales.
5. No asumas linealidad si el modelo experimental no la demuestra.
6. Considera las limitaciones de los sensores VL53L0X y del motor NEMA 17.
7. Justifica matemáticamente cada decisión.
8. Considera saturaciones, ruido, perturbaciones y retardos.
9. Mantén coherencia entre modelo, controlador, discretización y código.
10. Prioriza algoritmos eficientes para tiempo real.
11. Evita que la interfaz gráfica interfiera con el control.
12. Implementa protecciones ante pérdida de comunicación y lecturas inválidas.
13. Utiliza bibliografía técnica confiable, artículos científicos y libros especializados. Incluye DOI y enlaces cuando estén disponibles.

## 12. Información experimental que proporcionaré

Utiliza los archivos, datos y documentación que proporcionaré como fuente principal.

Antes de comenzar el diseño, analiza el modelo experimental y verifica que contiene toda la información necesaria.

Si falta algún dato, solicita específicamente la información requerida antes de asumir valores.

Presta atención a:

**Modelo experimental**

- Función de transferencia o espacio de estados.
- Parámetros identificados.
- Tiempo de muestreo.
- Variables de entrada y salida.
- Unidades físicas.
- Rango de operación.
- Condiciones de identificación.
- Código de entrenamiento.

**Sensores**

- Ubicación física de los dos VL53L0X.
- Orientación de cada sensor.
- Distancias de montaje.
- Dimensiones de la viga.
- Rango de medición.
- Conexiones I²C y XSHUT.

**Actuador**

- Referencia exacta del NEMA 17.
- Corriente nominal por fase.
- Tensión y alimentación.
- Relación de transmisión mecánica.
- Configuración de micropasos.
- Límites de movimiento.
- Conexiones del A4988.

No inventes la geometría de montaje ni las características eléctricas que no se hayan proporcionado.

## 13. Entregables esperados

El desarrollo debe producir:

1. Análisis y selección justificada de tres controladores.
2. Desarrollo matemático completo.
3. Modelos discretos.
4. Simulaciones en lazo cerrado.
5. Modelo de adquisición de posición con los dos VL53L0X.
6. Modelo de accionamiento con A4988 y NEMA 17.
7. Proyecto completo para ESP32 DevKit V1 con VS Code y PlatformIO.
8. Arquitectura modular.
9. Implementación de FreeRTOS únicamente si se justifica técnicamente.
10. Interfaz gráfica funcional.
11. Comunicación bidireccional entre ESP32 e interfaz.
12. Selección de controladores desde la interfaz.
13. Visualización en tiempo real de referencia, posición, error y señal de control.
14. Registro de datos experimentales en CSV.
15. Metodología de pruebas y validación.
16. Comparación cuantitativa del desempeño.
17. Documentación técnica y bibliografía.

**Objetivo general del proyecto:**

Desarrollar, simular e implementar tres controladores diferentes para una planta experimental Ball & Beam utilizando un modelo matemático obtenido mediante identificación experimental, ejecutar los algoritmos en un ESP32 DevKit V1 mediante Visual Studio Code y PlatformIO, adquirir la posición de la bola mediante dos sensores VL53L0X, controlar la inclinación de la viga mediante un driver A4988 y un motor paso a paso NEMA 17, y desarrollar una interfaz gráfica que permita seleccionar los controladores, modificar sus parámetros y visualizar la respuesta dinámica de la planta en tiempo real.

El resultado esperado es disponer de un sistema de control experimental completo, modular, supervisable, seguro y con capacidad de comparar cuantitativamente las tres estrategias de control.
