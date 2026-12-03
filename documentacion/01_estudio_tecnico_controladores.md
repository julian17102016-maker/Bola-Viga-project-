# Estudio Técnico: Selección, Modelado Matemático, Sensores, Actuador y Simulación (Secciones 1 a 5)

**Proyecto:** Diseño, simulación e implementación de tres controladores para una planta experimental _Ball & Beam_ (ESP32 DevKit V1, 2 × VL53L0X, A4988, NEMA 17).  
**Fuente del modelo experimental:** `C:\PlatformIO\PROYECTO_FINAL_CONTROL\BOLA_VIGA\results\models\modelo_experimental_final.json` (identificado sobre 20 repeticiones reales a 25 Hz).

---

## 1. Selección justificada de los tres controladores

La planta experimental _Ball & Beam_ identificada en `BOLA_VIGA` responde a una dinámica de segundo orden no lineal con polo integrador en el origen ($s=0$), amortiguamiento viscoso identificado ($\theta_3 = 0.6462\text{ s}^{-1}$), desfase de horizontalidad ($\alpha_0 = -3.58^\circ$), saturación angular del motor paso a paso NEMA 17 y ruido de medición del sensor óptico ToF VL53L0X ($\sigma \approx 1.5\text{–}2.5\text{ mm}$).

Se seleccionan tres estrategias complementarias que representan tres paradigmas distintos del control automático —**clásico**, **moderno óptimo en espacio de estados** y **no lineal robusto**— todas ejecutables en $< 150\,\mu\text{s}$ por iteración en el ESP32 a $T_s = 40\text{ ms}$ ($25\text{ Hz}$):

1. **Controlador 1 — PID Discreto 2-DOF con filtro derivativo en la medición (_Derivative-on-Measurement_) y anti-windup (_Back-Calculation_)**:
   - Referente industrial y académico directo.
   - Derivar sobre $-x(t)$ en lugar de $e(t)$ evita el _derivative kick_ cuando el usuario varía bruscamente el setpoint mediante el Sensor 2 (VL53L0X #2) o escalones desde la GUI.
   - El filtro derivativo $N$ limita la amplificación del ruido ToF hacia los pulsos `STEP` del A4988, y el anti-windup evita sobreimpulsos cuando el actuador satura en $\pm 10^\circ$.
2. **Controlador 2 — LQI Discreto (LQR con Acción Integral) + Observador de Estado de Luenberger**:
   - Aprovecha directamente la discretización exacta ZOH $(A_d, B_d, C_d)$ del modelo experimental identificado.
   - El observador discreto estima la velocidad $\hat{v}_k$ usando tanto la posición medida $y_k$ como el **ángulo real ejecutado por el stepper** $u_{\text{act},k-1}$, reduciendo significativamente el ruido transmitido al NEMA 17.
   - La función de costo cuadrática $J = \sum (\mathbf{x}_a^T Q \mathbf{x}_a + R u^2)$ permite equilibrar explícitamente rapidez de posicionamiento frente a suavidad y preservación de pasos del motor.
3. **Controlador 3 — Control por Modos Deslizantes Integral Suavizado (SMC — _Sliding Mode Control_) con capa límite $\tanh(s/\Phi)$ y compensación no lineal**:
   - Incorpora explícitamente la ecuación experimental no lineal completa ($\theta_1 x \dot{\alpha}^2$, $\theta_2 g \sin(\alpha-\alpha_0)$ y $\theta_3 \dot{x}$).
   - La superficie integral con separación integral elimina el error estacionario causado por derivas del cero horizontal $\alpha_0$ y pérdidas mecánicas.
   - La sustitución de $\text{sign}(s)$ por $\tanh(s/\Phi)$ suprime el _chattering_ de alta frecuencia, haciéndolo compatible con la inercia y límites de aceleración del motor paso a paso NEMA 17 + A4988.

### Tabla comparativa de estrategias de control

| Criterio                               | Controlador 1: PID Discreto 2-DOF                                                        | Controlador 2: LQI + Observador Luenberger                                                   | Controlador 3: SMC Integral Suavizado                                                                 |
| -------------------------------------- | ---------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------- |
| **Paradigma**                          | Control clásico en frecuencia/tiempo                                                     | Control moderno óptimo en espacio de estados                                                 | Control no lineal robusto (Lyapunov)                                                                  |
| **Uso del modelo experimental**        | Indirecto (cálculo de ganancias por polos)                                               | Directo (matrices $A_d, B_d, C_d$ y DARE)                                                    | Directo y no lineal ($\theta_1, \theta_2, \theta_3, \sin u$)                                          |
| **Ventajas principales**               | Sintonización intuitiva en planta; mínima matemática; bajo costo en CPU                  | Óptimo compromiso error vs. esfuerzo del NEMA 17; excelente filtrado de ruido vía observador | Máxima velocidad de subida; alta robustez frente a variaciones de $\theta_2, \theta_3$ y $\alpha_0$   |
| **Desventajas principales**            | Menos robusto ante cambios grandes de ganancia; derivada sensible a ruido si $N$ es alto | Requiere resolver DARE offline; depende de precisión de $A_d, B_d$                           | Mayor esfuerzo de control ($u_{\text{rms}}$); ajuste fino de $\Phi$ para evitar vibración del stepper |
| **Complejidad matemática**             | Baja                                                                                     | Media-Alta (Riccati discreta y separación)                                                   | Alta (superficie deslizante y análisis de Lyapunov)                                                   |
| **Carga computacional ESP32**          | Muy baja (~15–25 $\mu$s, ~12 FLOPs)                                                      | Baja (~35–55 $\mu$s, ~28 FLOPs)                                                              | Baja-Media (~50–80 $\mu$s, incluye `tanhf` y `asinf`)                                                 |
| **Parámetros de ajuste**               | 5 ($K_p, K_i, K_d, N, K_t$)                                                              | 6 ($K_x, K_v, K_i, L_1, L_2, K_t$; derivados de $Q, R$)                                      | 5 ($\lambda_1, \lambda_2, k_s, k_{ps}, \Phi$)                                                         |
| **Compatibilidad con A4988 + NEMA 17** | Alta (con filtro $N$ y anti-windup)                                                      | Muy alta (mínima variación total $\text{TV}(u)$)                                             | Media-Alta (gracias a capa límite $\tanh(s/\Phi)$)                                                    |
| **Dificultad de implementación**       | Baja                                                                                     | Media                                                                                        | Media-Alta                                                                                            |

- **Primera opción recomendada para puesta en marcha:** **PID Discreto 2-DOF**, por su trazabilidad física inmediata durante la verificación inicial de signos, límites y estabilidad en la planta física.
- **Comparación académica y experimental más enriquecedora:** **LQI + Observador vs. SMC**, ya que contrasta el mejor desempeño en eficiencia energética/suavidad de pulsos `STEP` bajo ruido ToF (LQI) frente a la mayor rapidez transitoria e invarianza ante incertidumbre paramétrica del modelo (SMC).

---

## 2. Análisis del modelo experimental y desarrollo matemático

### 2.1. Separación entre modelo de la planta, modelo del actuador y sistema completo

A partir del informe y archivo JSON de `BOLA_VIGA` (`modelo_experimental_final.json`, 20 repeticiones a $f_s = 25\text{ Hz}$, $T_s = 0.04\text{ s}$):

1. **Modelo experimental de la planta (entrada: ángulo real del motor $\alpha(t)$; salida: posición de la bola $x(t)$):**
   $$\ddot{x}(t) = \theta_1 \, x(t) \, \dot{\alpha}(t)^2 - \theta_2 \, g \, \sin\big(\alpha(t) - \alpha_0\big) - \theta_3 \, \dot{x}(t)$$
   con $\alpha(t) = \frac{\pi}{180}\big(\alpha_{\text{motor}}(t) - 90^\circ\big)$ y parámetros identificados (validación hold-out Rep 5 y validación cruzada 5-fold):
   - $\theta_1 = 0.0495322 \pm 0.0000941$ (término centrífugo; valor experimental medido).
   - $\theta_2 = 0.0869213 \pm 0.0001181$ (ganancia gravitacional efectiva; ya incorpora la reducción mecánica motor$\to$viga y pérdidas de rodadura).
   - $\theta_3 = 0.6462225 \pm 0.0074512\text{ s}^{-1}$ (amortiguamiento viscoso).
   - $\theta_4 = 0$ (fricción seca de Coulomb convergió a cero; excluida).
   - $\alpha_0 = -3.58243^\circ \pm 0.02064^\circ = -0.062525\text{ rad} \implies \alpha_{\text{neutro}} = 86.4176^\circ$.
   - $g = 9.81\text{ m/s}^2 \implies K_g = \theta_2 g = 0.8526975\text{ m/(s}^2\cdot\text{rad)}$.
   - Rango experimental validado: $x \in [0.026,\; 0.398]\text{ m}$, $\alpha_{\text{motor}} \in [75.9^\circ,\; 105.0^\circ]$, $\dot{x} \in [-0.4195,\; +0.5162]\text{ m/s}$.

2. **Definición de la entrada de control normalizada (convención de signos verificada):**
   En `BOLA_VIGA/data/experiments/experimento_1/repeticion_1.csv`, cuando $\alpha_{\text{motor}}$ disminuye por debajo de $86.42^\circ$ ($\alpha - \alpha_0 < 0$), $-\theta_2 g \sin(\alpha - \alpha_0) > 0$ y la bola acelera alejándose del Sensor 1 ($x$ crece). Para trabajar con ganancia estática positiva estándar, se define la señal de control virtual:
   $$u_{\text{eff}}(t) \triangleq -\big(\alpha(t) - \alpha_0\big) = \frac{\pi}{180}\big(\alpha_{\text{neutro}} - \alpha_{\text{motor}}(t)\big) \quad [\text{rad}]$$
   de modo que la ecuación no lineal queda:
   $$\ddot{x}(t) = \theta_1 \, x(t) \, \dot{u}_{\text{eff}}(t)^2 + K_g \sin\big(u_{\text{eff}}(t)\big) - \theta_3 \, \dot{x}(t)$$
   y la conversión al ángulo de consigna del motor es:
   $$\alpha_{\text{motor,cmd}}(t) = \text{clamp}\!\left(86.4176^\circ - \frac{180}{\pi} u_{\text{eff}}(t),\; 75.9^\circ,\; 105.0^\circ\right)$$
   Con saturación simétrica $|u_{\text{eff}}| \le u_{\max} = 10.0^\circ = 0.17453\text{ rad}$, el motor permanece siempre en $[76.42^\circ,\; 96.42^\circ] \subset [75.9^\circ,\; 105.0^\circ]$, estrictamente dentro del dominio experimental validado.

3. **Modelo del actuador (NEMA 17 + A4988 con rampa trapezoidal):**
   En `BOLA_VIGA`, la variable `alpha_ref_deg` registrada correspondía a `getCurrentAngleDeg()` (ángulo instantáneo contado en pasos). Por tanto, el modelo de planta **ya incluye la transmisión estática motor$\to$viga**, pero **no incluye el retardo dinámico de la rampa trapezoidal** del motor entre $\alpha_{\text{target}}$ y $\alpha_{\text{actual}}$. Para el movimiento de $13.9^\circ$ observado en `repeticion_1.csv` ($\omega_{\max} = 180^\circ/\text{s}$, $a_{\max} = 800^\circ/\text{s}^2$), el tiempo de establecimiento es $\approx 0.24\text{ s}$, aproximable localmente para análisis de márgenes por:
   $$G_a(s) = \frac{U_{\text{eff,actual}}(s)}{U_{\text{eff,cmd}}(s)} \approx \frac{1}{\tau_a s + 1}, \quad \tau_a \approx 0.07\text{ s} \; (\omega_a \approx 14.3\text{ rad/s})$$
   En la simulación no lineal (`simulacion/modelo_experimental.py`), el actuador se simula exactamente con su rampa trapezoidal cuantizada a 5 kHz en 1/16 microstepping ($8.8889\text{ pasos/grado}$).

4. **Linealización y simplificaciones alrededor del equilibrio $(x_e, \dot{x}_e, u_{\text{eff},e}) = (r, 0, 0)$:**
   - Para $|u_{\text{eff}}| \le 10^\circ = 0.1745\text{ rad}$, $\sin(u_{\text{eff}}) \approx u_{\text{eff}}$ con error relativo $< 0.51\%$.
   - El término centrífugo $\theta_1 x \dot{u}_{\text{eff}}^2$ es cuadrático en $\dot{u}_{\text{eff}}$; su jacobiano en $\dot{u}_{\text{eff},e}=0$ es exactamente cero, y su magnitud máxima ($0.0495 \times 0.35 \times 1.5^2 \approx 0.039\text{ m/s}^2$) es pequeña frente a $K_g \sin(10^\circ) = 0.148\text{ m/s}^2$ (aunque el controlador SMC sí lo compensa explícitamente).
   - **Función de transferencia linealizada de la planta:**
     $$G_p(s) = \frac{X(s)}{U_{\text{eff}}(s)} = \frac{K_g}{s(s + \theta_3)} = \frac{0.8527}{s(s + 0.6462)}$$
   - **Dinámica completa aproximada (planta + actuador):**
     $$G_{\text{total}}(s) = G_a(s) G_p(s) = \frac{0.8527}{s(s + 0.6462)(0.07 s + 1)}$$
     Manteniendo la frecuencia natural en lazo cerrado en $\omega_n \approx 1.4\text{–}1.6\text{ rad/s} \ll \omega_a = 14.3\text{ rad/s}$, el polo del actuador aporta un desfase reducido ($\approx -6^\circ$ en $\omega_c$) que no compromete la estabilidad.

5. **Representación en espacio de estados continuo y discreto ZOH ($T_s = 0.04\text{ s}$):**
   Con vector de estado $\mathbf{x}(t) = [x(t),\; \dot{x}(t)]^T$:
   $$\dot{\mathbf{x}}(t) = \underbrace{\begin{bmatrix} 0 & 1 \\ 0 & -0.6462225 \end{bmatrix}}_{A} \mathbf{x}(t) + \underbrace{\begin{bmatrix} 0 \\ 0.8526975 \end{bmatrix}}_{B} u_{\text{eff}}(t), \qquad y(t) = \underbrace{\begin{bmatrix} 1 & 0 \end{bmatrix}}_{C} \mathbf{x}(t)$$
   Discretización exacta por retenedor de orden cero (ZOH), $A_d = e^{A T_s}$ y $B_d = \int_0^{T_s} e^{A \tau} B \, d\tau$:
   $$A_d = \begin{bmatrix} 1 & \dfrac{1 - e^{-\theta_3 T_s}}{\theta_3} \\[6pt] 0 & e^{-\theta_3 T_s} \end{bmatrix} = \begin{bmatrix} 1.000000 & 0.039487 \\ 0.000000 & 0.974482 \end{bmatrix}, \qquad B_d = \begin{bmatrix} \dfrac{K_g}{\theta_3}\!\left(T_s - \dfrac{1 - e^{-\theta_3 T_s}}{\theta_3}\right) \\[8pt] \dfrac{K_g}{\theta_3}\!\left(1 - e^{-\theta_3 T_s}\right) \end{bmatrix} = \begin{bmatrix} 0.00067632 \\ 0.03367085 \end{bmatrix}$$

---

### 2.2. Controlador 1: PID Discreto 2-DOF con filtro derivativo y anti-windup

- **Modelo utilizado:** $G_p(s) = \dfrac{K_g}{s(s + \theta_3)}$.
- **Ley de control continua (2-DOF: derivada sobre $-x$):**
  $$U_{\text{eff}}(s) = K_p \big(R(s) - X(s)\big) + \frac{K_i}{s}\big(R(s) - X(s)\big) - K_d \frac{N s}{s + N} X(s)$$
- **Ecuación característica en lazo cerrado:**
  1. _Sin filtro derivativo ($N \to \infty$, para cálculo analítico inicial de ganancias):_
     $$1 + G_p(s)\left(K_p + \frac{K_i}{s} + K_d s\right) = 0 \implies s^3 + (\theta_3 + K_g K_d) s^2 + K_g K_p s + K_g K_i = 0$$
  2. _Con filtro derivativo $N$ (4.º orden exacto):_
     $$s^4 + (\theta_3 + N) s^3 + \big(N\theta_3 + K_g(K_p + K_d N)\big) s^2 + K_g (K_p N + K_i) s + K_g K_i N = 0$$
- **Ecuaciones de diseño (ubicación de polos dominantes $\omega_n = 1.50\text{ rad/s}$, $\zeta = 0.88$, $p_3 = 0.35\text{ rad/s}$, $N = 8.0\text{ rad/s}$):**
  Igualando $s^3 + (\theta_3 + K_g K_d)s^2 + K_g K_p s + K_g K_i = (s^2 + 2\zeta\omega_n s + \omega_n^2)(s + p_3)$:
  $$K_d = \frac{2\zeta\omega_n + p_3 - \theta_3}{K_g} = \frac{2(0.88)(1.50) + 0.35 - 0.64622}{0.85270} = 2.74866\text{ rad}\cdot\text{s/m}$$
  $$K_p = \frac{\omega_n^2 + 2\zeta\omega_n p_3}{K_g} = \frac{2.25 + 2.64(0.35)}{0.85270} = 3.72230\text{ rad/m}$$
  $$K_i = \frac{\omega_n^2 p_3}{K_g} = \frac{2.25(0.35)}{0.85270} = 0.92354\text{ rad/(m}\cdot\text{s)}$$
  Constante de seguimiento anti-windup: $T_t = \sqrt{T_i T_d} = \sqrt{(K_p/K_i)(K_d/K_p)} = \sqrt{K_d/K_i} = 1.7252\text{ s} \implies K_t = 1/T_t = 0.57965\text{ s}^{-1}$.
- **Condiciones de estabilidad (Criterio de Routh-Hurwitz sobre el polinomio de 3.er orden):**
  $$K_p > 0, \quad K_i > 0, \quad \theta_3 + K_g K_d > 0, \qquad (\theta_3 + K_g K_d)(K_g K_p) > K_g K_i \iff (\theta_3 + K_g K_d) K_p > K_i$$
  Verificación numérica: $(0.64622 + 0.85270 \times 2.74866) \times 3.72230 = 2.9900 \times 3.72230 = 11.130 > 0.92354$ (amplio margen de estabilidad).
- **Discretización exacta para el ESP32 ($T_s = 0.04\text{ s}$, Tustin para derivada filtrada + back-calculation):**
  Sustituyendo $s = \frac{2}{T_s}\frac{1 - z^{-1}}{1 + z^{-1}}$ en $D(s) = -K_d \frac{N s}{s + N} X(s)$:
  $$d[k] = \frac{2 - N T_s}{2 + N T_s}\, d[k-1] - \frac{2 K_d N}{2 + N T_s}\big(x[k] - x[k-1]\big) = 0.72414\, d[k-1] - 18.9563\,\big(x[k] - x[k-1]\big)$$
  $$v[k] = K_p \big(r[k] - x[k]\big) + I[k] + d[k], \qquad u_{\text{eff}}[k] = \text{clamp}\big(v[k],\; -u_{\max},\; +u_{\max}\big)$$
  $$I[k+1] = I[k] + T_s \Big(K_i \big(r[k] - x[k]\big) + K_t \big(u_{\text{eff}}[k] - v[k]\big)\Big)$$
- **Influencia de cada parámetro:** $K_p$ acelera la respuesta pero en exceso provoca oscilaciones y saturación; $K_d$ aporta amortiguamiento esencial para estabilizar la planta integradora; $K_i$ elimina el error estacionario por desnivel $\alpha_0$ pero en exceso causa sobreimpulso; $N$ equilibra rapidez derivativa vs. rechazo de ruido ToF; $K_t$ controla la rapidez de descarga del integrador durante saturación.

---

### 2.3. Controlador 2: LQI Discreto + Observador de Estado de Luenberger

- **Modelo aumentado en espacio de estados discreto:**
  Se incorpora el estado integral discreto $z[k+1] = z[k] + T_s\big(r[k] - x[k]\big)$ al vector $\mathbf{x}_a[k] = [x[k],\; v[k],\; z[k]]^T$:
  $$\mathbf{x}_a[k+1] = \underbrace{\begin{bmatrix} A_d & \mathbf{0}_{2\times 1} \\ -T_s C_d & 1 \end{bmatrix}}_{A_a} \mathbf{x}_a[k] + \underbrace{\begin{bmatrix} B_d \\ 0 \end{bmatrix}}_{B_a} u_{\text{eff}}[k] + \begin{bmatrix} 0 \\ 0 \\ T_s \end{bmatrix} r[k]$$
- **Ecuación de diseño (Ecuación Algebraica Discreta de Riccati — DARE):**
  Minimizando el índice cuadrático $J = \sum_{k=0}^{\infty} \big(\mathbf{x}_a[k]^T Q \mathbf{x}_a[k] + R \, u_{\text{eff}}[k]^2\big)$ con pesos $Q = \text{diag}(140,\; 22,\; 25)$ y $R = 14.0$:
  $$P = A_a^T P A_a - A_a^T P B_a \big(R + B_a^T P B_a\big)^{-1} B_a^T P A_a + Q$$
  $$K_{\text{aug}} = \big(R + B_a^T P B_a\big)^{-1} B_a^T P A_a = \begin{bmatrix} K_x & K_v & -K_i \end{bmatrix} = \begin{bmatrix} 4.25711 & 2.69804 & -1.27452 \end{bmatrix}$$
- **Observador discreto de Luenberger (Filtro de Kalman estacionario predictor-corrector):**
  Con covarianza de proceso $Q_o = \text{diag}(10^{-7},\; 3.5\times 10^{-4})$ y varianza experimental del VL53L0X $R_o = (0.003\text{ m})^2$, se resuelve la DARE dual para $P_o$ y la ganancia de corrección:
  $$L = P_o C_d^T \big(C_d P_o C_d^T + R_o\big)^{-1} = \begin{bmatrix} 0.50125 \\ 4.08043 \end{bmatrix}$$
- **Ecuación característica en lazo cerrado y principio de separación:**
  $$\det\!\big(z I - (A_a - B_a K_{\text{aug}})\big) \cdot \det\!\big(z I - (I - L C_d) A_d\big) = 0$$
  - Polos del regulador LQI: $z_{1,2} = 0.9489 \pm 0.0376j$ ($|z|=0.9497 < 1$), $z_3 = 0.9829$ ($|z|<1$).
  - Polos del observador: $z_{o1,o2} = 0.6561 \pm 0.2358j$ ($|z|=0.6972 < 1$, ~3.5× más rápidos que el regulador, amortiguando eficazmente el ruido ToF).
- **Condición de estabilidad:** El par $(A_a, B_a)$ es controlable ($\text{rank}[B_a, A_a B_a, A_a^2 B_a] = 3$), el par $(A_d, C_d)$ es observable ($\text{rank}[C_d; C_d A_d] = 2$), $Q \succeq 0$ y $R > 0$; por el teorema de Riccati y el principio de separación discreto, todos los polos residen estrictamente dentro del círculo unitario ($|z_i| < 1$).
- **Ley de control discreta (en coordenadas de error con anti-windup, implementada en ESP32):**
  $$\hat{\mathbf{x}}[k|k-1] = A_d \hat{\mathbf{x}}[k-1|k-1] + B_d u_{\text{act}}[k-1], \qquad \hat{\mathbf{x}}[k|k] = \hat{\mathbf{x}}[k|k-1] + L\big(y[k] - C_d \hat{\mathbf{x}}[k|k-1]\big)$$
  $$v[k] = K_x \big(r[k] - \hat{x}[k]\big) - K_v \hat{v}[k] + K_i z[k], \qquad u_{\text{eff}}[k] = \text{clamp}\big(v[k],\; -u_{\max},\; +u_{\max}\big)$$
  $$z[k+1] = z[k] + T_s \left(\big(r[k] - y[k]\big) + \frac{K_t}{K_i}\big(u_{\text{eff}}[k] - v[k]\big)\right)$$
  donde $u_{\text{act}}[k-1]$ es el ángulo real contado en pasos del motor NEMA 17 en el instante anterior.
- **Influencia de parámetros:** Incrementar $Q_{11}$ penaliza error de posición (sube $K_x$); incrementar $Q_{22}$ aumenta amortiguamiento ($K_v$); incrementar $Q_{33}$ acelera eliminación de sesgo $\alpha_0$ ($K_i$); incrementar $R$ suaviza la acción del motor reduciendo velocidad y aceleración de los pulsos `STEP`.

---

### 2.4. Controlador 3: Modos Deslizantes Integral Suavizado (SMC)

- **Modelo no lineal utilizado:**
  $$\ddot{x} = \theta_1 x \dot{\alpha}^2 + K_g \sin(u_{\text{eff}}) - \theta_3 \dot{x} + \Delta(t)$$
  donde $\Delta(t)$ agrupa perturbaciones externas e incertidumbre en $\theta_2, \theta_3$ y $\alpha_0$ ($|\Delta(t)| \le \Delta_{\max}$).
- **Superficie deslizante integral:**
  Con $e = r - x$, $\dot{e} = -\dot{x}$ (referencia constante a tramos, evitando picos derivativos) y $e_I(t) = \int_0^t e(\tau)\,d\tau$:
  $$s(t) = \dot{e}(t) + \lambda_1 e(t) + \lambda_2 e_I(t)$$
  Sobre el modo deslizante ($s = 0, \dot{s} = 0$), la ecuación característica del error es:
  $$\ddot{e} + \lambda_1 \dot{e} + \lambda_2 e = 0$$
  Con $\lambda_1 = 2.60\text{ s}^{-1}$ y $\lambda_2 = 1.20\text{ s}^{-2}$, los polos deslizantes son reales negativos $p_{s1} = -0.599\text{ s}^{-1}$, $p_{s2} = -2.001\text{ s}^{-1}$ ($\zeta_s = 1.187$, dinámica sobreamortiguada).
- **Desarrollo de la ley de control y demostración de estabilidad de Lyapunov:**
  Derivando $s(t)$:
  $$\dot{s} = \ddot{e} + \lambda_1 \dot{e} + \lambda_2 e = -\theta_1 x \dot{\alpha}^2 - K_g \sin(u_{\text{eff}}) + \theta_3 \dot{x} - \Delta(t) + \lambda_1 \dot{e} + \lambda_2 e$$
  Se elige la función candidata de Lyapunov $V(s) = \frac{1}{2} s^2 > 0$ ($\forall s \neq 0$) y se impone la ley de alcance suavizada $\dot{s} = -k_s \tanh(s/\Phi) - k_{ps} s$:
  $$\sin(u_{\text{eff}}) = \frac{1}{K_g}\Big(\underbrace{\theta_3 \dot{x} - \theta_1 x \dot{\alpha}^2 + \lambda_1 \dot{e} + \lambda_2 e}_{\text{Control equivalente } u_{\text{eq}}} + \underbrace{k_s \tanh\!\left(\frac{s}{\Phi}\right) + k_{ps} s}_{\text{Ley de alcance } u_{\text{sw}}}\Big)$$
  Entonces:
  $$\dot{V} = s \dot{s} = -k_s s \tanh\!\left(\frac{s}{\Phi}\right) - k_{ps} s^2 - s \Delta(t) \le -|s|\left(k_s \tanh\!\left(\frac{|s|}{\Phi}\right) + k_{ps}|s| - \Delta_{\max}\right)$$
  **Condición de estabilidad:** Para todo $|s| \ge \Phi$, si $k_s \tanh(1) + k_{ps}\Phi > \Delta_{\max}$ (con $k_s = 0.16, k_{ps} = 0.85, \Phi = 0.12 \implies 0.16(0.7616) + 0.85(0.12) = 0.224\text{ m/s}^2 > \Delta_{\max}$, suficiente para rechazar hasta $\pm 15^\circ$ de incertidumbre o perturbación equivalente), entonces $\dot{V} < 0$, garantizando convergencia en tiempo finito hacia la capa límite $|s| \le \Phi$.
- **Ecuación en tiempo discreto (ESP32, $T_s = 0.04\text{ s}$):**
  Utilizando el observador de Luenberger para obtener $[\hat{x}_k, \hat{v}_k]$ libres de ruido derivativo, con separación integral ($|e_k| < 0.06\text{ m}$) y _clamping_ anti-windup:
  $$s[k] = -\hat{v}[k] + \lambda_1 \big(r[k] - \hat{x}[k]\big) + \lambda_2 e_I[k]$$
  $$w[k] = \frac{1}{K_g}\Big(\theta_3 \hat{v}[k] - \theta_1 \hat{x}[k]\dot{\alpha}[k]^2 - \lambda_1 \hat{v}[k] + \lambda_2 (r[k] - \hat{x}[k]) + k_s \tanh\!\left(\frac{s[k]}{\Phi}\right) + k_{ps} s[k]\Big)$$
  $$u_{\text{eff}}[k] = \arcsin\!\Big(\text{clamp}\big(w[k],\; -\sin u_{\max},\; +\sin u_{\max}\big)\Big)$$
- **Influencia de parámetros:** $\lambda_1, \lambda_2$ definen los polos de convergencia en la superficie; $k_s$ fija el margen de robustez frente a perturbaciones $\Delta(t)$; $k_{ps}$ acelera el alcance cuando $|s|$ es grande; $\Phi$ controla el compromiso entre precisión última y ausencia de _chattering_ en el NEMA 17.

---

## 3. Análisis de los dos sensores VL53L0X y adquisición de posición y setpoint

### 3.1. Configuración eléctrica, I²C y resolución de direcciones mediante `XSHUT`

- **Principio de funcionamiento:** El VL53L0X es un sensor láser _Time-of-Flight_ (ToF, VCSEL 940 nm, clase 1 seguro para la vista) que mide el tiempo de vuelo de fotones reflejados con resolución nominal de $1\text{ mm}$ y presupuesto temporal configurable (`20 ms` permite muestreo sostenido a $25\text{ Hz}$).
- **Comunicación I²C y compatibilidad eléctrica con ESP32 DevKit V1:**
  - `SDA` $\to$ `GPIO 21`, `SCL` $\to$ `GPIO 22` (bus I²C hardware a `400 kHz` Fast Mode).
  - Alimentación: `VCC = 3.3 V` (lógica nativa de 3.3 V compatible directamente con el ESP32 sin conversor de nivel; compartir `GND` común).
- **Resolución del conflicto de dirección I²C (`0x29`):**
  Ambos módulos VL53L0X arrancan con la dirección fija `0x29` (volátil, se pierde al reiniciar). Se conectan sus pines `XSHUT` (apagado hardware activo en `LOW`) a salidas digitales independientes del ESP32:
  - **Sensor 1 (Posición real de la bola):** `XSHUT1 = GPIO 25` $\to$ reasignado a **`0x30`**.
  - **Sensor 2 (Setpoint físico):** `XSHUT2 = GPIO 26` $\to$ reasignado a **`0x31`**.
- **Secuencia determinística de inicialización (`SensorVL53L0X::begin()`):**
  1. Configurar `GPIO 25` y `GPIO 26` como `OUTPUT` y poner ambos en `LOW` durante `20 ms` (ambos sensores apagados).
  2. Inicializar `Wire.begin(21, 22)` a `400 kHz`.
  3. Poner `XSHUT1 = HIGH`, esperar `20 ms`, ejecutar `sensor1.begin(0x30, false, &Wire)`, configurar `timingBudget = 20000 us` y arrancar `startRangeContinuous(30)`.
  4. Poner `XSHUT2 = HIGH`, esperar `20 ms`, ejecutar `sensor2.begin(0x31, false, &Wire)`, configurar `timingBudget = 20000 us` y arrancar `startRangeContinuous(30)`.
- **Frecuencia de adquisición:** Ambos operan en modo continuo no bloqueante (`isRangeComplete()`), leídos sincrónicamente cada `40 ms` (`25 Hz`) por la tarea de control sin esperas bloqueantes.

### 3.2. Geometría y relación matemática (Sensor 1 = Posición, Sensor 2 = Setpoint)

De acuerdo con la arquitectura física confirmada para la planta, **NO se promedian las dos mediciones** porque cada sensor cumple una función físicamente distinta:

1. **Sistema de coordenadas:** El eje unidimensional $x$ [m] tiene su origen ($x = 0$) en la cara óptica del **Sensor 1**, orientado a lo largo de la viga hacia el extremo opuesto. El rango útil validado en `BOLA_VIGA` es $x \in [26.0,\; 398.0]\text{ mm}$ (longitud física parametrizable `BEAM_LENGTH_MM = 420.0` mm en `Config.h`).
2. **Posición física de la bola (Sensor 1, `0x30`):**
   $$x_{\text{mm}}(k) = \text{clamp}\!\big(a_1 \, d_{1,\text{filt}}(k) + b_1,\; x_{\min},\; x_{\max}\big), \qquad x(k) = 10^{-3}\, x_{\text{mm}}(k) \quad [\text{m}]$$
   con calibración lineal por defecto $a_1 = 1.0$, $b_1 = 0.0\text{ mm}$ (ajustable mediante calibración en dos puntos conocidos con regla graduada sobre la viga, p. ej. $x = 100\text{ mm}$ y $x = 300\text{ mm}$).
3. **Referencia física / Setpoint (Sensor 2, `0x31`):**
   El Sensor 2 mide la distancia $d_2(k)$ a un objeto móvil de consigna (mano o deslizador). Para evitar referencias fuera de los topes de la viga o micro-oscilaciones por ruido ToF, se aplica un mapeo lineal saturado más zona muerta (`S2_DEADBAND_MM = 3.0 mm`):
   $$\eta(k) = \text{clamp}\!\left(\frac{d_{2,\text{filt}}(k) - d_{2,\min}}{d_{2,\max} - d_{2,\min}},\; 0,\; 1\right)$$
   $$r_{\text{cand}}(k) = r_{\text{safe,min}} + \eta(k)\,\big(r_{\text{safe,max}} - r_{\text{safe,min}}\big)$$
   $$r_{\text{S2}}(k) = \begin{cases} r_{\text{cand}}(k), & \text{si } |r_{\text{cand}}(k) - r_{\text{S2}}(k-1)| \ge \delta_{\text{db}} \\ r_{\text{S2}}(k-1), & \text{en caso contrario} \end{cases}$$
   con $r_{\text{safe}} \in [60,\; 360]\text{ mm}$ y $d_2 \in [50,\; 350]\text{ mm}$ (todo editable en `Config.h`). El sistema permite además conmutar la fuente de setpoint entre `Sensor 2` (operación interactiva física) y `GUI` (escalones exactos y repetibles para la evaluación comparativa).
4. **Calibración y validación experimental:** Colocar la bola en 5 marcas fijas ($60, 130, 200, 270, 340\text{ mm}$), promediar 50 lecturas del Sensor 1 por punto, ajustar $(a_1, b_1)$ por mínimos cuadrados y verificar error residual $< 3\text{ mm}$.

### 3.3. Procesamiento digital de las mediciones

| Filtro                                                      | Ecuación                                                                                         | Complejidad ESP32            | Retardo de fase (25 Hz)                                                            | Rechazo de picos atípicos                              |
| ----------------------------------------------------------- | ------------------------------------------------------------------------------------------------ | ---------------------------- | ---------------------------------------------------------------------------------- | ------------------------------------------------------ | ---------------------------------------------------- | -------------------------------------------------------------------------------------- |
| **Media móvil ($M=5$)**                                     | $\bar{x}_k = \frac{1}{M}\sum_{i=0}^{M-1} x_{k-i}$                                                | Muy baja                     | Alto ($\frac{M-1}{2}T_s = 80\text{ ms}$)                                           | Pobre (un pico contamina 5 muestras)                   |
| **Exponencial (EMA)**                                       | $y_k = \alpha x_k + (1-\alpha) y_{k-1}$                                                          | Mínima (2 mul, 1 sum)        | Bajo ($\approx \frac{1-\alpha}{\alpha}T_s \approx 22\text{ ms}$ con $\alpha=0.65$) | Pobre ante picos aislados                              |
| **Mediana-3 + EMA (Seleccionado S1/S2)**                    | Rechazo si $                                                                                     | x*k - \text{med}(x*{k-2..k}) | > 45\text{ mm}$, luego EMA                                                         | Muy baja (~10 ops)                                     | Muy bajo (~22 ms)                                    | **Excelente** (elimina el 100% de picos aislados como los 4 detectados en `BOLA_VIGA`) |
| **Kalman / Observador Luenberger (Integrado en LQI y SMC)** | $\hat{\mathbf{x}}_k = A_d \hat{\mathbf{x}}_{k-1} + B*d u*{k-1} + L(y*k - C_d \hat{\mathbf{x}}*{k | k-1})$                       | Baja (~16 ops)                                                                     | **Casi nulo** (predice dinámicamente usando $u_{k-1}$) | Requiere pre-rechazo de inválidos (`RangeStatus==4`) |

- **Alternativa seleccionada e integrada:** Capa 1 común de validación (`RangeStatus != 4`, rango `[10, 1200] mm`, _timeout_ de `400 ms` por pérdida I²C) + **Mediana de 3 muestras + EMA** ($\alpha_{\text{pos}} = 0.65$ para baja latencia en Sensor 1; $\alpha_{\text{sp}} = 0.25$ para setpoint suave en Sensor 2); y Capa 2 de **Observador de Luenberger** en LQI y SMC para estimar $[\hat{x}_k, \hat{v}_k]$ sin diferenciar ruido.

---

## 4. Modelado del actuador: Driver A4988 y Motor NEMA 17

### 4.1. Funcionamiento eléctrico, térmico y conexiones con ESP32

- **Motor paso a paso NEMA 17:** Motor bipolar de 2 fases (200 pasos completos/vuelta, $1.8^\circ/\text{paso}$).
- **Driver Allegro A4988:** Controlador _chopper_ microstepping de corriente constante.
  - `STEP` $\to$ `GPIO 18` (flanco ascendente avanza 1 micropaso; ancho mínimo $\ge 1\,\mu\text{s}$, implementado con `3 us`).
  - `DIR` $\to$ `GPIO 19` (sentido de giro; tiempo de establecimiento $\ge 200\text{ ns}$, implementado con `2 us`).
  - `ENABLE` $\to$ `GPIO 23` (**activo en `LOW`**: `LOW` energiza bobinas con torque de retención, `HIGH` deja el eje libre).
  - `MS1 = MS2 = MS3 = 3.3 V` $\to$ **1/16 microstepping** ($3200\text{ micropasos/vuelta} = 8.8889\text{ pasos/grado}$).
  - `RESET` puenteado a `SLEEP`; `VDD = 3.3 V`; `VMOT = 12 V` ($\ge 2\text{ A}$) con **capacitor electrolítico $\ge 100\,\mu\text{F} / 25\text{ V}$** entre `VMOT` y `GND`, y `GND` común con el ESP32.
- **Ajuste de corriente $V_{\text{ref}}$ (sin inventar datos de ficha técnica):**
  Dado que la referencia exacta del NEMA 17 y la resistencia de sensado $R_S$ del módulo A4988 ($0.05\,\Omega$, $0.068\,\Omega$ o $0.10\,\Omega$ según fabricante) no constan en `BOLA_VIGA`, **no se asume ningún valor numérico**. Antes de operar la planta, leer $I_{\text{nom}}$ en la etiqueta/ficha del NEMA 17 y el valor impreso en las resistencias `R100` ($0.10\,\Omega$), `R068` ($0.068\,\Omega$) o `R050` ($0.05\,\Omega$) del A4988, y ajustar el potenciómetro con multímetro según la hoja de datos del Allegro A4988:
  $$V_{\text{ref}} = 8 \cdot I_{\text{trip}} \cdot R_S, \qquad I_{\text{trip}} \le 0.70 \cdot I_{\text{nom}} \;\text{(en paso completo) ó } \le 1.0\cdot I_{\text{nom}} \;\text{(en 1/16 microstepping)}$$
- **Consideraciones térmicas y eléctricas:** Instalar disipador de aluminio sobre el IC A4988 (apagado térmico interno a $T_j \approx 165^\circ\text{C}$), limitar $I_{\text{trip}} \le 1.0\text{–}1.2\text{ A}$ sin ventilación forzada, y **nunca desconectar el motor con `VMOT = 12 V` energizado** (destruye los MOSFETs del A4988 por fuerza contraelectromotriz).

### 4.2. Relación cinemática pasos $\to$ ángulo del eje $\to$ inclinación de la viga

Sea $N_{\text{pasos}} = 200$ pasos/rev y $M = 16$ micropasos:
$$\theta_{\text{eje}}(k) = \theta_{\text{neutro}} + \frac{360^\circ}{N_{\text{pasos}} \cdot M}\, n_{\text{pasos}}(k) = 86.4176^\circ + 0.1125^\circ \cdot n_{\text{pasos}}(k)$$
Si existe una relación de transmisión mecánica $r_{\text{trans}} = \frac{\Delta \alpha_{\text{viga}}}{\Delta \theta_{\text{eje}}}$ (por brazo-biela $r/L_{\text{brazo}}$, poleas o engranajes), la aceleración teórica de la bola sería:
$$\ddot{x} = \frac{3}{5} r_{\text{trans}}^2 \, x \, \dot{\theta}_{\text{eje}}^2 - \frac{3}{5} g \sin\big(r_{\text{trans}}(\theta_{\text{eje}} - \theta_{\text{neutro}})\big) \approx -\left(\frac{3}{5} r_{\text{trans}}\right) g (\theta_{\text{eje}} - \theta_{\text{neutro}})$$
Comparando con el parámetro experimental identificado $\theta_2 = 0.0869213$, se observa que $\theta_2 / 0.60 \approx 0.1449 \approx 1/6.9$, lo cual demuestra cuantitativamente que **el modelo experimental ya engloba la relación de transmisión mecánica efectiva y las pérdidas de rodadura dentro de $\theta_2$**. Si posteriormente se midiera físicamente el mecanismo (biela/polea), la constante `ActuatorCfg::GEAR_RATIO` en `Config.h` permite desacoplarlo explícitamente.

### 4.3. Conversión de la salida del controlador y elección de variable de mando

- **Decisión técnica:** Los tres controladores entregan una **referencia de posición angular** $u_{\text{eff}}[k] \in [-10^\circ, +10^\circ]$, convertida a posición objetivo en micropasos $n_{\text{target}} = \text{round}\big((\alpha_{\text{motor,cmd}} - \alpha_{\text{neutro}})\cdot 8.8889\big)$, y el lazo interno del generador `esp_timer` calcula la frecuencia de pulsos `STEP` y la señal `DIR` siguiendo un perfil trapezoidal de velocidad/aceleración.
- **Justificación:** El modelo experimental relaciona directamente **ángulo** $\alpha$ con aceleración de la bola $\ddot{x}$. Comandar velocidad angular introduciría un tercer integrador en serie ($1/s^3$), reduciendo drásticamente el margen de fase y haciendo muy difícil estabilizar la bola frente a retrasos y ruido ToF.

### 4.4. Generación no bloqueante de pulsos `STEP` y límites físicos

- **Mecanismo elegido:** Temporizador hardware de alta resolución de ESP-IDF **`esp_timer`** a **`5 kHz` (`200 us` por tick)** con acumulador fraccional DDA y rampa trapezoidal de velocidad ($\omega_{\max} = 180^\circ/\text{s} = 1600\text{ pasos/s}$, $a_{\max} = 800^\circ/\text{s}^2 = 7111\text{ pasos/s}^2$, tope de seguridad al 85% del timer $= 4250\text{ pasos/s}$).
- **Por qué no bloquea el ESP32 ni altera el periodo $T_s = 40\text{ ms}$:** `esp_timer` se ejecuta en su propia tarea de alta prioridad con duración $< 8\,\mu\text{s}$ por tick y comparte variables con `TaskControl` únicamente mediante secciones críticas `portENTER_CRITICAL` de menos de $1\,\mu\text{s}$. La rampa de aceleración finita ($800^\circ/\text{s}^2$) evita saltos instantáneos de frecuencia que provocarían pérdida de pasos del NEMA 17.

---

## 5. Guía detallada de diseño, simulación y validación (Etapas 1 a 4)

### Etapa 1. Preparación del modelo experimental

1. Entrada $u_{\text{eff}} = -(\alpha - \alpha_0)$ [rad], salida $x$ [m]; periodo de muestreo $T_s = 0.04\text{ s}$ ($25\text{ Hz}$, coincidente con la identificación en `BOLA_VIGA`).
2. Punto de operación: equilibrio horizontal $\alpha_{\text{neutro}} = 86.42^\circ$, $x_e = 0.21\text{ m}$, $\dot{x}_e = 0$.
3. Límites físicos: bola $x \in [26, 398]\text{ mm}$, setpoint seguro $[60, 360]\text{ mm}$, motor $[75.9^\circ, 105.0^\circ]$ ($|u_{\text{eff}}| \le 10^\circ$).

### Etapa 2. Diseño matemático

Ganancias finales verificadas (idénticas en simulación, firmware ESP32 y GUI):

- **PID 2-DOF:** $K_p = 3.72230$, $K_i = 0.92354$, $K_d = 2.74866$, $N = 8.0$, $K_t = 0.57965$.
- **LQI + Observador:** $K_x = 4.25711$, $K_v = 2.69804$, $K_i = 1.27452$, $L_1 = 0.50125$, $L_2 = 4.08043$, $K_t = 2.50$.
- **SMC Integral Suavizado:** $\lambda_1 = 2.60$, $\lambda_2 = 1.20$, $k_s = 0.16$, $k_{ps} = 0.85$, $\Phi = 0.12$.

### Etapa 3. Simulación en Python (resultados ejecutados y verificados)

Se recomienda **Python (`NumPy` + `SciPy` + `Pandas` + `Matplotlib`)** frente a MATLAB/Simulink por ser gratuito, reproducible, compartir exactamente el mismo ecosistema que la GUI PySide6 y permitir simular bit-a-bit la misma lógica discreta y rampa trapezoidal del ESP32. Los scripts ejecutables se encuentran en `simulacion/` (`modelo_experimental.py`, `controladores_sim.py`, `simular_y_comparar.py`).

#### Resultados cuantitativos obtenidos en simulación (Planta no lineal + Stepper NEMA 17 5 kHz)

**Escenario 1 — Escalón nominal ($120 \to 280\text{ mm}$, sin ruido):**

| Controlador   | $e_{ss}$ [mm] | Sobreimpulso [%] | $t_r$ (10–90%) [s] | $t_s$ ($\pm 2\%$) [s] |   IAE [m·s] |   ISE [m²·s] | ITAE [m·s²] | $u_{\text{rms}}$ [°] | $\text{TV}(u)$ [°] |
| ------------- | ------------: | ---------------: | -----------------: | --------------------: | ----------: | -----------: | ----------: | -------------------: | -----------------: |
| **PID 2-DOF** |        +0.198 |         **0.00** |               2.40 |                  4.92 |     0.26085 |     0.027397 |     0.31490 |            **3.028** |          **13.49** |
| **LQI + Obs** |        +0.661 |         **0.00** |               1.88 |              **4.60** |     0.24368 |     0.026494 |     0.28289 |                3.128 |              14.23 |
| **SMC**       |        -0.363 |             4.58 |           **1.40** |                  5.52 | **0.22631** | **0.025304** | **0.25207** |                3.676 |              19.26 |

**Escenario 3 — Perturbación impulsiva ($t = 7\text{ s}$) + desnivel no modelado $\alpha_0 + 1.5^\circ$ + ruido ToF ($\sigma = 2\text{ mm}$):**

| Controlador   | $e_{ss}$ [mm] | Desv. máx. pert. [mm] | $t_s$ global [s] |   IAE [m·s] |   ISE [m²·s] | $u_{\text{rms}}$ [°] | $\text{TV}(u)$ [°] | Frec. STEP máx. [Hz] |
| ------------- | ------------: | --------------------: | ---------------: | ----------: | -----------: | -------------------: | -----------------: | -------------------: |
| **PID 2-DOF** |        +1.787 |                 35.61 |            12.28 |     0.20892 |     0.010181 |                3.885 |             543.86 |                748.1 |
| **LQI + Obs** |    **+0.124** |             **35.42** |         **9.44** | **0.18326** |     0.009694 |            **3.628** |         **330.09** |            **748.1** |
| **SMC**       |        +0.526 |                 40.65 |            11.64 |     0.18843 | **0.009072** |                4.986 |             561.84 |                839.1 |

**Escenario 4 — Robustez paramétrica ($\theta_2 -20\%$, $\theta_3 +25\%$, $\alpha_0 -1.0^\circ$, ruido $\sigma = 2\text{ mm}$):**

| Controlador   | $e_{ss}$ [mm] |         $ |  e\_{ss} |   $ [mm] | Sobreimpulso [%] |   $t_r$ [s] |  $t_s$ [s] | IAE [m·s] | $\text{TV}(u)$ [°] |
| ------------- | ------------: | --------: | -------: | -------: | ---------------: | ----------: | ---------: | --------- | ------------------ |
| **PID 2-DOF** |        -0.895 |     0.949 |     1.32 |     2.68 |             6.28 |     0.30585 |     457.60 |
| **LQI + Obs** |        +1.328 |     1.328 | **0.34** |     2.28 |         **4.12** |     0.28957 | **273.08** |
| **SMC**       |    **-0.238** | **0.536** |     5.42 | **1.72** |             5.12 | **0.27099** |     486.71 |

Gráficas generadas automáticamente en `simulacion/resultados/`:

- `escenario1_escalon_nominal.png`
- `escenario2_multisetpoint_ruido.png`
- `escenario3_perturbacion_bias.png`
- `escenario4_robustez_parametrica.png`

### Etapa 4. Procedimiento de implementación experimental segura

1. **Sin bola y con `VMOT = 12 V` apagado:** verificar continuidad, capacitor $100\,\mu\text{F}$ y ajuste $V_{\text{ref}}$ del A4988.
2. **Solo USB (ESP32):** cargar el firmware PlatformIO y comprobar en la GUI que `S1: OK` (`0x30`) y `S2: OK` (`0x31`) reportan distancias coherentes con una regla física.
3. **Nivelación de cero horizontal:** deshabilitar motor (`SET_MOTOR_ENABLE: false`), nivelar la viga manualmente con nivel de burbuja, enviar `SET_ZERO` (`86.42°`) y energizar el motor.
4. **Verificación de signo:** en modo `IDLE`, inclinar $+3^\circ$ y confirmar que la bola rueda hacia el Sensor 1 ($x$ disminuye); de lo contrario activar `INVERT_DIR = true`.
5. **Arranque en lazo cerrado:** iniciar con **PID 2-DOF** y setpoint GUI centrado (`210 mm`), validar estabilidad sin oscilaciones sostenidas, luego conmutar en caliente a **LQI** y **SMC**, y finalmente habilitar `Sensor 2 VL53L0X` como setpoint físico.
