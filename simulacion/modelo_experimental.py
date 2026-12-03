"""
modelo_experimental.py
======================
Modelo matematico experimental de la planta Ball & Beam (obtenido en BOLA_VIGA)
junto con el modelo del actuador NEMA 17 + A4988 (rampa trapezoidal a 5 kHz)
y las herramientas de linealizacion y discretizacion ZOH para diseno de control.

Parametros identificados en BOLA_VIGA/results/models/modelo_experimental_final.json:
    x_ddot = theta1 * x * alpha_dot^2 - theta2 * g * sin(alpha - alpha0) - theta3 * x_dot
    theta1 = 0.04953222851667648
    theta2 = 0.08692125685371437
    theta3 = 0.6462224627559661  [1/s]
    alpha0 = -3.5824324426830096 [deg]  (servo_neutral_deg = 86.41756755731699 deg)
    g      = 9.81 [m/s^2]
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple

import numpy as np
from scipy.linalg import expm


@dataclass(frozen=True)
class ExperimentalPlantParams:
    """Parametros exactos del modelo experimental validado en BOLA_VIGA."""
    theta1: float = 0.04953222851667648
    theta2: float = 0.08692125685371437
    theta3: float = 0.6462224627559661
    theta4: float = 0.0
    alpha0_deg: float = -3.5824324426830096
    servo_neutral_deg: float = 86.41756755731699
    g: float = 9.81

    # Rango validado experimentalmente
    x_min_m: float = 0.026
    x_max_m: float = 0.398
    xdot_min_m_s: float = -0.420
    xdot_max_m_s: float = 0.516
    alpha_min_deg: float = 75.9
    alpha_max_deg: float = 105.0

    # Limite simetrico seguro para u_eff = -(alpha - alpha0) [rad]
    # Con u_max_deg = 10.0 deg -> motor en [76.42, 96.42] deg (dentro de [75.9, 105.0] deg)
    u_max_deg: float = 10.0

    # Periodo de muestreo nominal (25 Hz, igual que en la identificacion)
    ts: float = 0.04

    @property
    def kg(self) -> float:
        """Ganancia gravitacional efectiva K_g = theta2 * g [m/(s^2 * rad)]."""
        return self.theta2 * self.g

    @property
    def alpha0_rad(self) -> float:
        return math.radians(self.alpha0_deg)

    @property
    def u_max_rad(self) -> float:
        return math.radians(self.u_max_deg)

    def u_eff_to_motor_deg(self, u_eff_rad: float) -> float:
        """Convierte u_eff [rad] a angulo comandado del motor [deg]."""
        deg = self.servo_neutral_deg - math.degrees(u_eff_rad)
        return float(np.clip(deg, self.alpha_min_deg, self.alpha_max_deg))

    def motor_deg_to_u_eff(self, motor_deg: float) -> float:
        """Convierte angulo real del motor [deg] a u_eff [rad]."""
        return math.radians(self.servo_neutral_deg - motor_deg)


@dataclass
class StepperActuatorParams:
    """Parametros del actuador NEMA 17 + A4988 implementados en el ESP32."""
    full_steps_per_rev: int = 200
    microsteps: int = 16
    max_speed_deg_s: float = 180.0
    accel_deg_s2: float = 800.0
    tick_s: float = 200e-6  # esp_timer a 5 kHz
    min_deg: float = 75.9
    max_deg: float = 105.0
    neutral_deg: float = 86.41756755731699

    @property
    def steps_per_deg(self) -> float:
        return (self.full_steps_per_rev * self.microsteps) / 360.0


class StepperActuatorSim:
    """
    Simulador fiel al generador de pulsos con rampa trapezoidal del ESP32
    (esp_timer a 5 kHz, pasos cuantizados en 1/16 microstepping).
    """

    def __init__(self, params: StepperActuatorParams | None = None):
        self.p = params or StepperActuatorParams()
        self.reset()

    def reset(self, angle_deg: float | None = None) -> None:
        init_deg = self.p.neutral_deg if angle_deg is None else angle_deg
        self.zero_deg = self.p.neutral_deg
        self.current_steps = int(round((init_deg - self.zero_deg) * self.p.steps_per_deg))
        self.target_steps = self.current_steps
        self.vel_steps_s = 0.0
        self.step_accum = 0.0
        self.last_step_rate_hz = 0.0

    def set_target_deg(self, angle_deg: float) -> None:
        clamped = float(np.clip(angle_deg, self.p.min_deg, self.p.max_deg))
        self.target_steps = int(round((clamped - self.zero_deg) * self.p.steps_per_deg))

    @property
    def current_deg(self) -> float:
        return self.zero_deg + self.current_steps / self.p.steps_per_deg

    @property
    def current_vel_rad_s(self) -> float:
        return math.radians(self.vel_steps_s / self.p.steps_per_deg)

    def advance(self, dt: float) -> Tuple[float, float, float]:
        """
        Avanza el generador de pasos un intervalo dt usando pasos internos de 200 us.
        Retorna (angulo_actual_deg, velocidad_angular_rad_s, frecuencia_step_hz).
        """
        n_ticks = max(1, int(round(dt / self.p.tick_s)))
        h = dt / n_ticks
        max_v = min(self.p.max_speed_deg_s * self.p.steps_per_deg, 0.85 / self.p.tick_s)
        acc = max(10.0, self.p.accel_deg_s2 * self.p.steps_per_deg)
        dv = acc * h

        for _ in range(n_ticks):
            dist = self.target_steps - self.current_steps
            if dist == 0 and abs(self.vel_steps_s) <= dv * 1.5:
                self.vel_steps_s = 0.0
                self.step_accum = 0.0
                continue

            stop_dist = (self.vel_steps_s * self.vel_steps_s) / (2.0 * acc)
            if dist > 0:
                if self.vel_steps_s < 0.0:
                    self.vel_steps_s += dv
                elif float(dist) <= stop_dist:
                    self.vel_steps_s = max(0.0, self.vel_steps_s - dv)
                else:
                    self.vel_steps_s = min(max_v, self.vel_steps_s + dv)
            elif dist < 0:
                if self.vel_steps_s > 0.0:
                    self.vel_steps_s -= dv
                elif float(-dist) <= stop_dist:
                    self.vel_steps_s = min(0.0, self.vel_steps_s + dv)
                else:
                    self.vel_steps_s = max(-max_v, self.vel_steps_s - dv)
            else:
                if self.vel_steps_s > 0.0:
                    self.vel_steps_s = max(0.0, self.vel_steps_s - dv)
                else:
                    self.vel_steps_s = min(0.0, self.vel_steps_s + dv)

            if dist != 0 and abs(self.vel_steps_s) < 20.0 and abs(dist) <= 2:
                self.vel_steps_s = 40.0 if dist > 0 else -40.0

            self.step_accum += self.vel_steps_s * h
            if self.step_accum >= 1.0:
                self.current_steps += 1
                self.step_accum -= 1.0
            elif self.step_accum <= -1.0:
                self.current_steps -= 1
                self.step_accum += 1.0

        self.last_step_rate_hz = abs(self.vel_steps_s)
        return self.current_deg, self.current_vel_rad_s, self.last_step_rate_hz


class NonlinearBallBeamPlant:
    """
    Planta experimental no lineal Ball & Beam integrada con RK4.
    Permite inyectar perturbaciones de aceleracion y desviacion de alpha0
    para pruebas de robustez.
    """

    def __init__(
        self,
        params: ExperimentalPlantParams | None = None,
        theta2_scale: float = 1.0,
        theta3_scale: float = 1.0,
        alpha0_bias_deg: float = 0.0,
    ):
        self.p = params or ExperimentalPlantParams()
        self.theta2_scale = theta2_scale
        self.theta3_scale = theta3_scale
        self.alpha0_bias_deg = alpha0_bias_deg
        self.state = np.array([0.20, 0.0], dtype=float)

    def reset(self, x0_m: float = 0.20, v0_m_s: float = 0.0) -> None:
        self.state = np.array([x0_m, v0_m_s], dtype=float)

    def _deriv(
        self,
        state: np.ndarray,
        alpha_motor_deg: float,
        alpha_dot_rad_s: float,
        disturbance_accel: float = 0.0,
    ) -> np.ndarray:
        x, x_dot = state[0], state[1]
        alpha_rad = math.radians(alpha_motor_deg - 90.0)
        alpha0_real = math.radians(self.p.alpha0_deg + self.alpha0_bias_deg)
        theta2_eff = self.p.theta2 * self.theta2_scale
        theta3_eff = self.p.theta3 * self.theta3_scale

        x_ddot = (
            self.p.theta1 * x * (alpha_dot_rad_s ** 2)
            - theta2_eff * self.p.g * math.sin(alpha_rad - alpha0_real)
            - theta3_eff * x_dot
            + disturbance_accel
        )
        return np.array([x_dot, x_ddot], dtype=float)

    def step_rk4(
        self,
        alpha_motor_deg: float,
        alpha_dot_rad_s: float,
        dt: float,
        disturbance_accel: float = 0.0,
    ) -> np.ndarray:
        s = self.state
        k1 = self._deriv(s, alpha_motor_deg, alpha_dot_rad_s, disturbance_accel)
        k2 = self._deriv(s + 0.5 * dt * k1, alpha_motor_deg, alpha_dot_rad_s, disturbance_accel)
        k3 = self._deriv(s + 0.5 * dt * k2, alpha_motor_deg, alpha_dot_rad_s, disturbance_accel)
        k4 = self._deriv(s + dt * k3, alpha_motor_deg, alpha_dot_rad_s, disturbance_accel)
        nxt = s + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

        # Limites fisicos de los topes de la viga
        if nxt[0] < self.p.x_min_m:
            nxt[0] = self.p.x_min_m
            if nxt[1] < 0.0:
                nxt[1] = 0.0
        elif nxt[0] > self.p.x_max_m:
            nxt[0] = self.p.x_max_m
            if nxt[1] > 0.0:
                nxt[1] = 0.0

        self.state = nxt
        return self.state.copy()


def get_linear_continuous_model(
    p: ExperimentalPlantParams | None = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Modelo linealizado en torno a (x_e, 0, alpha0) con entrada u_eff = -(alpha - alpha0):
        x_dot = A x + B u_eff
        y     = C x
    """
    p = p or ExperimentalPlantParams()
    A = np.array([[0.0, 1.0], [0.0, -p.theta3]], dtype=float)
    B = np.array([[0.0], [p.kg]], dtype=float)
    C = np.array([[1.0, 0.0]], dtype=float)
    return A, B, C


def get_discrete_zoh_model(
    p: ExperimentalPlantParams | None = None,
    ts: float | None = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Discretizacion exacta Zero-Order Hold (ZOH) mediante exponencial de matriz."""
    p = p or ExperimentalPlantParams()
    ts = p.ts if ts is None else ts
    A, B, C = get_linear_continuous_model(p)
    n = A.shape[0]
    m = B.shape[1]
    M = np.zeros((n + m, n + m), dtype=float)
    M[:n, :n] = A * ts
    M[:n, n:] = B * ts
    Md = expm(M)
    Ad = Md[:n, :n]
    Bd = Md[:n, n:]
    return Ad, Bd, C
