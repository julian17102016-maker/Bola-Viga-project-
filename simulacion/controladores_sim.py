"""
controladores_sim.py
====================
Diseno matematico y realizacion en tiempo discreto (Ts = 0.04 s) de los tres
controladores seleccionados para la planta Ball & Beam:

1. Controlador 1: PID Discreto 2-DOF (derivada filtrada sobre medicion + anti-windup back-calculation)
2. Controlador 2: LQI Discreto (LQR con accion integral) + Observador de Luenberger (Kalman estacionario)
3. Controlador 3: SMC Integral Suavizado (Modos Deslizantes con capa limite tanh y compensacion no lineal)

Las ecuaciones discretas implementadas aqui corresponden 1:1 con el firmware C++ del ESP32.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Tuple

import numpy as np
from scipy.linalg import solve_discrete_are

from modelo_experimental import (
    ExperimentalPlantParams,
    get_discrete_zoh_model,
)


# =============================================================================
# Funciones de diseno analitico / matricial
# =============================================================================

def design_pid_gains(
    p: ExperimentalPlantParams | None = None,
    wn: float = 1.50,
    zeta: float = 0.88,
    p3: float = 0.35,
    N: float = 8.0,
) -> Dict[str, float]:
    """
    Ubicacion de polos dominantes para G_p(s) = K_g / (s (s + theta3)):
        s^3 + (theta3 + K_g Kd) s^2 + K_g Kp s + K_g Ki = (s^2 + 2*zeta*wn*s + wn^2)(s + p3)
    """
    p = p or ExperimentalPlantParams()
    kp = (wn ** 2 + 2.0 * zeta * wn * p3) / p.kg
    ki = (wn ** 2 * p3) / p.kg
    kd = (2.0 * zeta * wn + p3 - p.theta3) / p.kg
    ti = kp / ki
    td = kd / kp
    tt = math.sqrt(ti * td)
    kt = 1.0 / tt
    return {
        "kp": float(kp),
        "ki": float(ki),
        "kd": float(kd),
        "N": float(N),
        "kt": float(kt),
        "wn": float(wn),
        "zeta": float(zeta),
        "p3": float(p3),
    }


def design_lqi_and_observer(
    p: ExperimentalPlantParams | None = None,
    q_diag: Tuple[float, float, float] = (140.0, 22.0, 25.0),
    r_val: float = 14.0,
    q_obs_diag: Tuple[float, float] = (1e-7, 3.5e-4),
    r_obs: float = (0.0030) ** 2,
) -> Dict[str, object]:
    """
    Diseno optimo LQI en tiempo discreto mediante DARE + Observador de Luenberger
    (filtro de Kalman estacionario discreto predictor-corrector).
    """
    p = p or ExperimentalPlantParams()
    Ad, Bd, Cd = get_discrete_zoh_model(p, p.ts)

    # Sistema aumentado: x_a = [x, v, z]^T, z[k+1] = z[k] + Ts*(r[k] - x[k])
    Aa = np.zeros((3, 3), dtype=float)
    Aa[:2, :2] = Ad
    Aa[2, :2] = -p.ts * Cd
    Aa[2, 2] = 1.0

    Ba = np.zeros((3, 1), dtype=float)
    Ba[:2, 0] = Bd[:, 0]

    Q = np.diag(q_diag)
    R = np.array([[r_val]], dtype=float)
    P = solve_discrete_are(Aa, Ba, Q, R)
    K_aug = np.linalg.inv(R + Ba.T @ P @ Ba) @ (Ba.T @ P @ Aa)  # 1x3

    k_x = float(K_aug[0, 0])
    k_v = float(K_aug[0, 1])
    k_i = float(-K_aug[0, 2])  # positivo porque u = -k_x*x - k_v*v + k_i*z

    cl_eigs = np.linalg.eigvals(Aa - Ba @ K_aug)

    # Observador discreto predictor-corrector (Kalman estacionario)
    Qo = np.diag(q_obs_diag)
    Ro = np.array([[r_obs]], dtype=float)
    Po = solve_discrete_are(Ad.T, Cd.T, Qo, Ro)
    # Ganancia de correccion (current estimator): L = Po C^T (C Po C^T + Ro)^-1
    S = Cd @ Po @ Cd.T + Ro
    L = (Po @ Cd.T) @ np.linalg.inv(S)  # 2x1
    obs_eigs = np.linalg.eigvals((np.eye(2) - L @ Cd) @ Ad)

    return {
        "Ad": Ad,
        "Bd": Bd,
        "Cd": Cd,
        "Aa": Aa,
        "Ba": Ba,
        "Q": Q,
        "R": R,
        "k_x": k_x,
        "k_v": k_v,
        "k_i": k_i,
        "L1": float(L[0, 0]),
        "L2": float(L[1, 0]),
        "cl_eigs": cl_eigs,
        "obs_eigs": obs_eigs,
    }


def design_smc_params(
    p: ExperimentalPlantParams | None = None,
    lambda1: float = 2.60,
    lambda2: float = 1.20,
    ks: float = 0.16,
    kp_s: float = 0.85,
    phi: float = 0.12,
) -> Dict[str, float]:
    """
    Parametros del Controlador por Modos Deslizantes Integral Suavizado (SMC):
        Superficie: s = e_dot + lambda1 * e + lambda2 * integral(e)
        Polinomio deslizante: s_dot = 0 -> e_ddot + lambda1*e_dot + lambda2*e = 0
        wn_s = sqrt(lambda2) = 1.20 rad/s, zeta_s = lambda1 / (2*sqrt(lambda2)) = 1.08 (sobreamortiguado)
    """
    p = p or ExperimentalPlantParams()
    return {
        "lambda1": float(lambda1),
        "lambda2": float(lambda2),
        "ks": float(ks),
        "kp_s": float(kp_s),
        "phi": float(phi),
        "kg": p.kg,
        "theta1": p.theta1,
        "theta3": p.theta3,
    }


# =============================================================================
# Observador de estado compartido (Luenberger discreto)
# =============================================================================

class LuenbergerObserver:
    """Estimador discreto de [x_hat, v_hat] basado en el modelo ZOH."""

    def __init__(self, Ad: np.ndarray, Bd: np.ndarray, L1: float, L2: float):
        self.Ad = Ad
        self.Bd = Bd
        self.L1 = L1
        self.L2 = L2
        self.x_hat = 0.20
        self.v_hat = 0.0

    def reset(self, x0: float, v0: float = 0.0) -> None:
        self.x_hat = float(x0)
        self.v_hat = float(v0)

    def update(self, y_meas: float, u_actual_prev: float) -> Tuple[float, float]:
        # Prediccion con entrada real ejecutada por el motor
        x_pred = self.Ad[0, 0] * self.x_hat + self.Ad[0, 1] * self.v_hat + self.Bd[0, 0] * u_actual_prev
        v_pred = self.Ad[1, 0] * self.x_hat + self.Ad[1, 1] * self.v_hat + self.Bd[1, 0] * u_actual_prev

        # Innovacion y correccion
        innov = y_meas - x_pred
        self.x_hat = x_pred + self.L1 * innov
        self.v_hat = v_pred + self.L2 * innov
        return self.x_hat, self.v_hat


# =============================================================================
# Implementacion discreta de los 3 controladores (1:1 con ESP32)
# =============================================================================

class DiscretePIDController:
    """Controlador 1: PID 2-DOF (derivada filtrada en medicion + anti-windup)."""

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        N: float,
        kt: float,
        ts: float,
        u_max: float,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.N = N
        self.kt = kt
        self.ts = ts
        self.u_max = u_max
        self.reset()

    def reset(self, x0: float = 0.20, u_init: float = 0.0, r0: float = 0.20) -> None:
        # Bumpless transfer: inicializa el integrador para igualar u_init
        self.integral = float(np.clip(u_init - self.kp * (r0 - x0), -self.u_max, self.u_max))
        self.d_state = 0.0
        self.x_prev = float(x0)
        self.initialized = True

    def compute(self, r: float, x_meas: float, **kwargs) -> float:
        e = r - x_meas
        p_term = self.kp * e

        # Derivada filtrada sobre medicion (-x) por Tustin
        denom = 2.0 + self.N * self.ts
        a_d = (2.0 - self.N * self.ts) / denom
        b_d = (2.0 * self.kd * self.N) / denom
        self.d_state = a_d * self.d_state - b_d * (x_meas - self.x_prev)
        self.x_prev = x_meas

        u_unsat = p_term + self.integral + self.d_state
        u_sat = float(np.clip(u_unsat, -self.u_max, self.u_max))

        # Integrador con anti-windup back-calculation
        self.integral += self.ts * (self.ki * e + self.kt * (u_sat - u_unsat))
        self.integral = float(np.clip(self.integral, -self.u_max, self.u_max))
        return u_sat


class DiscreteLQIController:
    """Controlador 2: LQI discreto + Observador de Luenberger."""

    def __init__(
        self,
        k_x: float,
        k_v: float,
        k_i: float,
        Ad: np.ndarray,
        Bd: np.ndarray,
        L1: float,
        L2: float,
        ts: float,
        u_max: float,
        kt: float = 2.5,
    ):
        self.k_x = k_x
        self.k_v = k_v
        self.k_i = k_i
        self.ts = ts
        self.u_max = u_max
        self.kt = kt
        self.observer = LuenbergerObserver(Ad, Bd, L1, L2)
        self.z_int = 0.0

    def reset(self, x0: float = 0.20, u_init: float = 0.0, r0: float = 0.20) -> None:
        self.observer.reset(x0, 0.0)
        if abs(self.k_i) > 1e-6:
            self.z_int = float(np.clip((u_init - self.k_x * (r0 - x0)) / self.k_i, -0.25, 0.25))
        else:
            self.z_int = 0.0

    def compute(self, r: float, x_meas: float, u_actual_prev: float = 0.0, **kwargs) -> float:
        x_hat, v_hat = self.observer.update(x_meas, u_actual_prev)
        e = r - x_meas
        e_hat = r - x_hat

        # Ley LQI en coordenadas de error (equivale a -Kx*x_hat - Kv*v_hat + Ki*z + Kx*r)
        u_unsat = self.k_x * e_hat - self.k_v * v_hat + self.k_i * self.z_int
        u_sat = float(np.clip(u_unsat, -self.u_max, self.u_max))

        # Actualizacion del estado integral con anti-windup back-calculation
        aw_corr = (self.kt / max(self.k_i, 1e-4)) * (u_sat - u_unsat)
        self.z_int += self.ts * (e + aw_corr)
        z_lim = self.u_max / max(self.k_i, 1e-4)
        self.z_int = float(np.clip(self.z_int, -z_lim, z_lim))
        return u_sat


class DiscreteSMCController:
    """Controlador 3: Modos Deslizantes Integral Suavizado (tanh) + compensacion no lineal."""

    def __init__(
        self,
        lambda1: float,
        lambda2: float,
        ks: float,
        kp_s: float,
        phi: float,
        p: ExperimentalPlantParams,
        Ad: np.ndarray,
        Bd: np.ndarray,
        L1: float,
        L2: float,
    ):
        self.lambda1 = lambda1
        self.lambda2 = lambda2
        self.ks = ks
        self.kp_s = kp_s
        self.phi = max(phi, 1e-4)
        self.p = p
        self.ts = p.ts
        self.u_max = p.u_max_rad
        self.observer = LuenbergerObserver(Ad, Bd, L1, L2)
        self.e_int = 0.0
        self.last_surface = 0.0

    def reset(self, x0: float = 0.20, u_init: float = 0.0, r0: float = 0.20) -> None:
        self.observer.reset(x0, 0.0)
        self.e_int = 0.0
        self.last_surface = 0.0

    def compute(
        self,
        r: float,
        x_meas: float,
        u_actual_prev: float = 0.0,
        alpha_dot_rad_s: float = 0.0,
        **kwargs,
    ) -> float:
        x_hat, v_hat = self.observer.update(x_meas, u_actual_prev)
        e = r - x_hat
        e_dot = -v_hat  # derivada sobre la salida para evitar picos en escalon

        # Superficie deslizante integral
        s = e_dot + self.lambda1 * e + self.lambda2 * self.e_int
        self.last_surface = s

        # Ley de control equivalente (modelo no lineal) + ley de alcance suavizada
        u_eq_acc = (
            self.p.theta3 * v_hat
            - self.p.theta1 * x_hat * (alpha_dot_rad_s ** 2)
            + self.lambda1 * e_dot
            + self.lambda2 * e
        )
        u_sw_acc = self.ks * math.tanh(s / self.phi) + self.kp_s * s
        sin_u_unsat = (u_eq_acc + u_sw_acc) / self.p.kg

        sin_lim = math.sin(self.u_max)
        sin_u_sat = float(np.clip(sin_u_unsat, -sin_lim, sin_lim))
        u_sat = math.asin(sin_u_sat)

        # Integracion condicional (separacion integral + anti-windup por clamping)
        saturated_same_sign = (abs(sin_u_unsat) >= sin_lim) and ((sin_u_unsat * e) > 0.0)
        if (not saturated_same_sign) and (abs(e) < 0.06):
            self.e_int += self.ts * e
            self.e_int = float(np.clip(self.e_int, -0.15, 0.15))

        return u_sat
