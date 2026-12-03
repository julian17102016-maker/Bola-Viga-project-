"""
simular_y_comparar.py
=====================
Ejecuta la bateria completa de simulaciones en lazo cerrado sobre el modelo
experimental no lineal de Ball & Beam con actuador trapezoidal NEMA 17 + A4988
y ruido del sensor VL53L0X:

  Escenario 1: Seguimiento de escalon (0.12 m -> 0.28 m) sin ruido (respuesta nominal)
  Escenario 2: Seguimiento multi-setpoint (0.20 -> 0.30 -> 0.12 -> 0.22 m) con ruido ToF
  Escenario 3: Rechazo de perturbacion impulsiva (t = 7 s) + desfase de horizontalidad (+1.5 deg)
  Escenario 4: Robustez ante incertidumbre parametrica (theta2 -20%, theta3 +25%, ruido ToF)

Genera graficas PNG de alta resolucion, archivos CSV compatibles con el modulo
de analisis y un resumen JSON con ganancias exactas y metricas cuantitativas.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Callable, Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from modelo_experimental import (
    ExperimentalPlantParams,
    NonlinearBallBeamPlant,
    StepperActuatorParams,
    StepperActuatorSim,
)
from controladores_sim import (
    DiscreteLQIController,
    DiscretePIDController,
    DiscreteSMCController,
    design_lqi_and_observer,
    design_pid_gains,
    design_smc_params,
)

RESULTS_DIR = Path(__file__).parent / "resultados"
RESULTS_DIR.mkdir(parents=True, exist_ok=True)


def run_closed_loop(
    controller_name: str,
    controller,
    plant: NonlinearBallBeamPlant,
    actuator: StepperActuatorSim,
    p: ExperimentalPlantParams,
    duration_s: float,
    ref_func: Callable[[float], float],
    dist_func: Callable[[float], float] | None = None,
    sensor_noise_std_m: float = 0.0,
    x0_m: float = 0.12,
    seed: int = 42,
) -> pd.DataFrame:
    """Simula el lazo cerrado discreto a Ts = 40 ms con planta continua RK4 y stepper 5 kHz."""
    rng = np.random.default_rng(seed)
    n_steps = int(round(duration_s / p.ts))
    substeps = 8
    dt_sub = p.ts / substeps

    plant.reset(x0_m=x0_m, v0_m_s=0.0)
    actuator.reset(angle_deg=p.servo_neutral_deg)
    controller.reset(x0=x0_m, u_init=0.0, r0=ref_func(0.0))

    rows: List[Dict[str, float]] = []
    u_actual_prev = 0.0
    alpha_dot_actual = 0.0
    step_freq_hz = 0.0
    ema_x = x0_m
    ema_alpha = 0.65

    for k in range(n_steps + 1):
        t = k * p.ts
        r = ref_func(t)
        x_true = float(plant.state[0])
        v_true = float(plant.state[1])

        # Medicion VL53L0X (cuantizacion 1 mm + ruido gaussiano)
        if sensor_noise_std_m > 0.0:
            x_raw = round((x_true + rng.normal(0.0, sensor_noise_std_m)) * 1000.0) / 1000.0
            x_raw = float(np.clip(x_raw, p.x_min_m, p.x_max_m))
            ema_x = ema_alpha * x_raw + (1.0 - ema_alpha) * ema_x
            x_meas = ema_x
        else:
            x_raw = x_true
            x_meas = x_true

        # Calculo de la ley de control
        u_eff_cmd = controller.compute(
            r=r,
            x_meas=x_meas,
            u_actual_prev=u_actual_prev,
            alpha_dot_rad_s=alpha_dot_actual,
        )
        motor_target_deg = p.u_eff_to_motor_deg(u_eff_cmd)
        actuator.set_target_deg(motor_target_deg)

        rows.append({
            "t_s": round(t, 4),
            "controller": controller_name,
            "ref_mm": r * 1000.0,
            "x_true_mm": x_true * 1000.0,
            "x_meas_mm": x_meas * 1000.0,
            "x_raw_mm": x_raw * 1000.0,
            "v_true_mm_s": v_true * 1000.0,
            "error_mm": (r - x_true) * 1000.0,
            "u_eff_rad": u_eff_cmd,
            "u_eff_deg": math.degrees(u_eff_cmd),
            "motor_target_deg": motor_target_deg,
            "motor_actual_deg": actuator.current_deg,
            "step_freq_hz": step_freq_hz,
        })

        # Integracion de actuador y planta durante Ts
        d_acc = dist_func(t) if dist_func is not None else 0.0
        for _ in range(substeps):
            ang_deg, alpha_dot_actual, step_freq_hz = actuator.advance(dt_sub)
            plant.step_rk4(ang_deg, alpha_dot_actual, dt_sub, disturbance_accel=d_acc)

        u_actual_prev = p.motor_deg_to_u_eff(actuator.current_deg)

    return pd.DataFrame(rows)


def compute_step_metrics(df: pd.DataFrame, x0_mm: float, ref_mm: float, ts: float) -> Dict[str, float]:
    """Calcula todos los indicadores de desempeno de la Seccion 8."""
    t = df["t_s"].values
    x = df["x_true_mm"].values
    err = df["error_mm"].values
    u_deg = df["u_eff_deg"].values
    freq = df["step_freq_hz"].values

    delta_r = ref_mm - x0_mm
    sign_r = 1.0 if delta_r >= 0 else -1.0

    # Error en estado estacionario (ultimo 15% de la ventana)
    n_tail = max(1, int(0.15 * len(err)))
    ess_mm = float(np.mean(err[-n_tail:]))
    ess_abs_mm = float(np.mean(np.abs(err[-n_tail:])))

    # Sobreimpulso (%)
    if abs(delta_r) > 1e-3:
        peak = np.max(x) if sign_r > 0 else np.min(x)
        overshoot_pct = max(0.0, float((sign_r * (peak - ref_mm) / abs(delta_r)) * 100.0))
    else:
        overshoot_pct = 0.0

    # Tiempo de subida (10% -> 90%)
    tr_s = float("nan")
    if abs(delta_r) > 1e-3:
        y10 = x0_mm + 0.10 * delta_r
        y90 = x0_mm + 0.90 * delta_r
        idx10 = np.where(sign_r * (x - y10) >= 0)[0]
        idx90 = np.where(sign_r * (x - y90) >= 0)[0]
        if len(idx10) > 0 and len(idx90) > 0:
            tr_s = float(t[idx90[0]] - t[idx10[0]])

    # Tiempo de establecimiento (banda +/-2% del escalon o +/-3 mm minimo)
    band = max(0.02 * abs(delta_r), 3.0)
    out_of_band = np.where(np.abs(err) > band)[0]
    if len(out_of_band) == 0:
        ts_settle_s = 0.0
    elif out_of_band[-1] < len(t) - 1:
        ts_settle_s = float(t[out_of_band[-1] + 1])
    else:
        ts_settle_s = float(t[-1])

    # Integrales de error (en m*s y m^2*s) y esfuerzo de control
    e_m = err / 1000.0
    iae = float(np.trapezoid(np.abs(e_m), t))
    ise = float(np.trapezoid(e_m ** 2, t))
    itae = float(np.trapezoid(t * np.abs(e_m), t))
    control_effort_l2 = float(np.sqrt(np.mean(u_deg ** 2)))
    tv_u = float(np.sum(np.abs(np.diff(u_deg))))
    max_step_hz = float(np.max(freq))

    return {
        "ess_mm": round(ess_mm, 3),
        "ess_abs_mm": round(ess_abs_mm, 3),
        "overshoot_pct": round(overshoot_pct, 2),
        "rise_time_s": round(tr_s, 3) if not math.isnan(tr_s) else None,
        "settling_time_s": round(ts_settle_s, 3),
        "IAE_m_s": round(iae, 5),
        "ISE_m2_s": round(ise, 6),
        "ITAE_m_s2": round(itae, 5),
        "u_rms_deg": round(control_effort_l2, 3),
        "u_tv_deg": round(tv_u, 2),
        "max_step_hz": round(max_step_hz, 1),
    }


def make_controllers(p: ExperimentalPlantParams, pid_g: dict, lqi_g: dict, smc_g: dict) -> Dict[str, object]:
    return {
        "PID": DiscretePIDController(
            kp=pid_g["kp"],
            ki=pid_g["ki"],
            kd=pid_g["kd"],
            N=pid_g["N"],
            kt=pid_g["kt"],
            ts=p.ts,
            u_max=p.u_max_rad,
        ),
        "LQI": DiscreteLQIController(
            k_x=lqi_g["k_x"],
            k_v=lqi_g["k_v"],
            k_i=lqi_g["k_i"],
            Ad=lqi_g["Ad"],
            Bd=lqi_g["Bd"],
            L1=lqi_g["L1"],
            L2=lqi_g["L2"],
            ts=p.ts,
            u_max=p.u_max_rad,
        ),
        "SMC": DiscreteSMCController(
            lambda1=smc_g["lambda1"],
            lambda2=smc_g["lambda2"],
            ks=smc_g["ks"],
            kp_s=smc_g["kp_s"],
            phi=smc_g["phi"],
            p=p,
            Ad=lqi_g["Ad"],
            Bd=lqi_g["Bd"],
            L1=lqi_g["L1"],
            L2=lqi_g["L2"],
        ),
    }


def plot_scenario(dfs: Dict[str, pd.DataFrame], title: str, out_path: Path) -> None:
    colors = {"PID": "#1f77b4", "LQI": "#2ca02c", "SMC": "#d62728"}
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 8.2), sharex=True)

    # 1. Posicion y referencia
    first_df = next(iter(dfs.values()))
    axes[0].plot(first_df["t_s"], first_df["ref_mm"], "k--", lw=1.6, label="Referencia r(t)")
    for name, df in dfs.items():
        axes[0].plot(df["t_s"], df["x_true_mm"], lw=1.9, color=colors[name], label=f"{name} - x(t)")
    axes[0].set_ylabel("Posicion [mm]")
    axes[0].set_title(title, fontsize=12, fontweight="bold")
    axes[0].grid(True, alpha=0.35)
    axes[0].legend(loc="best", ncol=4, fontsize=9)

    # 2. Error
    axes[1].axhline(0.0, color="gray", lw=0.9, ls=":")
    for name, df in dfs.items():
        axes[1].plot(df["t_s"], df["error_mm"], lw=1.6, color=colors[name], label=f"{name}")
    axes[1].set_ylabel("Error e(t) [mm]")
    axes[1].grid(True, alpha=0.35)
    axes[1].legend(loc="best", ncol=3, fontsize=9)

    # 3. Accion de control (u_eff y angulo real del motor)
    for name, df in dfs.items():
        axes[2].plot(df["t_s"], df["u_eff_deg"], lw=1.6, color=colors[name], label=f"{name} cmd")
        axes[2].plot(
            df["t_s"],
            86.4176 - df["motor_actual_deg"],
            lw=1.0,
            ls=":",
            color=colors[name],
            alpha=0.75,
        )
    axes[2].axhline(10.0, color="k", lw=0.8, ls="--", alpha=0.5)
    axes[2].axhline(-10.0, color="k", lw=0.8, ls="--", alpha=0.5)
    axes[2].set_ylabel("u_eff [deg]")
    axes[2].set_xlabel("Tiempo [s]")
    axes[2].grid(True, alpha=0.35)
    axes[2].legend(loc="best", ncol=3, fontsize=9)

    plt.tight_layout()
    plt.savefig(out_path, dpi=150)
    plt.close(fig)


def main() -> None:
    p = ExperimentalPlantParams()
    act_p = StepperActuatorParams()

    pid_g = design_pid_gains(p)
    lqi_g = design_lqi_and_observer(p)
    smc_g = design_smc_params(p)

    print("=== MODELO DISCRETO ZOH (Ts = 0.04 s) ===")
    print("Ad =\n", lqi_g["Ad"])
    print("Bd =\n", lqi_g["Bd"])
    print("\n=== GANANCIAS DE DISENO ===")
    print("PID:", {k: round(v, 5) for k, v in pid_g.items()})
    print("LQI:", {k: round(lqi_g[k], 5) for k in ("k_x", "k_v", "k_i", "L1", "L2")})
    print("LQI pol. lazo cerrado |z|:", np.round(np.abs(lqi_g["cl_eigs"]), 4), "z =", np.round(lqi_g["cl_eigs"], 4))
    print("Obs pol. |z|:", np.round(np.abs(lqi_g["obs_eigs"]), 4), "z =", np.round(lqi_g["obs_eigs"], 4))
    print("SMC:", {k: round(v, 5) for k, v in smc_g.items()})

    summary: Dict[str, object] = {
        "plant_params": {
            "theta1": p.theta1,
            "theta2": p.theta2,
            "theta3": p.theta3,
            "alpha0_deg": p.alpha0_deg,
            "servo_neutral_deg": p.servo_neutral_deg,
            "kg": p.kg,
            "ts": p.ts,
            "u_max_deg": p.u_max_deg,
        },
        "discrete_model": {
            "Ad": lqi_g["Ad"].tolist(),
            "Bd": lqi_g["Bd"].tolist(),
        },
        "gains": {
            "PID": pid_g,
            "LQI": {
                "k_x": lqi_g["k_x"],
                "k_v": lqi_g["k_v"],
                "k_i": lqi_g["k_i"],
                "L1": lqi_g["L1"],
                "L2": lqi_g["L2"],
                "cl_eigs_abs": [float(abs(z)) for z in lqi_g["cl_eigs"]],
                "obs_eigs_abs": [float(abs(z)) for z in lqi_g["obs_eigs"]],
            },
            "SMC": smc_g,
        },
        "scenarios": {},
    }

    # -------------------------------------------------------------------------
    # Escenario 1: Escalon nominal 120 mm -> 280 mm (sin ruido)
    # -------------------------------------------------------------------------
    dfs_s1 = {}
    metrics_s1 = {}
    for name, ctrl in make_controllers(p, pid_g, lqi_g, smc_g).items():
        df = run_closed_loop(
            name,
            ctrl,
            NonlinearBallBeamPlant(p),
            StepperActuatorSim(act_p),
            p,
            duration_s=10.0,
            ref_func=lambda t: 0.28,
            sensor_noise_std_m=0.0,
            x0_m=0.12,
        )
        dfs_s1[name] = df
        df.to_csv(RESULTS_DIR / f"sim_escenario1_escalon_{name.lower()}.csv", index=False)
        metrics_s1[name] = compute_step_metrics(df, 120.0, 280.0, p.ts)
    plot_scenario(
        dfs_s1,
        "Escenario 1: Respuesta al Escalon Nominal (120 mm -> 280 mm) con Actuador NEMA 17 + A4988",
        RESULTS_DIR / "escenario1_escalon_nominal.png",
    )
    summary["scenarios"]["escenario1_escalon_nominal"] = metrics_s1

    # -------------------------------------------------------------------------
    # Escenario 2: Multi-setpoint con ruido realista del VL53L0X (sigma = 2.0 mm)
    # -------------------------------------------------------------------------
    def multi_ref(t: float) -> float:
        if t < 5.0:
            return 0.28
        if t < 11.0:
            return 0.12
        if t < 17.0:
            return 0.30
        return 0.21

    dfs_s2 = {}
    metrics_s2 = {}
    for name, ctrl in make_controllers(p, pid_g, lqi_g, smc_g).items():
        df = run_closed_loop(
            name,
            ctrl,
            NonlinearBallBeamPlant(p),
            StepperActuatorSim(act_p),
            p,
            duration_s=22.0,
            ref_func=multi_ref,
            sensor_noise_std_m=0.0020,
            x0_m=0.20,
        )
        dfs_s2[name] = df
        df.to_csv(RESULTS_DIR / f"sim_escenario2_multisetpoint_{name.lower()}.csv", index=False)
        metrics_s2[name] = compute_step_metrics(df, 200.0, 210.0, p.ts)
    plot_scenario(
        dfs_s2,
        "Escenario 2: Seguimiento Multi-Setpoint con Ruido VL53L0X (sigma = 2 mm)",
        RESULTS_DIR / "escenario2_multisetpoint_ruido.png",
    )
    summary["scenarios"]["escenario2_multisetpoint_ruido"] = metrics_s2

    # -------------------------------------------------------------------------
    # Escenario 3: Perturbacion impulsiva (t=7.0..7.25 s) + error horizontal alpha0 (+1.5 deg)
    # -------------------------------------------------------------------------
    def impulse_dist(t: float) -> float:
        return 0.35 if 7.0 <= t <= 7.25 else 0.0

    dfs_s3 = {}
    metrics_s3 = {}
    for name, ctrl in make_controllers(p, pid_g, lqi_g, smc_g).items():
        df = run_closed_loop(
            name,
            ctrl,
            NonlinearBallBeamPlant(p, alpha0_bias_deg=1.5),
            StepperActuatorSim(act_p),
            p,
            duration_s=14.0,
            ref_func=lambda t: 0.22,
            dist_func=impulse_dist,
            sensor_noise_std_m=0.0020,
            x0_m=0.12,
        )
        dfs_s3[name] = df
        df.to_csv(RESULTS_DIR / f"sim_escenario3_perturbacion_{name.lower()}.csv", index=False)
        # Metricas post-perturbacion
        df_post = df[df["t_s"] >= 7.0]
        max_dev_mm = float(np.max(np.abs(df_post["error_mm"].values)))
        m = compute_step_metrics(df, 120.0, 220.0, p.ts)
        m["max_disturbance_dev_mm"] = round(max_dev_mm, 2)
        metrics_s3[name] = m
    plot_scenario(
        dfs_s3,
        "Escenario 3: Rechazo de Perturbacion Impulsiva (t = 7 s) + Desnivel alpha0 (+1.5 deg)",
        RESULTS_DIR / "escenario3_perturbacion_bias.png",
    )
    summary["scenarios"]["escenario3_perturbacion_bias"] = metrics_s3

    # -------------------------------------------------------------------------
    # Escenario 4: Robustez ante incertidumbre parametrica (theta2 -20%, theta3 +25%)
    # -------------------------------------------------------------------------
    dfs_s4 = {}
    metrics_s4 = {}
    for name, ctrl in make_controllers(p, pid_g, lqi_g, smc_g).items():
        df = run_closed_loop(
            name,
            ctrl,
            NonlinearBallBeamPlant(p, theta2_scale=0.80, theta3_scale=1.25, alpha0_bias_deg=-1.0),
            StepperActuatorSim(act_p),
            p,
            duration_s=12.0,
            ref_func=lambda t: 0.28,
            sensor_noise_std_m=0.0020,
            x0_m=0.12,
        )
        dfs_s4[name] = df
        df.to_csv(RESULTS_DIR / f"sim_escenario4_robustez_{name.lower()}.csv", index=False)
        metrics_s4[name] = compute_step_metrics(df, 120.0, 280.0, p.ts)
    plot_scenario(
        dfs_s4,
        "Escenario 4: Robustez Parametrica (theta2 -20%, theta3 +25%, alpha0 -1.0 deg, ruido 2 mm)",
        RESULTS_DIR / "escenario4_robustez_parametrica.png",
    )
    summary["scenarios"]["escenario4_robustez_parametrica"] = metrics_s4

    # Guardar resumen JSON
    out_json = RESULTS_DIR / "resumen_simulaciones.json"
    out_json.write_text(json.dumps(summary, indent=2), encoding="utf-8")

    print("\n=== METRICAS ESCENARIO 1 (ESCALON NOMINAL 120 -> 280 mm) ===")
    print(pd.DataFrame(metrics_s1).T.to_string())
    print("\n=== METRICAS ESCENARIO 3 (PERTURBACION + DESNIVEL +1.5 deg) ===")
    print(pd.DataFrame(metrics_s3).T.to_string())
    print("\n=== METRICAS ESCENARIO 4 (ROBUSTEZ PARAMETRICA) ===")
    print(pd.DataFrame(metrics_s4).T.to_string())
    print(f"\nResultados guardados en: {RESULTS_DIR}")


if __name__ == "__main__":
    main()
