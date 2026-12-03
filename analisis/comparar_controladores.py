"""
comparar_controladores.py
=========================
Herramienta de procesamiento de registros CSV (exportados desde la GUI o desde
la simulacion) para evaluar y comparar cuantitativamente PID, LQI y SMC bajo
las mismas condiciones experimentales (Seccion 8).

Uso:
    python analisis/comparar_controladores.py ^
        --pid simulacion/resultados/sim_escenario1_escalon_pid.csv ^
        --lqi simulacion/resultados/sim_escenario1_escalon_lqi.csv ^
        --smc simulacion/resultados/sim_escenario1_escalon_smc.csv ^
        --out analisis/comparacion_escenario1
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Dict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


def _col(df: pd.DataFrame, candidates: list[str], default: float = 0.0) -> np.ndarray:
    for c in candidates:
        if c in df.columns:
            return df[c].astype(float).values
    return np.full(len(df), default, dtype=float)


def compute_metrics_from_csv(path: Path) -> Dict[str, float]:
    df = pd.read_csv(path)
    t = _col(df, ["t_s"])
    r = _col(df, ["ref_mm"])
    x = _col(df, ["pos_mm", "x_true_mm", "x_meas_mm"])
    e = _col(df, ["err_mm", "error_mm"])
    if np.all(e == 0.0) and len(r) == len(x):
        e = r - x
    u_deg = _col(df, ["u_deg", "u_eff_deg"])
    step_hz = _col(df, ["step_hz", "step_freq_hz"])
    exec_us = _col(df, ["exec_us"], default=float("nan"))

    x0 = float(x[0])
    r_final = float(r[-1])
    delta_r = r_final - x0
    sign_r = 1.0 if delta_r >= 0 else -1.0

    # 1. Error en estado estacionario (ultimo 15% del ensayo)
    n_tail = max(1, int(0.15 * len(e)))
    ess_mm = float(np.mean(e[-n_tail:]))
    ess_std_mm = float(np.std(e[-n_tail:]))

    # 2. Sobreimpulso porcentual
    if abs(delta_r) > 5.0:
        peak = float(np.max(x) if sign_r > 0 else np.min(x))
        overshoot_pct = max(0.0, (sign_r * (peak - r_final) / abs(delta_r)) * 100.0)
    else:
        overshoot_pct = 0.0

    # 3. Tiempo de respuesta / subida (10% -> 90%)
    tr_s = float("nan")
    if abs(delta_r) > 5.0:
        y10 = x0 + 0.10 * delta_r
        y90 = x0 + 0.90 * delta_r
        i10 = np.where(sign_r * (x - y10) >= 0)[0]
        i90 = np.where(sign_r * (x - y90) >= 0)[0]
        if len(i10) > 0 and len(i90) > 0:
            tr_s = float(t[i90[0]] - t[i10[0]])

    # 4. Tiempo de establecimiento (+/-2% o +/-3 mm)
    band = max(0.02 * abs(delta_r), 3.0)
    out = np.where(np.abs(e) > band)[0]
    if len(out) == 0:
        ts_s = 0.0
    elif out[-1] < len(t) - 1:
        ts_s = float(t[out[-1] + 1])
    else:
        ts_s = float(t[-1])

    # 5. Integrales de error (m*s, m^2*s)
    e_m = e * 1e-3
    iae = float(np.trapezoid(np.abs(e_m), t))
    ise = float(np.trapezoid(e_m ** 2, t))
    itae = float(np.trapezoid(t * np.abs(e_m), t))

    # 6. Esfuerzo de control y regularidad de pulsos STEP
    u_rms = float(np.sqrt(np.mean(u_deg ** 2)))
    u_tv = float(np.sum(np.abs(np.diff(u_deg))))
    step_mean_hz = float(np.mean(step_hz))
    step_max_hz = float(np.max(step_hz))
    exec_mean_us = float(np.nanmean(exec_us)) if not np.all(np.isnan(exec_us)) else float("nan")

    return {
        "ess_mm": round(ess_mm, 3),
        "osc_std_mm": round(ess_std_mm, 3),
        "overshoot_pct": round(overshoot_pct, 2),
        "rise_time_s": round(tr_s, 3) if not math.isnan(tr_s) else float("nan"),
        "settling_time_s": round(ts_s, 3),
        "IAE_m_s": round(iae, 5),
        "ISE_m2_s": round(ise, 6),
        "ITAE_m_s2": round(itae, 5),
        "u_rms_deg": round(u_rms, 3),
        "u_tv_deg": round(u_tv, 2),
        "step_mean_hz": round(step_mean_hz, 1),
        "step_max_hz": round(step_max_hz, 1),
        "exec_mean_us": round(exec_mean_us, 1) if not math.isnan(exec_mean_us) else float("nan"),
    }


def _df_to_markdown(df: pd.DataFrame) -> str:
    cols = ["Controlador"] + list(df.columns)
    lines = [
        "| " + " | ".join(cols) + " |",
        "|---" + "|---:" * len(df.columns) + "|",
    ]
    for idx, row in df.iterrows():
        vals = [str(idx)] + [f"{v}" for v in row.values]
        lines.append("| " + " | ".join(vals) + " |")
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser(description="Comparacion cuantitativa de controladores Ball & Beam")
    ap.add_argument("--pid", type=Path, required=True)
    ap.add_argument("--lqi", type=Path, required=True)
    ap.add_argument("--smc", type=Path, required=True)
    ap.add_argument("--out", type=Path, default=Path("analisis/comparacion"))
    args = ap.parse_args()

    files = {"PID": args.pid, "LQI": args.lqi, "SMC": args.smc}
    metrics = {k: compute_metrics_from_csv(v) for k, v in files.items()}
    table = pd.DataFrame(metrics).T

    args.out.parent.mkdir(parents=True, exist_ok=True)
    csv_out = args.out.with_suffix(".csv")
    md_out = args.out.with_suffix(".md")
    png_out = args.out.with_suffix(".png")

    table.to_csv(csv_out)
    md_out.write_text("# Tabla Comparativa de Desempeno\n\n" + _df_to_markdown(table) + "\n", encoding="utf-8")

    # Grafica comparativa de 3 paneles
    colors = {"PID": "#1f77b4", "LQI": "#2ca02c", "SMC": "#d62728"}
    fig, axes = plt.subplots(3, 1, figsize=(10, 7.8), sharex=True)
    for name, fpath in files.items():
        df = pd.read_csv(fpath)
        t = _col(df, ["t_s"])
        r = _col(df, ["ref_mm"])
        x = _col(df, ["pos_mm", "x_true_mm", "x_meas_mm"])
        e = _col(df, ["err_mm", "error_mm"])
        u = _col(df, ["u_deg", "u_eff_deg"])
        if name == "PID":
            axes[0].plot(t, r, "k--", lw=1.5, label="Referencia")
        axes[0].plot(t, x, lw=1.8, color=colors[name], label=name)
        axes[1].plot(t, e, lw=1.6, color=colors[name], label=name)
        axes[2].plot(t, u, lw=1.6, color=colors[name], label=name)

    axes[0].set_ylabel("Posicion [mm]")
    axes[0].set_title("Comparacion Cuantitativa: PID vs LQI vs SMC")
    axes[0].grid(True, alpha=0.35)
    axes[0].legend(ncol=4)

    axes[1].set_ylabel("Error [mm]")
    axes[1].axhline(0, color="gray", ls=":", lw=0.9)
    axes[1].grid(True, alpha=0.35)

    axes[2].set_ylabel("Control u_eff [deg]")
    axes[2].set_xlabel("Tiempo [s]")
    axes[2].grid(True, alpha=0.35)

    plt.tight_layout()
    plt.savefig(png_out, dpi=150)
    plt.close(fig)

    print(table.to_string())
    print(f"\nExportado: {csv_out}, {md_out}, {png_out}")


if __name__ == "__main__":
    main()
