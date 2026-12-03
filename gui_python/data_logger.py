"""
data_logger.py
==============
Registro en memoria O(1) con deque y exportacion a CSV con Pandas de las
pruebas experimentales y simuladas de la planta Ball & Beam.
"""

from __future__ import annotations

from collections import deque
from datetime import datetime
from pathlib import Path
import time
from typing import Deque, Dict

import pandas as pd


class DataLogger:
    """Almacena paquetes de telemetria sin penalizar el hilo de UI y exporta CSV."""

    COLUMNS = [
        "timestamp_pc",
        "ts_ms",
        "t_s",
        "ctrl_id",
        "ctrl_name",
        "state",
        "sp_src",
        "s1_mm",
        "s2_mm",
        "pos_mm",
        "ref_mm",
        "err_mm",
        "u_rad",
        "u_deg",
        "m_tgt_deg",
        "m_act_deg",
        "step_hz",
        "dir",
        "s1_ok",
        "s2_ok",
        "m_en",
        "exec_us",
        "dt_ms",
    ]

    CTRL_NAMES = {1: "PID", 2: "LQI", 3: "SMC"}

    def __init__(self, max_rows: int = 100_000):
        self.max_rows = max_rows
        self._rows: Deque[Dict] = deque(maxlen=max_rows)
        self._t0_ms: int | None = None
        self._last_ts_ms: int | None = None
        self._t_offset_s: float = 0.0

    def clear(self) -> None:
        self._rows.clear()
        self._t0_ms = None
        self._last_ts_ms = None
        self._t_offset_s = 0.0

    def append(self, pkt: Dict) -> None:
        ts_ms = int(pkt.get("ts_ms", 0))
        if self._t0_ms is None:
            self._t0_ms = ts_ms
        elif self._last_ts_ms is not None and ts_ms < self._last_ts_ms:
            # Reinicio detectado en el ESP32: mantener tiempo monotono en el log
            self._t_offset_s += (self._last_ts_ms - self._t0_ms) * 1e-3 + 0.04
            self._t0_ms = ts_ms
        self._last_ts_ms = ts_ms

        t_s = self._t_offset_s + (ts_ms - self._t0_ms) * 1e-3
        cid = int(pkt.get("ctrl_id", 1))

        self._rows.append({
            "timestamp_pc": time.time(),
            "ts_ms": ts_ms,
            "t_s": round(t_s, 4),
            "ctrl_id": cid,
            "ctrl_name": self.CTRL_NAMES.get(cid, f"C{cid}"),
            "state": pkt.get("state", "unknown"),
            "sp_src": pkt.get("sp_src", "gui"),
            "s1_mm": pkt.get("s1_mm", 0.0),
            "s2_mm": pkt.get("s2_mm", 0.0),
            "pos_mm": pkt.get("pos_mm", 0.0),
            "ref_mm": pkt.get("ref_mm", 0.0),
            "err_mm": pkt.get("err_mm", 0.0),
            "u_rad": pkt.get("u_rad", 0.0),
            "u_deg": pkt.get("u_deg", 0.0),
            "m_tgt_deg": pkt.get("m_tgt_deg", 86.42),
            "m_act_deg": pkt.get("m_act_deg", 86.42),
            "step_hz": pkt.get("step_hz", 0.0),
            "dir": pkt.get("dir", 0),
            "s1_ok": pkt.get("s1_ok", False),
            "s2_ok": pkt.get("s2_ok", False),
            "m_en": pkt.get("m_en", False),
            "exec_us": pkt.get("exec_us", 0),
            "dt_ms": pkt.get("dt_ms", 40.0),
        })

    def __len__(self) -> int:
        return len(self._rows)

    def export_csv(self, file_path: str | Path) -> Path:
        path = Path(file_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        rows_fmt = []
        for r in self._rows:
            r_copy = dict(r)
            r_copy["timestamp_pc"] = datetime.fromtimestamp(r["timestamp_pc"]).isoformat(timespec="milliseconds")
            rows_fmt.append(r_copy)
        df = pd.DataFrame(rows_fmt, columns=self.COLUMNS)
        df.to_csv(path, index=False, encoding="utf-8")
        return path
