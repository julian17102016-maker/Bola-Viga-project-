"""
main.py
=======
Punto de entrada de la interfaz grafica de supervision y control Ball & Beam.

Uso:
    python main.py --port COM3     # Conexion a ESP32 real
    python main.py --sim           # Modo simulacion local sin hardware
"""

from __future__ import annotations

import argparse
import sys

from PySide6.QtWidgets import QApplication

from app_window import BallBeamMainWindow


def main() -> int:
    parser = argparse.ArgumentParser(description="Interfaz de Supervision Ball & Beam (ESP32)")
    parser.add_argument("--port", type=str, default=None, help="Puerto serial (ej. COM3 o /dev/ttyUSB0)")
    parser.add_argument("--sim", action="store_true", help="Iniciar directamente en modo simulacion local")
    args = parser.parse_args()

    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    win = BallBeamMainWindow(initial_port=args.port, start_sim=args.sim)
    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
