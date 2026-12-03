"""
app_window.py
=============
Ventana principal de supervision y control en tiempo real (PySide6 + PyQtGraph).
Optimizada para baja latencia sostenida en pruebas largas:
  - Ingesta por lotes (sin congestion de cola de eventos Qt)
  - Ventana deslizante de 15 s con ejes Y fijos y sin antialiasing por software
  - Sincronizacion automatica ante reconexion o reinicio del ESP32 (NVS + GET_STATUS)
  - Control dinamico de limites angulares (Min, Max, +/-u_max) y calibracion de Cero
"""

from __future__ import annotations

from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Dict, List

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QFileDialog,
    QHBoxLayout,
    QMainWindow,
    QMessageBox,
    QScrollArea,
    QSplitter,
    QStatusBar,
    QWidget,
    QVBoxLayout,
)

from data_logger import DataLogger
from serial_worker import SerialWorker, list_serial_ports
from widgets_paneles import (
    ConfigurationPanel,
    ControllerSelectionPanel,
    IndicatorsPanel,
    OperationPanel,
)


class BallBeamMainWindow(QMainWindow):
    WINDOW_SECONDS = 15.0

    def __init__(self, initial_port: str | None = None, start_sim: bool = False):
        super().__init__()
        self.setWindowTitle("Ball & Beam — Supervision y Control (PID / LQI / SMC) — ESP32 DevKit V1")
        self.resize(1380, 840)

        self.logger = DataLogger()
        self.worker = SerialWorker(self)

        # Buffers circulares (ultimos ~16 s a 25 Hz -> dibujo ultrarrapido sin lag)
        max_pts = 400
        self.t_buf = deque(maxlen=max_pts)
        self.ref_buf = deque(maxlen=max_pts)
        self.pos_buf = deque(maxlen=max_pts)
        self.err_buf = deque(maxlen=max_pts)
        self.u_buf = deque(maxlen=max_pts)
        self.m_tgt_buf = deque(maxlen=max_pts)
        self.m_act_buf = deque(maxlen=max_pts)

        self._t0_ms: int | None = None
        self._last_ts_ms: int | None = None
        self._neutral_deg: float = 86.42
        self._u_max_deg: float = 18.0
        self._latest_pkt: Dict | None = None
        self._plot_dirty: bool = False
        self._ind_dirty: bool = False

        self._build_ui()
        self._connect_signals()

        self.panel_op.set_ports(list_serial_ports())
        if initial_port:
            idx = self.panel_op.cmb_port.findText(initial_port)
            if idx >= 0:
                self.panel_op.cmb_port.setCurrentIndex(idx)
            else:
                self.panel_op.cmb_port.addItem(initial_port)
                self.panel_op.cmb_port.setCurrentText(initial_port)

        if start_sim:
            self.panel_op.chk_sim.setChecked(True)
            self._toggle_connection(True, self.panel_op.cmb_port.currentText(), True)

        # Refresco de graficas a ~15 FPS (66 ms) solo cuando hay datos nuevos
        self._plot_timer = QTimer(self)
        self._plot_timer.timeout.connect(self._refresh_plots)
        self._plot_timer.start(66)

        # Refresco de etiquetas numericas a 10 Hz (100 ms) para evitar carga de UI
        self._ind_timer = QTimer(self)
        self._ind_timer.timeout.connect(self._refresh_indicators)
        self._ind_timer.start(100)

    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QHBoxLayout(central)
        root.setContentsMargins(6, 6, 6, 6)

        main_splitter = QSplitter(Qt.Horizontal)
        main_splitter.setChildrenCollapsible(False)
        main_splitter.setHandleWidth(6)
        main_splitter.setStyleSheet(
            "QSplitter::handle { background-color: #cfd8dc; border-radius: 2px; }"
            "QSplitter::handle:hover { background-color: #90a4ae; }"
        )

        # Columna izquierda desplazable con paneles E, A, B, D
        left_container = QWidget()
        left_lay = QVBoxLayout(left_container)
        left_lay.setContentsMargins(6, 6, 8, 6)
        left_lay.setSpacing(8)
        self.panel_op = OperationPanel()
        self.panel_sel = ControllerSelectionPanel()
        self.panel_cfg = ConfigurationPanel()
        self.panel_ind = IndicatorsPanel()

        left_lay.addWidget(self.panel_op)
        left_lay.addWidget(self.panel_sel)
        left_lay.addWidget(self.panel_cfg)
        left_lay.addWidget(self.panel_ind)
        left_lay.addStretch()

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(left_container)
        scroll.setMinimumWidth(340)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        main_splitter.addWidget(scroll)

        # Columna derecha: Panel C (PyQtGraph optimizado sin antialiasing por software)
        pg.setConfigOptions(antialias=False, useOpenGL=False, background="w", foreground="k")
        plots_splitter = QSplitter(Qt.Vertical)
        plots_splitter.setChildrenCollapsible(False)
        plots_splitter.setHandleWidth(5)

        # Grafica 1: Referencia y Posicion real
        self.plt_pos = pg.PlotWidget(title="C1. Posicion de la Bola vs Referencia")
        self.plt_pos.setLabel("left", "Posicion", units="mm")
        self.plt_pos.showGrid(x=True, y=True, alpha=0.25)
        self.plt_pos.enableAutoRange(x=False, y=False)
        self.plt_pos.setYRange(0, 420, padding=0.02)
        self.plt_pos.setClipToView(True)
        self.plt_pos.addLegend(offset=(10, 8))
        self.curve_ref = self.plt_pos.plot(
            pen=pg.mkPen("#111111", width=2, style=Qt.DashLine), name="Referencia r(t)"
        )
        self.curve_pos = self.plt_pos.plot(pen=pg.mkPen("#1565c0", width=2), name="Posicion real x(t)")

        # Grafica 2: Error de seguimiento
        self.plt_err = pg.PlotWidget(title="C2. Error de Seguimiento e(t) = r(t) - x(t)")
        self.plt_err.setLabel("left", "Error", units="mm")
        self.plt_err.showGrid(x=True, y=True, alpha=0.25)
        self.plt_err.enableAutoRange(x=False, y=False)
        self.plt_err.setYRange(-220, 220, padding=0.02)
        self.plt_err.setClipToView(True)
        self.plt_err.addLine(y=0, pen=pg.mkPen("#888888", style=Qt.DotLine))
        self.curve_err = self.plt_err.plot(pen=pg.mkPen("#ef6c00", width=2), name="Error e(t)")

        # Grafica 3: Senal de control y angulo del motor NEMA 17
        self.plt_ctrl = pg.PlotWidget(title="C3. Accion de Control y Movimiento del Motor NEMA 17")
        self.plt_ctrl.setLabel("left", "Angulo", units="deg")
        self.plt_ctrl.setLabel("bottom", "Tiempo", units="s")
        self.plt_ctrl.showGrid(x=True, y=True, alpha=0.25)
        self.plt_ctrl.enableAutoRange(x=False, y=False)
        self.plt_ctrl.setYRange(-24, 24, padding=0.02)
        self.plt_ctrl.setClipToView(True)
        self.plt_ctrl.addLegend(offset=(10, 8))
        self.curve_u = self.plt_ctrl.plot(pen=pg.mkPen("#2e7d32", width=2), name="u_eff calculada [deg]")
        self.curve_m_tgt = self.plt_ctrl.plot(
            pen=pg.mkPen("#8e24aa", width=1.5, style=Qt.DashLine), name="Ref motor (rel. neutro)"
        )
        self.curve_m_act = self.plt_ctrl.plot(pen=pg.mkPen("#c62828", width=1.8), name="Motor estimado (rel. neutro)")

        plots_splitter.addWidget(self.plt_pos)
        plots_splitter.addWidget(self.plt_err)
        plots_splitter.addWidget(self.plt_ctrl)
        plots_splitter.setStretchFactor(0, 1)
        plots_splitter.setStretchFactor(1, 1)
        plots_splitter.setStretchFactor(2, 1)

        main_splitter.addWidget(plots_splitter)
        main_splitter.setStretchFactor(0, 0)
        main_splitter.setStretchFactor(1, 1)
        main_splitter.setSizes([520, 860])

        root.addWidget(main_splitter)

        self.setStatusBar(QStatusBar())
        self.statusBar().showMessage("Listo. Conecte el ESP32 o active Modo Sim.")

    def _connect_signals(self) -> None:
        # Operacion
        self.panel_op.connect_toggled.connect(self._toggle_connection)
        self.panel_op.refresh_ports_clicked.connect(lambda: self.panel_op.set_ports(list_serial_ports()))
        self.panel_op.start_clicked.connect(lambda: self.worker.send_command({"cmd": "START_CONTROL"}))
        self.panel_op.stop_clicked.connect(lambda: self.worker.send_command({"cmd": "STOP_CONTROL"}))
        self.panel_op.estop_clicked.connect(
            lambda: self.worker.send_command({"cmd": "EMERGENCY_STOP"}, priority=True)
        )
        self.panel_op.clear_estop_clicked.connect(lambda: self.worker.send_command({"cmd": "CLEAR_ESTOP"}))
        self.panel_op.reset_clicked.connect(self._on_reset_tests)
        self.panel_op.save_csv_clicked.connect(self._on_save_csv)

        # Seleccion de controlador
        self.panel_sel.rb_pid.toggled.connect(lambda ch: ch and self.panel_cfg.show_controller_page(1))
        self.panel_sel.rb_lqi.toggled.connect(lambda ch: ch and self.panel_cfg.show_controller_page(2))
        self.panel_sel.rb_smc.toggled.connect(lambda ch: ch and self.panel_cfg.show_controller_page(3))
        self.panel_sel.controller_selected.connect(
            lambda cid: self.worker.send_command({"cmd": "SELECT_CONTROLLER", "id": cid})
        )

        # Configuracion
        self.panel_cfg.setpoint_changed.connect(
            lambda ref_mm, src: self.worker.send_command({"cmd": "SET_SETPOINT", "ref_mm": ref_mm, "source": src})
        )
        self.panel_cfg.params_applied.connect(
            lambda cid, params: self.worker.send_command({"cmd": "SET_PARAMS", "controller": cid, **params})
        )
        self.panel_cfg.params_reset.connect(
            lambda cid: self.worker.send_command({"cmd": "RESET_PARAMS", "controller": cid})
        )
        self.panel_cfg.limits_applied.connect(self._on_apply_limits)
        self.panel_cfg.zero_requested.connect(
            lambda: self.worker.send_command({"cmd": "SET_ZERO", "angle": self._neutral_deg})
        )
        self.panel_cfg.motor_enable_toggled.connect(
            lambda en: self.worker.send_command({"cmd": "SET_MOTOR_ENABLE", "enabled": en})
        )

        # Worker -> GUI
        self.worker.telemetry_batch_received.connect(self._on_telemetry_batch)
        self.worker.startup_received.connect(self._on_esp32_startup)
        self.worker.status_received.connect(self._on_status_sync)
        self.worker.ack_received.connect(self._on_ack)
        self.worker.error_received.connect(self._on_error)
        self.worker.connection_changed.connect(self._on_connection_changed)

    def _on_apply_limits(self, mn: float, mx: float, sf: float, umax: float) -> None:
        self._u_max_deg = umax
        y_lim = max(14.0, umax + 6.0)
        self.plt_ctrl.setYRange(-y_lim, y_lim, padding=0.02)
        self.worker.send_command(
            {"cmd": "SET_LIMITS", "min_deg": mn, "max_deg": mx, "safe_deg": sf, "u_max_deg": umax}
        )

    def _clear_plot_buffers(self) -> None:
        self.t_buf.clear()
        self.ref_buf.clear()
        self.pos_buf.clear()
        self.err_buf.clear()
        self.u_buf.clear()
        self.m_tgt_buf.clear()
        self.m_act_buf.clear()
        self._t0_ms = None
        self._last_ts_ms = None

    def _toggle_connection(self, connect: bool, port: str, sim_mode: bool) -> None:
        if connect:
            self._clear_plot_buffers()
            self.worker.configure(port=port, baudrate=115200, sim_mode=sim_mode)
            self.worker.start()
        else:
            self.worker.stop_worker()

    def _on_connection_changed(self, connected: bool, msg: str) -> None:
        self.panel_op.set_connected(connected)
        self.panel_ind.set_comm_status(connected, msg)
        self.statusBar().showMessage(msg)

    def _on_esp32_startup(self, msg: dict) -> None:
        """Detecta reinicio del ESP32, limpia eje de tiempo y sincroniza estado NVS."""
        self._clear_plot_buffers()
        self._on_status_sync(msg)
        self.statusBar().showMessage("Reinicio del ESP32 detectado — estado sincronizado desde NVS.", 5000)

    def _on_status_sync(self, status: dict) -> None:
        """Alinea todos los controles de la GUI con el estado real del ESP32."""
        if "neutral_deg" in status:
            self._neutral_deg = float(status["neutral_deg"])
        if "u_max_deg" in status:
            self._u_max_deg = float(status["u_max_deg"])
            y_lim = max(14.0, self._u_max_deg + 6.0)
            self.plt_ctrl.setYRange(-y_lim, y_lim, padding=0.02)
        if "ctrl_id" in status:
            cid = int(status["ctrl_id"])
            self.panel_sel.sync_active(cid)
            self.panel_cfg.show_controller_page(cid)
        self.panel_cfg.sync_from_status(status)

    def _on_telemetry_batch(self, batch: List[Dict]) -> None:
        neutral = self._neutral_deg
        for pkt in batch:
            self.logger.append(pkt)
            ts_ms = int(pkt.get("ts_ms", 0))
            if self._t0_ms is None:
                self._t0_ms = ts_ms
            elif self._last_ts_ms is not None and ts_ms < self._last_ts_ms:
                # Proteccion adicional si el ESP32 se reinicio sin captar el paquete startup
                self._clear_plot_buffers()
                self._t0_ms = ts_ms
            self._last_ts_ms = ts_ms

            t_s = (ts_ms - self._t0_ms) * 1e-3
            self.t_buf.append(t_s)
            self.ref_buf.append(float(pkt.get("ref_mm", 0.0)))
            self.pos_buf.append(float(pkt.get("pos_mm", 0.0)))
            self.err_buf.append(float(pkt.get("err_mm", 0.0)))
            self.u_buf.append(float(pkt.get("u_deg", 0.0)))
            self.m_tgt_buf.append(neutral - float(pkt.get("m_tgt_deg", neutral)))
            self.m_act_buf.append(neutral - float(pkt.get("m_act_deg", neutral)))
            self._latest_pkt = pkt

        self._plot_dirty = True
        self._ind_dirty = True

    def _refresh_indicators(self) -> None:
        if not self._ind_dirty or self._latest_pkt is None:
            return
        self._ind_dirty = False
        self.panel_ind.update_telemetry(self._latest_pkt)

    def _refresh_plots(self) -> None:
        if not self._plot_dirty or not self.t_buf:
            return
        self._plot_dirty = False

        t = np.fromiter(self.t_buf, dtype=np.float64, count=len(self.t_buf))
        self.curve_ref.setData(t, np.fromiter(self.ref_buf, dtype=np.float64, count=len(self.ref_buf)))
        self.curve_pos.setData(t, np.fromiter(self.pos_buf, dtype=np.float64, count=len(self.pos_buf)))
        self.curve_err.setData(t, np.fromiter(self.err_buf, dtype=np.float64, count=len(self.err_buf)))
        self.curve_u.setData(t, np.fromiter(self.u_buf, dtype=np.float64, count=len(self.u_buf)))
        self.curve_m_tgt.setData(t, np.fromiter(self.m_tgt_buf, dtype=np.float64, count=len(self.m_tgt_buf)))
        self.curve_m_act.setData(t, np.fromiter(self.m_act_buf, dtype=np.float64, count=len(self.m_act_buf)))

        # Ventana deslizante limpia de 15 s para reflejar en vivo lo que ocurre en la planta
        t_end = float(t[-1])
        t_start = max(0.0, t_end - self.WINDOW_SECONDS)
        x_hi = max(self.WINDOW_SECONDS, t_end + 0.25)
        self.plt_pos.setXRange(t_start, x_hi, padding=0.0)
        self.plt_err.setXRange(t_start, x_hi, padding=0.0)
        self.plt_ctrl.setXRange(t_start, x_hi, padding=0.0)

    def _on_ack(self, ack: dict) -> None:
        cmd = str(ack.get("cmd", ""))
        ok = bool(ack.get("ok", False))
        msg = str(ack.get("msg", ""))
        if cmd == "SELECT_CONTROLLER" and ok:
            self.panel_sel.set_confirmed(self.panel_sel.selected_id(), f"Confirmado ({msg})")
        self.statusBar().showMessage(f"ACK [{cmd}]: {'OK' if ok else 'FALLO'} - {msg}", 4000)

    def _on_error(self, err_msg: str) -> None:
        self.statusBar().showMessage(f"ERROR: {err_msg}", 6000)

    def _on_reset_tests(self) -> None:
        self.logger.clear()
        self._clear_plot_buffers()
        self.worker.send_command({"cmd": "RESET_TESTS"})
        self.statusBar().showMessage("Pruebas y buffers reiniciados.", 3000)

    def _on_save_csv(self) -> None:
        if len(self.logger) == 0:
            QMessageBox.information(self, "Sin datos", "No hay muestras registradas para exportar.")
            return
        default_name = f"prueba_ball_beam_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        out_path, _ = QFileDialog.getSaveFileName(
            self, "Guardar registro experimental CSV", str(Path.cwd() / default_name), "CSV (*.csv)"
        )
        if out_path:
            saved = self.logger.export_csv(out_path)
            QMessageBox.information(
                self, "Datos exportados", f"Se guardaron {len(self.logger)} muestras en:\n{saved}"
            )

    def closeEvent(self, event) -> None:
        self.worker.stop_worker()
        super().closeEvent(event)
