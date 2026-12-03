"""
widgets_paneles.py
==================
Paneles modulares de la interfaz grafica de supervision y control (Seccion 7.1):
  A. Panel de seleccion de controladores (PID / LQI / SMC)
  B. Panel de configuracion (setpoint GUI vs Sensor 2, parametros, limites)
  D. Panel de indicadores en tiempo real
  E. Panel de operacion (iniciar, detener, parada de emergencia, conectar, exportar CSV)
"""

from __future__ import annotations

from typing import Dict

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QRadioButton,
    QSlider,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)


DEFAULT_PARAMS = {
    1: {"kp": 3.7223, "ki": 0.9235, "kd": 2.7487, "N": 8.0, "kt": 0.5797},
    2: {"kx": 4.2571, "kv": 2.6980, "ki": 1.2745, "l1": 0.5013, "l2": 4.0804, "kt": 2.5},
    3: {"lambda1": 2.60, "lambda2": 1.20, "ks": 0.16, "kp_s": 0.85, "phi": 0.12},
}


def _spin(val: float, mn: float, mx: float, step: float, dec: int = 4) -> QDoubleSpinBox:
    sb = QDoubleSpinBox()
    sb.setRange(mn, mx)
    sb.setSingleStep(step)
    sb.setDecimals(dec)
    sb.setValue(val)
    return sb


# =============================================================================
# A. Panel de seleccion de controlador
# =============================================================================
class ControllerSelectionPanel(QGroupBox):
    controller_selected = Signal(int)

    def __init__(self, parent=None):
        super().__init__("A. Seleccion de Controlador", parent)
        lay = QVBoxLayout(self)

        self.rb_pid = QRadioButton("1. PID Discreto 2-DOF (Anti-Windup)")
        self.rb_lqi = QRadioButton("2. LQI Discreto + Observador Luenberger")
        self.rb_smc = QRadioButton("3. SMC Integral Suavizado (Modos Deslizantes)")
        self.rb_pid.setChecked(True)

        self.btn_apply_ctrl = QPushButton("Cambiar Controlador (Sin Saltos)")
        self.lbl_active = QLabel("Activo: PID | Confirmacion: --")
        self.lbl_active.setWordWrap(True)
        self.lbl_active.setStyleSheet("font-weight: bold; color: #1565c0;")

        lay.addWidget(self.rb_pid)
        lay.addWidget(self.rb_lqi)
        lay.addWidget(self.rb_smc)
        lay.addWidget(self.btn_apply_ctrl)
        lay.addWidget(self.lbl_active)

        self.btn_apply_ctrl.clicked.connect(self._on_apply)

    def selected_id(self) -> int:
        if self.rb_lqi.isChecked():
            return 2
        if self.rb_smc.isChecked():
            return 3
        return 1

    def _on_apply(self) -> None:
        self.controller_selected.emit(self.selected_id())

    def set_confirmed(self, ctrl_id: int, confirmed_text: str) -> None:
        names = {1: "PID 2-DOF", 2: "LQI + Obs", 3: "SMC"}
        self.lbl_active.setText(f"Activo: {names.get(ctrl_id, '?')} | {confirmed_text}")

    def sync_active(self, ctrl_id: int) -> None:
        for rb in (self.rb_pid, self.rb_lqi, self.rb_smc):
            rb.blockSignals(True)
        self.rb_pid.setChecked(ctrl_id == 1)
        self.rb_lqi.setChecked(ctrl_id == 2)
        self.rb_smc.setChecked(ctrl_id == 3)
        for rb in (self.rb_pid, self.rb_lqi, self.rb_smc):
            rb.blockSignals(False)
        self.set_confirmed(ctrl_id, "Sincronizado con ESP32")


# =============================================================================
# B. Panel de configuracion (setpoint, parametros y limites)
# =============================================================================
class ConfigurationPanel(QGroupBox):
    setpoint_changed = Signal(float, str)
    params_applied = Signal(int, dict)
    params_reset = Signal(int)
    limits_applied = Signal(float, float, float, float)
    zero_requested = Signal()
    motor_enable_toggled = Signal(bool)

    def __init__(self, parent=None):
        super().__init__("B. Configuracion y Sintonizacion", parent)
        lay = QVBoxLayout(self)

        # Fuente de referencia: GUI vs Sensor 2 VL53L0X
        src_row = QHBoxLayout()
        src_row.addWidget(QLabel("Fuente Setpoint:"))
        self.cmb_sp_source = QComboBox()
        self.cmb_sp_source.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.cmb_sp_source.setMinimumContentsLength(18)
        self.cmb_sp_source.addItem("Interfaz GUI (Manual / Escalon)", "gui")
        self.cmb_sp_source.addItem("Sensor 2 VL53L0X (Setpoint Fisico)", "sensor2")
        src_row.addWidget(self.cmb_sp_source, 1)
        lay.addLayout(src_row)

        # Slider y SpinBox de referencia
        sp_row = QHBoxLayout()
        self.sp_ref = _spin(210.0, 60.0, 360.0, 5.0, 1)
        self.sp_ref.setSuffix(" mm")
        self.sld_ref = QSlider(Qt.Horizontal)
        self.sld_ref.setRange(60, 360)
        self.sld_ref.setValue(210)
        sp_row.addWidget(QLabel("Ref:"))
        sp_row.addWidget(self.sld_ref)
        sp_row.addWidget(self.sp_ref)
        lay.addLayout(sp_row)

        # Botones de escalon rapido para pruebas repetibles
        step_row = QHBoxLayout()
        for val in (120, 210, 280):
            b = QPushButton(f"{val} mm")
            b.clicked.connect(lambda _=False, v=val: self._set_quick_ref(v))
            step_row.addWidget(b)
        lay.addLayout(step_row)

        # Stack de parametros por controlador
        self.stack = QStackedWidget()
        self.pid_inputs: Dict[str, QDoubleSpinBox] = {}
        self.lqi_inputs: Dict[str, QDoubleSpinBox] = {}
        self.smc_inputs: Dict[str, QDoubleSpinBox] = {}

        self.stack.addWidget(self._build_pid_form())
        self.stack.addWidget(self._build_lqi_form())
        self.stack.addWidget(self._build_smc_form())
        lay.addWidget(self.stack)

        # Botones aplicar / restablecer
        btn_row = QHBoxLayout()
        self.btn_apply_params = QPushButton("Aplicar Parametros")
        self.btn_reset_params = QPushButton("Restablecer")
        btn_row.addWidget(self.btn_apply_params)
        btn_row.addWidget(self.btn_reset_params)
        lay.addLayout(btn_row)

        # Limites angulares del motor y saturacion dinamica u_max
        lim_row = QHBoxLayout()
        self.sp_min_deg = _spin(60.0, 30.0, 85.0, 1.0, 1)
        self.sp_max_deg = _spin(120.0, 88.0, 150.0, 1.0, 1)
        self.sp_umax_deg = _spin(18.0, 4.0, 35.0, 1.0, 1)
        lim_row.addWidget(QLabel("Min:"))
        lim_row.addWidget(self.sp_min_deg)
        lim_row.addWidget(QLabel("Max:"))
        lim_row.addWidget(self.sp_max_deg)
        lim_row.addWidget(QLabel("±u:"))
        lim_row.addWidget(self.sp_umax_deg)
        lay.addLayout(lim_row)

        lim_btn_row = QHBoxLayout()
        self.btn_apply_lim = QPushButton("Aplicar Limites [deg]")
        self.btn_set_zero = QPushButton("Fijar Horizontal (Cero)")
        self.btn_motor_free = QPushButton("Liberar Motor")
        self._motor_enabled = True
        lim_btn_row.addWidget(self.btn_apply_lim)
        lim_btn_row.addWidget(self.btn_set_zero)
        lim_btn_row.addWidget(self.btn_motor_free)
        lay.addLayout(lim_btn_row)

        # Conexiones
        self.sld_ref.valueChanged.connect(lambda v: self.sp_ref.setValue(float(v)))
        self.sp_ref.valueChanged.connect(lambda v: self.sld_ref.setValue(int(round(v))))
        self.sp_ref.editingFinished.connect(self._emit_setpoint)
        self.sld_ref.sliderReleased.connect(self._emit_setpoint)
        self.cmb_sp_source.currentIndexChanged.connect(self._emit_setpoint)
        self.btn_apply_params.clicked.connect(self._emit_params)
        self.btn_reset_params.clicked.connect(self._reset_current_params)
        self.btn_apply_lim.clicked.connect(
            lambda: self.limits_applied.emit(
                self.sp_min_deg.value(),
                self.sp_max_deg.value(),
                86.42,
                self.sp_umax_deg.value(),
            )
        )
        self.btn_set_zero.clicked.connect(self.zero_requested)
        self.btn_motor_free.clicked.connect(self._toggle_motor_enable)

    def _build_pid_form(self) -> QWidget:
        w = QWidget()
        f = QFormLayout(w)
        d = DEFAULT_PARAMS[1]
        self.pid_inputs = {
            "kp": _spin(d["kp"], 0.0, 30.0, 0.1),
            "ki": _spin(d["ki"], 0.0, 15.0, 0.05),
            "kd": _spin(d["kd"], 0.0, 20.0, 0.1),
            "N":  _spin(d["N"], 1.0, 40.0, 0.5, 2),
            "kt": _spin(d["kt"], 0.0, 10.0, 0.1),
        }
        for k, sb in self.pid_inputs.items():
            f.addRow(f"PID {k}:", sb)
        return w

    def _build_lqi_form(self) -> QWidget:
        w = QWidget()
        f = QFormLayout(w)
        d = DEFAULT_PARAMS[2]
        self.lqi_inputs = {
            "kx": _spin(d["kx"], 0.0, 30.0, 0.1),
            "kv": _spin(d["kv"], 0.0, 20.0, 0.1),
            "ki": _spin(d["ki"], 0.0, 15.0, 0.05),
            "l1": _spin(d["l1"], 0.05, 0.99, 0.05),
            "l2": _spin(d["l2"], 0.1, 20.0, 0.2),
            "kt": _spin(d["kt"], 0.0, 10.0, 0.1, 2),
        }
        for k, sb in self.lqi_inputs.items():
            f.addRow(f"LQI {k}:", sb)
        return w

    def _build_smc_form(self) -> QWidget:
        w = QWidget()
        f = QFormLayout(w)
        d = DEFAULT_PARAMS[3]
        self.smc_inputs = {
            "lambda1": _spin(d["lambda1"], 0.2, 12.0, 0.1, 3),
            "lambda2": _spin(d["lambda2"], 0.0, 8.0, 0.1, 3),
            "ks":      _spin(d["ks"], 0.0, 1.5, 0.02, 3),
            "kp_s":    _spin(d["kp_s"], 0.0, 5.0, 0.05, 3),
            "phi":     _spin(d["phi"], 0.02, 1.0, 0.01, 3),
        }
        for k, sb in self.smc_inputs.items():
            f.addRow(f"SMC {k}:", sb)
        return w

    def show_controller_page(self, ctrl_id: int) -> None:
        self.stack.setCurrentIndex(max(0, min(2, ctrl_id - 1)))

    def _set_quick_ref(self, val_mm: int) -> None:
        self.sp_ref.setValue(float(val_mm))
        self.cmb_sp_source.setCurrentIndex(0)
        self._emit_setpoint()

    def _emit_setpoint(self) -> None:
        src = str(self.cmb_sp_source.currentData())
        self.setpoint_changed.emit(self.sp_ref.value(), src)

    def _emit_params(self) -> None:
        cid = self.stack.currentIndex() + 1
        src_map = {1: self.pid_inputs, 2: self.lqi_inputs, 3: self.smc_inputs}[cid]
        params = {k: sb.value() for k, sb in src_map.items()}
        self.params_applied.emit(cid, params)

    def _reset_current_params(self) -> None:
        cid = self.stack.currentIndex() + 1
        src_map = {1: self.pid_inputs, 2: self.lqi_inputs, 3: self.smc_inputs}[cid]
        for k, v in DEFAULT_PARAMS[cid].items():
            src_map[k].setValue(v)
        self.params_reset.emit(cid)

    def _toggle_motor_enable(self) -> None:
        self._motor_enabled = not self._motor_enabled
        self.btn_motor_free.setText("Liberar Motor" if self._motor_enabled else "Energizar Motor")
        self.motor_enable_toggled.emit(self._motor_enabled)

    def sync_from_status(self, status: Dict) -> None:
        """Sincroniza controles con el estado persistido en el ESP32 sin disparar comandos."""
        if "sp_src" in status:
            src = str(status["sp_src"])
            idx = self.cmb_sp_source.findData(src)
            if idx >= 0:
                self.cmb_sp_source.blockSignals(True)
                self.cmb_sp_source.setCurrentIndex(idx)
                self.cmb_sp_source.blockSignals(False)

        if "ref_mm" in status:
            ref_val = float(status["ref_mm"])
            self.sp_ref.blockSignals(True)
            self.sld_ref.blockSignals(True)
            self.sp_ref.setValue(ref_val)
            self.sld_ref.setValue(int(round(ref_val)))
            self.sp_ref.blockSignals(False)
            self.sld_ref.blockSignals(False)

        if "min_deg" in status:
            self.sp_min_deg.setValue(float(status["min_deg"]))
        if "max_deg" in status:
            self.sp_max_deg.setValue(float(status["max_deg"]))
        if "u_max_deg" in status:
            self.sp_umax_deg.setValue(float(status["u_max_deg"]))

        for key, inputs in (("pid", self.pid_inputs), ("lqi", self.lqi_inputs), ("smc", self.smc_inputs)):
            if isinstance(status.get(key), dict):
                for p_name, sb in inputs.items():
                    if p_name in status[key]:
                        sb.setValue(float(status[key][p_name]))


# =============================================================================
# D. Panel de indicadores en tiempo real
# =============================================================================
class IndicatorsPanel(QGroupBox):
    def __init__(self, parent=None):
        super().__init__("D. Indicadores en Tiempo Real", parent)
        grid = QGridLayout(self)
        self._last_state_style: str = ""
        self._last_comm_ok: bool | None = None

        self.fields = {}
        specs = [
            ("ctrl", "Controlador activo"),
            ("state", "Estado planta"),
            ("pos", "Posicion bola (S1)"),
            ("ref", "Referencia (Setpoint)"),
            ("err", "Error instantaneo"),
            ("u_deg", "Control u_eff"),
            ("step_hz", "Frecuencia STEP"),
            ("dir", "Sentido giro"),
            ("dt", "Muestreo / Exec"),
            ("sensors", "Sensores S1 / S2"),
            ("comm", "Comunicacion"),
        ]
        for idx, (key, title) in enumerate(specs):
            lbl_t = QLabel(f"{title}:")
            lbl_v = QLabel("--")
            lbl_v.setWordWrap(True)
            lbl_v.setStyleSheet("font-weight: bold;")
            grid.addWidget(lbl_t, idx, 0)
            grid.addWidget(lbl_v, idx, 1)
            self.fields[key] = lbl_v
        grid.setColumnStretch(0, 0)
        grid.setColumnStretch(1, 1)

    def update_telemetry(self, pkt: Dict) -> None:
        cnames = {1: "PID 2-DOF", 2: "LQI + Obs", 3: "SMC"}
        cid = int(pkt.get("ctrl_id", 1))
        st = str(pkt.get("state", "idle"))
        d = int(pkt.get("dir", 0))
        d_str = "CW (+)" if d > 0 else ("CCW (-)" if d < 0 else "Detenido (0)")
        s1_ok = "OK" if pkt.get("s1_ok") else "FALLO"
        s2_ok = "OK" if pkt.get("s2_ok") else "OFF"
        sp_src = "S2" if pkt.get("sp_src") == "sensor2" else "GUI"

        self.fields["ctrl"].setText(cnames.get(cid, str(cid)))
        self.fields["state"].setText(st.upper())
        # Evitar llamar setStyleSheet() 25 veces/s (causaba lentitud progresiva en Qt)
        if st != self._last_state_style:
            self._last_state_style = st
            color = "#2e7d32" if st == "running" else ("#c62828" if "stop" in st or "fault" in st else "#37474f")
            self.fields["state"].setStyleSheet(f"font-weight: bold; color: {color};")

        self.fields["pos"].setText(f"{pkt.get('pos_mm', 0.0):.1f} mm")
        self.fields["ref"].setText(f"{pkt.get('ref_mm', 0.0):.1f} mm ({sp_src})")
        self.fields["err"].setText(f"{pkt.get('err_mm', 0.0):+.1f} mm")
        self.fields["u_deg"].setText(f"{pkt.get('u_deg', 0.0):+.2f} deg ({pkt.get('u_rad', 0.0):+.3f} rad)")
        self.fields["step_hz"].setText(f"{pkt.get('step_hz', 0.0):.1f} Hz")
        self.fields["dir"].setText(d_str)
        self.fields["dt"].setText(f"{pkt.get('dt_ms', 40.0):.1f} ms | {pkt.get('exec_us', 0)} us")
        self.fields["sensors"].setText(f"S1: {s1_ok} ({pkt.get('s1_mm', 0.0):.0f}) | S2: {s2_ok} ({pkt.get('s2_mm', 0.0):.0f})")

    def set_comm_status(self, connected: bool, text: str) -> None:
        self.fields["comm"].setText(text)
        if connected != self._last_comm_ok:
            self._last_comm_ok = connected
            self.fields["comm"].setStyleSheet(
                f"font-weight: bold; color: {'#2e7d32' if connected else '#c62828'};"
            )


# =============================================================================
# E. Panel de operacion y parada de emergencia
# =============================================================================
class OperationPanel(QGroupBox):
    connect_toggled = Signal(bool, str, bool)
    start_clicked = Signal()
    stop_clicked = Signal()
    estop_clicked = Signal()
    clear_estop_clicked = Signal()
    reset_clicked = Signal()
    save_csv_clicked = Signal()
    refresh_ports_clicked = Signal()

    def __init__(self, parent=None):
        super().__init__("E. Operacion y Seguridad", parent)
        lay = QVBoxLayout(self)

        # Conexion serial + modo simulacion
        conn_row = QHBoxLayout()
        self.cmb_port = QComboBox()
        self.btn_refresh = QPushButton("↻")
        self.btn_refresh.setMaximumWidth(32)
        self.chk_sim = QCheckBox("Modo Sim")
        self.btn_connect = QPushButton("Conectar")
        conn_row.addWidget(self.cmb_port, 1)
        conn_row.addWidget(self.btn_refresh)
        conn_row.addWidget(self.chk_sim)
        conn_row.addWidget(self.btn_connect)
        lay.addLayout(conn_row)

        # Iniciar / Detener
        run_row = QHBoxLayout()
        self.btn_start = QPushButton("▶ Iniciar Control")
        self.btn_start.setStyleSheet("background-color: #2e7d32; color: white; font-weight: bold; padding: 6px;")
        self.btn_stop = QPushButton("■ Detener Control")
        self.btn_stop.setStyleSheet("background-color: #455a64; color: white; font-weight: bold; padding: 6px;")
        run_row.addWidget(self.btn_start)
        run_row.addWidget(self.btn_stop)
        lay.addLayout(run_row)

        # Parada de emergencia prioritaria
        self.btn_estop = QPushButton("⛔ PARADA DE EMERGENCIA")
        self.btn_estop.setStyleSheet(
            "background-color: #c62828; color: white; font-weight: bold; font-size: 13px; padding: 10px;"
        )
        lay.addWidget(self.btn_estop)

        # Utilidades: Rearmar E-STOP, Reiniciar pruebas, Guardar CSV
        util_row = QHBoxLayout()
        self.btn_clear_estop = QPushButton("Rearmar E-STOP")
        self.btn_reset = QPushButton("Reiniciar Pruebas")
        self.btn_save = QPushButton("Guardar CSV")
        util_row.addWidget(self.btn_clear_estop)
        util_row.addWidget(self.btn_reset)
        util_row.addWidget(self.btn_save)
        lay.addLayout(util_row)

        self._connected = False
        self.btn_connect.clicked.connect(self._on_connect_click)
        self.btn_refresh.clicked.connect(self.refresh_ports_clicked)
        self.btn_start.clicked.connect(self.start_clicked)
        self.btn_stop.clicked.connect(self.stop_clicked)
        self.btn_estop.clicked.connect(self.estop_clicked)
        self.btn_clear_estop.clicked.connect(self.clear_estop_clicked)
        self.btn_reset.clicked.connect(self.reset_clicked)
        self.btn_save.clicked.connect(self.save_csv_clicked)

    def set_ports(self, ports: list[str]) -> None:
        current = self.cmb_port.currentText()
        self.cmb_port.clear()
        self.cmb_port.addItems(ports if ports else ["COM3"])
        idx = self.cmb_port.findText(current)
        if idx >= 0:
            self.cmb_port.setCurrentIndex(idx)

    def set_connected(self, connected: bool) -> None:
        self._connected = connected
        self.btn_connect.setText("Desconectar" if connected else "Conectar")
        self.cmb_port.setEnabled(not connected)
        self.chk_sim.setEnabled(not connected)

    def _on_connect_click(self) -> None:
        self.connect_toggled.emit(not self._connected, self.cmb_port.currentText(), self.chk_sim.isChecked())
