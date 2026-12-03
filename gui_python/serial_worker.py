"""
serial_worker.py
================
Comunicacion serial asincrona bidireccional (JSON por linea a 115200 bps)
con drenado de backlog en tiempo real para evitar latencia acumulada en la GUI,
deteccion automatica de reinicios del ESP32 (`startup` -> `GET_STATUS`) y modo
simulacion local integrado basado en el modelo experimental de BOLA_VIGA.
"""

from __future__ import annotations

import json
import math
import queue
import sys
import time
from pathlib import Path
from typing import Dict, List

from PySide6.QtCore import QThread, Signal

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

SIM_DIR = Path(__file__).resolve().parent.parent / "simulacion"
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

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


def list_serial_ports() -> List[str]:
    if serial is None:
        return []
    return [p.device for p in serial.tools.list_ports.comports()]


class SerialWorker(QThread):
    """Hilo de comunicacion asincrona con el ESP32 (o simulador local)."""

    telemetry_batch_received = Signal(list)
    startup_received = Signal(dict)
    ack_received = Signal(dict)
    status_received = Signal(dict)
    error_received = Signal(str)
    connection_changed = Signal(bool, str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._port: str = "COM3"
        self._baudrate: int = 115200
        self._sim_mode: bool = False
        self._running: bool = False
        self._tx_queue: queue.Queue[dict] = queue.Queue()
        self._ser = None

    def configure(self, port: str, baudrate: int = 115200, sim_mode: bool = False) -> None:
        self._port = port
        self._baudrate = baudrate
        self._sim_mode = sim_mode

    def send_command(self, payload: Dict, priority: bool = False) -> None:
        if priority:
            while not self._tx_queue.empty():
                try:
                    self._tx_queue.get_nowait()
                except queue.Empty:
                    break
        self._tx_queue.put(payload)

    def stop_worker(self) -> None:
        self._running = False
        self.wait(1500)

    def run(self) -> None:
        self._running = True
        if self._sim_mode:
            self._run_local_simulation()
        else:
            self._run_serial_hardware()

    # -------------------------------------------------------------------------
    # Modo Hardware Real (ESP32 via PySerial con drenado de buffer RX)
    # -------------------------------------------------------------------------
    def _run_serial_hardware(self) -> None:
        if serial is None:
            self.error_received.emit("pyserial no esta instalado (pip install pyserial).")
            self.connection_changed.emit(False, "Sin pyserial")
            return

        try:
            self._ser = serial.Serial(self._port, self._baudrate, timeout=0.015)
            time.sleep(0.20)
            self._ser.reset_input_buffer()
            self.connection_changed.emit(True, f"Conectado a {self._port} @ {self._baudrate}")
            self.send_command({"cmd": "GET_STATUS"})
        except Exception as exc:
            self.error_received.emit(f"No se pudo abrir {self._port}: {exc}")
            self.connection_changed.emit(False, "Error de conexion")
            return

        rx_buf = bytearray()
        telemetry_batch: List[Dict] = []
        last_ping = time.monotonic()
        last_flush = last_ping

        try:
            while self._running:
                # 1. Enviar comandos pendientes de inmediato
                while not self._tx_queue.empty():
                    cmd_obj = self._tx_queue.get_nowait()
                    line = (json.dumps(cmd_obj, separators=(",", ":")) + "\n").encode("utf-8")
                    self._ser.write(line)

                # 2. Keepalive periodico cada 1.5 s
                now = time.monotonic()
                if now - last_ping >= 1.5:
                    self._ser.write(b'{"cmd":"PING"}\n')
                    last_ping = now

                # 3. Leer en bloque todos los bytes disponibles (evita atrasos en buffer OS)
                waiting = self._ser.in_waiting
                chunk = self._ser.read(waiting if waiting > 0 else 1)
                if chunk:
                    rx_buf.extend(chunk)
                    # Evitar crecimiento descontrolado si llegan datos corruptos al reiniciar
                    if len(rx_buf) > 16384:
                        rx_buf = rx_buf[-4096:]

                    while b"\n" in rx_buf:
                        nl_idx = rx_buf.index(b"\n")
                        raw_line = bytes(rx_buf[:nl_idx])
                        del rx_buf[: nl_idx + 1]

                        text = raw_line.decode("utf-8", errors="ignore").strip()
                        if not text or not text.startswith("{"):
                            continue
                        try:
                            msg = json.loads(text)
                        except json.JSONDecodeError:
                            continue

                        mtype = msg.get("type", "")
                        if mtype == "telemetry":
                            telemetry_batch.append(msg)
                        elif mtype == "startup":
                            # El ESP32 se reinicio: sincronizar estado completo de inmediato
                            self.startup_received.emit(msg)
                            self.send_command({"cmd": "GET_STATUS"})
                        elif mtype == "ack":
                            self.ack_received.emit(msg)
                        elif mtype == "status":
                            self.status_received.emit(msg)
                        elif mtype == "error":
                            self.error_received.emit(str(msg.get("error", "Error ESP32")))

                # 4. Emitir telemetria en lotes cada ~40 ms (max ~25 emisiones/s -> UI ultra fluida)
                now = time.monotonic()
                if telemetry_batch and (now - last_flush >= 0.038 or len(telemetry_batch) >= 8):
                    # Si hubo un gran atraso momentaneo, conservar solo las ultimas 30 muestras
                    if len(telemetry_batch) > 30:
                        telemetry_batch = telemetry_batch[-30:]
                    self.telemetry_batch_received.emit(telemetry_batch)
                    telemetry_batch = []
                    last_flush = now
        except Exception as exc:
            self.error_received.emit(f"Desconexion serial inesperada: {exc}")
        finally:
            try:
                if self._ser and self._ser.is_open:
                    self._ser.close()
            except Exception:
                pass
            self._ser = None
            self.connection_changed.emit(False, "Desconectado")

    # -------------------------------------------------------------------------
    # Modo Simulacion Local Integrado (modelo experimental real + 3 controladores)
    # -------------------------------------------------------------------------
    def _run_local_simulation(self) -> None:
        import numpy as np

        p = ExperimentalPlantParams(alpha_min_deg=60.0, alpha_max_deg=120.0, u_max_deg=18.0)
        act_p = StepperActuatorParams(min_deg=60.0, max_deg=120.0)
        plant = NonlinearBallBeamPlant(p)
        actuator = StepperActuatorSim(act_p)

        pid_g = design_pid_gains(p)
        lqi_g = design_lqi_and_observer(p)
        smc_g = design_smc_params(p)

        ctrls = {
            1: DiscretePIDController(pid_g["kp"], pid_g["ki"], pid_g["kd"], pid_g["N"], pid_g["kt"], p.ts, p.u_max_rad),
            2: DiscreteLQIController(lqi_g["k_x"], lqi_g["k_v"], lqi_g["k_i"], lqi_g["Ad"], lqi_g["Bd"], lqi_g["L1"], lqi_g["L2"], p.ts, p.u_max_rad),
            3: DiscreteSMCController(smc_g["lambda1"], smc_g["lambda2"], smc_g["ks"], smc_g["kp_s"], smc_g["phi"], p, lqi_g["Ad"], lqi_g["Bd"], lqi_g["L1"], lqi_g["L2"]),
        }

        ctrl_id = 1
        state = "idle"
        sp_src = "gui"
        ref_gui_mm = 210.0
        motor_en = True
        u_max_deg = 18.0
        rng = np.random.default_rng(7)
        plant.reset(0.14, 0.0)
        actuator.reset(p.servo_neutral_deg)

        u_cmd_rad = 0.0
        u_actual_prev = 0.0
        alpha_dot = 0.0
        step_hz = 0.0
        t0 = time.monotonic()
        next_tick = t0
        ema_pos = 140.0

        self.connection_changed.emit(True, "Simulador local activo (Modelo BOLA_VIGA, 25 Hz)")

        while self._running:
            while not self._tx_queue.empty():
                cmd_obj = self._tx_queue.get_nowait()
                cmd = cmd_obj.get("cmd", "")
                if cmd == "EMERGENCY_STOP":
                    state = "emergency_stop"
                    u_cmd_rad = 0.0
                    actuator.set_target_deg(actuator.current_deg)
                    self.ack_received.emit({"cmd": cmd, "ok": True, "msg": "emergency stop active (sim)"})
                elif cmd == "CLEAR_ESTOP":
                    state = "idle"
                    actuator.set_target_deg(p.servo_neutral_deg)
                    self.ack_received.emit({"cmd": cmd, "ok": True, "msg": "estop cleared (sim)"})
                elif cmd == "START_CONTROL":
                    if state != "emergency_stop":
                        state = "running"
                        motor_en = True
                        ctrls[ctrl_id].reset(plant.state[0], p.motor_deg_to_u_eff(actuator.current_deg), ref_gui_mm * 1e-3)
                        self.ack_received.emit({"cmd": cmd, "ok": True, "msg": "control started (sim)"})
                    else:
                        self.ack_received.emit({"cmd": cmd, "ok": False, "msg": "estop active"})
                elif cmd == "STOP_CONTROL":
                    if state != "emergency_stop":
                        state = "idle"
                    u_cmd_rad = 0.0
                    actuator.set_target_deg(p.servo_neutral_deg)
                    self.ack_received.emit({"cmd": cmd, "ok": True, "msg": "control stopped (sim)"})
                elif cmd == "RESET_TESTS":
                    state = "idle"
                    plant.reset(0.14, 0.0)
                    actuator.reset(p.servo_neutral_deg)
                    ema_pos = 140.0
                    for c in ctrls.values():
                        c.reset(0.14, 0.0, ref_gui_mm * 1e-3)
                    self.ack_received.emit({"cmd": cmd, "ok": True, "msg": "tests reset (sim)"})
                elif cmd == "SELECT_CONTROLLER":
                    nid = int(cmd_obj.get("id", 1))
                    if nid in ctrls:
                        ctrl_id = nid
                        ctrls[ctrl_id].reset(plant.state[0], p.motor_deg_to_u_eff(actuator.current_deg), ref_gui_mm * 1e-3)
                        cname = {1: "PID", 2: "LQI", 3: "SMC"}[nid]
                        self.ack_received.emit({"cmd": cmd, "ok": True, "msg": cname})
                elif cmd == "SET_SETPOINT":
                    if "ref_mm" in cmd_obj:
                        ref_gui_mm = float(np.clip(cmd_obj["ref_mm"], 60.0, 360.0))
                    if "source" in cmd_obj:
                        sp_src = str(cmd_obj["source"])
                    self.ack_received.emit({"cmd": cmd, "ok": True, "msg": "setpoint updated (sim)"})
                elif cmd == "SET_PARAMS":
                    cid = int(cmd_obj.get("controller", ctrl_id))
                    if cid == 1:
                        c = ctrls[1]
                        c.kp = float(cmd_obj.get("kp", c.kp))
                        c.ki = float(cmd_obj.get("ki", c.ki))
                        c.kd = float(cmd_obj.get("kd", c.kd))
                        c.N = float(cmd_obj.get("N", c.N))
                        c.kt = float(cmd_obj.get("kt", c.kt))
                    elif cid == 2:
                        c = ctrls[2]
                        c.k_x = float(cmd_obj.get("kx", c.k_x))
                        c.k_v = float(cmd_obj.get("kv", c.k_v))
                        c.k_i = float(cmd_obj.get("ki", c.k_i))
                        c.kt = float(cmd_obj.get("kt", c.kt))
                        c.observer.L1 = float(cmd_obj.get("l1", c.observer.L1))
                        c.observer.L2 = float(cmd_obj.get("l2", c.observer.L2))
                    elif cid == 3:
                        c = ctrls[3]
                        c.lambda1 = float(cmd_obj.get("lambda1", c.lambda1))
                        c.lambda2 = float(cmd_obj.get("lambda2", c.lambda2))
                        c.ks = float(cmd_obj.get("ks", c.ks))
                        c.kp_s = float(cmd_obj.get("kp_s", c.kp_s))
                        c.phi = float(cmd_obj.get("phi", c.phi))
                    self.ack_received.emit({"cmd": cmd, "ok": True, "msg": "params updated (sim)"})
                elif cmd == "RESET_PARAMS":
                    cid = int(cmd_obj.get("controller", ctrl_id))
                    u_lim = math.radians(u_max_deg)
                    if cid == 1:
                        ctrls[1] = DiscretePIDController(pid_g["kp"], pid_g["ki"], pid_g["kd"], pid_g["N"], pid_g["kt"], p.ts, u_lim)
                    elif cid == 2:
                        ctrls[2] = DiscreteLQIController(lqi_g["k_x"], lqi_g["k_v"], lqi_g["k_i"], lqi_g["Ad"], lqi_g["Bd"], lqi_g["L1"], lqi_g["L2"], p.ts, u_lim)
                    elif cid == 3:
                        ctrls[3] = DiscreteSMCController(smc_g["lambda1"], smc_g["lambda2"], smc_g["ks"], smc_g["kp_s"], smc_g["phi"], p, lqi_g["Ad"], lqi_g["Bd"], lqi_g["L1"], lqi_g["L2"])
                        ctrls[3].u_max = u_lim
                    self.ack_received.emit({"cmd": cmd, "ok": True, "msg": "default params restored (sim)"})
                elif cmd == "SET_LIMITS":
                    act_p.min_deg = float(cmd_obj.get("min_deg", act_p.min_deg))
                    act_p.max_deg = float(cmd_obj.get("max_deg", act_p.max_deg))
                    if "u_max_deg" in cmd_obj:
                        u_max_deg = float(np.clip(cmd_obj["u_max_deg"], 4.0, 35.0))
                        u_lim = math.radians(u_max_deg)
                        for c in ctrls.values():
                            c.u_max = u_lim
                    self.ack_received.emit({"cmd": cmd, "ok": True, "msg": "limits updated (sim)"})
                elif cmd == "SET_ZERO":
                    actuator.reset(p.servo_neutral_deg)
                    self.ack_received.emit({"cmd": cmd, "ok": True, "msg": "horizontal zero set (sim)"})
                elif cmd == "SET_MOTOR_ENABLE":
                    motor_en = bool(cmd_obj.get("enabled", True))
                    if not motor_en:
                        state = "idle"
                    self.ack_received.emit({"cmd": cmd, "ok": True, "msg": "motor state updated (sim)"})

            t_exec0 = time.perf_counter()
            now_s = time.monotonic() - t0

            s2_mm = 210.0 + 70.0 * math.sin(0.25 * now_s)
            active_ref_mm = s2_mm if sp_src == "sensor2" else ref_gui_mm

            s1_raw_mm = float(np.clip(plant.state[0] * 1000.0 + rng.normal(0.0, 1.8), 26.0, 398.0))
            ema_pos = 0.65 * s1_raw_mm + 0.35 * ema_pos

            if state == "running" and motor_en:
                u_cmd_rad = ctrls[ctrl_id].compute(
                    r=active_ref_mm * 1e-3,
                    x_meas=ema_pos * 1e-3,
                    u_actual_prev=u_actual_prev,
                    alpha_dot_rad_s=alpha_dot,
                )
                target_deg = float(np.clip(p.servo_neutral_deg - math.degrees(u_cmd_rad), act_p.min_deg, act_p.max_deg))
                actuator.set_target_deg(target_deg)
            else:
                u_cmd_rad = 0.0
                target_deg = p.servo_neutral_deg

            exec_us = int((time.perf_counter() - t_exec0) * 1e6)

            for _ in range(4):
                ang_deg, alpha_dot, step_hz = actuator.advance(p.ts / 4.0)
                plant.step_rk4(ang_deg, alpha_dot, p.ts / 4.0)
            u_actual_prev = p.motor_deg_to_u_eff(actuator.current_deg)

            direction = 1 if actuator.vel_steps_s > 1.0 else (-1 if actuator.vel_steps_s < -1.0 else 0)
            pkt = {
                "type": "telemetry",
                "ts_ms": int(now_s * 1000.0),
                "ctrl_id": ctrl_id,
                "state": state,
                "sp_src": sp_src,
                "s1_mm": round(s1_raw_mm, 1),
                "s2_mm": round(s2_mm, 1),
                "pos_mm": round(ema_pos, 1),
                "ref_mm": round(active_ref_mm, 1),
                "err_mm": round(active_ref_mm - ema_pos, 1),
                "u_rad": round(u_cmd_rad, 4),
                "u_deg": round(math.degrees(u_cmd_rad), 2),
                "m_tgt_deg": round(target_deg, 2),
                "m_act_deg": round(actuator.current_deg, 2),
                "step_hz": round(step_hz, 1),
                "dir": direction,
                "s1_ok": True,
                "s2_ok": True,
                "m_en": motor_en,
                "exec_us": max(exec_us, 45),
                "dt_ms": 40.0,
            }
            self.telemetry_batch_received.emit([pkt])

            next_tick += p.ts
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_tick = time.monotonic()

        self.connection_changed.emit(False, "Simulador detenido")
