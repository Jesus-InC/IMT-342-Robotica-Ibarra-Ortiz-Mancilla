#!/usr/bin/env python3
"""Panel de laboratorio IRB120/IRC5: lectura RWS y consignas ROS 2 Jazzy.

No inicia RAPID, no habilita motores y no envía objetivos al abrirse.
Destinos ABSOLUTOS dentro del rango estándar del manual IRB120 y del URDF.
Permite varios ejes simultáneos; los no seleccionados conservan su posición.
Velocidad pico nominal seleccionable entre 0.1 y 5°/s por eje.
Conserva las tolerancias de seguimiento: no oculta ni reintenta un aborto.
No comprueba colisiones ni sustituye las protecciones del controlador.
"""
import argparse
import math
import queue
import threading
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

NAMES = [f"joint_{i}" for i in range(1, 7)]
ACTION = "/egm_real/irb120_arm_controller/follow_joint_trajectory"
TOPIC = "/egm_real/joint_state_broadcaster/joint_states"
MAX_AGE = 1.0
AGREEMENT_DEG = 0.10
MANUAL_LIMITS_DEG = ((-165.0, 165.0), (-110.0, 110.0), (-110.0, 70.0),
                     (-160.0, 160.0), (-120.0, 120.0), (-400.0, 400.0))
# ABB 3HAC035960-001, 1.8.1: rango estándar, sin habilitar extensiones de giro.
MIN_SPEED_DEG_S = 0.1
MAX_SPEED_DEG_S = 5.0
DEFAULT_SPEED_DEG_S = 0.5
NOMINAL_ACCEL_DEG_S2 = 0.5
ROUNDING_EPS_DEG = 0.001


def span_value(root, name):
    for element in root.iter():
        if name in element.get("class", "").split():
            return (element.text or "").strip()
    raise ValueError(f"La respuesta del IRC5 no contiene {name}")


def read_limits(path):
    root = ET.parse(path).getroot()
    result = []
    for name in NAMES:
        element = root.find(f"joint[@name='{name}']/limit")
        if element is None:
            raise ValueError(f"Faltan límites para {name}")
        low, high = float(element.get("lower")), float(element.get("upper"))
        if not (math.isfinite(low) and math.isfinite(high) and low < high):
            raise ValueError(f"Límites inválidos: {name}")
        result.append((low, high))
    return result


def effective_limits(limits):
    """Intersección estricta del URDF y el rango estándar del manual."""
    if len(limits) != 6:
        raise ValueError("Se requieren los límites de seis ejes")
    result = []
    for (low, high), (manual_low, manual_high) in zip(limits, MANUAL_LIMITS_DEG):
        if not all(math.isfinite(x) for x in (low, high)):
            raise ValueError("Límites no finitos")
        low = max(low, math.radians(manual_low))
        high = min(high, math.radians(manual_high))
        if low >= high:
            raise ValueError("Un eje no tiene intervalo común entre manual y URDF")
        result.append((low, high))
    return result


def ui_limits(limits):
    """Presenta extremos del manual pese al redondeo radianes del URDF.

    Una diferencia <=0.001° al convertir radianes se presenta como el extremo
    exacto del manual. make_target limita el comando al intervalo estricto:
    no se amplían los límites físicos/URDF ni se cambia el controlador.
    """
    result = []
    for (raw_low, raw_high), (manual_low, manual_high) in zip(effective_limits(limits), MANUAL_LIMITS_DEG):
        low_deg, high_deg = math.degrees(raw_low), math.degrees(raw_high)
        low = manual_low if abs(low_deg - manual_low) <= ROUNDING_EPS_DEG else math.ceil(low_deg * 100) / 100
        high = manual_high if abs(high_deg - manual_high) <= ROUNDING_EPS_DEG else math.floor(high_deg * 100) / 100
        if low >= high:
            raise ValueError("Un eje no tiene intervalo disponible")
        result.append((low, high))
    return result


def make_target(current, destinations_deg, selected, limits):
    if any(len(values) != 6 for values in (current, destinations_deg, selected, limits)):
        raise ValueError("Se requieren exactamente seis ejes")
    if not all(math.isfinite(x) for x in [*current, *destinations_deg]):
        raise ValueError("Hay valores no finitos")
    if not any(selected):
        raise ValueError("Selecciona al menos un eje con su casilla")
    target = list(current)
    strict = effective_limits(limits)
    allowed = ui_limits(limits)
    for i, use_axis in enumerate(selected):
        if use_axis:
            if not allowed[i][0] <= destinations_deg[i] <= allowed[i][1]:
                raise ValueError(f"Destino del eje {i + 1} fuera del intervalo "
                                 f"{allowed[i][0]:.2f}° a {allowed[i][1]:.2f}°")
            requested = math.radians(destinations_deg[i])
            clipped = min(strict[i][1], max(strict[i][0], requested))
            if abs(math.degrees(clipped - requested)) > ROUNDING_EPS_DEG + 1e-10:
                raise ValueError(f"Eje {i + 1}: destino fuera del límite exacto")
            target[i] = clipped
    for i, (q, dest, bound) in enumerate(zip(current, target, strict)):
        if not (bound[0] <= q <= bound[1] and bound[0] <= dest <= bound[1]):
            raise ValueError(f"Eje {i + 1}: posición fuera del límite URDF")
    if max(abs(a - b) for a, b in zip(current, target)) < math.radians(0.005):
        raise ValueError("El destino ya coincide con la posición medida")
    return target


def trajectory_seconds(current, target, peak_deg_s=DEFAULT_SPEED_DEG_S):
    """q(s)=q0+delta*(3s²-2s³): pico=1.5*abs(delta)/T.

    También respeta la aceleración nominal: pico=6*abs(delta)/T².
    Un segundo inicial de posición constante y mínimo cinco de movimiento.
    La cota es de la trayectoria ordenada, no una función de seguridad.
    """
    if len(current) != 6 or len(target) != 6:
        raise ValueError("Se requieren seis posiciones")
    if not all(math.isfinite(x) for x in [*current, *target]):
        raise ValueError("Posiciones no finitas")
    if not math.isfinite(peak_deg_s) or not MIN_SPEED_DEG_S <= peak_deg_s <= MAX_SPEED_DEG_S:
        raise ValueError(f"Velocidad válida: {MIN_SPEED_DEG_S} a {MAX_SPEED_DEG_S} °/s")
    delta_deg = max(abs(math.degrees(b - a)) for a, b in zip(current, target))
    return 1 + math.ceil(max(5.0, 1.5 * delta_deg / peak_deg_s,
                            math.sqrt(6.0 * delta_deg / NOMINAL_ACCEL_DEG_S2)))


def feedback_errors(names, positions):
    """Devuelve errores de seguimiento por eje, sin inferir causas mecánicas."""
    if len(names) != len(positions):
        raise ValueError("Feedback de trayectoria incompleto")
    return {name: abs(math.degrees(value)) for name, value in zip(names, positions)
            if name in NAMES and math.isfinite(value)}


@dataclass
class Sample:
    q: list
    ctrl: str
    rapid: str
    begin: float
    received: float


class RwsReader(threading.Thread):
    def __init__(self, base, user, password):
        super().__init__(daemon=True)
        self.base, self.user, self.password = base.rstrip("/"), user, password
        self.stop_event = threading.Event()
        self.wake = threading.Event()
        self.events = queue.Queue(maxsize=1)

    def emit(self, item):
        try:
            self.events.get_nowait()
        except queue.Empty:
            pass
        self.events.put_nowait(item)

    def run(self):
        import requests
        from requests.auth import HTTPDigestAuth
        with requests.Session() as session:
            session.trust_env = False
            session.auth = HTTPDigestAuth(self.user, self.password)
            self.password = None

            def fetch(path):
                response = session.get(self.base + path, timeout=(1.0, 1.0))
                response.raise_for_status()
                return ET.fromstring(response.content)

            while not self.stop_event.is_set():
                self.wake.clear()
                begin = time.monotonic()
                try:
                    ctrl = span_value(fetch("/rw/panel/ctrlstate"), "ctrlstate")
                    rapid = span_value(fetch("/rw/rapid/execution"), "ctrlexecstate")
                    root = fetch("/rw/motionsystem/mechunits/ROB_1/jointtarget?ignore=1")
                    q = [math.radians(float(span_value(root, f"rax_{i}")))
                         for i in range(1, 7)]
                    if not all(math.isfinite(x) for x in q):
                        raise ValueError("Ángulos no finitos en RWS")
                    sample = Sample(q, ctrl, rapid, begin, time.monotonic())
                    self.emit(("sample", sample))
                except Exception as exc:
                    self.emit(("error", f"{type(exc).__name__}: {exc}"))
                self.wake.wait(0.25)


def main():
    import getpass
    import tkinter as tk
    from tkinter import ttk, messagebox
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from control_msgs.action import FollowJointTrajectory
    from control_msgs.msg import JointTolerance
    from trajectory_msgs.msg import JointTrajectoryPoint
    from builtin_interfaces.msg import Duration

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ip", default="192.168.125.1")
    parser.add_argument("--user", default="Default User")
    parser.add_argument("--urdf", type=Path, default=Path.home() /
                        "robotica_egm_ws/config_irb120_real/irb120_real.urdf")
    parser.add_argument("--topic", default=TOPIC)
    args, ros_args = parser.parse_known_args()
    limits = read_limits(args.urdf.expanduser())
    allowed = ui_limits(limits)
    password = getpass.getpass("Contraseña del IRC5 (no se guarda): ")
    rclpy.init(args=ros_args)
    node = rclpy.create_node("interfaz_irb120")
    client = ActionClient(node, FollowJointTrajectory, ACTION)
    reader = RwsReader(f"http://{args.ip}", args.user, password)
    del password

    root = tk.Tk()
    root.title("ABB IRB 120 · Lectura y movimiento articular")
    root.geometry("1140x860")
    root.minsize(1090, 820)
    root.configure(bg="#edf2f6")
    style = ttk.Style(root)
    style.theme_use("clam")
    style.configure("TFrame", background="#edf2f6")
    style.configure("TLabel", background="#edf2f6", font=("DejaVu Sans", 11))
    style.configure("TButton", font=("DejaVu Sans", 11), padding=8)

    class Panel:
        def __init__(self):
            self.sample = None
            self.rws_error = "Esperando primera lectura del IRC5"
            self.ros_q = None
            self.ros_time = 0.0
            self.busy = False
            self.pending = None
            self.goal_handle = None
            self.send_future = None
            self.cancel_requested = False
            self.result_target = None
            self.result_after = 0.0
            self.action_started = 0.0
            self.closed = False
            self.feedback_time = 0.0
            self.initialized = False
            self.duration = 6
            self.approved_ref = None
            self.peak_errors = {}
            self.last_errors = {}
            self.speed = tk.DoubleVar(value=DEFAULT_SPEED_DEG_S)
            self.subscription = node.create_subscription(
                JointState, args.topic, self.on_ros, qos_profile_sensor_data)

            box = ttk.Frame(root, padding=20)
            box.pack(fill="both", expand=True)
            ttk.Label(box, text="IRB 120 · Control articular", font=(
                "DejaVu Sans", 22, "bold")).grid(row=0, column=0, columnspan=4, sticky="w")
            ttk.Label(box, text="Destinos absolutos · varios ejes · rangos del manual y URDF · velocidad seleccionable").grid(
                row=1, column=0, columnspan=4, sticky="w", pady=(4, 15))
            self.rws_label = ttk.Label(box, text="IRC5: esperando lectura")
            self.rws_label.grid(row=2, column=0, columnspan=4, sticky="w")
            self.ros_label = ttk.Label(box, text="ROS: esperando estados")
            self.ros_label.grid(row=3, column=0, columnspan=4, sticky="w", pady=(3, 15))
            for col, text in enumerate(("Enviar eje", "Medido IRC5 [°]", "Destino ABSOLUTO [°]", "Recorrido [°]")):
                ttk.Label(box, text=text, font=("DejaVu Sans", 10, "bold")).grid(
                    row=4, column=col, padx=8, pady=5)
            self.measured, self.estimated, self.changes, self.scales = [], [], [], []
            self.selected, self.checks, self.entries = [], [], []
            for i in range(6):
                row = i + 5
                use_axis = tk.BooleanVar(value=False)
                axis_box = ttk.Frame(box)
                axis_box.grid(row=row, column=0, padx=8, pady=5)
                check = ttk.Checkbutton(axis_box, text=f"Eje {i + 1}", variable=use_axis)
                check.pack(anchor="w")
                self.selected.append(use_axis)
                self.checks.append(check)
                measured = ttk.Label(box, text="—", font=("DejaVu Sans Mono", 15))
                measured.grid(row=row, column=1, padx=12)
                self.measured.append(measured)
                frame = ttk.Frame(box)
                frame.grid(row=row, column=2, padx=10, pady=5)
                var = tk.DoubleVar(value=0.0)
                scale = tk.Scale(frame, from_=allowed[i][0], to=allowed[i][1], resolution=0.01,
                                 orient="horizontal", length=330, variable=var,
                                 bg="#edf2f6", highlightthickness=0, digits=6,
                                 showvalue=False)
                scale.pack(side="left")
                entry = ttk.Spinbox(frame, from_=allowed[i][0], to=allowed[i][1],
                                    increment=0.1, width=9, textvariable=var, format="%.2f")
                entry.pack(side="left", padx=(8, 0))
                self.entries.append(entry)
                ttk.Label(axis_box, text=f"[{allowed[i][0]:.2f}, {allowed[i][1]:.2f}]°",
                          font=("DejaVu Sans", 8)).pack(anchor="w")
                self.changes.append(var)
                self.scales.append(scale)
                estimated = ttk.Label(box, text="—", font=("DejaVu Sans Mono", 14))
                estimated.grid(row=row, column=3, padx=12)
                self.estimated.append(estimated)
            speed_box = ttk.Frame(box)
            speed_box.grid(row=11, column=0, columnspan=4, sticky="ew", pady=(8, 3))
            ttk.Label(speed_box, text="Velocidad pico nominal [°/s]:").pack(side="left")
            self.speed_scale = tk.Scale(speed_box, from_=MIN_SPEED_DEG_S, to=MAX_SPEED_DEG_S,
                                       resolution=0.1, orient="horizontal", length=300,
                                       variable=self.speed, showvalue=False,
                                       bg="#edf2f6", highlightthickness=0)
            self.speed_scale.pack(side="left", padx=10)
            self.speed_entry = ttk.Spinbox(speed_box, from_=MIN_SPEED_DEG_S, to=MAX_SPEED_DEG_S,
                                           increment=0.1, width=7, textvariable=self.speed, format="%.1f")
            self.speed_entry.pack(side="left")
            ttk.Label(box, text="Se aplica a la próxima trayectoria; los ejes llegan juntos. La aceleración también puede aumentar la duración.",
                      font=("DejaVu Sans", 9), wraplength=1050).grid(
                          row=12, column=0, columnspan=4, sticky="w")
            buttons = ttk.Frame(box)
            buttons.grid(row=13, column=0, columnspan=4, sticky="ew", pady=(12, 7))
            self.execute = ttk.Button(buttons, text="Revisar y ejecutar", command=self.request_move)
            self.execute.pack(side="left", padx=(0, 10))
            self.zero = ttk.Button(buttons, text="Cargar posición actual", command=self.reset)
            self.zero.pack(side="left", padx=(0, 10))
            self.cancel = ttk.Button(buttons, text="Cancelar trayectoria (ROS)", command=self.request_cancel)
            self.cancel.pack(side="left")
            self.message = ttk.Label(box, text="Abrir el panel no envía movimientos.", wraplength=860)
            self.message.grid(row=14, column=0, columnspan=4, sticky="w", pady=8)
            self.duration_label = ttk.Label(box, text="Marca los ejes que quieres mover. Los demás mantienen su posición.")
            self.duration_label.grid(row=15, column=0, columnspan=4, sticky="w", pady=3)
            self.tracking_label = ttk.Label(box, text="Seguimiento: sin trayectoria nueva", wraplength=1050)
            self.tracking_label.grid(row=16, column=0, columnspan=4, sticky="w", pady=3)
            ttk.Label(box, text="La lectura mostrada es RWS. Coincidir con ROS no prueba por sí solo que EGM siga activo.",
                      wraplength=860, font=("DejaVu Sans", 9)).grid(
                          row=17, column=0, columnspan=4, sticky="w")
            ttk.Label(box, text="Cancelar solicita una parada al controlador ROS; no sustituye Stop ni el paro de emergencia del FlexPendant.",
                      wraplength=860, font=("DejaVu Sans", 9)).grid(
                          row=18, column=0, columnspan=4, sticky="w", pady=5)
            ttk.Label(box, text="Esta interfaz no verifica colisiones. Revisa el recorrido completo con el responsable del laboratorio.",
                      wraplength=1000, font=("DejaVu Sans", 9)).grid(
                          row=19, column=0, columnspan=4, sticky="w")

        def on_ros(self, msg):
            mapping = dict(zip(msg.name, msg.position))
            if all(name in mapping and math.isfinite(mapping[name]) for name in NAMES):
                self.ros_q = [mapping[name] for name in NAMES]
                self.ros_time = time.monotonic()

        def problem(self, require_motors=True, check_agreement=True):
            now = time.monotonic()
            s = self.sample
            if self.rws_error or s is None or now - s.begin > MAX_AGE:
                return "Sin lectura reciente del IRC5"
            if self.ros_q is None or now - self.ros_time > MAX_AGE:
                return "Sin estados recientes de ROS"
            difference = max(abs(math.degrees(a - b)) for a, b in zip(s.q, self.ros_q))
            if check_agreement and difference > AGREEMENT_DEG:
                return f"RWS y ROS difieren {difference:.3f}°. No se envía movimiento"
            if require_motors and (s.ctrl != "motoron" or s.rapid != "running"):
                return "Ejecuta ros_egm y habilita normalmente desde el FlexPendant"
            if not client.server_is_ready():
                return "La acción de trayectorias no está disponible"
            return ""

        def reset(self):
            if not self.busy and self.sample is not None:
                for i, var in enumerate(self.changes):
                    # Cargar no ordena volver a cero ni selecciona articulaciones.
                    value = math.degrees(self.sample.q[i])
                    var.set(round(min(allowed[i][1], max(allowed[i][0], value)), 2))
                    self.selected[i].set(False)

        def values(self):
            return [var.get() for var in self.changes], [var.get() for var in self.selected]

        def request_move(self):
            if self.busy:
                return
            reason = self.problem()
            try:
                if reason:
                    raise ValueError(reason)
                destinations, selected = self.values()
                target = make_target(self.sample.q, destinations, selected, limits)
                speed = self.speed.get()
                duration = trajectory_seconds(self.sample.q, target, speed)
            except (ValueError, tk.TclError) as exc:
                messagebox.showinfo("Movimiento no enviado", str(exc), parent=root)
                return
            reference = list(self.sample.q)
            lines = [f"Eje {i + 1}: {math.degrees(reference[i]):+.2f}° → "
                     f"{math.degrees(target[i]):+.2f}° "
                     f"(cambio {math.degrees(target[i] - reference[i]):+.2f}°)"
                     for i in range(6) if selected[i]]
            summary = "\n".join(lines) + f"\n\nVelocidad pico nominal máxima: {speed:.1f} °/s.\nDuración aproximada: {duration} s.\n" + (
                "Los ejes seleccionados se moverán simultáneamente.\n"
                "Revisa todo el recorrido: no hay comprobación de colisiones.\n\n"
                "¿Enviar esta trayectoria al brazo físico?")
            if not messagebox.askyesno("Revisar trayectoria física", summary, parent=root):
                return
            self.busy = True
            self.cancel_requested = False
            self.action_started = time.monotonic()
            self.approved_ref = reference
            self.pending = (self.action_started, destinations, selected, speed)
            self.message.config(text="Solicitando una nueva lectura del IRC5 antes del envío…")
            reader.wake.set()

        def send(self, sample, destinations, selected, speed):
            reason = self.problem()
            if reason:
                raise ValueError(reason)
            if self.approved_ref is None or max(abs(math.degrees(a - b))
                    for a, b in zip(sample.q, self.approved_ref)) > AGREEMENT_DEG:
                raise ValueError("La postura cambió durante la revisión. Revisa de nuevo el destino.")
            target = make_target(sample.q, destinations, selected, limits)
            self.duration = trajectory_seconds(sample.q, target, speed)
            self.peak_errors = {}
            self.last_errors = {}
            self.tracking_label.config(text="Seguimiento: esperando feedback de la nueva trayectoria")
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = NAMES
            for positions, second in ((sample.q, 1), (target, self.duration)):
                point = JointTrajectoryPoint()
                point.positions = list(positions)
                point.velocities = [0.0] * 6
                point.time_from_start = Duration(sec=second)
                goal.trajectory.points.append(point)
            goal.goal_time_tolerance = Duration(sec=3)
            goal.path_tolerance = [JointTolerance(name=name, position=math.radians(1.0)) for name in NAMES]
            goal.goal_tolerance = [JointTolerance(name=name, position=math.radians(0.1)) for name in NAMES]
            self.result_target = target
            self.send_future = client.send_goal_async(goal, feedback_callback=self.on_feedback)
            self.send_future.add_done_callback(self.on_response)
            self.message.config(text="Objetivo enviado una sola vez. Esperando aceptación…")

        def on_feedback(self, msg):
            feedback = msg.feedback
            try:
                errors = feedback_errors(feedback.joint_names, feedback.error.positions)
                self.last_errors = errors
                self.feedback_time = time.monotonic()
                for name, value in errors.items():
                    self.peak_errors[name] = max(value, self.peak_errors.get(name, 0.0))
                if errors:
                    worst = max(errors, key=errors.get)
                    self.tracking_label.config(text=f"Seguimiento ROS: {worst}, error {errors[worst]:.3f}° · "
                                               f"máximo observado {max(self.peak_errors.values()):.3f}°")
            except (ValueError, AttributeError):
                self.tracking_label.config(text="Seguimiento: feedback incompleto; revisa el registro del driver")

        def tracking_summary(self):
            if not self.peak_errors:
                return "Sin detalle de error recibido; consulta arranque_real.log."
            worst = max(self.peak_errors, key=self.peak_errors.get)
            return f"Mayor error observado: {worst}, {self.peak_errors[worst]:.3f}°."

        def on_response(self, future):
            try:
                handle = future.result()
                if not handle.accepted:
                    self.finish("El controlador rechazó la trayectoria")
                    return
                self.goal_handle = handle
                handle.get_result_async().add_done_callback(self.on_result)
                self.message.config(text=f"Trayectoria aceptada; duración nominal {self.duration} s. Observa el brazo y el FlexPendant.")
                if self.cancel_requested:
                    handle.cancel_goal_async()
            except Exception as exc:
                self.message.config(text=f"No se pudo confirmar la aceptación: {exc}. Pulsa Stop en el FlexPendant.")
                self.cancel_requested = True

        def on_result(self, future):
            try:
                response = future.result()
                result = response.result
                if response.status == 4 and result.error_code == 0 and not self.cancel_requested:
                    self.goal_handle = None
                    self.send_future = None
                    self.result_after = time.monotonic()
                    self.message.config(text="ROS informa éxito; comprobando posición final mediante RWS…")
                    reader.wake.set()
                else:
                    self.finish(f"Trayectoria terminada. Estado ROS: {response.status}; "
                                f"código: {result.error_code}. {result.error_string} "
                                f"{self.tracking_summary()}")
            except Exception as exc:
                self.message.config(text=f"Resultado desconocido: {exc}. Pulsa Stop en el FlexPendant.")

        def finish(self, text):
            self.busy = False
            self.pending = None
            self.goal_handle = None
            self.send_future = None
            self.result_target = None
            self.result_after = 0.0
            self.cancel_requested = False
            self.approved_ref = None
            self.reset()
            self.message.config(text=text)

        def request_cancel(self, reason="Cancelación solicitada"):
            if not self.busy:
                return
            if self.pending is not None:
                self.finish("Envío cancelado antes de solicitar movimiento")
                return
            if self.result_after:
                self.finish("Comprobación terminada. Verifica la postura en el FlexPendant.")
                return
            if not self.cancel_requested:
                self.cancel_requested = True
                if self.goal_handle is not None:
                    future = self.goal_handle.cancel_goal_async()
                    future.add_done_callback(self.on_cancel_response)
                self.message.config(text=f"{reason}; si no se detiene, utiliza Stop en el FlexPendant.")

        def on_cancel_response(self, future):
            try:
                response = future.result()
                if not response.goals_canceling:
                    self.message.config(text="ROS no confirmó la cancelación. Utiliza Stop en el FlexPendant.")
            except Exception:
                self.message.config(text="No se pudo confirmar la cancelación. Utiliza Stop en el FlexPendant.")

        def tick(self):
            if self.closed:
                return
            try:
                rclpy.spin_once(node, timeout_sec=0.0)
            except (KeyboardInterrupt, ExternalShutdownException):
                self.close()
                return
            try:
                kind, data = reader.events.get_nowait()
                if kind == "sample":
                    self.sample, self.rws_error = data, ""
                    if not self.initialized:
                        self.reset()
                        self.initialized = True
                    if self.pending and data.begin >= self.pending[0]:
                        _, destinations, selected, speed = self.pending
                        self.pending = None
                        try:
                            self.send(data, destinations, selected, speed)
                        except Exception as exc:
                            self.finish(f"No se envió movimiento: {exc}")
                    if self.result_after and data.begin >= self.result_after:
                        error = max(abs(math.degrees(q - t))
                                    for q, t in zip(data.q, self.result_target))
                        self.finish(f"Verificación RWS: error máximo {error:.3f}°. " +
                                    ("Destino alcanzado." if error <= 0.1 else
                                     "La posición final NO coincide dentro de 0.1°. Revisa el FlexPendant."))
                else:
                    self.rws_error = data
            except queue.Empty:
                pass

            now = time.monotonic()
            fresh = self.sample is not None and not self.rws_error and now - self.sample.begin <= MAX_AGE
            if self.sample:
                label = "Lectura RWS reciente" if fresh else "ÚLTIMA LECTURA; no actual"
                self.rws_label.config(text=f"IRC5: {label} · {self.sample.ctrl} · RAPID {self.sample.rapid}",
                                      foreground="#16713a" if fresh else "#ad2929")
                for i, value in enumerate(self.sample.q):
                    self.measured[i].config(text=f"{math.degrees(value):+.3f}")
                    try:
                        delta = self.changes[i].get() - math.degrees(value)
                        self.estimated[i].config(text=f"{delta:+.2f}" if self.selected[i].get() else "Mantener")
                    except tk.TclError:
                        self.estimated[i].config(text="Destino inválido")
            else:
                self.rws_label.config(text=f"IRC5: {self.rws_error}", foreground="#ad2929")
            if self.ros_q is None or now - self.ros_time > MAX_AGE:
                self.ros_label.config(text="ROS: sin mensajes recientes", foreground="#ad2929")
            elif self.sample:
                error = max(abs(math.degrees(a - b)) for a, b in zip(self.ros_q, self.sample.q))
                self.ros_label.config(text=f"ROS: mensajes recibidos · diferencia máxima con IRC5 {error:.3f}°",
                                      foreground="#16713a" if error <= AGREEMENT_DEG else "#ad2929")
            if self.busy:
                if self.pending and now - self.pending[0] > 3.0:
                    self.finish("No llegó una lectura nueva a tiempo. No se envió movimiento.")
                elif self.result_after and now - self.result_after > 3.0:
                    self.finish("ROS terminó, pero no se pudo verificar la posición final por RWS.")
                elif not self.pending and not self.result_after:
                    # RWS y EGM no están sincronizados durante el movimiento:
                    # comparar sus posiciones con tolerancia estática causaría
                    # cancelaciones falsas. Se vigilan frescura, estado y plazo;
                    # el controlador supervisa path_tolerance respecto a EGM.
                    reason = self.problem(check_agreement=False)
                    if reason or now - self.action_started > self.duration + 10.0:
                        self.request_cancel(reason or "Tiempo de trayectoria excedido")
            for i, scale in enumerate(self.scales):
                editable = not self.busy and self.initialized and self.selected[i].get()
                scale.config(state="normal" if editable else "disabled")
                self.entries[i].config(state="normal" if editable else "disabled")
                self.checks[i].config(state="disabled" if self.busy or not self.initialized else "normal")
            self.zero.config(state="disabled" if self.busy else "normal")
            self.speed_scale.config(state="disabled" if self.busy else "normal")
            self.speed_entry.config(state="disabled" if self.busy else "normal")
            valid = False
            if not self.busy and self.sample is not None:
                try:
                    destinations, selected = self.values()
                    target = make_target(self.sample.q, destinations, selected, limits)
                    speed = self.speed.get()
                    duration = trajectory_seconds(self.sample.q, target, speed)
                    self.duration_label.config(text=f"{sum(selected)} eje(s) · pico nominal ≤{speed:.1f} °/s · duración {duration} s · destino absoluto")
                    valid = True
                except (ValueError, tk.TclError) as exc:
                    self.duration_label.config(text=str(exc))
            self.execute.config(state="normal" if not self.busy and not self.problem() and valid else "disabled")
            self.cancel.config(state="normal" if self.busy else "disabled")
            root.after(40, self.tick)

        def close(self):
            if self.busy:
                self.request_cancel()
                messagebox.showinfo("Movimiento pendiente", "Se solicitó cancelar. Confirma Stop en el FlexPendant "
                                    "y espera el resultado antes de cerrar.", parent=root)
                return
            self.closed = True
            reader.stop_event.set()
            reader.wake.set()
            root.destroy()

    panel = Panel()
    root.protocol("WM_DELETE_WINDOW", panel.close)
    reader.start()
    root.after(40, panel.tick)
    try:
        root.mainloop()
    finally:
        reader.stop_event.set()
        reader.wake.set()
        client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
