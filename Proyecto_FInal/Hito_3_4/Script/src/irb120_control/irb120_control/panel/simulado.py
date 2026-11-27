"""Robot ficticio con la misma interfaz que Mover, para practicar sin conexión."""
import threading
import time
import types

from irb120_control.rws_mover import MAX_STEP_DEG, check_target
from irb120_control.panel.limites import EXT


class SimulatedMover:
    """Robot ficticio para practicar con el panel sin conexión."""
    module_version = 'simulado'
    velocidad_max_pct = 100

    def __init__(self, start=(0., 0., 0., 0., 30., 0.), speed=5., sleep=time.sleep, *, celda=None):
        self.q, self.speed, self.sleep = list(start), speed, sleep
        self.celda = celda
        self.velocidad_pct = 8
        self.lock = threading.RLock()
        self.on_joints = None
        self.seq = 0
        self.rmmp = types.SimpleNamespace(granted=True, close=lambda: None)

    def joints(self):
        if self.on_joints is not None:
            self.on_joints(list(self.q))
        return [list(self.q), list(EXT)]

    def status(self):
        return {'opmode': 'SIMULADO', 'ctrlstate': 'motoron', 'execution': 'running',
                'joints_deg': self.joints()[0], 'module': self.module_version, 'pcSeq': float(self.seq),
                'celda': 'sin modelo' if self.celda is None else ('medida' if self.celda.medida else 'sin medir'),
                'pcVelPct': self.velocidad_pct, 'rbSeq': float(self.seq), 'rbCodigo': 2. if self.seq else 0., 'rbActivo': 1., 'pcFin': 0.}

    def ready(self, state):
        return []

    def configurar_velocidad_v4(self, pct=8):
        if (isinstance(pct, bool) or not isinstance(pct, (int, float)) or
                not 1 <= pct <= self.velocidad_max_pct or int(pct) != pct):
            from irb120_control.rws_j6 import Refused
            raise Refused(f'Velocidad debe ser un porcentaje entero entre 1 y {self.velocidad_max_pct}.')
        self.velocidad_pct = int(pct)
        return self.velocidad_pct

    def ensure_rmmp(self, state):
        pass

    def start_keeper(self):
        return threading.Event()

    def comprobar_recorrido(self, puntos):
        if self.celda is None or not self.celda.modelo_disponible:
            return
        from irb120_control.envolventes import comprobar
        try:
            comprobar(self.celda, puntos)
        except ValueError as exc:
            from irb120_control.rws_j6 import Refused
            raise Refused(f'Recorrido no verificado: {exc}') from exc

    def send(self, target, step=MAX_STEP_DEG, timeout=120., echo=print):
        start = self.joints()
        target = check_target(target, start, step)
        self.comprobar_recorrido([start[0], target[0]])
        self.seq += 1
        if target[0] == start[0]:
            return {'seq': self.seq, 'code': 2, 'joints_deg': list(self.q), 'max_error_deg': 0.}
        from irb120_control.panel.trayectorias import _modelo
        lspb = _modelo()[-1]
        perfil = lspb.plan_lspb_trapezoidal(start[0], target[0], self.speed * self.velocidad_pct / 8., .25)
        began = time.monotonic()
        while True:
            transcurrido = time.monotonic() - began
            llegada = transcurrido >= perfil.tf
            self.q = perfil.sample(transcurrido)[0].tolist()
            q = self.joints()[0]
            error = max(abs(a - b) for a, b in zip(q, target[0]))
            echo(f'  falta {error:7.3f}° | robot: {"llegada" if llegada else "moviendo"}')
            if llegada:
                return {'seq': self.seq, 'code': 2, 'joints_deg': q, 'max_error_deg': error}
            self.sleep(.1)

    def controller_pose(self):
        """Como el robtarget del ABB, pero con la FK propia (el simulador no tiene otro modelo)."""
        from irb120_control.panel.cinematica import pose_of
        q = self.joints()[0]
        return q, pose_of(q, 'brida')

    def finish(self):
        pass
