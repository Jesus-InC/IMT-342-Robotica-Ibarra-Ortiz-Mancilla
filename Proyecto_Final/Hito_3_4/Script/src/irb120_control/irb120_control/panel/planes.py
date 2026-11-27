"""Planificación de Hito 2 en segundo plano. El ejecutor ROS sigue recibiendo lecturas y cancelaciones."""
import threading

from irb120_control.panel.limites import clean_target
from irb120_control.panel.trayectorias import calcular_trayectoria
from irb120_control.rws_j6 import Refused


class Planes:
    def __init__(self, panel):
        self.panel = panel
        self.lock = threading.Lock()
        self.calculando = False
        self.plan = None
        self.error = ''

    def solicitar(self, body):
        with self.lock:
            if self.calculando:
                raise Refused('Hay un cálculo de trayectoria en curso.')
            self.plan, self.error = None, ''
        inicio = self.panel.fresh_measurement()
        if inicio is None:
            raise Refused('Se requiere una postura inicial reciente para planificar.')
        destino = clean_target(body.get('q'))
        with self.panel.mutex:
            if self.panel.busy or self.panel.closed:
                raise Refused('Esperar a que termine la orden antes de planificar.')
            velocidad = (self.panel.state or {}).get('pcVelPct')
            herramienta = self.panel.tool
        maximo = self.panel.mover.velocidad_max_pct
        if not isinstance(velocidad, (int, float)) or not 1 <= velocidad <= maximo:
            raise Refused(f'Se necesita la velocidad global confirmada entre 1 y {maximo:g} %.')
        ident = body.get('id')
        if type(ident) is not int:
            raise Refused('Falta el identificador del cálculo.')
        args = (inicio, destino, velocidad, body.get('rampa_s', .25), body.get('muestras', 51), body.get('pinza', False), herramienta)
        with self.lock:
            self.calculando = True
        threading.Thread(target=self._calcular, args=(ident, body.get('cliente'), args),
                         daemon=True, name='irb120-plan').start()

    def _calcular(self, ident, cliente, args):
        try:
            plan = calcular_trayectoria(*args)
            # El banco LSPB y MoveAbsJ comparten destino. El barrido del controlador
            # se comprueba usando sus tramos articulares, no el muestreo de la gráfica.
            plan.update(id=ident, cliente=cliente, bloqueo_celda='')
            try:
                self.panel.comprobar_destino(plan['q0_deg'], plan['qf_deg'])
            except ValueError as exc:
                plan['bloqueo_celda'] = str(exc)
            with self.lock:
                self.plan = plan
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
            self.panel.say(f'No se pudo calcular la trayectoria: {exc}')
        finally:
            with self.lock:
                self.calculando = False

    def ejecutar(self, body):
        with self.lock:
            plan = self.plan
            if (self.calculando or plan is None or body.get('calculo') != plan['id'] or
                    body.get('cliente') != plan['cliente']):
                raise Refused('Recalcular la trayectoria en este panel antes de enviarla.')
        if plan['bloqueo_celda']:
            raise Refused(plan['bloqueo_celda'])
        self.panel.send(plan['qf_deg'], plan=plan)

    def estado(self):
        with self.lock:
            return {'plan': self.plan, 'plan_calculando': self.calculando, 'plan_error': self.error}
