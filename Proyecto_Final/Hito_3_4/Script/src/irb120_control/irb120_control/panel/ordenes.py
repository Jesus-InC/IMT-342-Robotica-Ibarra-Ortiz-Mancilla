"""Órdenes del panel de RViz (JSON por /irb120/panel/orden) y estado de vuelta (/irb120/panel/estado).

Sin ROS: el puente solo mueve cadenas de texto. Formato de una orden:
    {"id": 7, "accion": "objetivo", "q": [j1..j6]}      ángulos en grados
    {"id": 8, "accion": "ik", "pose": [x, y, z, roll, pitch, yaw]}   mm y grados
    {"id": 9, "accion": "enviar", "q": [...]}           también: cancelar, sincronizar,
    {"accion": "paso", "valor": 5}                      herramienta ("tcp"|"brida"), terminar
El resultado vuelve en estado["respuesta"] (mismo id) y, para "ik", en estado["ik"].
Mientras se atiende una orden, su identificador se publica en estado["orden_en_curso"].
"""
import json
import math
import threading

from irb120_control.rws_j6 import Refused
from irb120_control.panel.estado import ACTIONS
from irb120_control.panel.planes import Planes
from irb120_control.panel.rutas import ACCIONES_RUTA, Rutas

MAX_ORDER_BYTES = 4096
LOG_LINES = 60


def finite(value):
    """JSON estricto: NaN/inf → null, en cualquier nivel."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {key: finite(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite(item) for item in value]
    return value


class Ordenes:
    def __init__(self, panel, archivo_ruta=None):
        self.panel = panel
        self.planes = Planes(panel)
        self.rutas = Rutas(panel, archivo_ruta)
        self.lock = threading.Lock()
        self.respuesta = None
        self.en_curso = None
        self.ik = None

    def atender(self, texto):
        """Ejecuta una orden; nunca lanza: el resultado queda en self.respuesta."""
        ident, accion, cliente = None, None, None
        try:
            if len(texto) > MAX_ORDER_BYTES:
                raise Refused('Orden demasiado grande.')
            try:
                body = json.loads(texto)
            except ValueError as exc:
                raise Refused('Orden no válida (JSON).') from exc
            if not isinstance(body, dict):
                raise Refused('Orden no válida (se espera un objeto JSON).')
            ident, accion = body.get('id'), body.get('accion')
            cliente = body.get('cliente')
            if cliente is not None and (not isinstance(cliente, str) or len(cliente) > 80):
                raise Refused('Identificador de cliente no válido.')
            if accion not in ACTIONS and accion not in ACCIONES_RUTA:
                raise Refused(f'Acción desconocida: {accion}.')
            with self.lock:
                self.en_curso = {'id': ident, 'accion': accion, 'cliente': cliente}
            if accion in ACCIONES_RUTA:
                self.rutas.atender(accion, body)
            elif accion == 'planificar':
                self.planes.solicitar(body)
            elif accion == 'ejecutar_plan':
                self.planes.ejecutar(body)
            elif accion == 'rama':
                with self.lock:
                    calculo = self.ik
                if (not calculo or calculo.get('cliente') != cliente or calculo['id'] != body.get('calculo') or
                        calculo['herramienta'] != self.panel.tool):
                    raise Refused('Recalcular las ramas para la pose y herramienta actuales.')
                fila = next((r for r in calculo['ramas'] if r['usable'] and r['q'] == body.get('q')), None)
                if fila is None:
                    raise Refused('La rama seleccionada no es viable para esta pose.')
                self.panel.set_target(fila['q'], desired=list(calculo['pose']))
                result = {}
            else:
                if accion in ('ik', 'herramienta'):
                    with self.lock:
                        self.ik = None
                result = self.panel.handle(accion, body)
            with self.lock:
                if accion == 'ik':
                    self.ik = {'id': ident, 'cliente': cliente, **{k: v for k, v in result.items() if k != 'objetivo'}}
                self.respuesta = {'id': ident, 'accion': accion, 'ok': True, 'error': None}
                if cliente is not None:
                    self.respuesta['cliente'] = cliente
                self.en_curso = None
        except Refused as exc:
            self._fallo(ident, accion, cliente, str(exc))
        except Exception as exc:  # p. ej. fallo de red al terminar: se informa, el nodo sigue
            self._fallo(ident, accion, cliente, f'Fallo: {exc}')
        return self.respuesta

    def _fallo(self, ident, accion, cliente, error):
        with self.lock:
            self.respuesta = {'id': ident, 'accion': accion, 'ok': False, 'error': error}
            if cliente is not None:
                self.respuesta['cliente'] = cliente
            self.en_curso = None
        self.panel.say(f'Orden «{accion}» rechazada: {error}')

    def estado(self):
        with self.lock:
            respuesta, ik, en_curso = self.respuesta, self.ik, self.en_curso
        shot = self.panel.snapshot()
        shot['registro'] = shot['registro'][-LOG_LINES:]
        shot.update(respuesta=respuesta, ik=ik, orden_en_curso=en_curso)
        shot.update(self.planes.estado())
        shot['ruta'] = self.rutas.snapshot()
        return json.dumps(finite(shot), ensure_ascii=False, allow_nan=False)
