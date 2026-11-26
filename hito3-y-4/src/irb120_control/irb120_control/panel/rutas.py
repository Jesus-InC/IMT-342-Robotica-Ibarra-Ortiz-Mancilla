"""Edición, almacenamiento y ejecución segura de posiciones enseñadas."""
import json
from math import ceil
import os
import threading
import time
from tempfile import NamedTemporaryFile

from irb120_control.panel.limites import EXT, clean_target
from irb120_control.panel.curva_ruta import CurvaRuta
from irb120_control.rws_mover import ARRIVAL_DEG, Refused, move_to, split_path

ACCIONES_RUTA = ('ruta_agregar', 'ruta_quitar', 'ruta_mover', 'ruta_limpiar',
                'ruta_previsualizar', 'ruta_ejecutar')
MAX_PUNTOS = 32


class Rutas:
    def __init__(self, panel, archivo=None):
        self.panel = panel
        self.archivo = archivo
        self.lock = threading.Lock()
        self.puntos = []
        self.revision = 0
        self.estado = 'editando'
        self.indice = None
        self.error = ''
        self.archivo_invalido = False
        if archivo is not None:
            try:
                datos = json.loads(archivo.read_text(encoding='utf-8'))
                puntos = datos['puntos']
                if datos['version'] != 1 or not isinstance(puntos, list) or len(puntos) > MAX_PUNTOS:
                    raise ValueError('Formato o cantidad de puntos no válidos.')
                self.puntos = [clean_target(q) for q in puntos]
            except FileNotFoundError:
                pass
            except (ValueError, OSError, TypeError, KeyError) as exc:
                self.archivo_invalido = True
                self.error = f'Ruta guardada ilegible: {exc}. Vacía la ruta para crear una nueva.'

    def snapshot(self):
        with self.lock:
            return {'puntos': self.puntos, 'revision': self.revision, 'estado': self.estado,
                    'indice': self.indice, 'error': self.error, 'max_puntos': MAX_PUNTOS}

    def _guardar(self, puntos):
        if self.archivo is not None:
            carpeta = self.archivo.parent
            carpeta.mkdir(parents=True, exist_ok=True)
            temporal = None
            try:
                with NamedTemporaryFile('w', encoding='utf-8', dir=carpeta, prefix='.ruta-',
                                        delete=False) as salida:
                    temporal = salida.name
                    json.dump({'version': 1, 'puntos': puntos}, salida, allow_nan=False, indent=2)
                    salida.write('\n')
                os.replace(temporal, self.archivo)
            finally:
                if temporal is not None and os.path.exists(temporal):
                    os.unlink(temporal)
        self.puntos = puntos
        self.revision += 1
        self.estado, self.indice, self.error = 'editando', None, ''
        self.archivo_invalido = False

    def atender(self, accion, body):
        panel = self.panel
        if accion == 'ruta_ejecutar':
            self._iniciar(body)
            return
        q = None
        if accion == 'ruta_agregar':
            fuente = body.get('fuente')
            if fuente == 'medida':
                q = panel.fresh_measurement()
                if q is None:
                    raise Refused('Se necesita una postura medida reciente.')
            elif fuente == 'objetivo':
                q = panel.target_copy()
                informe = panel.verification() or {}
                if q is None or not informe.get('alcanzable'):
                    raise Refused('Se necesita un objetivo alcanzable para guardarlo.')
                if not panel.solo_lectura and not informe['envio_permitido']:
                    raise Refused('Revisa la verificación del objetivo antes de guardarlo.')
            else:
                raise Refused('Selecciona la postura medida o el objetivo.')
            q = clean_target(q)
        with panel.mutex, self.lock:
            if panel.closed or panel.busy:
                raise Refused('Espera a que termine el movimiento para editar la ruta.')
            if self.archivo_invalido and accion != 'ruta_limpiar':
                raise Refused(self.error)
            puntos = self.puntos.copy()
            if accion == 'ruta_limpiar':
                puntos.clear()
            elif accion == 'ruta_agregar':
                if len(puntos) >= MAX_PUNTOS:
                    raise Refused(f'La ruta admite hasta {MAX_PUNTOS} puntos.')
                puntos.append(q)
            else:
                indice = body.get('indice')
                if type(indice) is not int or not 0 <= indice < len(puntos):
                    raise Refused('Selecciona un punto guardado.')
                if accion == 'ruta_previsualizar':
                    q = puntos[indice]
                elif accion == 'ruta_quitar':
                    puntos.pop(indice)
                else:
                    delta = body.get('delta')
                    if type(delta) is not int or delta not in (-1, 1) or not 0 <= indice + delta < len(puntos):
                        raise Refused('No se puede mover el punto en esa dirección.')
                    puntos.insert(indice + delta, puntos.pop(indice))
            if accion != 'ruta_previsualizar':
                self._guardar(puntos)
                return
        panel.set_target(q)

    def _iniciar(self, confirmacion):
        panel = self.panel
        medida = panel.fresh_measurement()
        revision = confirmacion.get('revision')
        with panel.mutex, self.lock:
            if type(revision) is not int or revision != self.revision:
                raise Refused('La ruta cambió después de confirmarla. Revísala y vuelve a confirmar.')
            if len(self.puntos) < 2:
                raise Refused('Guarda al menos dos posiciones para ejecutar una ruta.')
            if panel.closed or panel.busy or panel.solo_lectura or panel.problems or medida is None:
                raise Refused('El panel necesita una lectura reciente y estar listo para enviar.')
            if panel.seguimiento or panel.vista_puntero is not None:
                raise Refused('Suelta el puntero y desactiva su seguimiento para ejecutar una ruta.')
            velocidad = (panel.state or {}).get('pcVelPct')
            if type(velocidad) not in (int, float) or not 1 <= velocidad <= panel.mover.velocidad_max_pct:
                raise Refused('Hace falta confirmar la velocidad antes de ejecutar la ruta.')
            postura = clean_target(confirmacion.get('medido'))
            if (confirmacion.get('velocidad_pct') != velocidad or confirmacion.get('paso') != panel.step or
                    max(abs(a - b) for a, b in zip(medida, postura)) > ARRIVAL_DEG):
                raise Refused('Cambió la postura, el paso o la velocidad. Vuelve a confirmar la ruta.')
            panel.busy, panel.progress = True, 'Validando la ruta completa'
            panel.cancel.clear()
            self.estado, self.indice, self.error = 'validando', None, ''
            panel.worker = threading.Thread(
                target=self._ejecutar, args=(self.puntos, postura, panel.step, velocidad),
                name='panel-ruta', daemon=True)
            panel.worker.start()

    def _ejecutar(self, puntos, postura_confirmada, paso, velocidad):
        panel, mover = self.panel, self.panel.mover
        try:
            with mover.lock:
                inicio, _ = panel._fresh_check(postura_confirmada, usar_pose_pedida=False)
                if max(abs(a - b) for a, b in zip(inicio, postura_confirmada)) > ARRIVAL_DEG:
                    raise Refused('La postura cambió después de confirmar. Vuelve a confirmar la ruta.')
                if panel.simulated:
                    curva = CurvaRuta([inicio, *puntos], mover.speed * velocidad / 8.)
                    recorrido = self._cajas_curva(curva, inicio, puntos, paso)
                else:
                    recorrido = [inicio]
                    for destino in puntos:
                        recorrido.extend(t[0] for t in split_path([recorrido[-1], EXT], [destino, EXT], paso))
                mover.comprobar_recorrido(recorrido)
                self._comprobar_cancelacion()
                self._comprobar_velocidad(velocidad)
                with panel.mutex:
                    panel.start = list(inicio)
                with self.lock:
                    self.estado = 'ejecutando'
                if panel.simulated:
                    self._simular(curva, puntos)
                else:
                    self._ejecutar_irc5(puntos, paso, velocidad)
            self._terminar('completa', '')
            panel.say(f'Ruta completada: {len(puntos)} puntos.')
        except Exception as exc:
            # Un fallo de comunicación o de llegada sigue siendo un fallo
            # aunque el operador haya pulsado cancelar durante esa orden.
            cancelada = isinstance(exc, RutaCancelada) or (
                isinstance(exc, Refused) and str(exc).startswith('CANCELADO antes de la orden'))
            self._terminar('cancelada' if cancelada else 'bloqueada', str(exc))
            panel.say(f'Ruta detenida: {exc}')
        finally:
            with panel.mutex:
                panel.busy, panel.progress = False, ''
            if not panel.closed:
                panel.poll()

    def _terminar(self, estado, error):
        with self.lock:
            self.estado, self.error = estado, error

    def _comprobar_cancelacion(self):
        if self.panel.cancel.is_set():
            raise RutaCancelada('Ruta cancelada antes del siguiente punto.')

    def _comprobar_velocidad(self, esperada):
        if self.panel.mover.status().get('pcVelPct') != esperada:
            raise Refused('Cambió la velocidad confirmada. Vuelve a confirmar la ruta.')

    def _objetivo_actual(self, indice, q, cantidad):
        with self.lock:
            self.indice = indice
        with self.panel.mutex:
            self.panel.target = list(q)
            self.panel.desired, self.panel.reachable = None, True
            self.panel.bloqueo_objetivo, self.panel.paso_posicion = None, None
            self.panel.progress = f'Ruta · punto {indice + 1} de {cantidad}'

    @staticmethod
    def _cajas_curva(curva, inicio, puntos, paso):
        """Cada par delimita una caja que contiene la curva monótona entre sus instantes."""
        recorrido = [inicio]
        for q0, q1, t0, t1 in zip([inicio, *puntos], puntos, curva.tiempos, curva.tiempos[1:]):
            amplitud = max(abs(a - b) for a, b in zip(q0, q1))
            if amplitud > paso:
                # La derivada cúbica está acotada por 1,5 veces la pendiente media.
                partes = ceil(1.5 * amplitud / paso)
                recorrido.extend(curva.muestrear(t0 + (t1 - t0) * k / partes) for k in range(1, partes))
            if q1 != recorrido[-1]:
                recorrido.append(q1)
        return recorrido

    def _ejecutar_irc5(self, puntos, paso, velocidad):
        panel, mover = self.panel, self.panel.mover
        for indice, q in enumerate(puntos):
            self._comprobar_cancelacion()
            self._objetivo_actual(indice, q, len(puntos))
            panel._fresh_check(q)
            if panel.state.get('pcVelPct') != velocidad:
                raise Refused('Cambió la velocidad confirmada. Vuelve a confirmar la ruta.')
            move_to(mover, [q, EXT], paso, panel.timeout, echo=panel.say, cancel=panel.cancel)
            _, informe = panel._fresh_check(q)
            llegada = informe['robot']
            if not llegada or not llegada['ok'] or llegada['max_eje_deg'] > ARRIVAL_DEG:
                raise Refused(f'Punto {indice + 1}: llegada fuera de tolerancia.')
            panel.say(f'Ruta · punto {indice + 1}/{len(puntos)} confirmado por IRC5.')

    def _simular(self, curva, puntos):
        mover = self.panel.mover
        reloj = time.monotonic()
        for indice, (fin, q) in enumerate(zip(curva.tiempos[1:], puntos)):
            self._comprobar_cancelacion()
            self._objetivo_actual(indice, q, len(puntos))
            transcurrido = time.monotonic() - reloj
            while transcurrido < fin:
                self._comprobar_cancelacion()
                mover.q = curva.muestrear(transcurrido)
                mover.joints()
                self.panel.cancel.wait(min(.02, fin - transcurrido))
                transcurrido = time.monotonic() - reloj
            self._comprobar_cancelacion()
            mover.q = list(q)
            mover.seq += 1
            mover.joints()
            self.panel.say(f'Ruta · punto {indice + 1}/{len(puntos)} confirmado en simulación.')


class RutaCancelada(Refused):
    """Interrupción pedida por el operador entre envíos."""
