"""Estado compartido del panel: objetivo, lectura del robot, envío en segundo plano y registro.

Lo usan por igual el panel de RViz (tópicos ROS), los controles 3D y la página web opcional.
Sin ROS ni HTTP: se prueba solo.
"""
import collections
import math
from datetime import datetime
import threading
import time

from irb120_control.rws_j6 import Refused
from irb120_control.rws_mover import CODES, MAX_STEP_DEG, move_to, split_path
from irb120_control.panel.cinematica import clean_tool, pose_of, solve_pose
from irb120_control.panel.limites import BOUNDS, EXT, clean_target
from irb120_control.panel import verificacion

FRESH_S = 3.0            # una medida más antigua no se dibuja como postura actual
ACTIONS = ('planificar', 'ejecutar_plan', 'seguimiento', 'rama', 'objetivo', 'enviar', 'enviar_eje', 'cancelar', 'sincronizar', 'paso', 'velocidad', 'terminar', 'ik', 'herramienta', 'posicion')
# Posición 0 = calibración ABB (todos los ejes en 0°). Reposo = igual con la muñeca doblada (J5 30°),
# fuera de la singularidad de muñeca de J5 = 0°, cómoda para empezar a arrastrar la pose.
POSICIONES = {'cero': [0.] * 6, 'reposo': [0., 0., 0., 0., 30., 0.]}
PASO_MINIMO_REGRESO_DEG = 5.


class Panel:
    """Estado compartido entre la página, RViz y el hilo que envía. Sin ROS ni HTTP: se prueba solo."""

    def __init__(self, mover, step=40., timeout=120., simulated=False, clock=time.monotonic, require_auto=False):
        self.mover, self.timeout, self.simulated, self.clock = mover, timeout, simulated, clock
        self.require_auto = require_auto
        celda = mover.celda
        self.celda_medida = bool(celda and celda.medida)
        self.comprueba_geometria = bool(celda and (celda.modelo_disponible if simulated else celda.medida))
        self.solo_lectura = not simulated and not self.celda_medida
        if self.celda_medida:
            self.detalle_celda = 'Estructura medida en base_link.'
        elif simulated and self.comprueba_geometria:
            self.detalle_celda = f'Modelo preliminar de la estructura · margen de {celda.margen_mm:g} mm.'
        else:
            self.detalle_celda = 'Validación física de la estructura pendiente. Movimientos físicos bloqueados.'
        self.bloqueo_objetivo = None
        self.paso_posicion = None
        self.step = self.clean_step(step)
        self.mutex = threading.Lock()
        self.measured = None
        self.measured_at = None
        self.state = None
        self.problems = ['Todavía no hay lectura del robot.']
        self.target = None
        self.vista_puntero = None
        self.busy = False
        self.cancel = threading.Event()
        self.progress = ''
        self.log = collections.deque(maxlen=200)
        self.worker = None
        self.closed = False
        self.seguimiento = False
        self.generacion_puntero = 0
        self.tool = 'tcp'
        self.desired = None        # pose pedida por IK [mm, °] en self.tool; None si el objetivo son ángulos
        self.reachable = True
        self.abb = None            # (q leído, pose tool0 del ABB, instante) para la verificación 3
        self.start = None          # ejes al empezar la última orden (base del error en %)
        mover.on_joints = self._measured

    # ---------- lectura ----------
    def _measured(self, q):
        with self.mutex:
            self.measured, self.measured_at = list(q), self.clock()
            if self.target is None:
                self.target = list(q)

    def say(self, text):
        stamp = datetime.now().strftime('%H:%M:%S')
        with self.mutex:
            self.log.append(f'{stamp}  {text}')

    def poll(self, full=True):
        """Lectura periódica; se salta mientras hay un envío (que ya refresca la postura).

        full=False solo lee los ejes; full=True lee además estado, faltas y la pose del ABB."""
        if self.busy or not self.mover.lock.acquire(timeout=.2):
            return
        abb = None
        try:
            if not full:
                self.mover.joints()
                return
            state = self.mover.status()
            problems = [self.detalle_celda] if self.solo_lectura else self.mover.ready(state)
            try:
                clean_target(state['joints_deg'])
            except Refused as exc:
                problems.append(f'Postura medida fuera del intervalo del panel: {exc}')
            try:
                q_abb, abb_pose = verificacion.pose_controlador(self.mover)
                abb = (q_abb, abb_pose, self.clock())
            except Exception:  # sin robtarget: la verificación 3 queda sin dato y el envío bloqueado
                abb = None
            # Publicar la muestra antes de ceder RWS, para que un sondeo antiguo
            # no sustituya una velocidad confirmada después por el operador.
            with self.mutex:
                self.state, self.problems = state, problems
                self.abb = abb
                if problems or abb is None:
                    self.seguimiento = False
        except Exception as exc:  # red caída, 401, 503...: se muestra y se reintenta
            with self.mutex:
                self.seguimiento = False
                self.state, self.problems = None, [f'Sin lectura del robot: {exc}']
            return
        finally:
            self.mover.lock.release()

    # ---------- órdenes de la página ----------
    @staticmethod
    def clean_step(value):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not 0 < value <= MAX_STEP_DEG:
            raise Refused(f'El paso debe estar entre 0 y {MAX_STEP_DEG:g}°.')
        return float(value)

    def comprobar_destino(self, inicio, destino, *, paso=None):
        if self.simulated and not self.comprueba_geometria:
            return
        tramos = split_path([inicio, EXT], [destino, EXT], self.step if paso is None else paso)
        self.mover.comprobar_recorrido([inicio, *(tramo[0] for tramo in tramos)])

    def set_target(self, values, desired=None, *, posicion_fija=False):
        """desired: pose [mm, °] que se pidió por IK; None si el objetivo se dio en ángulos."""
        target = clean_target(values)
        bloqueo = None
        paso_posicion = self.step if posicion_fija else None
        if self.comprueba_geometria and self.measured is not None:
            partida = list(self.measured)
            if posicion_fija:
                while True:
                    try:
                        self.comprobar_destino(partida, target, paso=paso_posicion)
                        break
                    except Refused as exc:
                        if paso_posicion <= PASO_MINIMO_REGRESO_DEG:
                            bloqueo = str(exc)
                            break
                        paso_posicion = max(PASO_MINIMO_REGRESO_DEG, paso_posicion / 2.)
            else:
                try:
                    self.comprobar_destino(partida, target)
                except Refused as exc:
                    bloqueo = str(exc)
        return self._establecer_objetivo(target, desired, bloqueo, paso_posicion=paso_posicion)

    def _establecer_objetivo(self, target, desired, bloqueo=None, *, paso_posicion=None):
        with self.mutex:
            if self.busy:
                raise Refused('Hay un envío en curso: el objetivo no se cambia hasta que termine.')
            self.bloqueo_objetivo = bloqueo
            self.paso_posicion = paso_posicion
            self.target, self.desired, self.reachable = target, desired, True
            self.start = None   # el error en % se mide desde el inicio de la próxima orden
        return target

    def verification(self):
        with self.mutex:
            target, measured, desired, tool = self.target, self.measured, self.desired, self.tool
            abb, busy, reachable, start = self.abb, self.busy, self.reachable, self.start
            bloqueo = self.detalle_celda if self.solo_lectura else self.bloqueo_objetivo
            if self.vista_puntero is not None:
                bloqueo = 'Vista previa del puntero. Suelta para verificar el recorrido.'
        informe = verificacion.evaluar(target, measured, desired, tool, abb, busy, self.simulated, self.clock(),
                                       reachable, start)
        if informe and bloqueo:
            informe.update(envio_permitido=False, motivo=bloqueo)
        return informe

    def sync(self):
        with self.mutex:
            if self.busy:
                raise Refused('Hay un envío en curso.')
            if self.measured is None:
                raise Refused('Todavía no hay lectura del robot.')
            self.desired, self.reachable, self.start = None, True, None
            self.bloqueo_objetivo = None
            self.paso_posicion = None
            self.target = [min(hi, max(lo, v)) for v, (lo, hi) in zip(self.measured, BOUNDS)]
            return list(self.target)

    def send_axis(self, axis, value):
        if isinstance(axis, bool) or not isinstance(axis, int) or axis not in range(1, 7):
            raise Refused('El eje debe ser un entero entre 1 y 6.')
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise Refused('El valor del eje debe ser un número finito.')
        lo, hi = BOUNDS[axis - 1]
        if not lo <= value <= hi:
            raise Refused('Valor fuera de los límites del eje.')
        with self.mutex:
            if self.closed or self.busy or self.problems:
                raise Refused('El robot no está listo o hay un envío en curso.')
            self.busy, self.progress = True, ''
            self.cancel.clear()
            step = self.step
            self.worker = threading.Thread(target=self._run, args=(None, step, (axis - 1, float(value))),
                                           daemon=True, name='panel-envio')
            self.worker.start()

    def send(self, values, *, generacion_puntero=None, plan=None):
        target = clean_target(values)
        with self.mutex:
            same = self.target is not None and all(abs(a - b) < 1e-9 for a, b in zip(target, self.target))
        if plan is not None and (self.target is None or
                max(abs(a - b) for a, b in zip(target, self.target)) > .02):
            raise Refused('El destino cambió. Recalcular la trayectoria.')
        if not same:
            self.set_target(target)   # ángulos nuevos: se verifican como objetivo articular
        check = self.verification()
        if not check['envio_permitido']:
            raise Refused('Envío bloqueado por la verificación: ' + check['motivo'])
        with self.mutex:
            desde_puntero = generacion_puntero is not None
            if desde_puntero and (not self.seguimiento or self.generacion_puntero != generacion_puntero):
                raise Refused('Seguimiento desactivado.')
            if desde_puntero and (self.measured is None or
                    any(abs(a - b) > 180. for a, b in zip(target, self.measured))):
                raise Refused('El puntero requiere cambiar de vuelta articular. Revisa y confirma la rama en Inversa.')
            if self.closed or self.busy:
                raise Refused('Panel cerrado o hay un envío en curso.')
            if self.problems:
                raise Refused('El robot no está listo: ' + '; '.join(self.problems))
            self.busy, self.progress = True, ''
            self.start = None if self.measured is None else list(self.measured)
            self.cancel.clear()
            step = min(self.step, self.paso_posicion) if self.paso_posicion is not None else self.step
            if plan is not None:
                try:
                    self._validar_inicio_plan(plan, self.measured, self.state)
                except Refused:
                    self.busy = False
                    raise
            self.worker = threading.Thread(target=self._run, args=(target, step), kwargs={'plan': plan},
                                           daemon=True, name='panel-envio')
            self.worker.start()

    def _fresh_check(self, target, *, usar_pose_pedida=True):
        """Relee estado y brida con el bloqueo RWS; no confía en el sondeo visual."""
        state = self.mover.status()
        if self.require_auto and state.get('opmode') != 'AUTO':
            raise Refused('El panel real requiere modo AUTO.')
        problems = self.mover.ready(state)
        if problems:
            raise Refused('El robot no está listo: ' + '; '.join(problems))
        measured = clean_target(state['joints_deg'])
        read_at = self.clock()
        q, brida = verificacion.pose_controlador(self.mover)
        q = clean_target(q)
        if max(abs(a - b) for a, b in zip(q, measured)) > .02:
            raise Refused('La postura cambió durante la lectura de la brida.')
        deseada = self.desired if usar_pose_pedida else None
        check = verificacion.evaluar(target, measured, deseada, self.tool, (q, brida, read_at),
                                     False, self.simulated, self.clock())
        if not check['envio_permitido']:
            raise Refused('Verificación FK: ' + check['motivo'])
        with self.mutex:
            self.state, self.problems = state, []
            self.abb = (q, brida, read_at)
        return measured, check

    def _validar_inicio_plan(self, plan, medida, estado):
        if (not medida or not estado or self.tool != plan['herramienta'] or estado.get('pcVelPct') != plan['velocidad_pct'] or
                max(abs(a - b) for a, b in zip(medida, plan['q0_deg'])) > .02):
            raise Refused('Cambió la postura inicial, el punto de referencia o la velocidad. Recalcular la trayectoria.')

    def _run(self, target, step, axis=None, plan=None):
        try:
            with self.mover.lock:
                if axis is not None:
                    state = self.mover.status()
                    target = clean_target(state['joints_deg'])
                    target[axis[0]] = axis[1]
                    target = clean_target(target)
                    with self.mutex:
                        self.bloqueo_objetivo = None
                        self.paso_posicion = None
                        self.target, self.desired, self.reachable = list(target), None, True
                target = clean_target(target)
                measured, _ = self._fresh_check(target)
                if axis is not None and any(abs(a - b) > .02 for i, (a, b) in enumerate(zip(measured, target))
                                            if i != axis[0]):
                    raise Refused('La postura cambió antes del envío de un eje.')
                with self.mutex:
                    self.start = list(measured)
                state = self.mover.status()
                if plan is not None:
                    self._validar_inicio_plan(plan, state['joints_deg'], state)
                if state['opmode'] in ('MANR', 'MANF') and not self.mover.rmmp.granted:
                    self.say('Acceso remoto: pulsar «Conceder» en el FlexPendant.')
                    self.mover.ensure_rmmp(state)
                self.say('Envío → ' + ', '.join(f'{v:.2f}' for v in target))
                result = move_to(self.mover, [target, list(EXT)], step, self.timeout, echo=self._echo,
                                 cancel=self.cancel)
                final, check = self._fresh_check(target)
                robot = check['robot']
                if not robot or not robot['ok'] or robot['max_eje_deg'] > .02:
                    raise Refused('Llegada fuera de tolerancia articular o TCP.')
                self.say(f"Verificación tras la llegada: {robot['pos_mm']:.3f} mm / "
                         f"{robot['rot_deg']:.3f}°, dentro de tolerancia.")
                self.say('Error por eje: ' + ', '.join(
                    f"J{i} {m - g:+.3f}°" for i, (m, g) in enumerate(zip(final, target), 1)))
                self.say(f"LLEGADA confirmada por el robot (orden {result['seq']}), "
                         f"error máximo {robot['max_eje_deg']:.3f}°; TCP {robot['pos_mm']:.3f} mm / "
                         f"{robot['rot_deg']:.3f}°.")
        except Exception as exc:
            self.say(f'DETENIDO: {exc}')
        finally:
            with self.mutex:
                self.busy, self.progress = False, ''
            if not self.closed:
                self.poll()

    def cerrar(self, timeout=None):
        """Impide envíos nuevos, pide cancelar y espera el hilo; False si sigue activo."""
        deadline = None if timeout is None else time.monotonic() + timeout
        with self.mutex:
            self.closed = True
            self.cancel.set()
            worker = self.worker
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout)
        if worker is not None and worker.is_alive():
            return False
        # Una configuración de velocidad puede estar ejecutándose en el hilo que atiende órdenes.
        if deadline is None:
            acquired = self.mover.lock.acquire()
        else:
            acquired = self.mover.lock.acquire(timeout=max(0., deadline - time.monotonic()))
        if acquired:
            self.mover.lock.release()
        return acquired

    def _progress(self, text):
        with self.mutex:
            self.progress = text

    def _echo(self, line):
        line = line.strip()
        if line.startswith('Orden '):
            self._order = line.split(' →')[0]
            self._progress(self._order)
        elif line.startswith(('Recorrido', 'AVISO')):
            self.say(line)
        else:
            self._progress(getattr(self, '_order', 'Orden') + ' · ' + line.split(' | ', 1)[-1])

    def request_cancel(self):
        with self.mutex:
            if not self.busy:
                raise Refused('No hay ningún envío en curso.')
        self.cancel.set()
        self.say('Cancelación pedida: se detendrá al terminar la orden en curso. '
                 'Para parar YA: soltar el habilitador, Stop o paro de emergencia.')

    def set_step(self, value):
        value = self.clean_step(value)
        with self.mutex:
            self.step = value

    def set_speed(self, value):
        if self.solo_lectura:
            raise Refused(self.detalle_celda)
        maximo = self.mover.velocidad_max_pct
        if (isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or
                int(value) != value or not 1 <= value <= maximo):
            raise Refused(f'La velocidad debe ser un porcentaje entero entre 1 y {maximo:g}.')
        with self.mutex:
            if self.closed or self.busy:
                raise Refused('Panel cerrado o hay una operación en curso.')
            self.busy = True
        try:
            with self.mover.lock:
                with self.mutex:
                    if self.closed:
                        raise Refused('Panel cerrado.')
                state = self.mover.status()
                if not self.simulated and (state.get('module') != 'servidor_v4_auto' or state.get('opmode') != 'AUTO'):
                    raise Refused('La velocidad editable requiere V4 en AUTO.')
                result = self.mover.configurar_velocidad_v4(int(value))
                updated = self.mover.status()
                with self.mutex:
                    self.state = updated
            self.say(f'Velocidad confirmada: {result:g} % de vMax.')
            return result
        finally:
            with self.mutex:
                self.busy = False
            if not self.closed:
                self.poll()

    def finish(self):
        if self.solo_lectura:
            raise Refused(self.detalle_celda)
        with self.mutex:
            if self.busy:
                raise Refused('Hay un envío en curso.')
        with self.mover.lock:
            self.mover.finish()
        self.say('pcFin=1 enviado: ServidorPC termina en el robot.')
        self.poll()

    def solve(self, pose, quiet=False, *, puntero=False):
        """Pose → ángulos. La rama elegida pasa a ser el objetivo (vista previa); no envía nada.

        quiet=True no escribe en el registro (se usa mientras se arrastra el control de RViz)."""
        with self.mutex:
            if self.busy:
                raise Refused('Hay un envío en curso.')
            reference, tool = self.measured or self.target, self.tool
        if reference is None:
            raise Refused('Todavía no hay lectura del robot.')
        result = solve_pose(pose, reference, tool)
        candidatos = [row for row in result['ramas'] if row['usable']]
        if puntero:
            # Para el puntero solo hace falta certificar la mejor rama disponible.
            candidatos.sort(key=lambda row: (row['cambio_max'], row['costo']))
        if self.comprueba_geometria:
            for row in candidatos:
                try:
                    self.comprobar_destino(reference, row['q'])
                except Refused as exc:
                    row.update(usable=False, estado=str(exc))
                else:
                    if puntero:
                        break
        aptas = [row for row in candidatos if row['usable']]
        chosen = (next(iter(aptas), None) if puntero else
                  min(aptas, key=lambda row: (row['puesto'] or 99, row['costo']), default=None))
        result['elegida'] = chosen['rama'] if chosen else None
        if self.comprueba_geometria and not aptas:
            result['veredicto'] = 'Ninguna rama tiene un recorrido permitido para esta celda.'
        if chosen is not None:
            result['objetivo'] = self._establecer_objetivo(chosen['q'], list(result['pose']))
        else:
            with self.mutex:
                self.reachable = False   # se conserva el objetivo anterior, pero no se envía
        if quiet:
            pass
        elif chosen is not None:
            self.say('Cinemática inversa: rama {rama} ({brazo}, codo {codo}, {muneca}) → '.format(**chosen) +
                     ', '.join(f'{v:.2f}' for v in chosen['q']))
        else:
            self.say('Cinemática inversa: ' + result['veredicto'])
        return result

    def previsualizar_puntero(self, pose):
        """Actualiza solo el dibujo durante el arrastre. La orden conserva su validación propia."""
        with self.mutex:
            if self.busy or self.closed:
                raise Refused('El panel está ocupado.')
            referencia = self.vista_puntero or self.measured or self.target
            tool = self.tool
        if referencia is None:
            raise Refused('Todavía no hay lectura del robot.')
        result = solve_pose(pose, referencia, tool)
        rama = min((row for row in result['ramas'] if row['usable']),
                   key=lambda row: (row['cambio_max'], row['costo']), default=None)
        with self.mutex:
            if not self.busy and self.tool == tool:
                self.vista_puntero = None if rama is None else rama['q']

    def acabar_vista_puntero(self):
        with self.mutex:
            self.vista_puntero = None

    def objetivo_visual(self):
        with self.mutex:
            q = self.vista_puntero or self.target
            return None if q is None else list(q)

    def nudge(self, axis, delta):
        """Suma delta grados a un eje del objetivo (vista previa)."""
        with self.mutex:
            base = None if self.target is None else list(self.target)
        if base is None or axis not in range(6):
            raise Refused('Todavía no hay objetivo.')
        base[axis] += delta
        return self.set_target(base)

    def target_copy(self):
        with self.mutex:
            return None if self.target is None else list(self.target)

    def set_tool(self, tool):
        tool = clean_tool(tool)
        with self.mutex:
            if self.busy:
                raise Refused('Esperar a que termine la orden antes de cambiar la herramienta.')
            if tool != self.tool and self.desired is not None and self.target is not None:
                self.desired = pose_of(self.target, tool)   # la misma pose, vista desde el otro punto
            self.tool = tool
            self.vista_puntero = None

    def handle(self, action, body):
        if action == 'seguimiento':
            activo = body.get('valor')
            if not isinstance(activo, bool):
                raise Refused('Seguimiento requiere un booleano.')
            with self.mutex:
                if activo:
                    if (self.problems or self.busy or self.closed or self.measured_at is None
                            or self.clock() - self.measured_at > FRESH_S):
                        raise Refused('Se necesita una lectura reciente y un robot listo.')
                    self.bloqueo_objetivo = None
                    self.paso_posicion = None
                    self.target = clean_target(self.measured)
                    self.desired, self.reachable, self.start = None, True, None
                    self.generacion_puntero += 1
                self.seguimiento = activo
            return {}
        if action == 'objetivo':
            return {'objetivo': self.set_target(body.get('q'))}
        if action == 'ik':
            return self.solve(body.get('pose'))
        if action == 'posicion':
            name = body.get('valor')
            if name not in POSICIONES:
                raise Refused('Posición desconocida: usar «cero» o «reposo».')
            target = self.set_target(POSICIONES[name], posicion_fija=True)
            self.say(f'Objetivo = posición {name}: ' + ', '.join(f'{v:g}' for v in target) +
                     '. Revisar el robot naranja y pulsar «Enviar al robot».')
            return {'objetivo': target}
        if action == 'herramienta':
            self.set_tool(body.get('valor'))
            return {}
        if action == 'enviar':
            self.send(body.get('q'))
        elif action == 'enviar_eje':
            self.send_axis(body.get('eje'), body.get('valor'))
        elif action == 'cancelar':
            self.request_cancel()
        elif action == 'sincronizar':
            return {'objetivo': self.sync()}
        elif action == 'paso':
            self.set_step(body.get('valor'))
        elif action == 'velocidad':
            return {'velocidad_pct': self.set_speed(body.get('valor'))}
        elif action == 'terminar':
            self.finish()
        else:
            raise Refused('Acción desconocida.')
        return {}

    # ---------- salida ----------
    def fresh_measurement(self):
        with self.mutex:
            if self.measured is None or self.clock() - self.measured_at > FRESH_S:
                return None
            return list(self.measured)

    def snapshot(self):
        shot = self._snapshot()
        try:
            shot['verificacion'] = self.verification()
        except Exception as exc:  # el panel sigue funcionando aunque falle el modelo
            shot['verificacion'] = None
            shot['faltas'] = shot['faltas'] + [f'Verificación no disponible: {exc}']
        return shot

    def _snapshot(self):
        with self.mutex:
            state = self.state or {}
            editable = not self.solo_lectura and not self.closed and not self.busy and (self.simulated or
                (state.get('module') == 'servidor_v4_auto' and state.get('opmode') == 'AUTO'
                 and state.get('ctrlstate') == 'motoron' and state.get('execution') == 'running'
                 and state.get('rbActivo') == 1 and state.get('pcFin') == 0
                 and state.get('pcSeq') == state.get('rbSeq') and state.get('rbCodigo') in (0, 2)))
            age = None if self.measured_at is None else self.clock() - self.measured_at
            paso_objetivo = min(self.step, self.paso_posicion) if self.paso_posicion is not None else self.step
            orders = None
            if self.measured is not None and self.target is not None:
                worst = max(abs(a - b) for a, b in zip(self.measured, self.target))
                try:
                    clean_target(self.target)
                    orders = 0 if worst < .01 else len(split_path([self.measured, EXT], [self.target, EXT], paso_objetivo))
                except Refused:
                    pass  # Una lectura fuera del margen sigue siendo visible en RViz.
            code = state.get('rbCodigo')
            poses = {}
            for name, q in (('pose_medida', self.measured), ('pose_objetivo', self.target)):
                try:
                    poses[name] = None if q is None else pose_of(q, self.tool)
                except Exception:  # el panel de ángulos sigue funcionando sin el modelo
                    poses[name] = None
            for name, q in (('pose_tcp_medida', self.measured), ('pose_tcp_objetivo', self.target)):
                try:
                    poses[name] = None if q is None else pose_of(q, 'tcp')
                except Exception:
                    poses[name] = None
            return {**poses, 'celda': {'configurada': self.celda_medida, 'detalle': self.detalle_celda},
                    'seguimiento': self.seguimiento, 'herramienta': self.tool, 'simulado': self.simulated, 'modo': state.get('opmode'), 'motores': state.get('ctrlstate'),
                    'rapid': state.get('execution'), 'modulo': state.get('module'),
                    'servidor_activo': state.get('rbActivo') == 1,
                    'ultimo': None if code is None else CODES.get(int(code), str(code)),
                    'velocidad_pct': state.get('pcVelPct'), 'velocidad_editable': editable,
                    'velocidad_max_pct': self.mover.velocidad_max_pct,
                    'medido': self.measured, 'edad_s': age, 'objetivo': self.target, 'limites': BOUNDS,
                    'paso': self.step, 'paso_objetivo': paso_objetivo, 'paso_max': MAX_STEP_DEG,
                    'posiciones': POSICIONES, 'ordenes': orders, 'ocupado': self.busy,
                    'faltas': list(self.problems), 'listo': not self.problems and not self.busy,
                    'progreso': self.progress, 'registro': list(self.log)}
