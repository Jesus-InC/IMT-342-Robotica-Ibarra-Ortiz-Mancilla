"""Barrido articular relativo con comprobación del TCP y de la brida del IRC5."""
import time

from irb120_control.panel.cinematica import pose_of
from irb120_control.panel.limites import EXT, clean_target
from irb120_control.panel.verificacion import evaluar, pose_controlador
from irb120_control.plan_fk import planificar
from irb120_control.rws_mover import ARRIVAL_DEG, Mover, Refused, move_to


class MoverAuto(Mover):
    def ready(self, state):
        problems = super().ready(state)
        if state['opmode'] != 'AUTO':
            problems.append('El ciclo automático requiere llave en AUTO.')
        return problems


def comprobar_estado(mover, simulado):
    state = mover.status()
    modo = 'SIMULADO' if simulado else 'AUTO'
    if state['opmode'] != modo:
        raise Refused(f"Se requiere modo {modo}. Modo actual: {state['opmode']}.")
    problems = mover.ready(state)
    if problems:
        raise Refused('; '.join(problems))
    return clean_target(state['joints_deg'])


def verificar(mover, objetivo, simulado):
    with mover.lock:
        inicio_lectura = time.monotonic()
        q, brida = pose_controlador(mover)
        medida = comprobar_estado(mover, simulado)
    q = clean_target(q)
    if max(abs(a - b) for a, b in zip(q, medida)) > ARRIVAL_DEG:
        raise Refused('El brazo cambió de postura durante la lectura de la brida.')
    informe = evaluar(objetivo, medida, None, 'tcp', abb=(q, brida, inicio_lectura), simulated=simulado)
    if not informe['envio_permitido']:
        raise Refused(informe['motivo'])
    return informe


def exigir_llegada(informe):
    error = informe['robot']
    if not error['ok'] or error['max_eje_deg'] > ARRIVAL_DEG:
        raise Refused(f"Postura fuera de tolerancia: {error['max_eje_deg']:.4f}° por eje, "
                      f"TCP {error['pos_mm']:.4f} mm / {error['rot_deg']:.4f}°.")


def ejecutar(mover, amplitud, ejes, *, simulado=False, echo=print, paso=5., timeout=120.):
    inicio = comprobar_estado(mover, simulado)
    plan = planificar(inicio, amplitud, ejes)
    mover.comprobar_recorrido([inicio] + [objetivo for _, objetivo in plan])
    echo('Postura inicial J1–J6 (°): ' + ' '.join(f'{a:.3f}' for a in inicio))
    # Calcular el modelo antes de abrir la ventana de muestreo del controlador.
    poses = [pose_of(objetivo, 'tcp') for _, objetivo in plan]
    anterior = inicio
    for i, ((nombre, objetivo), pose) in enumerate(zip(plan, poses), 1):
        exigir_llegada(verificar(mover, anterior, simulado))
        echo(f'[{i}/{len(plan)}] {nombre} | J1–J6 (°): ' + ' '.join(f'{a:.3f}' for a in objetivo))
        echo('  TCP objetivo XYZ (mm), RPY (°): ' + ' '.join(f'{v:.3f}' for v in pose))
        move_to(mover, [objetivo, EXT], step=paso, timeout=timeout, echo=echo)
        informe = verificar(mover, objetivo, simulado)
        exigir_llegada(informe)
        error = informe['robot']
        echo(f"  Llegada: error TCP {error['pos_mm']:.3f} mm / {error['rot_deg']:.3f}°"
             f" | error máximo articular {error['max_eje_deg']:.4f}°")
        if not simulado:
            mover.record(event='llegada_fk', punto=nombre, objetivo_deg=objetivo, pose_tcp=pose,
                         error_tcp_mm=error['pos_mm'], error_tcp_deg=error['rot_deg'],
                         error_eje_deg=error['max_eje_deg'], brida_abb=informe['controlador'])
        anterior = objetivo
    return len(plan)
