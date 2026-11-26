"""Recorrido articular de la demostración de cinemática directa."""

import math

from irb120_control.panel.limites import clean_target
from irb120_control.rws_j6 import Refused
from irb120_control.rws_mover import ARRIVAL_DEG


def planificar(inicio, amplitud, ejes):
    """Devuelve las metas validadas (nombre, ángulos en grados) para los ejes 1–6 indicados."""
    origen = clean_target(inicio)
    minimo = 2 * ARRIVAL_DEG
    if (
        isinstance(amplitud, bool)
        or not isinstance(amplitud, (int, float))
        or not math.isfinite(amplitud)
        or amplitud <= minimo
    ):
        raise Refused(f'La amplitud debe ser un número finito mayor que {minimo:g}°.')

    ejes = tuple(ejes)
    if not ejes or any(type(eje) is not int or eje not in range(1, 7) for eje in ejes):
        raise Refused('Seleccionar uno o más ejes del 1 al 6.')
    if len(ejes) != len(set(ejes)):
        raise Refused('Cada eje puede aparecer una sola vez.')

    plan = []
    for eje in ejes:
        for desplazamiento in (amplitud, -amplitud, 0):
            nombre = f'J{eje} {desplazamiento:+g}°' if desplazamiento else f'J{eje} origen'
            objetivo = origen.copy()
            objetivo[eje - 1] += desplazamiento
            try:
                plan.append((nombre, clean_target(objetivo)))
            except Refused as exc:
                raise Refused(f'{nombre}: {exc}') from exc
    return plan
