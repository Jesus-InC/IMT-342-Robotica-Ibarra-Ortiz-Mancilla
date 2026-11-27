"""Condiciones del ensayo físico limitado de J6."""
from dataclasses import replace

from .rws_j6 import Refused


# Postura fotografiada y comprobada el 23/11/2026. Solo J6 gira durante el
# ensayo, así que base, hombro y codo permanecen en esta configuración.
POSTURA_J1_A_J5 = (-22.742, .735, 13.041, -61.007, -26.819)
TOLERANCIA_INICIO_DEG = .5
AMPLITUD_MAXIMA_DEG = 1.


def validar(celda, ejes, amplitud, articulaciones):
    """Devuelve una celda temporal habilitada para el único ciclo J6 permitido."""
    if list(ejes) != [6] or not 0 < amplitud <= AMPLITUD_MAXIMA_DEG:
        raise Refused('El ensayo restringido admite únicamente J6 con amplitud mayor que 0 y hasta 1°.')
    if len(articulaciones) != 6 or any(abs(leida - esperada) > TOLERANCIA_INICIO_DEG
                                       for leida, esperada in zip(articulaciones[:5], POSTURA_J1_A_J5)):
        raise Refused('La postura actual no coincide con la postura validada para el ensayo restringido de J6.')
    if celda.margen_mm != 50 or tuple(celda.error_articular_deg or ()) != (1.,) * 6:
        raise Refused('El ensayo restringido requiere margen de 50 mm y tolerancia de 1° por eje.')
    return replace(celda, medida=True)
