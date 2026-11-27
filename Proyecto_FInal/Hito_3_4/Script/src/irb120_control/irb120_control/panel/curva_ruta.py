"""Interpolación articular monótona para reproducir rutas en simulación."""

from bisect import bisect_right
from math import copysign, inf, isfinite, nextafter
from numbers import Real


def _finito(valor):
    return isinstance(valor, Real) and not isinstance(valor, bool) and isfinite(valor)


def _tangente(anterior, siguiente):
    """Un cambio de sentido o una meseta requieren velocidad nula en el punto."""
    if anterior == 0 or siguiente == 0 or (anterior < 0) != (siguiente < 0):
        return 0.
    return copysign(min(abs(anterior), abs(siguiente)), anterior)


class CurvaRuta:
    """Hermite cúbica C1 que permanece en la caja articular de cada tramo.

    La secuencia incluye la postura de partida. `tiempos` tiene una marca por
    postura original, incluso si se repite. Los duplicados consecutivos se
    representan con el mismo instante y no crean tramos de duración cero.
    """

    def __init__(self, puntos, velocidad_deg_s):
        if not _finito(velocidad_deg_s) or velocidad_deg_s <= 0:
            raise ValueError('La velocidad de la ruta debe ser finita y positiva.')
        posturas, instantes, tiempos = [], [], []
        pendientes = []
        for valores in puntos:
            postura = tuple(valores)
            if len(postura) != 6 or not all(_finito(valor) for valor in postura):
                raise ValueError('Cada punto debe contener seis ángulos finitos.')
            postura = tuple(float(valor) for valor in postura)
            if not posturas:
                posturas.append(postura)
                instantes.append(0.)
            elif postura != posturas[-1]:
                diferencia = tuple(actual - previo for previo, actual in zip(posturas[-1], postura))
                # Con pendientes de extremo entre 0 y la pendiente del tramo,
                # la derivada Hermite alcanza como máximo 1,5 veces esa pendiente.
                duracion = max(map(abs, diferencia)) / velocidad_deg_s * 1.5
                siguiente = nextafter(instantes[-1] + duracion, inf)
                if not isfinite(siguiente) or duracion <= 0.:
                    raise ValueError('La duración del tramo no se puede representar.')
                transcurrido = siguiente - instantes[-1]
                pendientes.append(tuple(desplazamiento / transcurrido for desplazamiento in diferencia))
                posturas.append(postura)
                instantes.append(siguiente)
            tiempos.append(instantes[-1])
        if not posturas:
            raise ValueError('Falta la postura inicial de la ruta.')

        reposo = (0.,) * 6
        tangentes = [reposo]
        for anterior, siguiente in zip(pendientes, pendientes[1:]):
            tangentes.append(tuple(_tangente(a, b) for a, b in zip(anterior, siguiente)))
        if len(posturas) > 1:
            tangentes.append(reposo)
        self._posturas = posturas
        self._instantes = instantes
        self._tangentes = tangentes
        self.tiempos = tuple(tiempos)
        self.duracion = instantes[-1]

    def muestrear(self, t):
        """Devuelve seis ángulos en el instante indicado, en segundos."""
        if not _finito(t):
            raise ValueError('El tiempo de la ruta debe ser finito.')
        if t <= 0.:
            return list(self._posturas[0])
        if t >= self.duracion:
            return list(self._posturas[-1])
        i = bisect_right(self._instantes, t) - 1
        if t == self._instantes[i]:
            return list(self._posturas[i])
        duracion = self._instantes[i + 1] - self._instantes[i]
        u = (t - self._instantes[i]) / duracion
        h = u * u * (3. - 2. * u)
        peso_inicio = u * (1. - u) ** 2
        peso_fin = -u * u * (1. - u)
        muestra = []
        for a, b, ma, mb in zip(
                self._posturas[i], self._posturas[i + 1],
                self._tangentes[i], self._tangentes[i + 1]):
            angulo = a * (1. - h) + b * h + duracion * (peso_inicio * ma + peso_fin * mb)
            # Mantener la cota de seguridad incluso ante redondeo de coma flotante.
            muestra.append(max(min(a, b), min(max(a, b), angulo)))
        return muestra
