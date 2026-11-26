"""Barrido conservador de las cajas del robot contra la estructura, en mm."""
from dataclasses import dataclass
from functools import lru_cache
from itertools import product
from math import cos, sin
from numbers import Real
from struct import unpack_from
from xml.etree import ElementTree as ET

import numpy as np

from .celda import CeldaInsegura


NOMBRES = ('base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'tool0')
_STL = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('atributo', '<u2')])
_SIGNOS = np.array(list(product((-1., 1.), repeat=3)))
_MAX_CAJAS_POR_TRAMO = 1023  # Agotado el presupuesto se rechaza por incertidumbre.


@dataclass(frozen=True)
class Modelo:
    origenes: tuple
    limites_deg: np.ndarray
    inferior: np.ndarray
    superior: np.ndarray
    vertices: tuple


def _vertices(path):
    datos = path.read_bytes()
    if len(datos) < 84:
        raise ValueError(f'STL incompleto: {path.name}')
    n, = unpack_from('<I', datos, 80)
    if not n or 84 + 50 * n != len(datos):
        raise ValueError(f'STL con longitud inválida: {path.name}')
    vertices = np.frombuffer(datos, _STL, offset=84)['vertices'].reshape(-1, 3).astype(float) * 1000.
    if not np.isfinite(vertices).all():
        raise ValueError(f'STL con vértices no finitos: {path.name}')
    return vertices


@lru_cache(maxsize=1)
def _modelo():
    from irb120_conexion.rutas import PACKAGE
    from irb120_hito1.kinematics.urdf_chain import load_joints, _joint_transform
    ruta = PACKAGE / 'urdf/irb120.urdf'
    raiz = ET.parse(ruta).getroot()
    juntas = load_joints(ruta)
    origenes, limites, inferior, superior, vertices_modelo = [], [], [], [], []
    # En este URDF las mallas ya están expresadas en el marco móvil, sin escala ni offset.
    # Si cambia la convención, rechazar hasta que se valide la nueva geometría.
    for etapa, nombre in enumerate(NOMBRES):
        eslabones = raiz.findall(f"link[@name='{nombre}']")
        if len(eslabones) != 1:
            raise ValueError(f'Eslabón ausente o duplicado: {nombre}')
        vertices = []
        for tipo in ('visual', 'collision'):
            piezas = eslabones[0].findall(tipo)
            archivo = f'meshes/{tipo}/{nombre}.stl'
            if len(piezas) != 1 or piezas[0].find('origin') is not None:
                raise ValueError(f'Geometría {tipo} inesperada en {nombre}')
            malla = piezas[0].find('geometry/mesh')
            if malla is None or malla.attrib != {'filename': 'package://irb120_hito1/' + archivo}:
                raise ValueError(f'Malla o escala inesperada en {nombre}')
            vertices.append(_vertices(PACKAGE / archivo))
        # La unión de mallas visual y de colisión conserva las cotas de ambos
        # modelos. Quitar repetidos reduce el coste de sus proyecciones.
        puntos = np.unique(np.concatenate(vertices), axis=0)
        vertices_modelo.append(puntos)
        inferior.append(puntos.min(axis=0))
        superior.append(puntos.max(axis=0))
        if not (superior[-1] > inferior[-1]).all():
            raise ValueError(f'Envolvente degenerada en {nombre}')
        if etapa:
            junta = juntas[nombre]
            if (junta.name != f'joint_{etapa}' or junta.joint_type != 'revolute'
                    or junta.parent != NOMBRES[etapa - 1] or not np.array_equal(junta.axis, [0., 0., 1.])):
                raise ValueError(f'Cadena del IRB 120 inesperada en {nombre}')
            origen = _joint_transform(junta, 0.)
            origen[:3, 3] *= 1000.
            limite = raiz.find(f"joint[@name='{junta.name}']/limit")
            if limite is None or not np.isfinite(origen).all():
                raise ValueError(f'Junta incompleta: {junta.name}')
            origenes.append(origen)
            limites.append([float(limite.attrib[k]) for k in ('lower', 'upper')])
    limites = np.rad2deg(limites)
    if not np.isfinite(limites).all() or not (limites[:, 0] < limites[:, 1]).all():
        raise ValueError('Límites de posición inválidos en el URDF.')
    return Modelo(tuple(origenes), limites, np.array(inferior), np.array(superior), tuple(vertices_modelo))


def _marcos(modelo, q_rad):
    marco = np.eye(4)
    marcos = [marco]
    for origen, angulo in zip(modelo.origenes, q_rad, strict=True):
        giro = np.eye(4)
        c, s = cos(angulo), sin(angulo)
        giro[:2, :2] = ((c, -s), (s, c))
        marco = marco @ origen @ giro
        marcos.append(marco)
    return np.array([*marcos, marco])  # la herramienta comparte el marco de tool0


class _Barrido:
    def __init__(self, celda, modelo):
        self.celda = celda
        self.modelo = modelo
        self.nombres = NOMBRES
        a, b = modelo.inferior, modelo.superior
        self.vertices = list(modelo.vertices)
        if celda.herramienta is not None:
            self.nombres = (*NOMBRES, celda.herramienta.nombre)
            a = np.vstack((a, celda.herramienta.min_mm))
            b = np.vstack((b, celda.herramienta.max_mm))
            centro = (np.array(celda.herramienta.min_mm) + celda.herramienta.max_mm) / 2.
            semilado = (np.array(celda.herramienta.max_mm) - celda.herramienta.min_mm) / 2.
            self.vertices.append(centro + _SIGNOS * semilado)
        self.centros = (a + b) / 2.
        self.semilados = (b - a) / 2.
        self.min_obs = np.array([o.min_mm for o in celda.obstaculos])
        self.max_obs = np.array([o.max_mm for o in celda.obstaculos])
        self.centros_obs = (self.min_obs + self.max_obs) / 2.
        self.semilados_obs = (self.max_obs - self.min_obs) / 2.
        self.pares_fijos = [o.apoyo_base or o.revision_base_fija for o in celda.obstaculos]
        self.primero, self.segundo = np.triu_indices(len(self.nombres), k=2)
        self.ejes_pares = np.arange(6) >= self.primero[:, None]
        self.error_rad = np.deg2rad(celda.error_articular_deg)
        # radio[k,j] acota la distancia de TODO punto del cuerpo k al eje j en
        # cualquier postura: distancia al origen de k más longitudes de la cadena intermedia.
        esquinas = self.centros[:, None, :] + self.semilados[:, None, :] * _SIGNOS
        radios_locales = np.linalg.norm(esquinas, axis=2).max(axis=1)
        longitudes = np.array([np.linalg.norm(t[:3, 3]) for t in modelo.origenes])
        self.radios = np.zeros((len(self.nombres), 6))
        for k in range(1, len(self.nombres)):
            etapa = min(k, 6)
            for j in range(etapa):
                self.radios[k, j] = radios_locales[k] + longitudes[j + 1:etapa].sum()

    def _holguras(self, marcos):
        """Cota inferior de distancia, con proyección exacta cuando la caja no certifica."""
        rot = marcos[:, :3, :3]
        abs_rot = np.abs(rot)
        centros = marcos[:, :3, 3] + np.einsum('bij,bj->bi', rot, self.centros)
        delta = self.centros_obs[None, :, :] - centros[:, None, :]
        semilados_mundo = np.einsum('bij,bj->bi', abs_rot, self.semilados)
        huecos_mundo = np.abs(delta) - semilados_mundo[:, None, :] - self.semilados_obs
        delta_local = np.einsum('bij,boi->boj', rot, delta)
        semilados_obs_local = np.einsum('bij,oi->boj', abs_rot, self.semilados_obs)
        huecos_local = np.abs(delta_local) - self.semilados[:, None, :] - semilados_obs_local
        holguras = np.maximum(huecos_mundo.max(axis=2), huecos_local.max(axis=2))
        # Una caja orientada puede contener esquinas vacías de la malla. Cuando
        # esa aproximación no demuestra el margen, proyectar los vértices reales
        # sobre X/Y/Z. Una separación positiva por cualquiera de esos ejes sigue
        # siendo una cota inferior válida de la distancia. La reserva angular del
        # barrido se aplica después y permanece sin cambios.
        dudosos = holguras <= self.celda.margen_mm + 1.e-6
        dudosos[0, self.pares_fijos] = False
        for cuerpo in np.flatnonzero(dudosos.any(axis=1)):
            puntos = self.vertices[cuerpo] @ rot[cuerpo].T + marcos[cuerpo, :3, 3]
            inferior = puntos.min(axis=0)
            superior = puntos.max(axis=0)
            separacion = np.maximum(self.min_obs - superior, inferior - self.max_obs).max(axis=1)
            holguras[cuerpo, dudosos[cuerpo]] = np.maximum(
                holguras[cuerpo, dudosos[cuerpo]], separacion[dudosos[cuerpo]])
        if not np.isfinite(holguras).all():
            raise CeldaInsegura('No se pudo calcular una distancia finita.')
        # La placa de apoyo y los pares fijos revisados en la celda no forman
        # parte del barrido. Desde link_1 se comprueban todos los obstáculos.
        holguras[0, self.pares_fijos] = np.inf
        return holguras

    def _holguras_pares(self, marcos, umbral):
        """Proyecta todos los pares de cajas sobre los mismos 15 ejes SAT."""
        rot = marcos[:, :3, :3].transpose(0, 2, 1)
        primero, segundo = rot[self.primero], rot[self.segundo]
        cruzados = np.cross(primero[:, :, None], segundo[:, None, :]).reshape(-1, 9, 3)
        ejes = np.concatenate((primero, segundo, cruzados), axis=1)
        normas = np.linalg.norm(ejes, axis=2)
        validos = normas > 1.e-8
        ejes = (ejes / np.where(validos, normas, 1.)[:, :, None]).transpose(0, 2, 1)
        rot_i, rot_j = primero @ ejes, segundo @ ejes
        pos_i = np.einsum('pi,pia->pa', marcos[self.primero, :3, 3], ejes)
        pos_j = np.einsum('pi,pia->pa', marcos[self.segundo, :3, 3], ejes)
        diferencia = (pos_j + np.einsum('pi,pia->pa', self.centros[self.segundo], rot_j)
                      - pos_i - np.einsum('pi,pia->pa', self.centros[self.primero], rot_i))
        separacion = (np.abs(diferencia)
                      - np.einsum('pi,pia->pa', self.semilados[self.primero], np.abs(rot_i))
                      - np.einsum('pi,pia->pa', self.semilados[self.segundo], np.abs(rot_j)))
        cajas = np.where(validos, separacion, -np.inf).max(axis=1)
        for par in np.flatnonzero(cajas <= umbral):
            i, j = self.primero[par], self.segundo[par]
            columnas = validos[par]
            # Cada fila contiene una proyección completa y su reducción contigua.
            puntos_i = rot_i[par][:, columnas].T @ self.vertices[i].T
            puntos_j = rot_j[par][:, columnas].T @ self.vertices[j].T
            delta = pos_j[par, columnas] - pos_i[par, columnas]
            cajas[par] = np.maximum(puntos_j.min(axis=1) - puntos_i.max(axis=1) + delta,
                                    puntos_i.min(axis=1) - puntos_j.max(axis=1) - delta).max()
        return cajas

    def _internas(self, marcos, por_eje, margen):
        plano = self.celda.plano_montaje_z_mm
        if plano is not None:
            eje_z = marcos[:, 2, :3]
            cota = (marcos[:, 2, 3] + np.einsum('bi,bi->b', self.centros, eje_z)
                    - np.einsum('bi,bi->b', self.semilados, np.abs(eje_z)) - plano)
            reservas = por_eje.copy()
            reservas[:, 0] = 0.  # J1 gira sobre Z y no modifica la altura.
            for i in range(1, len(self.nombres)):
                distancia = cota[i]
                if distancia <= margen + reservas[i].sum():
                    distancia = (self.vertices[i] @ eje_z[i]).min() + marcos[i, 2, 3] - plano
                yield f'{self.nombres[i]} y plano de montaje', distancia, reservas[i]
        if self.celda.autocolision:
            # Los primeros i giros se aplican a ambos cuerpos por igual.
            reservas = por_eje[self.segundo] * self.ejes_pares
            distancias = self._holguras_pares(marcos, margen + reservas.sum(axis=1))
            for i, j, distancia, reserva in zip(self.primero, self.segundo, distancias, reservas):
                yield f'autocolisión entre {self.nombres[i]} y {self.nombres[j]}', distancia, reserva

    def tramo(self, inicio, fin, indice):
        # Analizamos TODA la caja articular, independientemente de la sincronía de
        # los ejes. Añadimos la desviación angular medida a ambos extremos de cada eje.
        problema = self._comprobar_caja(tuple(np.minimum(inicio, fin)), tuple(np.maximum(inicio, fin)))
        if problema:
            raise CeldaInsegura(f'Tramo {indice}: {problema}')

    @lru_cache(maxsize=512)
    def _comprobar_caja(self, inferior, superior):
        # Reutiliza únicamente cajas idénticas de esta misma geometría y tolerancia.
        pendientes = [(np.array(inferior) - self.error_rad, np.array(superior) + self.error_rad)]
        margen = self.celda.margen_mm + 1.e-6  # redondeo de operaciones en mm
        for _ in range(_MAX_CAJAS_POR_TRAMO):
            a, b = pendientes.pop()
            centro, semiancho = (a + b) / 2., (b - a) / 2.
            marcos = _marcos(self.modelo, centro)[:len(self.nombres)]
            distancia = self._holguras(marcos)
            # La longitud del arco barrido por cada punto es <= R * |delta_q|.
            # Sumar las contribuciones cubre el cambio simultáneo de todas las juntas.
            por_eje = self.radios * semiancho
            incertidumbre = np.zeros(6)
            for nombre, holgura, reserva_interna in self._internas(marcos, por_eje, margen):
                if holgura <= margen:
                    return f'margen insuficiente ({nombre}).'
                if holgura - margen <= reserva_interna.sum():
                    incertidumbre = np.maximum(incertidumbre, reserva_interna)
            reserva = distancia - margen - por_eje.sum(axis=1)[:, None]
            if (distancia <= margen).any():
                cuerpo, obst = np.unravel_index(np.argmin(distancia), distancia.shape)
                return ('posible contacto o margen insuficiente entre '
                        f'{self.nombres[cuerpo]} y {self.celda.obstaculos[obst].nombre}.')
            if (reserva <= 0.).any():
                cuerpos_dudosos = (reserva <= 0.).any(axis=1)
                incertidumbre = np.maximum(incertidumbre, por_eje[cuerpos_dudosos].max(axis=0))
            if incertidumbre.any():
                eje = int(incertidumbre.argmax())
                izq, der = b.copy(), a.copy()
                izq[eje] = der[eje] = centro[eje]
                pendientes.extend(((a, izq), (der, b)))
            if not pendientes:
                return
        return ('no se pudo demostrar la separación con la estructura o entre eslabones '
                'en todo el barrido articular.')


@lru_cache(maxsize=8)
def _barrido(celda):
    return _Barrido(celda, _modelo())


def comprobar(celda, posiciones_deg):
    try:
        with np.errstate(over='raise', invalid='raise'):
            modelo = _modelo()
            barrido = _barrido(celda)
            posturas = []
            for valores in posiciones_deg:
                valores = tuple(valores)
                if len(valores) != 6 or any(isinstance(x, (bool, np.bool_)) or not isinstance(x, Real)
                                           for x in valores):
                    raise CeldaInsegura('Se requieren seis ángulos numéricos por postura en grados.')
                q = np.asarray(valores, dtype=float)
                limites = modelo.limites_deg
                if (not np.isfinite(q).all() or (q < limites[:, 0] - 1.e-6).any()
                        or (q > limites[:, 1] + 1.e-6).any()):
                    raise CeldaInsegura('La postura contiene un valor no finito o fuera del rango del IRB 120.')
                posturas.append(np.deg2rad(q))
            if not posturas:
                raise CeldaInsegura('Falta la postura inicial medida.')
            destino = posturas[-1]
            barrido.tramo(destino, destino, len(posturas) - 1)
            for indice, (inicio, fin) in enumerate(zip(posturas, posturas[1:]), start=1):
                barrido.tramo(inicio, fin, indice)
    except CeldaInsegura:
        raise
    except (OSError, ET.ParseError, ImportError, KeyError, ValueError, TypeError, ArithmeticError) as exc:
        raise CeldaInsegura(f'No se pudo verificar la geometría del recorrido: {exc}') from exc
