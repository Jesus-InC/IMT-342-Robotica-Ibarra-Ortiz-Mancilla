"""Geometría medida de la celda del IRB 120. Unidades de entrada: mm y grados."""
from dataclasses import dataclass
from math import isfinite
from pathlib import Path

import yaml


class CeldaInsegura(ValueError):
    """La geometría, el estado de medición o el recorrido impiden autorizar movimiento."""


@dataclass(frozen=True)
class Caja:
    nombre: str
    min_mm: tuple
    max_mm: tuple
    apoyo_base: bool = False
    revision_base_fija: bool = False


@dataclass(frozen=True)
class Celda:
    medida: bool
    margen_mm: float | None
    error_articular_deg: tuple | None
    herramienta: Caja | None
    obstaculos: tuple
    velocidad_max_pct: int = 8
    plano_montaje_z_mm: float | None = None
    autocolision: bool = False

    @property
    def modelo_disponible(self):
        return bool(self.obstaculos and self.margen_mm is not None and self.error_articular_deg is not None)

    def comprobar_trayectoria(self, posiciones_deg):
        """Comprueba desde la postura inicial real por cada consigna absoluta, en orden."""
        if not self.medida:
            raise CeldaInsegura('Celda sin medir: completar y verificar config/celda.yaml antes de mover.')
        from .envolventes import comprobar
        comprobar(self, posiciones_deg)


class _YamlUnico(yaml.SafeLoader):
    """Evita que una segunda clave YAML sobrescriba silenciosamente una medición."""

    def construct_mapping(self, node, deep=False):
        claves = set()
        for clave, _ in node.value:
            nombre = self.construct_object(clave, deep=deep)
            if not isinstance(nombre, str) or nombre in claves:
                raise CeldaInsegura(f'Clave inválida o repetida en celda.yaml: {nombre!r}.')
            claves.add(nombre)
        return super().construct_mapping(node, deep)


def _campos(valor, requeridos, opcionales=()):
    if not isinstance(valor, dict) or not set(requeridos) <= valor.keys() <= set(requeridos) | set(opcionales):
        raise CeldaInsegura('Campos de geometría no válidos. Se requieren: ' + ', '.join(requeridos))


def _numero(valor, campo):
    if type(valor) not in (int, float) or not isfinite(valor):
        raise CeldaInsegura(f'{campo} debe contener números finitos.')
    return float(valor)


def _vector(valor, n, campo):
    if not isinstance(valor, list) or len(valor) != n:
        raise CeldaInsegura(f'{campo} requiere {n} números.')
    return tuple(_numero(x, campo) for x in valor)


def _caja(valor, es_herramienta=False):
    _campos(valor, ('nombre', 'min_mm', 'max_mm'),
            () if es_herramienta else ('apoyo_base', 'revision_base_fija'))
    nombre = valor['nombre']
    if not isinstance(nombre, str) or not nombre.strip():
        raise CeldaInsegura('Cada caja requiere un nombre.')
    inferior = _vector(valor['min_mm'], 3, 'min_mm')
    superior = _vector(valor['max_mm'], 3, 'max_mm')
    if any(a >= b for a, b in zip(inferior, superior)):
        raise CeldaInsegura(f'{nombre}: min_mm debe ser menor que max_mm en los tres ejes.')
    apoyo = valor.get('apoyo_base', False)
    if type(apoyo) is not bool or (apoyo and superior[2] != 0):
        raise CeldaInsegura(f'{nombre}: apoyo_base solo admite la placa cuya cara superior es Z=0 en base_link.')
    revision = valor.get('revision_base_fija', False)
    if type(revision) is not bool:
        raise CeldaInsegura(f'{nombre}: revision_base_fija debe ser booleana.')
    return Caja(nombre.strip(), inferior, superior, apoyo_base=apoyo, revision_base_fija=revision)


def cargar_celda(ruta=None):
    """Carga una sola instantánea. La plantilla incompleta permite visualizar y bloquea el envío."""
    if ruta is None:
        from irb120_conexion.rutas import PROJECT
        if PROJECT is None:
            raise CeldaInsegura('No se localizó el proyecto que contiene config/celda.yaml.')
        ruta = PROJECT / 'src/irb120_control/config/celda.yaml'
    try:
        datos = yaml.load(Path(ruta).read_text(encoding='utf-8'), Loader=_YamlUnico)
        _campos(datos, ('version', 'marco', 'medida', 'margen_mm', 'error_articular_deg',
                        'herramienta_tool0', 'obstaculos'),
                ('velocidad_max_pct', 'plano_montaje_z_mm', 'autocolision'))
        if type(datos['version']) is not int or datos['version'] != 1 or datos['marco'] != 'base_link':
            raise CeldaInsegura('Se requiere versión 1 y marco base_link.')
        medida = datos['medida']
        if type(medida) is not bool or not isinstance(datos['obstaculos'], list):
            raise CeldaInsegura('medida debe ser booleana y obstaculos debe ser una lista.')
        obstaculos = tuple(_caja(x) for x in datos['obstaculos'])
        if len({x.nombre for x in obstaculos}) != len(obstaculos) or sum(x.apoyo_base for x in obstaculos) > 1:
            raise CeldaInsegura('Se requieren nombres únicos y como máximo una placa de montaje.')
        margen = datos['margen_mm']
        if margen is not None:
            margen = _numero(margen, 'margen_mm')
            if margen <= 0:
                raise CeldaInsegura('margen_mm debe ser positivo.')
        error = datos['error_articular_deg']
        if error is not None:
            error = _vector(error, 6, 'error_articular_deg')
            if min(error) <= 0:
                raise CeldaInsegura('Cada cota de error articular debe ser positiva.')
        herramienta = datos['herramienta_tool0']
        brida_libre = herramienta == {'montaje': 'brida_libre'}
        if brida_libre:
            herramienta = None
        elif herramienta is not None:
            herramienta = _caja(herramienta, es_herramienta=True)
        if medida and (not obstaculos or margen is None or error is None or (herramienta is None and not brida_libre)):
            raise CeldaInsegura('Se requieren obstáculos medidos, montaje de brida declarado y ambos márgenes.')
        velocidad = datos.get('velocidad_max_pct', 8)
        if type(velocidad) is not int or not 1 <= velocidad <= 100:
            raise CeldaInsegura('velocidad_max_pct debe ser un entero entre 1 y 100.')
        plano = datos.get('plano_montaje_z_mm')
        if plano is not None:
            plano = _numero(plano, 'plano_montaje_z_mm')
        autocolision = datos.get('autocolision', False)
        if type(autocolision) is not bool:
            raise CeldaInsegura('autocolision debe ser booleana.')
        return Celda(medida, margen, error, herramienta, obstaculos, velocidad_max_pct=velocidad,
                     plano_montaje_z_mm=plano, autocolision=autocolision)
    except (OSError, UnicodeError, yaml.YAMLError, OverflowError, RecursionError) as exc:
        raise CeldaInsegura(f'Geometría de celda inutilizable ({ruta}): {exc}') from exc


def main():
    try:
        celda = cargar_celda()
    except CeldaInsegura as exc:
        print(f'Configuración inválida: {exc}')
        return 2
    if not celda.medida:
        if celda.modelo_disponible:
            print(f'Modelo preliminar: {len(celda.obstaculos)} obstáculos en base_link y margen de '
                  f'{celda.margen_mm:g} mm para simulación.')
        print('Validación física de la estructura pendiente. Panel físico de solo lectura; ciclo bloqueado.')
        return 3
    print(f'Geometría configurada: {len(celda.obstaculos)} obstáculos en base_link, margen {celda.margen_mm:g} mm.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
