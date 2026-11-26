"""Cajas medidas de la celda y línea del TCP del perfil LSPB, en base_link."""
from xml.etree.ElementTree import ParseError

import numpy as np
from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

TOPICO_ESCENA = '/irb120/panel/escena'
MALLA_PINZA = 'package://irb120_hito1/meshes/visual/gripper_link.stl'


def _marcador(ns, ident, tipo):
    marcador = Marker()
    marcador.header.frame_id = 'base_link'
    marcador.ns, marcador.id, marcador.type = ns, ident, tipo
    marcador.action = Marker.ADD
    marcador.pose.orientation.w = 1.
    return marcador


def _marcas_holgura_base(celda):
    """Señala un par de puntos del CAD dentro del margen para cotejarlo en la celda."""
    from irb120_control.envolventes import _modelo

    try:
        vertices = _modelo().vertices[0]  # La base fija coincide con base_link.
    except (OSError, ValueError, ImportError, KeyError, ParseError):
        return []  # El diagnóstico visual es opcional si no se puede leer el CAD.

    distancia = celda.margen_mm
    cercano = None
    for caja in celda.obstaculos:
        puntos_tubo = np.clip(vertices, caja.min_mm, caja.max_mm)
        distancias = np.linalg.norm(vertices - puntos_tubo, axis=1)
        indice = distancias.argmin()
        if distancias[indice] < distancia:
            distancia = distancias[indice]
            cercano = caja.nombre, vertices[indice], puntos_tubo[indice]
    if cercano is None:
        return []

    nombre, base, tubo = cercano
    grupo = 'Holgura de la base (CAD)'
    extremos = _marcador(grupo, 0, Marker.SPHERE_LIST)
    extremos.scale.x = extremos.scale.y = extremos.scale.z = .014
    extremos.points = [Point(x=x / 1000., y=y / 1000., z=z / 1000.) for x, y, z in (base, tubo)]
    etiqueta = _marcador(grupo, 1, Marker.TEXT_VIEW_FACING)
    x, y, z = (base + tubo) / 2000.
    etiqueta.pose.position = Point(x=x, y=y, z=z + .05)
    etiqueta.scale.z = .025
    etiqueta.text = f'Base fija / {nombre.replace("_", " ")}: {distancia:.1f} mm en CAD'
    for figura in (extremos, etiqueta):
        figura.color.r, figura.color.g, figura.color.b, figura.color.a = 1., .35, .2, 1.
    return [extremos, etiqueta]


def construir_escena(celda, plan, herramienta='brida'):
    """Cada mensaje reconstruye la escena completa para RViz, incluido al volver a abrirlo."""
    borrar = _marcador('', 0, Marker.CUBE)
    borrar.action = Marker.DELETEALL
    marcadores = [borrar]
    if herramienta == 'tcp':
        for indice, (gemelo, color) in enumerate((
                ('medido', (.42, .42, .40, 1.)), ('objetivo', (1., .5, .05, .45)))):
            pinza = _marcador('Herramienta TCP', indice, Marker.MESH_RESOURCE)
            pinza.header.frame_id = f'{gemelo}/gripper_link'
            pinza.mesh_resource = MALLA_PINZA
            pinza.frame_locked = True
            pinza.scale.x = pinza.scale.y = pinza.scale.z = 1.
            pinza.color.r, pinza.color.g, pinza.color.b, pinza.color.a = color
            marcadores.append(pinza)
    if celda is not None:
        grupo = 'Estructura medida' if celda.medida else 'Estructura preliminar'
        for indice, caja in enumerate(celda.obstaculos):
            objeto = _marcador(grupo, indice, Marker.CUBE)
            for eje, minimo, maximo in zip('xyz', caja.min_mm, caja.max_mm):
                setattr(objeto.pose.position, eje, (maximo + minimo) / 2000.)
                setattr(objeto.scale, eje, (maximo - minimo) / 1000.)
            objeto.color.r, objeto.color.g, objeto.color.b, objeto.color.a = .15, .52, .8, .45
            marcadores.append(objeto)
        if not celda.medida and celda.obstaculos and celda.margen_mm is not None:
            marcadores.extend(_marcas_holgura_base(celda))
    if plan is not None and plan.get('tcp_mm'):
        punto = 'Brida estimada' if plan.get('herramienta') == 'brida' else 'TCP estimado'
        linea = _marcador(punto, 0, Marker.LINE_STRIP)
        linea.scale.x = .004
        linea.color.r, linea.color.g, linea.color.b, linea.color.a = (
            (1., .2, .1, 1.) if plan.get('bloqueo_celda') else (1., .77, .18, 1.))
        linea.points = [Point(x=x / 1000., y=y / 1000., z=z / 1000.) for x, y, z in plan['tcp_mm']]
        marcadores.append(linea)
    return MarkerArray(markers=marcadores)


class EscenaPanel:
    def __init__(self, node, celda):
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.publicador = node.create_publisher(MarkerArray, TOPICO_ESCENA, qos)
        self.celda = celda
        self.ultimo_plan = None
        self.ultima_herramienta = 'brida'
        self.publicador.publish(construir_escena(celda, None))

    def actualizar(self, plan, herramienta='brida'):
        # Planes usa un diccionario nuevo al finalizar cada cálculo y None al descartarlo.
        if plan is not self.ultimo_plan or herramienta != self.ultima_herramienta:
            self.publicador.publish(construir_escena(self.celda, plan, herramienta))
            self.ultimo_plan = plan
            self.ultima_herramienta = herramienta
