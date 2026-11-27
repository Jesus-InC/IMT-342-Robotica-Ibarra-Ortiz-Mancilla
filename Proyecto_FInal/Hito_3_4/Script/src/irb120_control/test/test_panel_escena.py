"""Geometría y ciclo de publicación de las figuras de RViz, sin robot."""
from dataclasses import replace
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from irb120_control.celda import Caja, cargar_celda
try:
    from irb120_control.panel.escena import EscenaPanel, construir_escena
    from rclpy.qos import DurabilityPolicy
    from visualization_msgs.msg import Marker
    ROS_DISPONIBLE = True
except ImportError:
    ROS_DISPONIBLE = False


@unittest.skipUnless(ROS_DISPONIBLE, 'Requiere mensajes ROS 2 de visualización')
class EscenaTest(unittest.TestCase):
    def test_caja_medida_y_trayecto_tienen_unidades_ros(self):
        celda = SimpleNamespace(medida=True, margen_mm=None,
                                obstaculos=[Caja('perfil', (100., -200., 20.), (180., 200., 60.))])
        plan = {'herramienta': 'brida', 'tcp_mm': [[200., 0., 340.], [210., -100., 150.]]}
        borrar, perfil, curva = construir_escena(celda, plan).markers
        self.assertEqual(borrar.action, Marker.DELETEALL)
        for figura in (perfil, curva):
            self.assertEqual(figura.header.frame_id, 'base_link')
        self.assertEqual((perfil.scale.x, perfil.scale.y, perfil.scale.z), (.08, .4, .04))
        self.assertEqual((perfil.pose.position.x, perfil.pose.position.z), (.14, .04))
        self.assertEqual(curva.ns, 'Brida estimada')
        self.assertEqual((curva.points[1].x, curva.points[1].y), (.21, -.1))
        celda.medida = False
        self.assertEqual(construir_escena(celda, None).markers[1].ns, 'Estructura preliminar')

    def test_marca_los_puntos_del_cad_dentro_del_margen(self):
        celda = replace(cargar_celda(), medida=False)
        extremos, etiqueta = construir_escena(celda, None).markers[-2:]
        self.assertEqual(extremos.type, Marker.SPHERE_LIST)
        self.assertEqual(len(extremos.points), 2)
        self.assertAlmostEqual(extremos.points[1].z, .140)
        self.assertIn('perfil trasero', etiqueta.text)
        self.assertIn('mm en CAD', etiqueta.text)
        self.assertFalse(celda.medida)

    def test_qos_y_retirada_de_plan(self):
        nodo = MagicMock()
        escena = EscenaPanel(nodo, None)
        qos = nodo.create_publisher.call_args.args[2]
        self.assertEqual(qos.durability, DurabilityPolicy.TRANSIENT_LOCAL)
        self.assertEqual(qos.depth, 1)
        plan = {'herramienta': 'tcp', 'tcp_mm': [[0., 0., 0.], [5., 5., 5.]]}
        escena.actualizar(plan)
        escena.actualizar(plan)
        escena.actualizar(None)
        self.assertEqual(escena.publicador.publish.call_count, 3)
        self.assertEqual([m.action for m in escena.publicador.publish.call_args.args[0].markers], [Marker.DELETEALL])

    def test_tcp_muestra_ambas_pinzas_y_brida_las_retira(self):
        escena = EscenaPanel(MagicMock(), None)
        escena.actualizar(None, 'tcp')
        figuras = escena.publicador.publish.call_args.args[0].markers
        self.assertEqual([m.header.frame_id for m in figuras[1:]],
                         ['medido/gripper_link', 'objetivo/gripper_link'])
        self.assertTrue(all(m.type == Marker.MESH_RESOURCE and m.frame_locked for m in figuras[1:]))
        escena.actualizar(None, 'brida')
        self.assertEqual([m.action for m in escena.publicador.publish.call_args.args[0].markers],
                         [Marker.DELETEALL])
