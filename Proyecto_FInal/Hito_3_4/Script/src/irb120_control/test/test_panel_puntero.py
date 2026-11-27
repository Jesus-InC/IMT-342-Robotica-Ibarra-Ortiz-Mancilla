"""Seguimiento del marcador y selección de ramas, sin conexión ni escritorio."""
import json
import sys
import time
import unittest
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parents[3] / 'irb120_conexion')]
from irb120_control.panel.estado import Panel
from irb120_control.panel.simulado import SimulatedMover
from irb120_control.panel.ordenes import Ordenes
from irb120_control.panel.cinematica import pose_of
from irb120_control.rws_j6 import Refused

try:
    from visualization_msgs.msg import InteractiveMarkerFeedback
    from irb120_control.panel.rviz_controles import RvizControls, pose_message, NAME
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


def panel_simulado():
    panel = Panel(SimulatedMover(speed=5000., sleep=lambda _: None), simulated=True)
    panel.poll()
    return panel


def esperar(panel):
    if panel.worker is not None:
        panel.worker.join(5)
        if panel.worker.is_alive():
            raise AssertionError('El envío no terminó')


class SeleccionRama(unittest.TestCase):
    def test_salto_de_vuelta_requiere_seleccion_explicita(self):
        panel = panel_simulado()
        panel.handle('seguimiento', {'valor': True})
        q = panel.target_copy()
        q[5] += 360.
        with self.assertRaisesRegex(Refused, 'cambiar de vuelta'):
            panel.send(q, generacion_puntero=panel.generacion_puntero)
        self.assertEqual(panel.mover.seq, 0)

    def test_rama_conserva_pose_y_rechaza_calculo_obsoleto(self):
        panel = panel_simulado()
        ordenes = Ordenes(panel)
        objetivo = [10., -5., 5., 4., 35., 6.]
        pose = pose_of(objetivo, 'tcp')
        def enviar(body): return ordenes.atender(json.dumps(body))
        self.assertTrue(enviar({'id': 12, 'accion': 'ik', 'pose': pose})['ok'])
        result = ordenes.ik
        rama = next(row for row in result['ramas'] if row['usable'])
        self.assertTrue(enviar({'id': 13, 'accion': 'rama', 'calculo': 12, 'q': rama['q']})['ok'])
        self.assertEqual(panel.target_copy(), rama['q'])
        self.assertEqual(panel.desired, pose)
        self.assertEqual(panel.mover.seq, 0)
        self.assertTrue(enviar({'id': 14, 'accion': 'ik', 'pose': pose_of([9., -5., 5., 4., 35., 6.], 'tcp')})['ok'])
        self.assertFalse(enviar({'id': 15, 'accion': 'rama', 'calculo': 12, 'q': rama['q']})['ok'])
        self.assertEqual(panel.mover.seq, 0)


@unittest.skipUnless(ROS_AVAILABLE, 'Se necesitan mensajes ROS 2 y interactive_markers')
class SeguimientoPuntero(unittest.TestCase):
    def setUp(self):
        self.panel = panel_simulado()
        self.controls = RvizControls.__new__(RvizControls)
        self.controls.panel = self.panel
        self.controls.gesto = None
        self.controls.dragging = False
        self.controls.shown = None
        self.controls.vista_pendiente = None
        self.controls.message = ''
        self.controls.message_at = time.monotonic()
        self.start = pose_of(self.panel.mover.q, 'tcp')
        self.goal = pose_of([2., -2., 2., 1., 31., 1.], 'tcp')

    def feedback(self, kind, pose, client='test', frame='base_link'):
        msg = InteractiveMarkerFeedback()
        msg.marker_name = NAME
        msg.control_name = 'puntero'
        msg.client_id = client
        msg.header.frame_id = frame
        msg.event_type = kind
        msg.pose = pose_message(pose)
        self.controls.feedback(msg)

    def test_al_cambiar_de_punto_actualiza_la_etiqueta_y_la_pose_del_marcador(self):
        from unittest.mock import MagicMock
        self.controls.server = MagicMock()
        self.controls.menu = MagicMock()
        self.controls.publish_text = MagicMock()
        self.controls.inserted = False
        for tool, etiqueta in [('brida', 'Brida'), ('tcp', 'TCP')]:
            self.panel.set_tool(tool)
            self.controls.update()
            marker = self.controls.server.insert.call_args.args[0]
            self.assertEqual(marker.description, etiqueta)
            esperado = pose_message(pose_of(self.panel.target_copy(), tool))
            self.assertEqual(marker.pose.position, esperado.position)
        self.assertEqual(self.controls.server.insert.call_count, 2)

    def test_desarmado_solo_previsualiza(self):
        self.feedback(InteractiveMarkerFeedback.MOUSE_DOWN, self.start)
        self.feedback(InteractiveMarkerFeedback.POSE_UPDATE, self.goal)
        self.feedback(InteractiveMarkerFeedback.MOUSE_UP, self.goal)
        esperar(self.panel)
        self.assertEqual(self.panel.mover.seq, 0)
        self.assertNotEqual(self.panel.target_copy(), self.panel.mover.q)

    def test_arrastre_pinta_la_ultima_pose_y_valida_solo_al_soltar(self):
        from unittest.mock import patch

        self.panel.comprueba_geometria = True
        anterior = self.panel.target_copy()
        otro = pose_of([1., 1., 1., 1., 31., 1.], 'tcp')
        with patch.object(self.panel, 'comprobar_destino', side_effect=Refused('Trayecto bloqueado')) as validar:
            self.feedback(InteractiveMarkerFeedback.MOUSE_DOWN, self.start)
            self.feedback(InteractiveMarkerFeedback.POSE_UPDATE, otro)
            self.feedback(InteractiveMarkerFeedback.POSE_UPDATE, self.goal)
            self.controls.actualizar_vista_puntero()
            validar.assert_not_called()
            self.assertEqual(self.panel.target_copy(), anterior)
            for actual, esperado in zip(self.panel.objetivo_visual(), [2., -2., 2., 1., 31., 1.]):
                self.assertAlmostEqual(actual, esperado)
            self.assertFalse(self.panel.verification()['envio_permitido'])
            self.feedback(InteractiveMarkerFeedback.MOUSE_UP, self.goal)
            validar.assert_called()
            self.assertEqual(self.panel.objetivo_visual(), anterior)
            self.assertEqual(self.panel.mover.seq, 0)

    def test_armado_envia_una_vez_al_soltar(self):
        self.panel.handle('seguimiento', {'valor': True})
        self.feedback(InteractiveMarkerFeedback.MOUSE_DOWN, self.start)
        self.feedback(InteractiveMarkerFeedback.POSE_UPDATE, self.goal)
        self.assertEqual(self.panel.mover.seq, 0)
        self.feedback(InteractiveMarkerFeedback.MOUSE_UP, self.goal)
        esperar(self.panel)
        count = self.panel.mover.seq
        self.assertGreater(count, 0, list(self.panel.log))
        self.assertTrue(any('LLEGADA confirmada' in line for line in self.panel.log))
        self.feedback(InteractiveMarkerFeedback.MOUSE_UP, self.goal)
        esperar(self.panel)
        self.assertEqual(self.panel.mover.seq, count)

    def test_sin_click_y_pose_invalida_no_mueven(self):
        self.panel.handle('seguimiento', {'valor': True})
        self.feedback(InteractiveMarkerFeedback.MOUSE_UP, self.goal)
        self.assertEqual(self.panel.mover.seq, 0)

        self.feedback(InteractiveMarkerFeedback.MOUSE_DOWN, self.start)
        self.feedback(InteractiveMarkerFeedback.MOUSE_UP, [1400., 100., 350., 0., 180., 0.])
        esperar(self.panel)
        self.assertEqual(self.panel.mover.seq, 0)
        self.feedback(InteractiveMarkerFeedback.MOUSE_DOWN, self.start)
        self.feedback(InteractiveMarkerFeedback.MOUSE_UP, self.goal, client='otro')
        esperar(self.panel)
        self.assertEqual(self.panel.mover.seq, 0)

    def test_rearmar_exige_un_arrastre_nuevo(self):
        self.panel.handle('seguimiento', {'valor': True})
        self.feedback(InteractiveMarkerFeedback.MOUSE_DOWN, self.start)
        self.panel.handle('seguimiento', {'valor': False})
        self.panel.handle('seguimiento', {'valor': True})
        self.feedback(InteractiveMarkerFeedback.MOUSE_UP, self.goal)
        esperar(self.panel)
        self.assertEqual(self.panel.mover.seq, 0)


if __name__ == '__main__': unittest.main()
