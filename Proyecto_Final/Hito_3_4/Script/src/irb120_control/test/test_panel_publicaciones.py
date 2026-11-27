"""El reloj de RViz publica estado mientras una orden sigue en comprobación."""
import json
from threading import Event, Thread
import unittest
from unittest.mock import MagicMock, patch

from irb120_control.panel.estado import Panel
from irb120_control.panel.simulado import SimulatedMover

try:
    from irb120_control.panel.puente_ros import PuenteRos
    from std_msgs.msg import String
except ImportError:
    PuenteRos = None


@unittest.skipUnless(PuenteRos, 'Requiere mensajes ROS 2')
class PublicacionesTest(unittest.TestCase):
    def test_estado_se_publica_durante_comprobacion_y_despues_con_el_acuse(self):
        mover = SimulatedMover()
        panel = Panel(mover, simulated=True)
        panel.poll()
        control, reloj = MagicMock(), MagicMock()
        control.create_publisher.side_effect = lambda *_: MagicMock()
        puente = PuenteRos(control, panel, reloj_estado=reloj)
        publicar_estado = reloj.create_timer.call_args_list[-1].args[1]
        self.assertEqual(publicar_estado, puente.publish_state)
        control.create_timer.assert_not_called()
        atender_orden = control.create_subscription.call_args.args[2]

        empezo, continuar = Event(), Event()
        objetivo = mover.q.copy()
        objetivo[0] += 2
        set_target = panel.set_target

        def validacion(q):
            empezo.set()
            if not continuar.wait(timeout=5):
                raise RuntimeError('La prueba no liberó la comprobación.')
            return set_target(q)

        datos = {'id': 21, 'accion': 'objetivo', 'q': objetivo, 'cliente': 'rviz_prueba'}
        with patch.object(panel, 'set_target', side_effect=validacion):
            hilo = Thread(target=atender_orden, args=(String(data=json.dumps(datos)),))
            hilo.start()
            try:
                self.assertTrue(empezo.wait(timeout=2))
                publicar_estado()
                estado = json.loads(puente.state_pub.publish.call_args.args[0].data)
                self.assertEqual(estado['orden_en_curso']['id'], 21)
                self.assertEqual(estado['medido'], mover.q)
                self.assertIsNone(estado['respuesta'])
            finally:
                continuar.set()
                hilo.join(timeout=5)
        self.assertFalse(hilo.is_alive())
        estado = json.loads(puente.state_pub.publish.call_args.args[0].data)
        self.assertIsNone(estado['orden_en_curso'])
        self.assertTrue(estado['respuesta']['ok'])
        self.assertEqual(estado['respuesta']['id'], 21)
        self.assertEqual(estado['objetivo'], objetivo)
