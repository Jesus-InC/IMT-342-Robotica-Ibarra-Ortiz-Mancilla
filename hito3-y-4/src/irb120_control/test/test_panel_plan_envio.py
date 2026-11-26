"""Interfaz ROS de planes y bloqueo de la celda. Usa exclusivamente controladores de prueba."""
import json
import time
import unittest

from irb120_control.panel.estado import Panel
from irb120_control.panel.ordenes import Ordenes
from irb120_control.panel.simulado import SimulatedMover


class PlanInteractivo(unittest.TestCase):
    def setUp(self):
        self.mover = SimulatedMover(speed=2000.)
        self.panel = Panel(self.mover, simulated=True)
        self.panel.poll()
        self.api = Ordenes(self.panel)
        self.q = self.mover.q.copy()
        self.q[1] += 2
        self.panel.set_target(self.q)
        self.num = 0

    def orden(self, accion, cliente='prueba', **body):
        self.num += 1
        return self.api.atender(json.dumps(dict(accion=accion, cliente=cliente, id=self.num, **body)))

    def plan(self):
        r = self.orden('planificar', q=self.q, rampa_s=.25, pinza=False, muestras=9)
        self.assertTrue(r['ok'], r)
        limite = time.monotonic() + 12.
        while self.api.planes.estado()['plan_calculando'] and time.monotonic() < limite:
            time.sleep(.01)
        estado = self.api.planes.estado()
        self.assertIsNotNone(estado['plan'], estado)
        return estado['plan']

    def test_plan_preview_y_envio_al_simulador(self):
        self.assertTrue(self.orden('velocidad', valor=75)['ok'])
        plan = self.plan()
        self.assertEqual(plan['velocidad_pct'], 75)
        self.assertEqual(self.mover.seq, 0)
        self.assertFalse(self.orden('ejecutar_plan', 'otro', calculo=plan['id'])['ok'])
        self.assertTrue(self.orden('ejecutar_plan', calculo=plan['id'])['ok'])
        self.panel.worker.join(timeout=5.)
        self.assertGreater(self.mover.seq, 0)
        for actual, prevista in zip(self.mover.q, self.q):
            self.assertAlmostEqual(actual, prevista)

    def test_destino_partida_y_velocidad_obsoletos(self):
        plan = self.plan()
        self.orden('velocidad', valor=4)
        self.assertFalse(self.orden('ejecutar_plan', calculo=plan['id'])['ok'])
        self.orden('velocidad', valor=plan['velocidad_pct'])
        self.panel.set_target([*self.q[:5], self.q[5]+1.])
        self.assertFalse(self.orden('ejecutar_plan', calculo=plan['id'])['ok'])
        self.panel.set_target(self.q)
        self.mover.q[2] += .1
        self.panel.poll()
        self.assertFalse(self.orden('ejecutar_plan', calculo=plan['id'])['ok'])
        self.assertEqual(self.mover.seq, 0)

    def test_tcp_brida_y_seleccion_obsoleta(self):
        import math
        tcp = self.plan()
        self.panel.set_tool('brida')
        self.assertFalse(self.orden('ejecutar_plan', calculo=tcp['id'])['ok'])
        brida = self.plan()
        for a, b in zip(tcp['tcp_mm'], brida['tcp_mm']):
            self.assertAlmostEqual(math.dist(a, b), 150., places=6)
        self.assertEqual(self.mover.seq, 0)

    def test_solo_lectura_sin_medidas_no_escribe(self):
        # El doble permite contar envíos sin conectar a un IRC5.
        panel = Panel(self.mover, simulated=False)
        panel.poll()
        estado = panel.snapshot()
        self.assertFalse(estado['listo'])
        self.assertFalse(estado['celda']['configurada'])
        self.assertFalse(estado['velocidad_editable'])
        for accion, datos in [('enviar', {'q': self.q}), ('enviar_eje', {'eje': 2, 'valor': 2.}),
                              ('velocidad', {'valor': 4}), ('seguimiento', {'valor': True}), ('terminar', {})]:
            with self.subTest(accion=accion), self.assertRaises(ValueError):
                panel.handle(accion, datos)
        self.assertEqual(self.mover.seq, 0)
