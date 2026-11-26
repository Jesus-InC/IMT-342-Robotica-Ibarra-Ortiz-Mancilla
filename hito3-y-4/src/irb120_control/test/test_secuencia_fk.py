"""Pruebas offline de la secuencia frente al protocolo RWS simulado."""
import unittest

from test_rws_mover import Abb, V2, BASE_SYMBOL, RMMP, quiet, CeldaEnsayo
from irb120_control.panel.cinematica import pose_of
from irb120_control.rws_mover import Refused
from irb120_control.secuencia_fk import MoverAuto, ejecutar


class Controlador(Abb):
    def __init__(self, mode='AUTO', mismatch=False, no_arrival=False):
        super().__init__(mode)
        self.source = V2.replace('permitirAuto := FALSE', 'permitirAuto := TRUE')
        self.mismatch = mismatch
        self.no_arrival = no_arrival
        self.orders = []

    def robot(self, seq):
        self.orders.append(list(self.target[0]))
        super().robot(seq)

    def tick(self):
        if self.no_arrival and self.pending is not None:
            seq, _, _ = self.pending
            self.nums['rbCodigo'] = 2.
            self.nums['rbSeq'] = seq
            self.pending = None
        else:
            super().tick()


def cliente(abb):
    client = MoverAuto(abb, 'http://127.0.0.1', session_factory=lambda: abb, sleep=lambda _: None, celda=CeldaEnsayo())
    client.controller_pose = lambda: (list(abb.current), [v + (10 if i == 0 and abb.mismatch else 0)
                                                         for i, v in enumerate(pose_of(abb.current, 'brida'))])
    client.connect()
    return client


class SecuenciaFK(unittest.TestCase):
    def test_auto_completa_y_vuelve_al_origen(self):
        abb = Controlador()
        origin = list(abb.current)
        count = ejecutar(cliente(abb), 1, [1], echo=quiet)
        self.assertEqual(count, 3)
        self.assertEqual(len(abb.orders), 3)
        self.assertAlmostEqual(abb.orders[0][0], origin[0] + 1, places=3)
        self.assertAlmostEqual(abb.orders[1][0], origin[0] - 1, places=3)
        self.assertAlmostEqual(abb.current[0], origin[0], places=3)
        self.assertFalse(any(c[1] == RMMP for c in abb.calls))

    def test_manual_se_rechaza_antes_de_escribir(self):
        abb = Controlador('MANR')
        with self.assertRaises(Refused):
            ejecutar(cliente(abb), 1, [1], echo=quiet)
        self.assertFalse(any(c[0] == 'POST' for c in abb.calls))

    def test_discrepancia_fk_rechaza_antes_de_mover(self):
        abb = Controlador(mismatch=True)
        with self.assertRaises(Refused):
            ejecutar(cliente(abb), 1, [1], echo=quiet)
        self.assertEqual(abb.orders, [])
        self.assertEqual(abb.nums['pcSeq'], 0)

    def test_sin_llegada_no_avanza_al_siguiente_punto(self):
        abb = Controlador(no_arrival=True)
        origin = list(abb.current)
        with self.assertRaises(Refused):
            ejecutar(cliente(abb), 1, [1], echo=quiet)
        self.assertTrue(abb.orders)
        self.assertTrue(all(abs(q[0] - (origin[0] + 1)) < .001 for q in abb.orders))
        self.assertEqual(abb.current, origin)


if __name__ == '__main__':
    unittest.main()

class SecuenciaCelda(unittest.TestCase):
    def test_vuelta_obstruida_rechaza_antes_del_primer_envio(self):
        class VueltaBloqueada(CeldaEnsayo):
            def comprobar_trayectoria(self, puntos):
                if len(puntos) >= 4 and puntos[-1] == puntos[0]:
                    raise ValueError('Colisión en la vuelta')
                super().comprobar_trayectoria(puntos)
        abb = Controlador(); client = cliente(abb); client._celda = VueltaBloqueada()
        with self.assertRaises(Refused):
            ejecutar(client, 1, [1], echo=quiet)
        self.assertEqual(abb.orders, [])
        self.assertFalse(any(c[0] == 'POST' and (c[1].endswith('pcSeq') or 'pcTarget' in c[1]) for c in abb.calls))
