import json
import math
import unittest

from irb120_control.panel.trayectorias import calcular_trayectoria


class TrayectoriasTest(unittest.TestCase):
    def test_trapezoide_en_recorrido_corto_y_velocidad_programada(self):
        from irb120_control.panel.trayectorias import _modelo

        dh, *_ = _modelo()
        plan = calcular_trayectoria([0]*6, [-.5, 0, 0, 0, 0, 0], 75, .25, 4)
        esperada = -.75 * math.degrees(dh.MAX_SPEED_RAD_S[0])
        self.assertGreater(plan['crucero_s'], 0)
        self.assertLess(plan['mezcla_s'], .25)
        self.assertEqual(len(plan['t_s']), 4)
        self.assertAlmostEqual(plan['t_s'][1], plan['mezcla_s'])
        self.assertAlmostEqual(plan['t_s'][2] - plan['t_s'][1], plan['crucero_s'])
        self.assertAlmostEqual(plan['dq_deg_s'][1][0], esperada)
        self.assertAlmostEqual(plan['dq_deg_s'][2][0], esperada)
        self.assertAlmostEqual(plan['q_deg'][-1][0], -.5)
        self.assertAlmostEqual(plan['dq_deg_s'][-1][0], 0.)

    def test_extremos_y_limites(self):
        result = calcular_trayectoria([0]*6, [10, -10, 5, 0, 20, 0], 25, .25, 9, True)
        self.assertEqual(result['q_deg'][0], [0]*6)
        for actual, esperado in zip(result['q_deg'][-1], [10, -10, 5, 0, 20, 0]):
            self.assertAlmostEqual(actual, esperado)
        self.assertTrue(all(abs(v) < 1e-10 for v in result['dq_deg_s'][0] + result['dq_deg_s'][-1]))
        self.assertGreater(result['duracion_s'], 0)
        self.assertEqual(len(result['tcp_mm']), 9)
        self.assertEqual(len(result['torque_nm']), 9)
        json.dumps(result, allow_nan=False)

    def test_reposo_y_gravedad(self):
        result = calcular_trayectoria([0]*6, [0]*6, 25, .25, 2, False)
        self.assertEqual(result['duracion_s'], 0)
        self.assertEqual(result['ddq_deg_s2'], [[0]*6]*2)
        self.assertGreater(max(result['pico_torque_nm']), 0)

    def test_rechaza_datos_invalidos(self):
        for args in (([math.nan]*6, [0]*6, 25, .25, 2, True),
                     ([0]*6, [0]*6, 0, .25, 2, True),
                     ([0]*6, [0]*6, 25, -1, 2, True),
                     ([0]*6, [0]*6, 25, .25, 1, True),
                     ([0]*6, [0]*6, 25, .25, 2, 1)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                calcular_trayectoria(*args)


if __name__ == '__main__':
    unittest.main()
