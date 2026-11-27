import math
import unittest

from irb120_control.panel.curva_ruta import CurvaRuta


class TestCurvaRuta(unittest.TestCase):
    def test_pasa_por_cada_punto_sin_rebasar_cotas_articulares_ni_velocidad(self):
        puntos = [
            [0., 3., -11., 0., 1., 4.],
            [5., -2., 10., 0., 6., 4.],
            [8., -5., 12., 5., -5., 4.],
            [9., -3., 12., 3., 2., 4.],
        ]
        velocidad = 23.
        curva = CurvaRuta(puntos, velocidad)
        for t, q in zip(curva.tiempos, puntos):
            self.assertEqual(curva.muestrear(t), q)
        for t0, t1, q0, q1 in zip(curva.tiempos, curva.tiempos[1:], puntos, puntos[1:]):
            anterior = curva.muestrear(t0)
            dt = (t1 - t0) / 300
            for i in range(1, 301):
                actual = curva.muestrear(t0 + i * dt)
                for a, b, pos, previa in zip(q0, q1, actual, anterior):
                    self.assertLessEqual(min(a, b), pos)
                    self.assertLessEqual(pos, max(a, b))
                    self.assertLessEqual(abs(pos - previa) / dt, velocidad + 1.e-8)
                    self.assertGreaterEqual((b - a) * (pos - previa), -1.e-10)
                anterior = actual

    def test_continuidad_y_reposo_en_cambio_de_sentido(self):
        puntos = [[0., 0., 0., 0., 0., 0.],
                  [4., 2., 0., 0., 0., 0.],
                  [5., -1., 0., 0., 0., 0.]]
        curva = CurvaRuta(puntos, 10.)
        t = curva.tiempos[1]
        e = 1.e-7
        a, b, c = (curva.muestrear(v) for v in (t - e, t, t + e))
        for i in range(6):
            self.assertAlmostEqual((b[i] - a[i]) / e, (c[i] - b[i]) / e, places=4)
        self.assertGreater((b[0] - a[0]) / e, 1.)
        self.assertAlmostEqual((b[1] - a[1]) / e, 0., places=4)
        self.assertAlmostEqual(curva.muestrear(e)[0] / e, 0., places=4)
        self.assertAlmostEqual((5. - curva.muestrear(curva.duracion - e)[0]) / e, 0., places=4)

    def test_conserva_marca_de_puntos_repetidos(self):
        q0, q1, q2 = ([i] * 6 for i in (0., 2., 3.))
        puntos = [q0, q0, q1, q1, q2, q2]
        curva = CurvaRuta(puntos, 2.5)
        self.assertEqual(len(curva.tiempos), len(puntos))
        self.assertEqual(curva.tiempos[0], curva.tiempos[1])
        self.assertEqual(curva.tiempos[2], curva.tiempos[3])
        self.assertEqual(curva.tiempos[4], curva.tiempos[5])
        self.assertEqual([curva.muestrear(t) for t in curva.tiempos], puntos)
        estacionaria = CurvaRuta([q1, q1], 2.5)
        self.assertEqual(estacionaria.duracion, 0.)
        self.assertEqual(estacionaria.muestrear(1.), q1)
        with self.assertRaises(ValueError):
            curva.muestrear(math.nan)


if __name__ == '__main__':
    unittest.main()
