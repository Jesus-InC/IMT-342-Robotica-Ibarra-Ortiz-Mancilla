"""Pruebas de enseñanza y reproducción sin conexión al IRC5."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from irb120_control.celda import cargar_celda
from irb120_control.panel.estado import Panel
from irb120_control.panel.ordenes import Ordenes
from irb120_control.panel.simulado import SimulatedMover


class RutasGuardadas(unittest.TestCase):
    def setUp(self):
        temporal = TemporaryDirectory()
        self.addCleanup(temporal.cleanup)
        self.archivo = Path(temporal.name) / 'rutas' / 'simulada.json'
        config = Path(__file__).resolve().parents[1] / 'config' / 'celda.yaml'
        self.mover = SimulatedMover(speed=120., celda=cargar_celda(config))
        self.panel = Panel(self.mover, simulated=True)
        self.panel.poll()
        self.api = Ordenes(self.panel, self.archivo)

    def orden(self, accion, **datos):
        respuesta = self.api.atender(json.dumps({'accion': accion, **datos}))
        self.assertTrue(respuesta['ok'], respuesta)

    def guardar(self, q):
        self.orden('objetivo', q=q)
        self.orden('ruta_agregar', fuente='objetivo')

    def ruta(self):
        return json.loads(self.api.estado())['ruta']

    def esperar(self):
        self.panel.worker.join(timeout=10.)
        self.assertFalse(self.panel.worker.is_alive())

    def ejecutar(self):
        self.orden('ruta_ejecutar', revision=self.ruta()['revision'], medido=self.mover.q.copy(),
                   paso=self.panel.step, velocidad_pct=self.mover.velocidad_pct)

    def test_ensenar_editar_recargar_y_reproducir(self):
        inicio = self.mover.q.copy()
        a, b = [3., -2., 1., 0., 31., 0.], [6., -4., 2., 0., 32., 0.]
        self.orden('ruta_agregar', fuente='medida')
        self.guardar(b)
        self.guardar(a)
        self.orden('ruta_mover', indice=1, delta=1)
        self.orden('ruta_quitar', indice=0)
        self.assertEqual(self.ruta()['puntos'], [a, b])
        self.api = Ordenes(self.panel, self.archivo)
        self.assertEqual(self.ruta()['puntos'], [a, b])
        self.orden('ruta_previsualizar', indice=1)
        self.assertEqual(self.panel.target_copy(), b)
        self.assertEqual(self.mover.q, inicio)

        capturas = []
        notificar = self.mover.on_joints
        self.mover.on_joints = lambda q: (capturas.append(q), notificar(q))
        self.ejecutar()
        self.esperar()
        self.assertEqual(self.ruta()['estado'], 'completa', self.ruta())
        self.assertLess(capturas.index(a), capturas.index(b))
        self.assertEqual(self.mover.seq, 2)
        self.assertEqual(self.mover.q, b)
        self.orden('ruta_limpiar')
        self.assertEqual(Ordenes(self.panel, self.archivo).rutas.snapshot()['puntos'], [])

    def test_colision_del_ultimo_punto_bloquea_toda_la_ruta(self):
        self.guardar([3., -2., 1., 0., 31., 0.])
        # Equivale a reabrir una ruta guardada con una geometría anterior.
        self.archivo.write_text(json.dumps({'version': 1, 'puntos': [
            [3., -2., 1., 0., 31., 0.], [0., 0., 68., 0., 0., 0.]]}), encoding='utf-8')
        self.api = Ordenes(self.panel, self.archivo)
        self.ejecutar()
        self.esperar()
        self.assertEqual(self.ruta()['estado'], 'bloqueada')
        self.assertIn('autocolisión', self.ruta()['error'])
        self.assertEqual(self.mover.seq, 0)
        self.assertEqual(self.mover.q, [0., 0., 0., 0., 30., 0.])

    def test_recupera_calibracion_y_reposo_despues_de_una_ruta_bloqueada(self):
        partida = [94.98, 17.86, 8.46, 56.62, -15.34, -55.66]
        cero = [0.] * 6
        reposo = [0., 0., 0., 0., 30., 0.]
        for nombre, objetivo in (('cero', cero), ('reposo', reposo)):
            with self.subTest(nombre=nombre):
                self.mover = SimulatedMover(start=partida, speed=5000., celda=self.mover.celda)
                self.panel = Panel(self.mover, step=40., simulated=True)
                self.panel.poll()
                self.archivo.parent.mkdir(parents=True, exist_ok=True)
                self.archivo.write_text(json.dumps({'version': 1, 'puntos': [
                    partida, [0., 0., 68., 0., 0., 0.]]}), encoding='utf-8')
                self.api = Ordenes(self.panel, self.archivo)

                self.orden('objetivo', q=objetivo)
                self.assertFalse(self.panel.verification()['envio_permitido'])
                self.ejecutar()
                self.esperar()
                self.assertEqual(self.ruta()['estado'], 'bloqueada')
                self.assertEqual(self.mover.seq, 0)
                self.assertFalse(self.panel.verification()['envio_permitido'])

                self.orden('posicion', valor=nombre)
                self.assertTrue(self.panel.verification()['envio_permitido'], self.panel.bloqueo_objetivo)
                self.assertEqual(self.panel.snapshot()['paso_objetivo'], 20.)
                self.assertEqual(self.panel.step, 40.)
                self.orden('enviar', q=objetivo)
                self.esperar()
                self.assertEqual(self.mover.q, objetivo)
                self.assertTrue(any('LLEGADA confirmada' in linea for linea in self.panel.log))
                self.assertEqual(self.ruta()['estado'], 'bloqueada')

    def test_regreso_conserva_el_paso_configurado_cuando_es_verificable(self):
        self.mover.q = [54.75, 20.61, 0., 0., 0., 0.]
        self.panel.set_step(40.)
        self.panel.poll()
        self.orden('posicion', valor='cero')
        estado = self.panel.snapshot()
        self.assertTrue(estado['verificacion']['envio_permitido'])
        self.assertEqual(estado['paso_objetivo'], 40.)
        self.assertEqual(estado['ordenes'], 2)

    def test_confirmacion_obsoleta_y_cancelacion_en_prevalidacion(self):
        self.guardar([3., -2., 1., 0., 31., 0.])
        anterior = self.ruta()['revision']
        self.guardar([6., -4., 2., 0., 32., 0.])
        respuesta = self.api.atender(json.dumps({'accion': 'ruta_ejecutar', 'revision': anterior}))
        self.assertFalse(respuesta['ok'])
        self.assertEqual(self.mover.seq, 0)

        comprobar = self.mover.comprobar_recorrido

        def validacion_con_cancelacion(puntos):
            self.orden('cancelar')
            comprobar(puntos)

        with patch.object(self.mover, 'comprobar_recorrido', side_effect=validacion_con_cancelacion):
            self.ejecutar()
            self.esperar()
        self.assertEqual(self.ruta()['estado'], 'cancelada')
        self.assertEqual(self.mover.seq, 0)

    def test_irc5_confirma_llegada_a_cada_punto_antes_de_continuar(self):
        class IRC5SinRed(SimulatedMover):
            def status(self):
                return {**super().status(), 'opmode': 'AUTO', 'module': 'servidor_v4_auto'}

            def send(self, target, **_):
                self.comprobar_recorrido([self.q, target[0]])
                self.q = list(target[0])
                self.seq += 1
                llegadas.append(self.q)
                return {'seq': self.seq}

        llegadas = []
        self.mover = IRC5SinRed(celda=self.mover.celda)
        self.panel = Panel(self.mover, step=5., require_auto=True)
        self.panel.poll()
        self.api = Ordenes(self.panel, self.archivo)
        a, b = [3., -2., 1., 0., 31., 0.], [6., -4., 2., 0., 32., 0.]
        self.guardar(a)
        self.guardar(b)
        self.ejecutar()
        self.esperar()
        self.assertEqual(self.ruta()['estado'], 'completa', self.ruta())
        self.assertEqual(llegadas, [a, b])

    def test_subdivision_acota_las_cajas_y_conserva_los_puntos_ensenados(self):
        from irb120_control.panel.curva_ruta import CurvaRuta
        from irb120_control.panel.rutas import Rutas

        a = [0., 0., 0., 0., 30., 0.]
        b = [12., -8., 2., 0., 34., 0.]
        c = [5., -10., 4., 0., 35., 0.]
        curva = CurvaRuta([a, a, b, c], 10.)
        recorrido = Rutas._cajas_curva(curva, a, [a, b, c], paso=5.)
        self.assertEqual(recorrido.count(a), 1)
        self.assertIn(b, recorrido)
        self.assertEqual(recorrido[-1], c)
        for primero, siguiente in zip(recorrido, recorrido[1:]):
            self.assertLessEqual(max(abs(x - y) for x, y in zip(primero, siguiente)), 5. + 1.e-9)
