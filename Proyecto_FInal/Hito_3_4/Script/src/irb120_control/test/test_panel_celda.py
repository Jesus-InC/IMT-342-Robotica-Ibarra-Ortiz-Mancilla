"""Ensayos offline con una celda sintética, sin sesión ROS ni conexión al robot."""
import copy
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
import yaml

from irb120_control.celda import Caja, CeldaInsegura, cargar_celda
from irb120_control.envolventes import _marcos, _modelo


PLANTILLA = Path(__file__).resolve().parents[1] / 'config/celda.yaml'
CERO = [0.] * 6
EJEMPLO = {
    'version': 1, 'marco': 'base_link', 'medida': True, 'margen_mm': 1.,
    'error_articular_deg': [.05] * 6,
    'herramienta_tool0': {'nombre': 'tenaza', 'min_mm': [-20, -20, 0], 'max_mm': [20, 20, 155]},
    'obstaculos': [{'nombre': 'poste', 'min_mm': [1400, 1800, 900], 'max_mm': [1440, 1840, 1500]}],
}


class TestGeometria(unittest.TestCase):
    def setUp(self):
        temporal = TemporaryDirectory()
        self.addCleanup(temporal.cleanup)
        self.ruta = Path(temporal.name) / 'celda.yaml'
        self.ruta.write_text(yaml.safe_dump(EJEMPLO))
        self.celda = cargar_celda(self.ruta)

    def con_perfil(self, q):
        # Perfil delgado que corta el extremo sólido de la herramienta en q.
        punta = (_marcos(_modelo(), np.deg2rad(q))[-1] @ [0., 0., 145., 1.])[:3]
        caja = Caja('perfil delgado', tuple(punta - 2), tuple(punta + 2))
        return replace(self.celda, obstaculos=(caja,))

    def test_celda_pendiente_y_fichero_ausente_bloquean(self):
        self.ruta.write_text(yaml.safe_dump({**EJEMPLO, 'medida': False}))
        pendiente = cargar_celda(self.ruta)
        self.assertFalse(pendiente.medida)
        with self.assertRaisesRegex(CeldaInsegura, 'sin medir'):
            pendiente.comprobar_trayectoria([CERO])
        with self.assertRaises(CeldaInsegura):
            cargar_celda(self.ruta.with_suffix('.ausente'))

    def test_configuracion_incompleta_ambigua_y_no_finita(self):
        for cambio in ({'version': True}, {'medida': 1}, {'marco': 'world'}, {'margen_mm': 0.},
                       {'margen_mm': float('inf')}, {'error_articular_deg': [0.] * 6},
                       {'error_articular_deg': [1.] * 5}, {'obstaculos': []}, {'otro': 1},
                       {'obstaculos': EJEMPLO['obstaculos'] * 2},
                       {'herramienta_tool0': None}, {'herramienta_tool0': {
                           'nombre': 'pinza', 'min_mm': [1, 2, 3], 'max_mm': [2, 2, 4]}}):
            with self.subTest(cambio=cambio):
                self.ruta.write_text(yaml.safe_dump({**copy.deepcopy(EJEMPLO), **cambio}))
                with self.assertRaises(CeldaInsegura):
                    cargar_celda(self.ruta)
        original = yaml.safe_dump(EJEMPLO)
        self.ruta.write_text(original + 'marco: base_link\n')
        with self.assertRaisesRegex(CeldaInsegura, 'repetida'):
            cargar_celda(self.ruta)

    def test_trayectoria_despejada_y_entradas_invalidas(self):
        self.celda.comprobar_trayectoria([CERO, [1, -2, 3, -4, 5, -6], CERO])
        for invalida in ([], [CERO[:4]], [[0, 0, 0, True, 0, 0]],
                         [[0, 0, 0, 0, float('nan'), 0]], [[220, 0, 0, 0, 0, 0]]):
            with self.subTest(invalida=invalida), self.assertRaises(CeldaInsegura):
                self.celda.comprobar_trayectoria(invalida)

    def test_brida_libre_conserva_cuerpo_tool0_y_no_prolonga_el_tcp_virtual(self):
        datos = copy.deepcopy(EJEMPLO)
        datos['herramienta_tool0'] = {'montaje': 'brida_libre'}
        self.ruta.write_text(yaml.safe_dump(datos))
        celda = cargar_celda(self.ruta)
        self.assertIsNone(celda.herramienta)
        celda.comprobar_trayectoria([CERO])
        marco = _marcos(_modelo(), np.zeros(6))[-1]
        virtual = (marco @ np.array([0, 0, 150, 1]))[:3]
        poste = Caja('solo en TCP virtual', tuple(virtual - 2), tuple(virtual + 2))
        replace(celda, obstaculos=(poste,)).comprobar_trayectoria([CERO])
        larga = Caja('útil físico', (-4, -4, 0), (4, 4, 155))
        with self.assertRaisesRegex(CeldaInsegura, 'útil físico'):
            replace(celda, obstaculos=(poste,), herramienta=larga).comprobar_trayectoria([CERO])

    def test_colision_de_eslabon_lejos_de_la_herramienta(self):
        poste = Caja('perfil a altura del codo', (-4, -4, 480), (4, 4, 490))
        with self.assertRaisesRegex(CeldaInsegura, 'link_2'):
            replace(self.celda, obstaculos=(poste,)).comprobar_trayectoria([CERO])

    def test_contacto_de_la_placa_solo_se_admite_con_base_fija(self):
        datos = copy.deepcopy(EJEMPLO)
        placa = {'nombre': 'placa', 'min_mm': [-900, -900, -40], 'max_mm': [900, 900, 0]}
        datos['obstaculos'] = [placa]
        self.ruta.write_text(yaml.safe_dump(datos))
        with self.assertRaisesRegex(CeldaInsegura, 'base_link'):
            cargar_celda(self.ruta).comprobar_trayectoria([CERO])
        placa['apoyo_base'] = True
        self.ruta.write_text(yaml.safe_dump(datos))
        celda = cargar_celda(self.ruta)
        celda.comprobar_trayectoria([CERO])
        with self.assertRaisesRegex(CeldaInsegura, 'placa'):
            celda.comprobar_trayectoria([[0., 100., 60., 0., 0., 0.]])
        placa['max_mm'][2] = 2
        self.ruta.write_text(yaml.safe_dump(datos))
        with self.assertRaisesRegex(CeldaInsegura, 'Z=0'):
            cargar_celda(self.ruta)

    def test_cruce_entre_extremos_y_fuera_del_punto_medio(self):
        celda = self.con_perfil([13., 0, 0, 0, 0, 0])
        a, b = [-30., 0, 0, 0, 0, 0], [30., 0, 0, 0, 0, 0]
        for q in (a, CERO, b):
            celda.comprobar_trayectoria([q])
        with self.assertRaisesRegex(CeldaInsegura, 'tenaza.*perfil delgado'):
            celda.comprobar_trayectoria([a, b])

    def test_cubre_desfase_entre_ejes(self):
        celda = self.con_perfil([-25., 20., 0, 0, 0, 0])
        a, b = np.array([-25., -20., 0., 0., 0., 0.]), np.array([25., 20., 0., 0., 0., 0.])
        for q in np.linspace(a, b, 101):
            celda.comprobar_trayectoria([q])
        with self.assertRaisesRegex(CeldaInsegura, 'tenaza.*perfil delgado'):
            celda.comprobar_trayectoria([a, b])

    def test_error_de_seguimiento_y_margen_geometrico_se_aplican(self):
        celda = self.con_perfil([5., 0, 0, 0, 0, 0])
        celda.comprobar_trayectoria([CERO])
        with self.assertRaises(CeldaInsegura):
            replace(celda, error_articular_deg=(6., .05, .05, .05, .05, .05)).comprobar_trayectoria([CERO])
        with self.assertRaises(CeldaInsegura):
            replace(celda, margen_mm=45.).comprobar_trayectoria([CERO])

    def test_perfil_lateral_no_usa_esquinas_vacias_de_link_1(self):
        # El perfil pasa cerca de link_1 con J1 girado. Su AABB contiene
        # una esquina inexistente. La proyección de malla conserva la reserva.
        perfil = Caja('perfil lateral de prueba', (-400, 200, 140), (400, 250, 190))
        celda = replace(self.celda, margen_mm=50, error_articular_deg=(1.,) * 6,
                        herramienta=None, obstaculos=(perfil,))
        celda.comprobar_trayectoria([[-22.742, .735, 13.041, -61.007, -26.819, 58.159]])

    def test_panel_simulado_excluye_el_par_fijo_y_comprueba_los_eslabones(self):
        from irb120_control.panel.conexion import abrir
        from irb120_control.panel.estado import Panel
        celda = replace(cargar_celda(PLANTILLA), medida=False)
        mover, sesion = abrir(None, None, None, simulated=True, celda=celda)
        self.assertIsNone(sesion)
        panel = Panel(mover, simulated=True)
        panel.poll()
        panel.set_target([0., 0., 0., 0., 30., 1.])
        self.assertTrue(panel.verification()['envio_permitido'])
        with self.assertRaisesRegex(ValueError, 'link_3 y perfil_trasero'):
            replace(celda, medida=True, plano_montaje_z_mm=None,
                    autocolision=False).comprobar_trayectoria([[130., 80., 40., 0., 0., 0.]])
        self.assertFalse(celda.medida)

    def test_panel_bloquea_plano_de_montaje_y_autocolision(self):
        from irb120_control.panel.estado import Panel
        from irb120_control.panel.simulado import SimulatedMover

        celda = cargar_celda(PLANTILLA)
        mover = SimulatedMover(start=CERO, celda=celda)
        panel = Panel(mover, simulated=True, step=5.)
        panel.poll()
        for objetivo, motivo in (
            ([-8.71, 108., 0., 0., 4.86, 0.], 'plano de montaje'),
            ([0., 0., 68., 0., 0., 0.], 'autocolisión entre link_2 y link_4'),
        ):
            with self.subTest(objetivo=objetivo):
                panel.set_target(objetivo)
                self.assertFalse(panel.verification()['envio_permitido'])
                self.assertIn(motivo, panel.verification()['motivo'])
                with self.assertRaisesRegex(ValueError, motivo):
                    panel.send(objetivo)
                self.assertEqual(mover.seq, 0)
        panel.set_target([0., 0., 0., 0., 0., 1.])
        self.assertTrue(panel.verification()['envio_permitido'])

    def test_ensayo_j6_restringido_exige_postura_eje_y_amplitud(self):
        from irb120_control.ensayo_j6_restringido import validar
        celda = replace(self.celda, medida=False, margen_mm=50, error_articular_deg=(1.,) * 6,
                        herramienta=None)
        q = [-22.742, .735, 13.041, -61.007, -26.819, 58.159]
        temporal = validar(celda, [6], 1., q)
        self.assertTrue(temporal.medida)
        temporal.comprobar_trayectoria([q, [*q[:5], q[5] + 1], [*q[:5], q[5] - 1], q])
        with self.assertRaises(ValueError):
            validar(celda, [5], 1., q)
        with self.assertRaises(ValueError):
            validar(celda, [6], 1.1, q)
        with self.assertRaises(ValueError):
            validar(celda, [6], 1., [q[0] + .6, *q[1:]])

    def test_tool0_comparte_la_cinematica_del_panel(self):
        from irb120_hito1.kinematics.dh import forward_kinematics
        for q in (CERO, [15., -7., 9., 50., 30., -15.]):
            esperado = forward_kinematics(np.deg2rad(q))
            esperado[:3, 3] *= 1000.
            np.testing.assert_allclose(_marcos(_modelo(), np.deg2rad(q))[-1], esperado, atol=1.e-9)
