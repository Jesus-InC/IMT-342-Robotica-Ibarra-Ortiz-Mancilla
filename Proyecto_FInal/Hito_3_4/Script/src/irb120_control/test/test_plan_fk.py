"""Recorrido de la demostración y regresión de la FK contra el FlexPendant."""

import json
import unittest

from irb120_conexion.rutas import PROJECT
from irb120_control.panel.cinematica import kinematics, pose_of
from irb120_control.panel.verificacion import pose_error
from irb120_control.plan_fk import planificar
from irb120_control.rws_j6 import Refused


class PlanFk(unittest.TestCase):
    def test_varia_un_eje_y_vuelve_al_origen_antes_del_siguiente(self):
        inicio = [10., 20., 30., 40., 50., 60.]
        plan = planificar(inicio, 5., [6, 2])
        self.assertEqual(plan, [
            ('J6 +5°', [10., 20., 30., 40., 50., 65.]),
            ('J6 -5°', [10., 20., 30., 40., 50., 55.]),
            ('J6 origen', [10., 20., 30., 40., 50., 60.]),
            ('J2 +5°', [10., 25., 30., 40., 50., 60.]),
            ('J2 -5°', [10., 15., 30., 40., 50., 60.]),
            ('J2 origen', [10., 20., 30., 40., 50., 60.]),
        ])
        self.assertEqual(inicio, [10., 20., 30., 40., 50., 60.])
        self.assertIsNot(plan[2][1], plan[5][1])

    def test_rechaza_el_plan_si_una_meta_posterior_excede_el_limite(self):
        with self.assertRaisesRegex(Refused, r'J3 \+5°.*fuera de'):
            planificar([0., 0., 65., 0., 0., 0.], 5., [1, 3])

    def test_rechaza_amplitudes_y_ejes_invalidos(self):
        for amplitud in (0., 0.04, -5., float('nan'), True):
            with self.subTest(amplitud=amplitud), self.assertRaises(Refused):
                planificar([0.] * 6, amplitud, [1])
        for ejes in ([], [0], [7], [True], [2, 2]):
            with self.subTest(ejes=ejes), self.assertRaises(Refused):
                planificar([0.] * 6, 5., ejes)

    def test_fk_de_brida_coincide_con_la_evidencia_del_flexpendant(self):
        archivo = PROJECT / 'docs/conexion_abb/evidencias/g2_fk_vs_controlador_pose1_2026-10-29.json'
        evidencia = json.loads(archivo.read_text(encoding='utf-8'))
        flexpendant = evidencia['flexpendant']
        w, x, y, z = flexpendant['cuaternion_q1_q4']
        _, _, _, transforms = kinematics()
        rotacion = transforms.quaternion_to_matrix(x, y, z, w)
        pose_abb = [*flexpendant['xyz_mm'], *transforms.matrix_to_rpy_deg(rotacion)]
        pose_fk = pose_of(evidencia['ejes_deg_rws'], 'brida')
        error_mm, error_deg = pose_error(pose_fk, pose_abb)
        self.assertLess(error_mm, 0.02)
        self.assertLess(error_deg, 0.005)
