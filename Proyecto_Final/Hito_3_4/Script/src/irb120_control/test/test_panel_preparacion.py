"""Recuperación de lecturas durante el arranque, sin controlador físico."""
import unittest
from unittest.mock import Mock, patch

from requests.exceptions import ReadTimeout

from irb120_control.preparacion_fk import preparar
from irb120_control.rws_j6 import Refused


class PreparacionTest(unittest.TestCase):
    def setUp(self):
        self.mover = Mock(velocidad_max_pct=75)
        self.mover.pointer.return_value = ({'modulemame': 'LabJointRws', 'routinename': 'ServidorPC'}, '')
        self.detenido = {'execution': 'stopped', 'module': 'servidor_v4_auto', 'opmode': 'AUTO',
                         'ctrlstate': 'motoron', 'pcSeq': 114, 'rbSeq': 114, 'rbActivo': 0,
                         'rbCodigo': 2, 'pcFin': 1}
        self.aceptado = dict(self.detenido, execution='running', rbActivo=1, rbCodigo=0, pcFin=0)

    def test_reanuda_lectura_sin_repetir_el_arranque(self):
        self.mover.status.side_effect = [self.detenido, ReadTimeout('sin respuesta'), self.aceptado]
        mensaje = Mock()
        with patch('irb120_control.preparacion_fk.time.sleep'):
            preparar(self.mover, echo=mensaje)
        self.mover.start_server.assert_called_once_with(echo=mensaje)
        self.mover.configurar_velocidad_v4.assert_called_once_with(8)
        self.assertTrue(any('Lectura RWS recuperada' in c.args[0] for c in mensaje.call_args_list))

    def test_despues_de_un_timeout_sigue_rechazando_secuencia_distinta(self):
        self.mover.status.side_effect = [self.detenido, ReadTimeout('sin respuesta'),
                                         dict(self.aceptado, pcSeq=115)]
        with patch('irb120_control.preparacion_fk.time.sleep'), self.assertRaisesRegex(Refused, 'pcSeq'):
            preparar(self.mover, echo=Mock())
        self.mover.start_server.assert_called_once()
        self.mover.configurar_velocidad_v4.assert_not_called()

    def test_no_reemplaza_una_sesion_que_ya_esta_ejecutandose(self):
        self.mover.status.return_value = self.aceptado
        with self.assertRaisesRegex(Refused, 'LabJointRws/ServidorPC'):
            preparar(self.mover, echo=Mock())
        self.mover.start_server.assert_not_called()

    def test_espera_vencida_indica_si_el_irc5_tiene_una_pregunta(self):
        self.mover.status.return_value = self.detenido
        for instrucciones, mensaje in (
                ([], 'no informó una pregunta'),
                ([{'instr': 'TPReadFK', 'stack': 'RAPID/T_ROB1/%$104'}], 'tiene una pregunta activa')):
            with self.subTest(instrucciones=instrucciones), self.assertRaisesRegex(Refused, mensaje):
                self.mover.instrucciones_ui_activas.return_value = instrucciones
                preparar(self.mover, echo=Mock(), timeout=0.)
        self.mover.configurar_velocidad_v4.assert_not_called()
