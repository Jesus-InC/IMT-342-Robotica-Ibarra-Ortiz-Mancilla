"""Ejecuta el ensayo de cinemática directa y publica los ángulos medidos en ROS 2."""

import argparse
from datetime import datetime, timezone
import getpass
import math
import os
from pathlib import Path
import sys

import rclpy
from rclpy.context import Context
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
import requests
from requests.auth import HTTPDigestAuth
from sensor_msgs.msg import JointState

from irb120_conexion.rutas import DEFAULT_OUTPUT
from irb120_control.panel.simulado import SimulatedMover
from irb120_control.rws_j6 import Refused, build_base_url
from irb120_control.rws_mover import MAX_STEP_DEG, logout
from irb120_control.secuencia_fk import MoverAuto, ejecutar


class NodoFk(Node):
    def __init__(self, context):
        super().__init__('irb120_ensayo_fk', context=context)
        self.articulaciones = self.create_publisher(JointState, '/irb120/ensayo_fk/joint_states', 10)

    def publicar_medida(self, angulos):
        mensaje = JointState()
        mensaje.header.stamp = self.get_clock().now().to_msg()
        mensaje.name = [f'joint_{eje}' for eje in range(1, 7)]
        mensaje.position = [math.radians(angulo) for angulo in angulos]
        self.articulaciones.publish(mensaje)


def ejecutar_real(nodo, args, base):
    from irb120_control.celda import cargar_celda
    celda = cargar_celda()
    if not celda.medida and not args.ensayo_j6_restringido:
        raise Refused('Ciclo físico bloqueado hasta completar la geometría de la estructura.')
    args.log_dir.mkdir(parents=True, exist_ok=True)
    fecha = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%fZ')
    registro = args.log_dir / f'ensayo_fk_{fecha}.jsonl'
    clave = getpass.getpass(f'Contraseña RWS de "{args.user}" (no se guarda): ')
    with requests.Session() as sesion:
        sesion.trust_env = False
        sesion.auth = HTTPDigestAuth(args.user, clave)
        mover = MoverAuto(sesion, base, session_factory=requests.Session, log=registro, celda=celda)
        mover.on_joints = nodo.publicar_medida
        try:
            identidad = mover.connect()
            print(f"Controlador {identidad['name']} | RobotWare {identidad['rwversionname']} | "
                  f"módulo {mover.module_version}")
            inicio = mover.joints()[0]
            if args.ensayo_j6_restringido:
                from irb120_control.ensayo_j6_restringido import validar
                celda = validar(celda, args.ejes, args.amplitud, inicio)
                mover._celda = celda
                mover.comprobar_recorrido([inicio])
                print('Ensayo restringido: solo J6 ±1° desde la postura validada.', flush=True)
            if args.arrancar:
                from irb120_control.preparacion_fk import preparar

                mover.comprobar_recorrido([mover.joints()[0]])
                preparar(mover, echo=print)
            puntos = ejecutar(mover, args.amplitud, args.ejes, paso=args.paso, timeout=args.timeout)
            if args.arrancar:
                mover.finish()
                print('Solicitud de cierre enviada a ServidorPC.')
            return puntos
        finally:
            mover.rmmp.close()
            logout(mover)
            if registro.is_file():
                print(f'Registro: {registro}')


def main(argv=None):
    argumentos = sys.argv[1:] if argv is None else argv
    completos = ['ensayo_fk', *argumentos]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--real', action='store_true', help='Ejecuta el ciclo en el IRC5 en AUTO.')
    parser.add_argument('--arrancar', action='store_true',
                        help='Arranca ServidorPC antes de ejecutar el ensayo real.')
    parser.add_argument('--ejes', type=int, nargs='+', choices=range(1, 7), default=list(range(1, 7)),
                        help='Ejes en el orden de ensayo (por defecto 1 a 6).')
    parser.add_argument('--amplitud', type=float, default=2., help='Excursión en grados a cada lado.')
    parser.add_argument('--ensayo-j6-restringido', action='store_true',
                        help='Solo J6 ±1° desde la postura validada, con el panel general bloqueado.')
    parser.add_argument('--paso', type=float, default=5., help='Cambio máximo por eje en cada orden.')
    parser.add_argument('--timeout', type=float, default=120., help='Segundos de espera por orden.')
    parser.add_argument('--host', default=os.environ.get('ROBOT_HOST', '192.168.125.1'))
    parser.add_argument('--user', default='Default User')
    parser.add_argument('--http-port', type=int, default=80)
    parser.add_argument('--log-dir', type=Path, default=DEFAULT_OUTPUT / 'control_articular/rws_mover')
    args = parser.parse_args(remove_ros_args(args=completos)[1:])
    if args.arrancar and not args.real:
        parser.error('--arrancar requiere --real')
    if args.ensayo_j6_restringido and not args.real:
        parser.error('--ensayo-j6-restringido requiere --real')
    if not 0 < args.paso <= MAX_STEP_DEG:
        parser.error(f'--paso debe ser mayor que 0 y como máximo {MAX_STEP_DEG:g}')
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout debe ser finito y positivo')
    base = None
    if args.real:
        try:
            base = build_base_url(args.host, args.http_port)
        except ValueError as exc:
            parser.error(str(exc))

    # Mantener Ctrl+C como KeyboardInterrupt para salir de la secuencia síncrona.
    contexto = Context()
    rclpy.init(args=completos, context=contexto, signal_handler_options=SignalHandlerOptions.NO)
    nodo = lock = None
    try:
        if args.real:
            from irb120_control.panel.arranque import bloquear
            lock = bloquear(parser)
        nodo = NodoFk(context=contexto)
        if args.real:
            puntos = ejecutar_real(nodo, args, base)
        else:
            from irb120_control.celda import cargar_celda
            celda = cargar_celda()
            mover = SimulatedMover(celda=celda)
            mover.on_joints = nodo.publicar_medida
            print('SIMULACIÓN del ciclo de cinemática directa', flush=True)
            puntos = ejecutar(mover, args.amplitud, args.ejes, simulado=True,
                              paso=args.paso, timeout=args.timeout)
        nodo.articulaciones.wait_for_all_acked(Duration(seconds=0.5))
        print(f'Ciclo completo: {puntos} puntos confirmados.')
        return 0
    except (Refused, ValueError, requests.RequestException, OSError, EOFError) as exc:
        print('DETENIDO:', exc, file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print('\nInterrumpido en la PC.', file=sys.stderr)
        if args.real:
            print('Para detener el robot, usar Stop en el FlexPendant.', file=sys.stderr)
        return 130
    finally:
        if nodo is not None:
            nodo.destroy_node()
        contexto.try_shutdown()
        if lock is not None:
            lock.close()


if __name__ == '__main__':
    raise SystemExit(main())
