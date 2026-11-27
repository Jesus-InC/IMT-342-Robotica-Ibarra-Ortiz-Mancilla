"""Panel FK del ABB IRB 120 dentro de RViz.

Sin argumentos usa el simulador. --real conecta al IRC5 en AUTO.
--real --arrancar prepara ServidorPC y espera «Iniciar» en el FlexPendant.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import fcntl
import math
import os
from pathlib import Path
import signal
import tempfile
import threading
import time
import webbrowser

from irb120_conexion.rutas import PROJECT
from irb120_conexion.nodos.lectura_articular.puente_rws import build_base_url
from irb120_control.rws_j6 import Refused
from irb120_control.rws_mover import MAX_STEP_DEG
from irb120_control.panel import conexion, vista
from irb120_control.panel.estado import Panel

LOCK = PROJECT / 'salidas/control_articular/instancia.lock'


def argumentos(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--host', default=os.environ.get('ROBOT_HOST', '192.168.125.1'))
    parser.add_argument('--user', default='Default User')
    parser.add_argument('--http-port', type=int, default=80, help='Puerto RWS; distinto de 80 solo en 127.0.0.1')
    parser.add_argument('--paso', type=float, default=5., help='Máximo cambio por eje en cada orden (≤40°)')
    parser.add_argument('--timeout', type=float, default=120., help='Segundos de espera por orden')
    modos = parser.add_mutually_exclusive_group()
    modos.add_argument('--simulado', action='store_true', help='Practicar con el brazo simulado (predeterminado)')
    modos.add_argument('--real', action='store_true', help='Conectar con el IRC5 real en AUTO')
    parser.add_argument('--arrancar', action='store_true', help='Iniciar ServidorPC y esperar al FlexPendant')
    parser.add_argument('--web', action='store_true', help='Abrir también la página local')
    parser.add_argument('--panel-port', type=int, default=8770, help='Puerto de la página local (--web)')
    parser.add_argument('--no-rviz', action='store_true')
    parser.add_argument('--no-browser', action='store_true')
    parser.add_argument('--duration', type=float, default=0, help=argparse.SUPPRESS)
    parser.add_argument('--log-dir', type=Path, default=PROJECT / 'salidas/control_articular/rws_mover')
    args = parser.parse_args(argv)
    args.simulado = not args.real
    if args.arrancar and not args.real:
        parser.error('--arrancar requiere --real')
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout debe ser un número finito positivo')
    if not 0 < args.paso <= MAX_STEP_DEG:
        parser.error(f'--paso debe estar entre 0 y {MAX_STEP_DEG:g}')
    if not 1024 <= args.panel_port <= 65535:
        parser.error('--panel-port debe estar entre 1024 y 65535')
    try:
        args.base = build_base_url(args.host, args.http_port)
    except ValueError as exc:
        parser.error(str(exc))
    return parser, args


def bloquear(parser):
    """Mismos tópicos que control_*: nunca dos sesiones a la vez."""
    LOCK.parent.mkdir(parents=True, exist_ok=True)
    handle = LOCK.open('a')
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        handle.close()
        parser.error('Ya hay una sesión de control o de panel abierta. Cerrarla antes de iniciar otra.')
    return handle


def leer_en_segundo_plano(panel, stop):
    def reader():
        count = 0
        while not stop.wait(.3):
            panel.poll(full=count % 5 == 0)   # postura cada 0,3 s; estado completo cada 1,5 s
            count += 1
    hilo = threading.Thread(target=reader, daemon=True, name='panel-lectura')
    hilo.start()
    return hilo


def instrucciones(con_panel, url):
    lines = ['', 'RViz: robot sólido = postura medida; naranja = objetivo.']
    if con_panel:
        lines.append('En Directa edita un ángulo en grados. Inversa permite elegir una rama y Trayectoria calcula el perfil y los torques.')
        lines.append('En Ruta guarda posturas, ordena la lista y reproduce la secuencia completa.')
    else:
        lines.append('AVISO: panel C++ sin compilar (./brazo.sh compilar). Quedan los controles 3D y --web.')
    if url:
        lines.append(f'Página local: {url}')
    lines += ['Cerrar el panel NO detiene el robot: habilitador, Stop o paro de emergencia.',
              'Ctrl+C aquí cierra panel y RViz.', '']
    print('\n'.join(lines), flush=True)


def main(argv=None):
    parser, args = argumentos(argv)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = '121' if args.simulado else '120'
    if not args.no_rviz and not vista.panel_disponible():
        parser.error('No se encontró el plugin de RViz. Ejecutar ./compilar.sh y usar ./panel-fk.sh.')
    from irb120_control.rviz_control import model_joints
    model_joints()  # no se inicia si modelo/URDF discrepan
    args.log_dir.mkdir(parents=True, exist_ok=True)
    lock = bloquear(parser)
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from irb120_control.panel.puente_ros import PuenteRos, crear_nodo
    from irb120_control.panel.rviz_controles import RvizControls
    mover = session = keeper = server = node = reader = panel = None
    reloj_estado = None
    children, stop = [], threading.Event()
    servidor_propio = False
    try:
        from irb120_control.celda import cargar_celda
        celda = cargar_celda()
        if args.real and not celda.medida:
            args.arrancar = False
            print('LECTURA FÍSICA · geometría pendiente. RAPID permanece bajo el control del operador.', flush=True)
        mover, session = conexion.abrir(args.base, args.user, args.log_dir, args.simulado, celda=celda)
        if args.arrancar:
            from irb120_control.preparacion_fk import preparar
            mover.comprobar_recorrido([mover.joints()[0]])
            preparar(mover)
            servidor_propio = True
        panel = Panel(mover, step=args.paso, timeout=args.timeout, simulated=args.simulado,
                      require_auto=args.real)
        panel.set_tool('brida' if celda.herramienta is None else 'tcp')
        panel.poll()
        keeper = mover.start_keeper()
        reader = leer_en_segundo_plano(panel, stop)
        url = None
        if args.web:
            from irb120_control.panel.web import serve
            server, _ = serve(panel, args.panel_port)
            url = f'http://127.0.0.1:{server.server_address[1]}/'
            if not args.no_browser:
                threading.Thread(target=lambda: webbrowser.open(url), daemon=True).start()
        rclpy.init(args=[])
        node = crear_nodo()
        reloj_estado = Node('irb120_panel_publicaciones', use_global_arguments=False)
        archivo_ruta = args.log_dir.parent / 'rutas' / ('simulada.json' if args.simulado else 'fisica.json')
        bridge = PuenteRos(node, panel, archivo_ruta, reloj_estado=reloj_estado)  # noqa: F841
        controls = RvizControls(node, panel)    # noqa: F841
        con_panel = vista.panel_disponible()
        with tempfile.TemporaryDirectory(prefix='irb120_panel_') as directory:
            children = vista.lanzar(vista.preparar(directory, con_panel), rviz=not args.no_rviz)
            instrucciones(con_panel, url)

            def interrupt(*_):
                raise KeyboardInterrupt
            signal.signal(signal.SIGTERM, interrupt)
            started = time.monotonic()
            with SingleThreadedExecutor() as publicador, ThreadPoolExecutor(max_workers=1) as hilos:
                publicador.add_node(reloj_estado)

                def publicar_estado():
                    while not stop.is_set() and rclpy.ok():
                        publicador.spin_once(timeout_sec=.1)

                publicando = hilos.submit(publicar_estado)
                try:
                    while rclpy.ok():
                        if publicando.done():
                            publicando.result()
                            break
                        rclpy.spin_once(node, timeout_sec=.05)
                        for child in children:
                            code = child.poll()
                            if code is not None:
                                if code != 0:
                                    print(f'El proceso {child.args[0]} terminó con código {code}.', flush=True)
                                return 0 if code == 0 else 2
                        if args.duration and time.monotonic() - started >= args.duration:
                            break
                finally:
                    stop.set()
    except KeyboardInterrupt:
        pass
    except ValueError as exc:
        print('DETENIDO:', exc, flush=True)
        return 2
    except (OSError, EOFError) as exc:  # incluye errores de red de requests y puerto ocupado
        print('No se pudo iniciar el panel:', exc, flush=True)
        return 2
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        stop.set()
        if keeper is not None:
            keeper.set()
        if server is not None:
            server.shutdown()
        if panel is not None:
            panel.cerrar()
        if reader is not None:
            reader.join()
        if servidor_propio:
            try:
                estado = mover.status()
                if (estado['execution'] == 'running' and estado['opmode'] == 'AUTO'
                        and estado['rbActivo'] == 1 and estado['pcFin'] == 0
                        and estado['pcSeq'] == estado['rbSeq']):
                    mover.finish()
                    print('Cierre de ServidorPC solicitado.', flush=True)
            except (OSError, ValueError) as exc:
                print(f'Revisar ServidorPC en el FlexPendant. Falló el cierre: {exc}', flush=True)
        if mover is not None:
            conexion.cerrar(mover, session)
        vista.detener(children)
        if node is not None:
            node.destroy_node()
        if reloj_estado is not None:
            reloj_estado.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lock.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
