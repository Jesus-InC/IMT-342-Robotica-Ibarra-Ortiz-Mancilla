"""Preparación de un ciclo nuevo desde la entrada de ServidorPC."""
import time

from requests.exceptions import ConnectionError, Timeout

from irb120_control.rws_j6 import Refused


INTERVALO_LECTURA_S = .75


def preparar(mover, echo=print, *, timeout=125.):
    estado = mover.status()
    if estado['execution'] != 'stopped':
        puntero, _ = mover.pointer()
        modulo = puntero.get('modulename') or puntero.get('modulemame') or 'módulo desconocido'
        rutina = puntero.get('routinename') or 'rutina desconocida'
        raise Refused(f'Preparar un ciclo nuevo requiere RAPID detenido. '
                      f'El puntero está en {modulo}/{rutina}; revisa la sesión activa en el FlexPendant.')
    if estado['module'] not in ('servidor_v3_auto', 'servidor_v4_auto'):
        raise Refused(f"Módulo incompatible: {estado['module']}.")
    if estado['opmode'] != 'AUTO' or estado['ctrlstate'] != 'motoron':
        raise Refused(f"Se necesita AUTO y motoron. Estado: {estado['opmode']} / {estado['ctrlstate']}.")
    seq = estado['pcSeq']
    # Un arranque fresco en la rutina descarta la orden anterior al aceptar «Iniciar».
    # Reanudar una instrucción MoveAbsJ detenida ejecutaría la trayectoria anterior.
    echo(f"Puntero antes del arranque: {mover.pointer()[0]}")
    echo(f"Secuencias previas: PC {seq:g}, robot {estado['rbSeq']:g}.")
    # Si el estado persistente ya parecía listo antes de arrancar, esperar su caída.
    espera_reinicio = (estado['rbActivo'] == 1 and estado['rbCodigo'] == 0
                       and estado['pcFin'] == 0 and estado['rbSeq'] == seq)
    mover.start_server(echo=echo)
    limite = time.monotonic() + timeout
    error_lectura = None
    while time.monotonic() < limite:
        try:
            estado = mover.status()
        except (Timeout, ConnectionError) as exc:
            if error_lectura is None:
                echo('RWS dejó de responder durante la espera. Reintentando la lectura del estado.')
            error_lectura = exc
            time.sleep(INTERVALO_LECTURA_S)
            continue
        if error_lectura is not None:
            echo('Lectura RWS recuperada. Verificando estado y secuencia de ServidorPC.')
            error_lectura = None
        if estado['execution'] != 'running' or estado['opmode'] != 'AUTO' or estado['ctrlstate'] != 'motoron':
            raise Refused('El controlador salió del estado de ejecución AUTO.')
        if estado['pcSeq'] != seq:
            raise Refused('Cambió pcSeq durante la espera de Iniciar.')
        if estado['rbActivo'] == 0:
            espera_reinicio = False
        if (not espera_reinicio and estado['rbActivo'] == 1 and estado['rbCodigo'] == 0 and estado['pcFin'] == 0
                and estado['rbSeq'] == seq):
            if estado['module'] == 'servidor_v4_auto':
                mover.configurar_velocidad_v4(min(8, mover.velocidad_max_pct))
            return
        time.sleep(INTERVALO_LECTURA_S)
    if error_lectura is not None:
        raise Refused(f'No se recuperó la lectura RWS antes de que terminara la espera: {error_lectura}. '
                      'Verifica el estado de RAPID en el FlexPendant antes de iniciar otro ciclo.')
    try:
        instrucciones = mover.instrucciones_ui_activas()
    except (Refused, Timeout, ConnectionError) as exc:
        raise Refused(f'Sin aceptación de ServidorPC. No se pudo consultar el diálogo activo: {exc}') from exc
    if any(fila.get('instr') == 'TPReadFK' and fila.get('stack', '').startswith('RAPID/T_ROB1/')
           for fila in instrucciones):
        raise Refused('Sin aceptación de ServidorPC. T_ROB1 tiene una pregunta activa. '
                      'Revisa la Ventana del operador en el FlexPendant.')
    raise Refused('Sin aceptación de ServidorPC. Al terminar la espera, el IRC5 no informó '
                  'una pregunta activa de T_ROB1. Revisa el puntero y la ejecución en el FlexPendant.')
