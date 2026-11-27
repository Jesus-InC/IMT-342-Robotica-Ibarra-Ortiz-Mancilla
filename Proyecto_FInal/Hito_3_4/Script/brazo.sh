#!/usr/bin/env bash
# brazo.sh · todos los comandos para mover el ABB IRB 120 desde la PC (RWS + LabJointRws v2).
# Uso: ./brazo.sh <comando> [opciones]     ·     ./brazo.sh ayuda
# Cada comando que habla con el robot pide la contraseña RWS de "Default User"; no se guarda.
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
host="${ROBOT_HOST:-192.168.125.1}"
cmd="${1:-ayuda}"
[[ $# -gt 0 ]] && shift
run() { exec "$here/iniciar.sh" "$@"; }

ayuda() {
  cat <<EOF
brazo.sh · IRB 120 desde la PC        (robot: $host · cambiar con ROBOT_HOST=...)

  PREPARAR
    ./brazo.sh enlace          cable, IP de la PC, ping y puerto RWS (no pide contraseña)
    ./brazo.sh estado          modo, motores, RAPID, módulo y ángulos; dice qué FALTA
    ./brazo.sh respaldar       copia los módulos RAPID del robot a rapid/respaldo_controlador/ (solo lectura)
    ./brazo.sh limpiar         vacía un objetivo pendiente     (llave AUTO, motores OFF)
    ./brazo.sh instalar        instala LabJointRws v2 (manual) (llave AUTO, motores OFF)
    ./brazo.sh instalar-auto   v2 que acepta modo AUTO         (llave AUTO, motores OFF, con autorización)

  MOVER (todo en RViz: panel «IRB 120» + control 3D de la pose)
    ./brazo.sh panel           robot real: ángulos, pose con cinemática inversa, Enviar al robot
    ./brazo.sh arrancar        solo AUTO: pone el puntero en ServidorPC y arranca RAPID (luego «Iniciar» en el FlexPendant)
    ./brazo.sh simulado        lo mismo sin robot, para practicar     (añadir --web para la página local)
    ./brazo.sh automatico      prueba por FK los ejes J1–J6 y regresa al inicio (simulado)
                               --ejes 1 6 --amplitud 2 elige ejes y grados; --real usa el IRC5 en AUTO
    ./brazo.sh terminal        prompt de órdenes: j6 +5 · j3= 20 · abs 0 0 0 0 30 0 · estado · fin
    ./brazo.sh mover j6 +5     una sola orden y sale

  CERRAR
    ./brazo.sh terminar        termina ServidorPC en el robot (pcFin=1)

  OTROS
    ./brazo.sh compilar        compila el panel «IRB 120» de RViz (una vez, o tras cambiarlo)
    ./brazo.sh pruebas         pruebas offline (sin robot ni red)
    ./brazo.sh ayuda           esta ayuda y los pasos del FlexPendant

PANEL FK · ServidorPC (V4 AUTO ya presente en el IRC5 del laboratorio)
  ./panel-fk.sh                     RViz con simulador
  ./panel-fk.sh --real --arrancar    AUTO + Motors On + RAPID detenido; aceptar «Iniciar»
  ./panel-fk.sh --real               conectarse a un servidor activo
  Un deslizador o una casilla cambia la vista previa. El botón de Jn envía solo ese eje.

PARAR EL ROBOT: soltar el habilitador, Stop, Motors Off o paro de emergencia.
Ctrl+C en la PC NO detiene el robot.
EOF
}

case "$cmd" in
  ayuda|help|-h|--help) ayuda ;;
  enlace)
    echo "== IP de la PC en la red del robot (192.168.125.x)"
    ip -br addr | grep -E '192\.168\.125\.' || echo "   NINGUNA: conectar el cable al puerto X2 Service y esperar el DHCP."
    echo "== Ping a $host"
    if ping -c 3 -W 1 "$host"; then echo "   OK"; else echo "   SIN RESPUESTA"; exit 2; fi
    echo "== Puerto RWS (HTTP 80)"
    if timeout 3 bash -c ": </dev/tcp/$host/80" 2>/dev/null; then echo "   ABIERTO: siguiente paso ./brazo.sh estado"
    else echo "   CERRADO"; exit 2; fi ;;
  estado)   run rws_mover estado --host "$host" "$@" ;;
  limpiar)  run rws_j6 limpiar --host "$host" "$@" ;;
  respaldar) run respaldar --host "$host" "$@" ;;
  instalar) run rws_mover instalar --host "$host" "$@" ;;
  instalar-auto)
    echo "Instala la variante que deja mover el robot en AUTO, SIN habilitador."
    echo "Solo con autorización del responsable y nadie dentro del alcance del brazo."
    read -r -p 'Escribir AUTO para continuar: ' answer
    [[ "$answer" == AUTO ]] || { echo "Cancelado."; exit 1; }
    run rws_mover instalar --auto --host "$host" "$@" ;;
  panel)    run panel --real --host "$host" "$@" ;;
  simulado) run panel --simulado "$@" ;;
  automatico) run rws_mover automatico --host "$host" "$@" ;;
  terminal) run rws_mover interactivo --host "$host" "$@" ;;
  arrancar) run rws_mover arrancar --host "$host" "$@" ;;
  mover)
    [[ $# -gt 0 ]] || { echo 'Uso: ./brazo.sh mover j6 +5   |   mover j3= 20   |   mover abs J1 J2 J3 J4 J5 J6'; exit 2; }
    run rws_mover mover "$@" --host "$host" ;;
  terminar) run rws_mover terminar --host "$host" "$@" ;;
  compilar)
    exec "$here/compilar.sh" "$@" ;;
  pruebas)
    if [[ -f /opt/ros/jazzy/setup.bash ]]; then source /opt/ros/jazzy/setup.bash; fi
    export PYTHONDONTWRITEBYTECODE=1
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    py="${ROS_PY312:-$HOME/ros_py312/bin/python}"; [[ -x "$py" ]] || py=python3
    cd "$here"
    "$py" -m unittest discover -s src/irb120_control/test -p 'test_r[we]*.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_panel*.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_*fk.py' ;;
  *) echo "Comando desconocido: $cmd"; echo; ayuda; exit 2 ;;
esac
