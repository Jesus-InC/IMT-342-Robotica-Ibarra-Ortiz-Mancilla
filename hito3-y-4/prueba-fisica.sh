#!/usr/bin/env bash
# Prueba del IRB 120 desde el workspace, con el entorno ROS 2 Jazzy.
set -eo pipefail
cd -- "$(dirname -- "$0")"
estado_celda() {
  PYTHONPATH="$PWD/src/irb120_conexion:$PWD/src/irb120_control${PYTHONPATH:+:$PYTHONPATH}" /usr/bin/python3 -m irb120_control.celda
}
case "${1:-}" in
  --pruebas)
    ./brazo.sh pruebas
    for prueba in src/irb120_rviz_panel/test/probar_*.sh; do bash "$prueba"; done
    exit 0 ;;
  --comprobar-celda) estado_celda; exit ;;
  --simulado) modo=3 ;;
  "") modo="" ;;
  *) echo 'Uso: ./prueba-fisica.sh [--simulado | --pruebas | --comprobar-celda]'; exit 2 ;;
esac
if [[ "$modo" != 3 && ! -t 0 ]]; then echo 'Ejecuta este archivo en una terminal de Ubuntu.'; exit 2; fi
mkdir -p salidas
registro="salidas/prueba_fisica_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee -a "$registro") 2>&1
export PYTHONUNBUFFERED=1
if [[ -z "$modo" ]]; then
  echo 'ABB IRB 120 · Control del brazo'
  echo '1. Panel físico RViz: FK, IK, trayectorias, rutas guardadas, dinámica y velocidad global.'
  echo '2. Ciclo automático de J6: +1°, −1° y regreso, con verificación de la celda.'
  echo '3. Simulación de la presentación en RViz, con ensayo de rutas guardadas.'
  read -r -p 'Elige 1, 2 o 3 (Enter = panel físico): ' modo
fi
case "${modo:-1}" in
  1) orden=(./panel-fk.sh --real --arrancar) ;;
  2) orden=(./ensayo.sh --real --arrancar --ejes 6 --amplitud 1) ;;
  3) orden=(./panel-fk.sh --simulado) ;;
  *) echo 'Prueba cancelada.'; exit 2 ;;
esac
plugin=install/irb120_rviz_panel/lib/libirb120_rviz_panel.so
marca=build/.panel-fk-compilado
if [[ ! -x install/irb120_control/lib/irb120_control/panel_fk || ! -s "$plugin" || ! -f "$marca" ]] ||
   [[ -n "$(find src/irb120_rviz_panel src/irb120_control -type f \( -name '*.cpp' -o -name '*.hpp' -o -name '*.xml' -o -name CMakeLists.txt -o -name setup.py \) -newer "$marca" -print -quit)" ]]; then
  ./compilar.sh
  touch "$marca"
fi
if [[ "$modo" == 3 ]]; then exec "${orden[@]}"; fi
celda_rc=0
estado_celda || celda_rc=$?
if ((celda_rc != 0)); then
  if ((celda_rc == 3)) && [[ "${modo:-1}" == 1 ]]; then
    echo 'Lectura de encoders y brida ABB. Introduce la contraseña RWS cuando la terminal la solicite.'
    exec ./panel-fk.sh --real
  fi
  exit "$celda_rc"
fi
mkdir -p salidas/control_articular
while ! flock -n salidas/control_articular/instancia.lock true; do
  read -r -p 'Hay otra sesión abierta. Cierra la ventana de RViz anterior y pulsa Enter aquí: ' _
done
echo 'Con el responsable de la celda, comprueba que el recorrido esté libre, AUTO seleccionado, Motors On y RAPID detenido.'
echo 'Si quedó una orden interrumpida, revisa su estado antes de iniciar un ciclo nuevo. Ten el Stop del controlador al alcance.'
read -r -p 'Cuando la celda esté lista, escribe LISTO para continuar: ' listo
[[ "$listo" == LISTO ]] || { echo 'Prueba cancelada.'; exit 0; }
echo 'Introduce la contraseña RWS en esta terminal. Espera a que la PC confirme LabJointRws/ServidorPC.'
echo 'Pulsa Iniciar únicamente en el diálogo «Aceptar objetivos enviados por la PC?» del FlexPendant.'
if [[ "${modo:-1}" == 1 ]]; then
  echo 'En RViz: lee el ángulo medido, escribe el objetivo ABSOLUTO en grados y pulsa Enter. Revisa la vista naranja y confirma Solo Jn.'
  echo 'En Inversa, calcula las ramas de Pieper, revisa la viabilidad y previsualiza la rama antes del envío.'
  echo 'En Ruta, guarda y ordena las posturas articulares para ejecutar la secuencia completa.'
  echo 'El selector de velocidad regula las próximas órdenes. Para enviar con el mouse activa el seguimiento, arrastra el puntero y suelta.'
  echo 'Para probar J6 a +1° desde su postura actual, escribe el valor medido de J6 más 1°. Para volver, usa el ángulo inicial.'
else
  echo 'Al aceptar Iniciar comenzará el ciclo físico de J6. Espera las tres llegadas y el cierre del servidor.'
fi
echo "Registro de terminal: $PWD/$registro"
resultado=0
"${orden[@]}" || resultado=$?
if ((resultado)); then echo 'El ensayo se detuvo. Revisa el mensaje anterior y el estado del IRC5 antes de repetir.'; fi
read -r -p 'Pulsa Enter para cerrar esta terminal.' _ || true
exit "$resultado"
