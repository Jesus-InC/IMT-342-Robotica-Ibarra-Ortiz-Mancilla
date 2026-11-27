# irb120_rviz_panel

Plugin de RViz2 en C++ que añade el panel **«IRB 120»**: muestra el estado del robot, permite editar los ángulos J1–J6 o una pose cartesiana (con cinemática inversa) y enviar el objetivo al robot. **El panel no habla con el robot**: solo intercambia texto con el nodo Python `irb120_panel_rws`.

## Compilar

Una vez, o tras cambiar los fuentes (requiere ROS 2 Jazzy):

```bash
cd ros2_ws
./brazo.sh compilar     # equivale a: colcon build --packages-select irb120_rviz_panel
```

## Usar

```bash
./brazo.sh panel        # robot real
./brazo.sh simulado     # sin robot, para practicar
```

Abre RViz con el panel y el control 3D. Si el panel no está compilado, `arranque.py` lo avisa y quedan el control 3D y `--web`. Detalle del uso: [COMO_FUNCIONA.md §7](../../../docs/conexion_abb/COMO_FUNCIONA.md) y [MOVER_DESDE_PC.md](../../../docs/conexion_abb/MOVER_DESDE_PC.md).

La pestaña **Articulaciones · FK** muestra la lectura J1–J6 al lado de los controles del objetivo y la pose del TCP respecto a la base. Cada casilla y su deslizador comparten los límites de movimiento del backend. Los cambios en estos controles actualizan la vista previa. **Solo Jn** confirma el envío de un eje y el backend toma las otras cinco posiciones de una nueva lectura. **Enviar objetivo J1–J6** confirma el vector completo. Las pestañas **Inversa**, **Verificación** y **Registro** reúnen los detalles del ensayo.

## Cómo se comunica

Dos tópicos `std_msgs/String` con un JSON cada uno (sin mensajes propios):

| Tópico | Sentido | Contenido |
|---|---|---|
| `/irb120/panel/estado` | nodo a panel | Modo, motores, RAPID, ángulos medidos y objetivo, `limites`, `pose_tcp_medida`, `pose_tcp_objetivo`, ramas de IK, registro |
| `/irb120/panel/orden` | panel a nodo | `{"id", "accion", ...}`. Edición de vista previa `objetivo` con `q`, envío individual `enviar_eje` con `eje` (1–6) y `valor` en grados, y envío del vector `enviar` con `q`. Otras acciones incluyen `ik`, `cancelar`, `sincronizar`, `paso`, `herramienta` y `terminar`. |

`iniciar.sh` limita el descubrimiento ROS a `localhost` en el modo `panel`, de modo que otras máquinas de la red no pueden publicar órdenes. Los envíos al robot piden confirmación.

## Archivos fuente (`src/`)

| Archivo | Papel |
|---|---|
| `panel_irb120.cpp/.hpp` | Ventana principal: compone los bloques y las acciones (enviar, cancelar, terminar), con cuadros de confirmación |
| `widget_estado.cpp/.hpp` | Bloque «Estado del robot»: modo, motores, RAPID, servidor, módulo y lo que falta |
| `widget_ejes.cpp/.hpp` | Bloque «Ángulos J1–J6»: medido, objetivo (casilla y deslizador) y cambio por eje |
| `widget_pose.cpp/.hpp` | Bloque de pose cartesiana: punto de referencia (TCP o brida), pose pedida y tabla de ramas de Pieper |
| `cliente_ros.cpp/.hpp` | Suscripción a `/irb120/panel/estado` y publicación en `/irb120/panel/orden` |
| `json_util.hpp` | Lectura tolerante del JSON (cualquier clave puede faltar o ser `null`) |

Registro del plugin: `plugins_description.xml`. Dependencias: `rclcpp`, `rviz_common`, `pluginlib`, `std_msgs`, Qt5 (ver `package.xml`).
