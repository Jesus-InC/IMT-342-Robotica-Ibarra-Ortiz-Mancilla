# ABB IRB 120 · cinemática, trayectorias y dinámica en RViz

Desde la carpeta del workspace se puede abrir el panel con un solo comando.

```bash
cd hito3-y-4
./prueba-fisica.sh
```

Elige **1** para el panel físico, **2** para el ciclo automático de J6 de ±1° o **3** para el panel simulado. `./prueba-fisica.sh --simulado` abre directamente el simulador. El lanzador prepara ROS 2 Jazzy y compila el plugin si hace falta.

**Configuración del laboratorio.** Las caras interiores están a 20 cm hacia −X, 50 cm hacia +X y 35 cm a cada lado en Y, medidos desde J1. La cara superior queda a 19 cm del plano de montaje. El robot tiene la brida libre. [Mediciones y croquis](docs/celda/README.md)

Las tres opciones usan el modelo del bastidor con 10 mm de margen y 1° de tolerancia articular por eje. Si se vuelve a dejar la celda pendiente de validación, la opción **1** queda en solo lectura y la opción **2** se bloquea. La aplicación arranca con **Brida** si la brida está libre. **TCP** desplaza el punto calculado 150 mm sobre el eje Z local de la brida. Seleccionar este punto o simular la masa de la pinza en dinámica conserva la geometría física declarada en la configuración.

```bash
./prueba-fisica.sh --simulado
./prueba-fisica.sh --pruebas
./prueba-fisica.sh --comprobar-celda
```

El comprobador devuelve 0 si la configuración está completa, 3 si está pendiente y 2 si es inválida. La matriz de presentación incluye pruebas con datos sintéticos y criterios por modalidad. [Pruebas de presentación](docs/PRUEBAS_PRESENTACION.md)

## Trayectorias, dinámica y estructura

Desde FK o IK, previsualiza un destino y abre la pestaña de trayectorias. La partida procede de los encoders en modo físico y del simulador en modo simulado. Elige la duración máxima de cada rampa, el número de muestras y, para estudiar otra carga, la pinza del modelo. La velocidad del perfil LSPB sube linealmente, alcanza el crucero y baja linealmente hasta cero. En recorridos cortos el modelo acorta las rampas y muestra la duración usada. También grafica posición, aceleración, torque estimado y el modelo 1R del hombro. La polilínea de RViz sigue el punto seleccionado. El porcentaje escala las velocidades nominales en el modelo y la referencia `vMax` en RAPID. El IRC5 ejecuta el destino con `MoveAbsJ` y calcula sus propias rampas.

El fichero de celda declara cada perfil o travesaño mediante una caja en milímetros respecto a la base. El comprobador usa las mallas del Hito 1 para la base, eslabones y brida, y añade la caja del útil cuando se declara uno. Comprueba el recorrido completo y después cada tramo desde las juntas medidas. Si las envolventes pueden tocar una caja o no se puede demostrar la separación con el margen indicado, se rechaza el movimiento. En RViz se dibujan las cajas registradas. La cobertura depende del montaje, los obstáculos declarados y sus tolerancias. El personal del laboratorio valida la instalación y los resguardos. [Configuración de la celda](src/irb120_control/config/celda.yaml) · [Manual de producto ABB IRB 120, apartado 1.4](https://library.e.abb.com/public/35c8d30aebad4d13b945a1943e354ac5/3HAC035728%20PM%20IRB%20120-en.pdf)

En la pestaña **Directa**, mueve el deslizador o escribe el ángulo absoluto en grados y pulsa Enter. El modelo naranja muestra el objetivo. El modelo sólido muestra la postura medida. El bloque de cinemática directa muestra XYZ en mm y roll, pitch y yaw en grados para el punto seleccionado respecto a la base.

- **Solo Jn** pide confirmación y envía el ángulo de esa fila. El programa vuelve a leer las otras cinco juntas del controlador justo antes del envío y las mantiene en esa postura.
- **Enviar objetivo J1–J6** muestra los seis ángulos para confirmar un movimiento conjunto.
- **Copiar postura actual** devuelve la vista previa a la postura medida. Las fichas **Verificación** y **Registro** muestran las comprobaciones y el resultado del envío.
- Para probar en simulación, cambia J1 de 0° a 10°. Comprueba cómo cambia el TCP objetivo con el brazo medido aún en su lugar. Pulsa **Solo J1** y confirma. Al llegar, ambas poses deben coincidir dentro de tolerancia.

## Enseñar y reproducir una ruta en RViz

1. Lleva el brazo o el gemelo a la primera postura con los controles habituales y, en **Ruta**, pulsa **Guardar postura medida**. Para preparar una postura en el gemelo naranja desde **Directa** o **Inversa**, usa **Guardar objetivo**.
2. Repite para guardar hasta 32 posturas. La tabla muestra los seis ángulos de cada punto. Selecciona una fila para previsualizarla, subirla, bajarla o quitarla. **Vaciar ruta** borra todos los puntos. La lista se conserva al cerrar el panel en `salidas/control_articular/rutas/`, con un archivo para el modo físico y otro para la simulación.
3. Con al menos dos puntos, ajusta la **Velocidad global**, desactiva **Seguir el puntero 3D** y pulsa **Ejecutar ruta…**. Confirma el orden en la ventana. Se verifica el recorrido completo desde la postura actual, incluida la llegada al primer punto. El panel muestra el punto activo y la causa de cualquier bloqueo.
4. **Cancelar próximos tramos** cancela los envíos pendientes. En el IRC5, un envío ya iniciado termina de acuerdo con la lógica del controlador. Para detenerlo de inmediato usa los controles de parada de la celda.

En simulación se usa una interpolación cúbica monótona por eje con velocidad continua. Las seis juntas pasan por cada postura guardada, reducen velocidad donde deben invertir el sentido y quedan en reposo al final. El IRC5 ejecuta la lista de forma automática con el V4 instalado. Cada consigna `MoveAbsJ` termina en un punto `fine` y el panel confirma la llegada antes de continuar. [Manual RAPID de ABB](https://library.e.abb.com/public/aeb16aa3d61f4e47a348ecc669ee9536/3HAC050917%20TRM%20RAPID%20RW%206-en.pdf)

## Velocidad y puntero en RViz

El control común de velocidad se comparte entre FK, IK, trayectorias y el puntero. En el panel físico permite elegir del 1 al 75 % de la referencia `vMax` de RAPID V4. La sesión arranca al 8 %. En simulación el deslizador llega a 100 %. El porcentaje junto al deslizador se confirma por lectura antes de habilitar el envío. Ajústalo entre movimientos para la orden siguiente. En V3 el ajuste queda deshabilitado.

La esfera naranja marca el TCP, o la brida si se ha seleccionado ese punto. Con **Interact** en la barra de RViz, arrastra la esfera para mover el punto, las flechas para trasladarlo sobre un eje o los anillos para cambiar su orientación. Al iniciar, el arrastre solo mueve la vista previa. Al activar **Seguir el puntero 3D**, la vista previa vuelve a la postura medida. El siguiente arrastre vuelve a calcular las ramas y, al soltar, envía una vez el objetivo viable más próximo a las juntas medidas. El robot ejecuta el movimiento en espacio articular. Si el objetivo exige un cambio de más de 180° en algún eje, el puntero lo deja en vista previa para que puedas revisarlo y enviarlo desde **Inversa**. Se mantienen disponibles los seis sliders y sus entradas en grados.

## Introducir una pose y elegir una rama

En **Inversa**, selecciona TCP o brida. Introduce X, Y, Z en milímetros respecto a la base y roll, pitch, yaw en grados, o pulsa **Copiar pose medida** como punto de partida. **Calcular ángulos (IK)** evalúa las ocho ramas de Pieper. En cada fila aparecen el brazo, el codo, la muñeca, los ángulos disponibles y el estado. Una fila descartada indica el motivo. En una singularidad de muñeca aparecen representantes de la familia de soluciones según la postura de referencia.

Selecciona una fila viable y pulsa **Previsualizar rama**. Revisa el gemelo naranja antes de pulsar **Enviar rama seleccionada** y confirmar. Tras editar la pose o cambiar de herramienta, vuelve a calcular las ramas. La viabilidad se refiere a la pose y a los límites de las articulaciones. El recorrido de la celda se verifica en el lugar.

## Leer el error de la cinemática directa

**Brida DH ↔ robtarget ABB** compara la cinemática directa de los ángulos leídos con la pose de la brida reportada por el IRC5. **TCP objetivo ↔ medido** compara el objetivo con la pose reconstruida a partir de los encoders. Ambas filas expresan la distancia en mm y el error de orientación en grados. La pestaña **Verificación** desglosa el error de cada junta. En simulación las lecturas están identificadas como simuladas.

## Límites en grados

| Eje | Rango nominal del proyecto | Rango de envío actual |
| --- | --- | --- |
| J1 | −165 a +165 | −163 a +163 |
| J2 | −110 a +110 | −108 a +108 |
| J3 | −110 a +70 | −108 a +68 |
| J4 | −160 a +160 | −158 a +158 |
| J5 | −120 a +120 | −118 a +118 |
| J6 | −400 a +400 | −398 a +398 |

Al arrancar, el backend cruza el margen de 2° de RAPID con los límites de posición de las articulaciones y de las interfaces de mando de `config_irb120_real/irb120_real.urdf`. Si se estrecha el URDF, reiniciar el panel para cargar los nuevos límites. Los sliders y las casillas reciben el mismo intervalo que se comprueba al enviar. La validación cubre límites articulares y pose; la celda y el útil se comprueban localmente para evitar colisiones.

## Controlador físico en AUTO

Para habilitar movimiento se requiere completar y verificar la geometría del bastidor. Cierra la simulación antes de abrir la sesión física. Con la celda habilitada para la prueba, llave en AUTO, motores encendidos y RAPID detenido:

```bash
cd hito3-y-4
./panel-fk.sh --real --arrancar
```

Introduce la contraseña RWS en la terminal. La PC verifica el puntero en **LabJointRws/ServidorPC** y espera **Iniciar** en el FlexPendant. Con V4 configura y relee `pcVelPct = 8`. La primera postura del panel procede de los encoders. Los sliders previsualizan el objetivo. Cada botón de envío pide confirmación. Con seguimiento del puntero activado, soltar el marcador envía el objetivo de ese arrastre. Para conectarse a un ServidorPC que ya esté listo se usa `./panel-fk.sh --real`.

Para parar un movimiento en curso, usa el Stop del controlador. **Cancelar próximos tramos** actúa entre órdenes. Al cerrar la sesión que arrancó ServidorPC, la PC solicita su cierre si el servidor está activo y las secuencias coinciden. Los registros RWS se guardan en `salidas/control_articular/rws_mover/`.

## Integración y pruebas

La ruta del panel usa el protocolo RWS probado con el IRC5 del laboratorio. El proyecto conserva sus lanzadores de `ros2_control` en `config_irb120` y `config_irb120_real`. Utiliza un único programa de mando para el brazo durante el ensayo.

El modelo de la pestaña FK y sus mallas proceden de `src/irb120_hito1`. Su orientación de brida está contrastada con el IRC5. En el URDF de EGM la orientación local de tool0 difiere en 180° alrededor de Z respecto a ese modelo. Para los límites articulares se emplea el URDF de EGM. En simulación el panel y RViz comparten el dominio ROS 121; en real usan el 120. Ambos usan descubrimiento local.

```bash
./compilar.sh                     # reconstruir paquetes ROS 2 Jazzy y plugin
./brazo.sh pruebas                # regresiones sin robot
./ensayo.sh --ejes 1 6 --amplitud 1  # secuencia automática simulada
```

`./prueba-j6.sh` conserva el ensayo físico de J6 de ±1° del proyecto anterior. Su registro del 18 de noviembre está en `salidas/control_articular/rws_mover/ensayo_fk_20261119_023356_011411Z.jsonl`.

El plugin Qt está en `src/irb120_rviz_panel`. El estado, los límites, la verificación y el puente ROS están en `src/irb120_control/irb120_control/panel`. La FK se calcula con el modelo DH de `hito2/irb120`.

## Verificación del panel

La prueba gráfica dejó J2 medido en 0° y ajustó la vista previa a 24°. El TCP objetivo pasó a X 544,7 mm, Y 0,0 mm, Z 298,2 mm. Se restauró el objetivo al finalizar. [Captura de la prueba en RViz](docs/panel-fk-rviz.png)

En la primera versión pasaron 87 regresiones. En una prueba entre nodos del simulador se verificaron el envío individual de cada eje conservando los otros cinco y el rechazo de doce entradas fuera del intervalo. También se comprobó que cancelar el diálogo de «Solo J4» no publicara una orden y que aceptarlo publicara únicamente J4 a −1,75°. La ruta V4 del panel se ejercitó con un controlador de prueba; la evidencia de hardware disponible corresponde al ensayo anterior de J6.

La versión con velocidad, Pieper y puntero pasó las 96 pruebas de `./brazo.sh pruebas`. En una prueba entre nodos ROS con el robot simulado se evaluaron ocho ramas, dos resultaron viables y el simulador llegó a la rama 2 elegida por el cliente. Con la velocidad en 4 %, al arrastrar no se publicó ninguna orden de movimiento y al soltar se ejecutó una. La comprobación física de estas funciones queda pendiente. [Vista del panel con el puntero sobre el gemelo](docs/panel-rviz-cinematica.png)
