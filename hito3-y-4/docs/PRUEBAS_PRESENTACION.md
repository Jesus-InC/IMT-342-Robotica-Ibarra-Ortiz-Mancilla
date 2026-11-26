# Matriz de pruebas para presentación del IRB 120

Fecha: __________  Responsable: __________  Versión/configuración: __________

Registrar para cada prueba resultado, evidencia (captura o registro), hora e incidencias. Las pruebas simuladas no demuestran el comportamiento de la instalación física. No inducir fallos ni pérdida de comunicación en el robot real; los casos de fallo se ejercitan con simulador o dobles controlados. Una prueba física es opcional y solo se realiza después de la puesta en servicio del laboratorio, por personal autorizado y con el área despejada.

## Preparación y puesta en servicio

- Confirmar que el modelo y herramientas seleccionados son los previstos, que la instalación, soportes, resguardos y paro están habilitados según el procedimiento del laboratorio y que no hay personas ni obstáculos dentro del espacio de trabajo. **No tocar ni modificar el marco, anclajes ni estructura.**
- Identificar y asegurar cables, piezas, herramientas y obstáculos; comprobar visualmente que la trayectoria y el volumen barrido, incluida la herramienta y la carga, están libres. El panel y el modelo no sustituyen la evaluación de colisiones.
- En simulación, iniciar el panel en modo simulado y comprobar que el estado lo identifica; no usar conexión de red del controlador. Para pruebas físicas opcionales, seguir el procedimiento del laboratorio, supervisión local, permisos, velocidad reducida y parada disponible. Ante incertidumbre, detener la prueba.
- Anotar versión de programa RAPID, configuración del TCP, límites, modo, velocidad y posición medida inicial. No asumir que el estado simulado corresponde al robot real.

## Casos de prueba

| ID | Modalidad y precondición | Datos o acción | Criterio de aceptación |
|---|---|---|---|
| P01 | Simulada; panel iniciado | Abrir y observar estado, ejes y modo. | Interfaz responde, identifica simulación y muestra seis ejes y estado coherente; sin conexión física. |
| P02 | Simulada; estado conocido y fresco | Elegir J1 y un destino pequeño dentro de límites; ejecutar por canal articular. | Solo se acepta el destino válido; estado y posición simulada siguen la orden y terminan coherentes. |
| P03 | Simulada; ninguna orden en curso | Intentar destino fuera de límites, texto inválido o valor no finito. | Rechazo claro, sin enviar movimiento; posición queda igual. |
| P04 | Simulada; posición conocida | Calcular FK en cero y en una configuración no singular; comparar contra Hito 2 con mismo TCP. | Pose coincide dentro de tolerancia numérica acordada; unidades mm y grados correctas. |
| P05 | Simulada; FK disponible | Tomar una pose calculada por FK y solicitar IK con referencia conocida. | Al menos una rama admisible reproduce la pose por FK dentro de tolerancia; ramas inválidas se identifican. |
| P06 | Simulada | Pedir IK de pose inalcanzable y evaluar postura con J5 = 0. | La pose inalcanzable se informa sin ejecutar; se indica singularidad/condicionamiento de muñeca y no se promete solución única. |
| P07 | Simulada; seleccionar velocidad | Registrar velocidad inicial, cambiarla y planificar la misma trayectoria. | Plan guarda la velocidad vigente como instantánea; cambio posterior no modifica resultados existentes. |
| P08 | Simulada; panel con puntero habilitado | Mover puntero/objetivo y revisar referencia y valores mostrados; probar valor fuera de rango. | Selección y coordenadas son coherentes; un valor inválido se rechaza sin movimiento. |
| P09 | Simulada; medición fresca | Planificar TRAY de [0,0,0,0,0,0]° a [10,-10,5,0,20,0]°, velocidad 25 %, rampa 0,25 s y 101 muestras. | Se muestran tiempo, q, dq, ddq y TCP con unidades; inicio y fin coinciden con extremos y velocidades inicial/final son cero; datos finitos. |
| P10 | Simulada | Planificar inicio igual a destino. | Duración cero, posición constante, velocidades y aceleraciones cero; torque gravitatorio puede ser distinto de cero. |
| P11 | Simulada; trayectoria calculada | Examinar torque 6R y 1R; alternar pinza y volver a calcular. | Series tienen seis torques 6R por muestra y una serie 1R de J2; se identifican como estimaciones, modelo 1R congelado en q inicial y supuestos de carga. |
| P12 | Simulada; trayectoria calculada | Comparar visualmente el valor singular mínimo y el TCP con el estado/modelo. | TCP corresponde a herramienta Hito 2; sigma mínimo se identifica como indicador dependiente de escala, no como margen certificado. |
| P13 | Solo simulación/dobles; movimiento simulado pendiente | Simular pérdida de comunicación, respuesta tardía o ACK ausente. | Se indica fallo o estado incierto; no se informa éxito sin confirmación y no se inicia una segunda orden automáticamente. Registrar comportamiento observado. |
| P14 | Solo simulación/dobles | Inyectar estado activo preventivo, lectura antigua, controlador ocupado o datos incompletos. | Se bloquea la orden con motivo visible; no se envía movimiento. No provocar estas condiciones en equipo físico. |
| P15 | Física opcional; inspección y autorización del laboratorio completas | Con operador junto a parada, ejecutar únicamente movimiento pequeño dentro de límites y con velocidad reducida, según procedimiento del laboratorio. | Área permanece despejada; operador observa respuesta y posición medida; detener ante discrepancia. Registrar límites, velocidad y resultado. |

## Pruebas del bastidor y del panel

| Caso | Dónde y qué hacer | Resultado esperado |
|---|---|---|
| P16 · Modelo pendiente | Ejecutar `./prueba-fisica.sh --comprobar-celda` con la configuración entregada. Revisar también la opción 2. | Estado pendiente, código 3 y ciclo físico bloqueado antes de escribir en el IRC5. La opción 1 solo lee. |
| P17 · Ángulos estables | En simulación escribir J1 = 2,25°, esperar varios refrescos antes de pulsar Enter, y arrastrar lentamente el slider. Cancelar el diálogo de envío. | Mientras se edita se conserva el valor local; el valor medido sigue identificado y no cambia al cancelar. |
| P18 · Velocidad común | Con el simulador parado fijar 3 %, cambiar de FK a IK y a trayectorias. Después cambiar a 5 %. | Las vistas comparten el porcentaje confirmado; el cambio por sí solo no mueve el brazo y obliga a actualizar cualquier plan anterior. |
| P19 · Brida libre | Con la misma postura alternar Brida y TCP. Planificar desde cada punto manteniendo los mismos ángulos. | La orientación coincide, la distancia entre los puntos es 150 mm y las juntas medidas se conservan. El verificador sigue incluyendo la malla de la brida. |
| P20 · Barrido entre extremos | En el banco automático usar el obstáculo sintético intermedio y el caso con ejes desfasados, ambos con extremos despejados. | Se rechaza el tramo que cruza el obstáculo; el doble de RWS no escribe `pcTarget` ni `pcSeq` para iniciar el movimiento rechazado. |
| P21 · Ciclo de regreso | Ejecutar la prueba automática con una vuelta que no se puede verificar. | El ciclo se rechaza antes de iniciar la ida. |
| P22 · Plan caducado | En simulación calcular un plan y cambiar el destino, la postura de inicio, el punto de cálculo o la velocidad. | El envío anterior queda deshabilitado o se rechaza. Recalcular permite revisar los nuevos datos. |
| P23 · Llegada y error | En simulación mover solo J6 1° desde su postura inicial y volver. Comparar los seis encoders y las dos filas de error. | Solo cambia J6; cada llegada cumple 0,02° por junta, 0,5 mm de posición y 0,1° de orientación según los umbrales configurados. |
| P24 · Geometría física registrada | Una vez levantada la geometría real, cotejar en reposo los cuatro laterales, cada travesaño y el útil con el modelo de RViz desde dos vistas. | Los signos de los ejes, caras, cotas y margen se corresponden con la instalación. Ante una discrepancia, mantener el ensayo en simulación o lectura física. |

### Orden sugerido para la demostración

1. Ejecutar la batería con `./prueba-fisica.sh --pruebas` y anotar los resultados. Comprobar el estado de la celda desde el mismo archivo.
2. Abrir `./prueba-fisica.sh --simulado`, mostrar el control común de velocidad y comparar una vista previa FK con la lectura medida.
3. Copiar una pose en IK, mostrar las ocho ramas y elegir una viable. Alternar brida y TCP conservando la postura para explicar el desplazamiento local.
4. Probar el puntero primero en vista previa. En simulación, armarlo, arrastrar y soltar una vez para demostrar el envío.
5. Calcular una trayectoria desde esa postura, mostrar q, velocidad, aceleración y torque, y comparar el modelo 1R del hombro con el de seis ejes. Distinguir en la presentación los valores medidos de los calculados.
6. Con la configuración pendiente, usar la lectura física para enseñar encoders y brida cuando el IRC5 esté disponible. El responsable de la celda decide cuándo corresponde validar un movimiento físico en la instalación medida.

## Interpretación de modelo y velocidad

TRAY utiliza las bibliotecas `hito2/irb120/lspb.py`, `dynamics.py`, `dynamics_1r.py`, `dh.py` y `jacobian.py`. La LSPB escala las velocidades máximas articulares nominales por el porcentaje indicado. La junta que limita el avance alcanza su velocidad programada y todas llegan juntas. En recorridos cortos el modelo acorta la rampa para conservar un tramo de crucero. El IRC5 usa el porcentaje para escalar `vMax` y calcula la temporización de `MoveAbsJ`.

La dinámica inversa usa parámetros inerciales CAD aproximados de Truc y Lam (2020), gravedad y, si se selecciona, pinza SMC MHZ2-16D aproximada. Omite fricción, reductores, actuadores y cargas externas; el resultado no es medición ni límite de torque. El 1R aproxima el hombro con las juntas 3–6 congeladas en la configuración inicial. La curva sigue el punto seleccionado. En Brida se usa tool0 y en TCP se aplican los 150 mm del Hito 2. La brida está libre en el montaje actual. En el LSPB la aceleración tiene discontinuidades; sus extremos usan el valor interior salvo la trayectoria de reposo.
