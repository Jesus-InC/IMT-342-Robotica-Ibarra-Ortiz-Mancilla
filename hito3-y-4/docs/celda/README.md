# Mediciones del bastidor

El bastidor mide **800 × 800 mm**. La base está desplazada hacia un lado. El operador confirmó que las anotaciones están en centímetros, que la superficie de los travesaños está a **Z = +190 mm** respecto al plano de montaje y que el robot lleva la brida libre. El [croquis](croquis.png) recoge las cotas de las tres vistas.

| Fotografía | Cota original | En milímetros | Referencia |
|---|---:|---:|---|
| [Imagen 1](Imagen1.jpeg) | 80 × 80 cm | 800 × 800 | Lados del marco superior. |
| [Imagen 1](Imagen1.jpeg) | 19 cm | +190 | Altura de la superficie de los travesaños desde Z = 0, confirmada por el operador. |
| [Imagen 1](Imagen1.jpeg) | 18 cm | 180 | Tramo marcado sobre el pie del robot. Falta identificar los dos planos que delimitan la cota. |
| [Imagen 2](Imagen2.jpeg) | 44,5 cm | 445 | Espacio libre al frente. |
| [Imagen 2](Imagen2.jpeg) | 14 cm | 140 | Tramo dibujado en el lado opuesto en esa vista. |
| [Imagen 3](Imagen3.jpeg) | 29,5 cm a cada lado | 295 por costado | Espacios libres a ambos costados. |

Las capturas anotadas de RViz sitúan las caras interiores a 200 mm hacia `−X` y 500 mm hacia `+X` desde el eje J1. La vista de frente muestra 350 mm por cada costado en Y. El perfil cuadrado mide 50 mm y su cara superior queda a Z = +190 mm. Los cuatro perfiles se registran como cajas en `celda.yaml`.

El modelo contiene los cuatro perfiles perimetrales, un margen de 10 mm y una tolerancia de 1° por eje. La operadora comunicó que el encargado verificó que los soportes inferiores y la placa quedan fuera del alcance de las piezas móviles. El panel físico usa esa configuración y valida los recorridos contra los cuatro perfiles. [Transcripción de medidas](mediciones.yaml)

RViz muestra en azul los perfiles registrados, con la etiqueta «Estructura preliminar» durante la verificación de la celda. La simulación aplica el margen y la tolerancia del archivo de configuración. La línea representa las muestras de la brida o del TCP nominal en el perfil LSPB y aparece en rojo si el comprobador rechaza el recorrido. [Configuración de celda](../../src/irb120_control/config/celda.yaml)

El verificador protege el semiespacio bajo el plano de montaje en Z = 0. La base fija apoya en el plano y las piezas móviles se mantienen por encima con el margen configurado. También se comprueba la separación entre eslabones no adyacentes a lo largo del recorrido. Los pares unidos directamente comparten el volumen de su junta. La pestaña Verificación informa el motivo cuando se bloquea una consigna.

En la vista preliminar, la marca naranja «Holgura de la base (CAD)» muestra la separación estimada entre dos puntos fijos. El par base fija y perfil trasero corresponde a la revisión del montaje. El verificador de movimiento aplica los 10 mm a todos los eslabones móviles que pasan cerca de ese perfil.
