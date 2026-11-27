# IMT-342 | Robótica

![UCB](https://img.shields.io/badge/UCB-Ingenier%C3%ADa%20Mecatr%C3%B3nica-003A70?style=flat-square)
![Asignatura](https://img.shields.io/badge/Asignatura-IMT--342-007ACC?style=flat-square)
![Repositorio](https://img.shields.io/badge/Repositorio-Acad%C3%A9mico-555555?style=flat-square)

**Universidad Católica Boliviana «San Pablo» — Sede Tarija**  
**Carrera:** Ingeniería Mecatrónica  
**Asignatura:** Robótica (IMT-342)

## Descripción

Este repositorio reúne los trabajos prácticos y el proyecto final desarrollados en la asignatura de Robótica. Su propósito es organizar y documentar las actividades académicas del equipo, relacionando los fundamentos teóricos de la robótica con el modelado, la programación, la simulación y el control de sistemas robóticos.

## Contenido

| Sección | Descripción |
| --- | --- |
| [Trabajos prácticos](./Trabajos_Practicos/) | Actividades y ejercicios realizados durante la asignatura. |
| [Proyecto final](./Proyecto_Final/) | Desarrollo integrador de los conocimientos adquiridos en la materia. |

## Objetivos

- Aplicar los fundamentos matemáticos y computacionales de la robótica.
- Desarrollar competencias en el modelado, análisis y programación de sistemas robóticos.
- Integrar herramientas de simulación y control para la resolución de problemas de ingeniería.
- Documentar los procedimientos y resultados de las actividades académicas.

## Trabajos prácticos

Esta sección centraliza las actividades desarrolladas durante el curso. Consulta la carpeta [`Trabajos_Practicos`](./Trabajos_Practicos/) para acceder a los recursos de cada actividad.

## Proyecto final — ABB IRB 120

El proyecto integrador aborda el modelado, simulación y control del manipulador industrial ABB IRB 120 mediante la integración de ROS 2 y el controlador ABB IRC5.

Los principales temas abordados son:

- Modelado cinemático mediante parámetros Denavit–Hartenberg.
- Cinemática directa e inversa, incluyendo el método de Pieper.
- Análisis del Jacobiano y de singularidades.
- Planificación de trayectorias con perfiles de velocidad trapezoidales (LSPB).
- Modelado dinámico y estimación de torques articulares.
- Visualización en RViz e interacción mediante una interfaz Qt.
- Comunicación con el controlador IRC5 mediante Robot Web Services (RWS) y rutinas RAPID.

La integración contempla tanto la simulación como la interacción con el robot físico. El alcance y los resultados de las pruebas deben consultarse en la documentación específica del proyecto.

Accede a la carpeta del [proyecto final](./Proyecto_Final/).

### Tecnologías del proyecto final

| Tecnología | Aplicación |
| --- | --- |
| Python | Implementación de algoritmos y componentes de software. |
| ROS 2 Jazzy | Integración y comunicación entre componentes robóticos. |
| RViz y URDF | Visualización y representación del robot. |
| Qt | Interfaz gráfica de usuario. |
| ABB IRC5 y RAPID | Control y programación del manipulador industrial. |
| Robot Web Services (RWS) | Comunicación con el controlador ABB. |

## Estructura del repositorio

```text
IMT-342-Robotica-Ibarra-Ortiz-Mancilla/
├── Proyecto_Final/
├── Trabajos_Practicos/
├── .gitignore
└── README.md
```

## Acceso al repositorio

Para obtener una copia local, ejecuta:

```bash
git clone https://github.com/Jesus-InC/IMT-342-Robotica-Ibarra-Ortiz-Mancilla.git
cd IMT-342-Robotica-Ibarra-Ortiz-Mancilla
```

Cada actividad o proyecto puede requerir herramientas y dependencias diferentes. Revisa los archivos correspondientes antes de ejecutarlos. Las pruebas con el robot físico requieren autorización, supervisión y las medidas de seguridad del laboratorio.

## Integrantes

- Milagros Lizeth Ortiz Vega
- Óscar Armando Mancilla Canaviri
- Jesús Fernando Ibarra Condori

## Finalidad académica

Repositorio desarrollado en el marco de la asignatura IMT-342 — Robótica, de la carrera de Ingeniería Mecatrónica de la Universidad Católica Boliviana «San Pablo», sede Tarija.
