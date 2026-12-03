# Repositorio de prácticas para Robótica Móvil

Bienvenido/a al repositorio de las prácticas de la asignatura **Robótica Móvil**. En este espacio se documenta la resolución técnica, los algoritmos desarrollados y los resultados obtenidos en cada una de las actividades prácticas del curso.

---

## Datos del Estudiante

- **Nombre:** Iván Navarro Minaya
- **Titulacion / Grado:** Grado en Ingeniería Robótica Sofware
- **Universidad:** Rey Juan Carlos - Escuela de Ingeniería de Fuenlabrada
- **Curso Académico:** 2026 / 2027

---

## Entorno y Herramientas

- **Plataforma de simulación:** [Unibotics](https://unibotics.org/)
- **Lenguaje:** Python 3
- **Librerías principales:**
  - `HAL` & `GUI` (Módulos de la API de Unibotics para lectura de sensores y control de actuadores)
  - `OpenCV` (Procesamiento de imagen para visión por computador)
  - `NumPy` (Cálculos vectoriales y procesamiento numérico)

---

## Índice de Prácticas

A continuación se muestra el listado completo de prácticas. Haz clic en cada una para acceder a su memoria explicativa detallada y demostración en vídeo:

| # | Práctica | Descripción Breve | Estado | Enlace |
|---|---|---|---|---|
| **01** | **Aspiradora Autónoma** | Navegación reactiva y evasión de obstáculos con FSM. | 🟢 Completada | [Ver memoria](./p1_basic_vacuum/README.md) |
| **02** | **Seguidor de Línea F1** | Control de trayectoria y estabilidad mediante PID en circuito. | 🟢 Completada | [Ver memoria](./p2_follow_line/README.md) |
| **03** | **Evasor de obstáculos F1** | Navegación local evadiendo obstáculos con algoritmo VFF | 🟢 Completada | [Ver memoria](./p3_obstacle_avoidance/README.md) |
| **04** | **Navegador global con TeleTaxi** | Navegación global implementando un algoritmo GPP | 🟢 Completada | [Ver memoria](./p4_global_navigation/README.md) |
| **05** | **Mapeo de almacén industrial** | Construcción de un mapa de ocupación probabilístico con un sensor laser y autolocalización | 🟢 Completada | [Ver memoria](./p5_laser_mapping/README.md) |
| **06** | **Localización de un robot usando el algoritmo de MonteCarlo adaptativo** | Programar un robot equipado con un laser y odometría para que se autolocalice | ⏳ En progreso | [Ver memoria](./p6_laser_loc/README.md) |

---

## Vistas Previas Destacadas

### Práctica 1: Aspiradora Autónoma
> *Navegación reactiva mediante sensor láser/bumpers y estados aleatorios.*

![Aspiradora Demo](./docs/p1/p1_demo.gif)

### Práctica 2: Seguidor de Línea F1 (Control PID)
> *Seguimiento de línea mediante visión por computador y sintonización PID.*

![F1 PID Demo](./docs/p2/SimpleCircuit_10s.gif)

### Práctica 3: Evasión de Obtáculos F1 (Implementación VFF)
> *Evasión de obstáculos en navegación local, implementando un algoritmo VFF*

![P3](./docs/p3/p3_demo.gif)

### Práctica 4: Navegador global con TeleTaxi (Implementación GPP)
> *Navegación global siguiendo una lógica de un algoritmo que planea caminos por gradiente*

![P4](./docs/p4/p4_demo.gif)

### Práctica 5: Mapeo de almacén industrial
> *Mapeo de un mapa de ocupación probabilística en forma de rejilla, a través de un sensor laser y autolocalización*

![P5](./docs/p5/p5_low_noise.gif)

### Práctica 6: Localización de un robot
> *Implementación de un algoritmo de autolocalización probabilística Montecarlo adaptativo para conseguir una aspiradora autolocalizable*

![P6](./docs/p6/p6_demo.gif)

---

## Política de Código
> **Nota:** Siguiendo las directrices académicas y de evaluación de la asignatura, el código fuente **no se incluye en este repositorio público** para evitar plagios entre alumnos. Las memorias contienen únicamente la explicación algorítmica, diagramas de flujo y videos demostrativos del correcto funcionamiento.