# Memoria de Práctica: Mapa de Ocupación con Láser
### Robótica Móvil — 3º Ingeniería de Robótica Software

---

## 1. Objetivo de la práctica

El objetivo de esta práctica es programar un robot equipado con un **sensor láser** y con **autolocalización** (`HAL.getOdom`) para que construya un **mapa de ocupación probabilístico en forma de rejilla** de la nave industrial en la que se encuentra. El entorno es el de **JdeRobot Robotics Academy (Unibotics)**.

El enunciado pide dos cosas:

- **(a) Un algoritmo de exploración** que haga navegar al robot por zonas no exploradas hasta cubrir todo el entorno.
- **(b) El algoritmo de construcción del mapa probabilístico**, con un modelo sensorial, la combinación de evidencias siguiendo la **regla de Bayes** y **mecanismos de saturación** para que la inercia probabilística no sea excesiva. El láser apenas se abre angularmente, así que la **geometría axial** (cada rayo como una línea) es una buena aproximación.

Además, propone una prueba: construir el mapa con `HAL.getOdom2` y `HAL.getOdom3`, que tienen más ruido, y observar cómo se deteriora. La práctica se plantea para ver lo sensible que es la calidad del mapa a la precisión de la localización.

---

## 2. Planteamiento inicial

Mi primera versión ya construía un mapa coherente y completo, y daba la exploración por terminada al no quedar zonas por visitar. Se basaba en dos partes que se han mantenido hasta el final:

- Un **mapa probabilístico en log-odds**, actualizado con cada escaneo del láser.
- Una **exploración por fronteras**: el robot va siempre a la zona sin explorar más cercana que puede alcanzar.

Al revisarla con el enunciado encontré dos problemas:

- **No se podía hacer la prueba con `getOdom2` y `getOdom3`,** porque la odometría estaba fija en el código.
- **El robot chocaba de vez en cuando con las estanterías,** sobre todo al girar cerca de ellas.

A lo largo del desarrollo aparecieron otros problemas relacionados con el ruido de la odometría, que cuento en los apartados 7 y 8.

---

## 3. Representación del mapa y coordenadas

### 3.1 La rejilla

El mapa es una matriz de **970 × 1500 píxeles**, del mismo tamaño que el mapa de usuario de la interfaz. Cada píxel es una celda y guarda su probabilidad de estar ocupada. Al dibujarlo con `WebGUI.setUserMap()`, el blanco es libre, el negro es ocupado y el gris es desconocido.

### 3.2 Conversión mundo - mapa

Para pasar de metros a píxeles no uso una fórmula fija, sino que la mido al arrancar con `WebGUI.poseToMap()`. Pregunto dónde caen el origen y un punto a 15 m en cada eje, y con eso obtengo una transformación afín:

```
(columna, fila) = M · (x, y) + origen
```

En mi caso sale `M ≈ [[0, 23.53], [23.6, 0]]` y origen `(752, 480)`. Cada metro son unos 23,5 píxeles, y los ejes están intercambiados: la `x` del mundo va por filas y la `y` por columnas. Al arrancar, el programa imprime la transformación y la compara con `poseToMap` en la posición real del robot, para comprobar que coinciden.

### 3.3 Orientación del láser

Cada rayo tiene un ángulo en el sistema del sensor, y hay que saber cuánto hay que sumarle para pasarlo al del robot. Para comprobarlo, al arrancar el robot avanza unos 25 cm y busca qué rayos se han acortado exactamente lo avanzado: esos apuntan al frente real. El resultado es siempre **−90°**, que es el valor por defecto.

---

## 4. Mapa probabilístico

### 4.1 Log-odds y regla de Bayes

Cada celda guarda su probabilidad de ocupación `p` en forma de **log-odds**:

```
l = ln(p / (1 − p))
```

La regla de Bayes vista en clase combina evidencias multiplicando ratios de probabilidad:

```
ρ_mapa(t) = ρ_obs / ρ_apriori · ρ_mapa(t−1)
```

Tomando logaritmos, el producto pasa a ser una suma, que es mucho más sencilla de calcular:

```
l(t) = l(t−1) + logit(p_obs) − logit(p_apriori)
```

Sin información, el a priori es `p = 0.5`, y su logit vale `0`. Por eso el mapa se inicializa con todas las celdas a cero.

### 4.2 Modelo sensorial

Con la geometría axial, cada rayo es una línea desde el robot hasta el punto de impacto:

- Las celdas que **atraviesa** el rayo reciben evidencia de libre: `P_FREE = 0.40`.
- La celda donde **impacta** recibe evidencia de ocupada: `P_OCCUPIED = 0.70`.
- Un rayo **sin eco** (lectura infinita o en el alcance máximo) marca libre todo su recorrido, pero sin celda ocupada al final.

Para trazar los rayos, el programa genera un punto cada píxel a lo largo de todos los rayos a la vez. Cada celda se actualiza **una sola vez por escaneo**, aunque la atraviesen varios rayos. Así un escaneo cuenta como una observación y no como varias. Si una celda sale a la vez como libre y como ocupada, gana ocupada.

### 4.3 Saturación

La probabilidad de cada celda se limita entre `P_MIN = 0.03` y `P_MAX = 0.97`. Sin este límite, una celda observada muchas veces llegaría a una certeza casi absoluta. Después harían falta muchísimas lecturas en contra para cambiarla, y el mapa no podría corregir errores. Con la saturación, unas pocas lecturas en contra bastan para cambiarla: es la "inercia no excesiva" que pide el enunciado.

### 4.4 Clasificación de las celdas

Para explorar, cada celda se clasifica con dos umbrales:

- **Libre** si `p < 0.35`. Una sola lectura de libre deja la celda en `0.40`, así que hacen falta al menos dos. Así un rayo suelto no basta para dar una zona por transitable.
- **Ocupada** si `p > 0.65`. Basta una lectura de ocupada (`0.70`), porque es preferible ser prudente con los obstáculos.
- **Desconocida** en el resto de casos.

---

## 5. Exploración por fronteras

### 5.1 Bloques de navegación

Planificar sobre los 1,4 millones de píxeles sería muy lento, así que el mapa se agrupa en **bloques de 5 × 5 píxeles** (unos 0,21 m):

- Un bloque está **ocupado** si tiene algún píxel ocupado.
- Está **libre** si tiene al menos 3 píxeles libres y ninguno ocupado.
- En otro caso, es **desconocido**.

Los bloques navegables son los libres que quedan a más de `INFLATION` bloques de cualquier obstáculo.

### 5.2 Fronteras y objetivo

Una **frontera** es un bloque navegable junto a uno desconocido: el límite entre lo explorado y lo que falta por explorar. Para encontrar la más cercana, propago una onda desde el robot por los bloques navegables, de forma que cada bloque guarda su distancia al robot. La frontera con menor distancia es el objetivo. Para llegar a ella, el camino se obtiene bajando la onda desde el objetivo, de uno en uno, hasta el robot.

El robot no apunta al siguiente bloque del camino, sino a uno situado 5 bloques más adelante (`LOOKAHEAD`), lo que suaviza la trayectoria. El camino se recalcula cada segundo, para aprovechar lo que el láser va descubriendo por el camino.

### 5.3 Objetivos alcanzados o inalcanzables

Cuando el robot llega a menos de 0,5 m del objetivo, o lleva 60 s sin alcanzarlo, la zona alrededor (3 bloques en cada dirección) se **veta**: deja de considerarse frontera. Esto evita que el robot insista en un objetivo al que no puede llegar.

### 5.4 Fin de la exploración

La exploración termina cuando el robot lleva **5 segundos seguidos** sin encontrar ninguna frontera alcanzable, parado e integrando escaneos. En el apartado 7.3 cuento por qué es un tiempo y no un número de iteraciones.

---

## 6. Control y seguridad reactiva

El robot gira hacia el punto de mira con una ley proporcional (`w = 1.5 · error`). Si el error supera 0,8 rad, gira sobre sí mismo sin avanzar. Si no, avanza más despacio cuanto peor orientado está:

```python
v = V_MAX * (1.0 - abs(err) / SPIN_ANGLE)
```

Por encima de todo esto hay una capa de seguridad que solo usa el láser, así que no depende de la odometría ni del mapa:

- **Delante (±30°):** frena de forma proporcional a partir de 1,2 m. Si tiene algo a menos de 0,5 m, se para y gira hacia el lado más despejado hasta tener 0,8 m libres.
- **A los lados (de 30° a 100°):** si tiene algo a menos de 0,4 m, corrige el giro para separarse.

---

## 7. Problemas encontrados y el camino hasta resolverlos

### 7.1 Choques con las estanterías

El robot chocaba con las estanterías sobre todo en dos situaciones. Viendo el mapa encontré dos causas:

- **El láser ve las estanterías como líneas discontinuas.** Solo detecta algunas partes de su estructura, y entre ellas hay huecos. Los rayos que pasan por esos huecos marcan como libre el interior de la estantería.
- **El margen de seguridad era más pequeño que el robot.** Con 1 bloque de inflado (0,21 m), el planificador trazaba caminos que pasaban rozando las estanterías, e incluso por esos huecos. Y la seguridad reactiva solo frenaba a 0,35 m: al girar tan cerca, las esquinas del robot barrían la estantería.

La solución fue aumentar los márgenes:

- `INFLATION` de 1 a 2 bloques (0,42 m). Es más que medio robot y cierra los huecos de las estanterías.
- Las distancias de seguridad: parada de 0,35 a 0,5 m, frenado de 0,9 a 1,2 m, fin del giro de 0,6 a 0,8 m y lateral de 0,30 a 0,40 m.

Al inflar más, el bloque del robot podía quedar dentro de la zona inflada si estaba cerca de una pared, y el robot se quedaba "encerrado". Por eso la zona alrededor del robot que siempre se considera transitable ahora crece con `INFLATION`.

### 7.2 Paredes desdobladas al girar

Para medir el error de la odometría, el programa compara cada 10 s la pose de `getOdom` con la real (`getPose3d`). Con eso vi algo curioso: durante los giros, el error de orientación saltaba a 5–8°, y en los tramos rectos volvía a estar en torno a 1°. No era error acumulado, sino un **pequeño retraso de la odometría**: al girar deprisa, unas décimas de segundo de retraso se convierten en varios grados. Los escaneos integrados durante los giros se pintaban rotados, y las paredes salían desdobladas.

La solución fue no integrar los escaneos mientras el robot gira deprisa:

```python
if abs(last_w) < MAX_W_FOR_SCAN:    # 0.3 rad/s
    update_map(...)
```

No se pierde información: esa misma zona la ve el láser antes y después del giro.

### 7.3 La exploración terminaba nada más arrancar

Después del cambio anterior, la exploración empezó a terminar a los pocos segundos de arrancar. La causa era la combinación de ese cambio con la condición de fin:

- La exploración terminaba tras **3 iteraciones seguidas** sin fronteras. A 30 Hz, eso es una décima de segundo, menos de lo que tarda el láser en publicar un escaneo nuevo.
- Al arrancar, el robot integraba el primer escaneo y empezaba a girar hacia su primer objetivo. Por el cambio anterior, ese giro le hacía perder el segundo escaneo. Con un solo escaneo no hay nada marcado como libre (apartado 4.4), así que no veía fronteras y gastaba las 3 iteraciones de golpe.

La solución tuvo dos partes:

- **Cuando no encuentra fronteras, el robot se para,** para seguir integrando escaneos antes de volver a buscar.
- **El fin depende del tiempo y no de las iteraciones:** 5 s seguidos sin fronteras. Así funciona igual sea cual sea la frecuencia del bucle y del láser.

---

## 8. Un intento descartado: exploración en cortacésped

Durante el desarrollo probé a sustituir la exploración por fronteras por un **barrido en cortacésped**: pasadas paralelas de ida y vuelta, con una máquina de estados que avanzaba recto, giraba 90°, se desplazaba al carril siguiente y volvía a girar. La idea era imitar un vídeo de referencia en el que el mapa salía muy limpio.

Funcionaba sin choques, pero empeoraba justo lo más importante, el error de la odometría:

- **Cada cambio de carril son dos giros de 90°.** Con un programa de diagnóstico medí que cada vuelta completa añade un error de orientación pequeño y aleatorio, de menos de 1°. En zonas estrechas los cambios de carril eran continuos y esos errores se acumulaban.
- **El error de orientación hace crecer el de posición:** con 5° de error, cada 10 m recorridos la posición se desvía casi 0,9 m.
- **El barrido tardaba mucho más:** en 7 minutos el error llegó a 1,2 m, en la nave pequeña y con ruido bajo. La exploración por fronteras completa el mapa en menos de 4 minutos.
- **El mapa se estropeaba al final.** Con la posición ya desviada, el robot veía como nuevas celdas que ya conocía, seguía explorando y pintaba encima del mapa bueno.

Por eso volví a la exploración por fronteras. La lección es que, con una odometría que acumula error, **lo más importante es terminar pronto y girar poco**, aunque las trayectorias sean menos ordenadas.

---

## 9. Calidad de la localización y prueba en mundos con mayor ruido

La odometría que se usa se elige con una sola constante al principio del programa:

```python
ODOMETRY = HAL.getOdom    # HAL.getOdom2 o HAL.getOdom3 para la prueba
```

El mapa se construye en el sistema de la odometría. Si la odometría se desvía, cada escaneo se pinta desplazado respecto a los anteriores, aunque el láser mida bien. Esto ha causado:

- **Paredes dobles o engordadas,** porque la misma pared se pinta en dos posiciones.
- **Zonas giradas respecto al resto del mapa,** cuando el error es de orientación.
- **Paredes que se borran en parte,** porque los rayos de un escaneo desviado atraviesan zonas que antes estaban ocupadas.

[![getOdom](../docs/p5/p5_low_noise.png)]

[![getOdom2](../docs/p5/p5_medium_noise.png)]


[![getOdom3](../docs/p5/p5_high_noise.png)]

---

## 10. Limitaciones

### 10.1 El error de la odometría no se corrige

El robot se localiza solo con la odometría, como pide el enunciado, así que su error crece durante toda la ejecución y nada lo corrige. Las medidas de los apartados 7.2, 7.3 y 8 reducen su efecto sobre el mapa, pero no lo eliminan. Corregirlo exigiría usar el láser para relocalizarse (SLAM), algo que va más allá de esta práctica.

### 10.2 Escaneos correlacionados con el robot parado

Con el robot parado, por ejemplo al arrancar o al terminar, se integran escaneos casi idénticos. La regla de Bayes supone observaciones independientes, así que esas lecturas repetidas sobrestiman la certeza. La saturación limita este efecto.

### 10.3 Zonas vetadas

Si un objetivo se veta por tiempo y la zona era alcanzable por otro camino, esa zona puede quedar sin explorar.

---

## 11. Flujo final

```
INICIO ──► CALIBRACIÓN (transformación + offset del láser)
                │
                ▼
     ┌──► LEER ODOMETRÍA Y LÁSER
     │          │
     │          ▼
     │   ¿escaneo nuevo y girando despacio? ──► ACTUALIZAR MAPA (Bayes + saturación)
     │          │
     │          ▼
     │   ¿objetivo alcanzado o agotado? ──► VETAR ZONA
     │          │
     │          ▼
     │   PLANIFICAR (cada 1 s): frontera más cercana + camino
     │          │                         │
     │          │                 (sin fronteras) ──► PARAR ──► ¿5 s sin fronteras? ──► TERMINAR
     │          ▼
     │   SEGUIR EL PUNTO DE MIRA + SEGURIDAD REACTIVA (láser)
     │          │
     └──────────┘
```

---

## 12. Demostración en vídeo
[![Demostración Mapa de Ocupación](../docs/p5/p5_low_noise.gif)]

---

## 13. Conclusiones

El aprendizaje principal de esta práctica es que la calidad del mapa depende directamente de la calidad de la localización. El modelo probabilístico puede ser correcto, pero si la pose con la que se pinta cada escaneo está desviada, el mapa sale mal. Esto obliga a pensar la exploración con otro criterio: no basta con cubrir todo el entorno, hay que hacerlo rápido y con pocos giros, porque cada segundo y cada giro añaden error.

También he aprendido a desconfiar de las suposiciones sobre el simulador. El retraso de la odometría durante los giros, o que el láser publique más despacio de lo que gira el bucle, no se ven a simple vista, pero provocaban errores reales en el mapa y en la exploración. Solo los encontré comparando la odometría con la posición real y midiendo lo que pasaba.