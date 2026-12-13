# SJK001 Lab — Rescue People con búsqueda en espiral y detección de caras

Solución a la práctica *Rescue People* de Robotics Academy (JdeRobot / Unibotics). Un dron sale de un barco, vuela hasta la zona donde se sabe que hay náufragos, la barre en espiral con la cámara ventral, detecta las caras de las personas con un clasificador de Haar, guarda sus posiciones y vuelve al barco a aterrizar. El controlador está en [`code.py`](code.py).

---

## Índice

1. [Instrucciones](#1-instrucciones)
2. [Cómo funciona](#2-cómo-funciona)
3. [Resultados](#3-resultados)
4. [Limitaciones](#4-limitaciones)

---

## 1. Instrucciones

1. Arrancar el contenedor de Robotics Academy (RADI) en local:

   ```bash
   docker run --rm -it -p 7163:7163 -p 6080-6090:6080-6090 jderobot/robotics-backend:latest
   ```

2. Abrir el ejercicio *Rescue People* en [Unibotics](https://unibotics.org/apps/academy/studio/rescue_people) y conectarlo al contenedor.
3. Pegar el contenido de [`code.py`](code.py) en el editor del ejercicio y pulsar **Play**.

La búsqueda completa, del despegue al aterrizaje, dura unos 12 minutos. No hay que recargar ni cerrar la pestaña mientras tanto: si el navegador se desconecta, el contenedor apaga la simulación.

Durante el vuelo, el panel derecho muestra la imagen de la cámara ventral y el izquierdo la imagen rotada en la que se ha detectado una cara, con su rectángulo. En la consola aparece una línea por cada superviviente nuevo y, al final, el resumen.

---

## 2. Cómo funciona

### 2.1 Visión general

```mermaid
flowchart LR
    A[Despegue a altura h] --> B[Ir al centro de búsqueda<br/>33, −35]
    B --> C[Siguiente punto<br/>de la espiral]
    C --> D[set_cmd_pos]
    D --> E{¿Ha llegado?}
    E -- no --> F[buscar_caras]
    F --> G[guardar_cara]
    G --> E
    E -- sí --> H{r < r_max?}
    H -- sí --> C
    H -- no --> I[Imprimir supervivientes]
    I --> J[Volver al barco y aterrizar]
```

El dron vuela en modo *heads free*: mantiene el yaw inicial durante todo el vuelo y se desplaza con `HAL.set_cmd_pos(x, y, z, yaw)`. Cada desplazamiento se espera con un bucle que comprueba la distancia al objetivo con `dist(x, y)` y llama a `Frequency.tick()` en cada vuelta. Mientras espera, analiza la imagen de la cámara ventral.

### 2.2 Altura de vuelo

Quiero que la cámara vea un cuadrado de `L` metros de lado. Con una apertura horizontal $\alpha$, por trigonometría:

```math
h = \frac{L/2}{\tan(\alpha/2)}
```

Con $L = 4$ m y $\alpha = 60°$ sale $h \approx 3{,}46$ m. La cámara ventral del modelo tiene una apertura de 1,02974 rad (59°) y una resolución de 320 × 240, así que el valor de 60° es una buena aproximación. A esta altura, cada píxel mide en el suelo:

```math
\frac{L}{\text{ancho}} = \frac{4}{320} = 0{,}0125 \ \text{m/píxel}
```

### 2.3 Búsqueda en espiral

La zona se barre con una espiral de Arquímedes centrada en el punto de búsqueda $(x_{obj}, y_{obj}) = (33, -35)$:

```math
r = \frac{b'}{2\pi}\,\theta, \qquad x = x_{obj} + r\cos\theta, \qquad y = y_{obj} + r\sin\theta
```

- **Separación entre vueltas, $b' = 1{,}5$ m.** Es menor que lo que ve la cámara (4 m), así que las vueltas se solapan y cada cara pasa varias veces por la imagen. Lo importante es que la espiral pasa a como mucho $b'/2 = 0{,}75$ m de cualquier punto, lo que permite el filtro del apartado 2.5.
- **Paso constante sobre la espiral.** Si $\theta$ avanzara siempre lo mismo, los puntos estarían muy juntos en el centro y muy separados fuera. Por eso el incremento es $\Delta\theta = \text{paso} / \max(r, \text{paso})$, que da arcos de aproximadamente `paso = 1` m en toda la espiral.
- **Radio máximo, $r_{max} = 12$ m.** Cubre las seis personas del escenario: la más lejana está a 10,3 m del centro de búsqueda.

### 2.4 Detección de caras

En cada iteración de espera se pasa la imagen ventral a escala de grises y se busca una cara con el clasificador de Haar que proporciona el ejercicio (`/resources/exercises/rescue_people/haarcascade_frontalface_default.xml`), con `detectMultiScale(imagen, 1.1, 5)`.

El clasificador de Haar está entrenado con caras más o menos derechas y no detecta las que están muy giradas. Vistas desde arriba, las personas pueden estar en cualquier orientación, y como el dron no cambia de yaw, una persona con un giro "malo" no se detectaría nunca. Por eso la imagen se rota de 30° en 30° (12 rotaciones, de 0° a 330°) alrededor de su centro y se prueba el detector en cada una, hasta encontrar una cara válida. Con pasos de 30°, cualquier cara queda a 15° o menos de alguna de las rotaciones.

### 2.5 Filtro de centro: posición de la persona

El dron no estima dónde está la cara en el suelo, sino que guarda su propia posición. Para que esa posición sea la de la persona, solo acepto caras cuyo centro esté a menos de $r_{centro} = 1$ m del centro de la imagen, es decir, a menos de 80 píxeles:

```math
\sqrt{p_x^2 + p_y^2}\cdot\frac{L}{\text{ancho}} < r_{centro}
```

donde $(p_x, p_y)$ es el desplazamiento en píxeles del centro de la cara respecto al centro de la imagen. Como las rotaciones se hacen alrededor del centro de la imagen, esta distancia es la misma en la imagen rotada y en la original, así que no hace falta deshacer la rotación.

Gracias a la espiral, que pasa a 0,75 m o menos de cualquier punto, toda cara acaba entrando en algún momento en ese círculo central.

### 2.6 Evitar guardar la misma persona dos veces

Cada superviviente se guarda como `[x, y, veces_visto]`. Cuando se detecta una cara, `guardar_cara` comprueba si ya hay un superviviente a menos de `d_min_entre`:

- **Si lo hay**, es la misma persona: su posición se actualiza con la media de todas las detecciones y se incrementa `veces_visto`.
- **Si no**, se añade como superviviente nuevo y se imprime en la consola.

Como cada detección está a menos de $r_{centro}$ de la persona, dos detecciones de la misma persona están como mucho a $2\,r_{centro}$. Por eso `d_min_entre = 2 * r_centro` = 2 m. En una versión anterior este umbral dependía del campo de visión ($L\sqrt{2} = 5{,}66$ m con $L = 4$) y juntaba en un solo superviviente a personas distintas: en este escenario, las dos caras más cercanas entre sí están a 4,24 m.

### 2.7 Parámetros

| Parámetro | Valor | Significado |
| :--- | :--- | :--- |
| `x_obj`, `y_obj` | 33, −35 | Centro de la búsqueda |
| `L` | 4 m | Lado del cuadrado que ve la cámara |
| `alpha` | 60° | Apertura de la cámara |
| `h` | 3,46 m | Altura de vuelo, calculada a partir de `L` y `alpha` |
| `b_prima` | 1,5 m | Separación entre vueltas de la espiral |
| `paso` | 1 m | Distancia entre puntos consecutivos de la espiral |
| `r_max` | 12 m | Radio máximo de la espiral |
| `r_centro` | 1 m | Distancia máxima de la cara al centro de la imagen |
| `d_min_entre` | 2 m | Distancia por debajo de la cual dos detecciones son la misma persona |

---

## 3. Resultados

Para comprobar la solución, saqué las posiciones reales de las caras del fichero del mundo del contenedor (`/opt/jderobot/Scenes/rescue_people_harmonic.world`) y registré la posición del dron por ROS 2 (`/drone/self_localization/pose`) durante una ejecución completa.

### 3.1 Trayectoria

![Trayectoria del dron durante la búsqueda, con las caras reales y las posiciones guardadas](docs/img/trayectoria_espiral.png)

La trayectoria real (azul) sigue la espiral de puntos objetivo y pasa por dentro del círculo de 1 m (verde) de todas las caras. Las líneas rectas son la ida desde el barco hasta el centro de búsqueda y la vuelta al final.

### 3.2 Supervivientes encontrados

Detecciones en la consola durante la búsqueda:

![Consola con las seis detecciones](docs/img/consola_detecciones.png)

Y el resumen al terminar, con la posición media de cada persona:

![Consola con el resumen final](docs/img/consola_resumen.png)

| Posición guardada | Cara real | Error | Veces vista |
| :--- | :--- | :--- | :--- |
| (35,92, −34,92) | face1 (35, −35) | 0,9 m | 312 |
| (31,50, −39,81) | face3 (32, −39) | 1,0 m | 214 |
| (37,36, −30,65) | face6 (37, −31) | 0,5 m | 57 |
| (40,23, −32,91) | face4 (40, −34) | 1,1 m | 89 |
| (24,06, −34,59) | face5 (25, −35) | 1,0 m | 145 |
| (41,47, −39,05) | face2 (42, −40) | 1,1 m | 122 |

- **Se encuentran las 6 personas**, sin duplicados ni falsos positivos. La que menos detecciones tiene, face6, se ha visto 57 veces.
- **Error de posición de 0,5–1,1 m.** Encaja con $r_{centro} = 1$ m y no tira hacia ningún lado en concreto.
- **Tiempo total de unos 12 minutos**, del despegue al aterrizaje en el barco.

---

## 4. Limitaciones

- **La precisión depende de `r_centro`.** El dron guarda su propia posición, no la de la cara, así que el error está limitado por el radio del círculo central. Bajar `r_centro` a 0,5 m lo reduciría, pero con `b_prima = 1,5` la espiral solo garantiza pasar a 0,75 m de cada punto, y alguna cara podría no entrar nunca en el círculo. Habría que bajar también `b_prima`, y la búsqueda tardaría más.
- **Es lenta.** La espiral tiene unos 300 m de recorrido. Reducirla (mayor `b_prima` o menor `r_max`) ahorra tiempo, pero deja menos margen para detectar cada cara.
- **El coste de la detección es alto.** Cada imagen se rota y se pasa por el clasificador hasta 12 veces. Con una cámara de 320 × 240 es asumible, pero limita la frecuencia del bucle.
- **El centro y el radio de la búsqueda están fijados para este escenario.** El centro se ha escogido a mano cerca de la zona de los supervivientes, y `r_max` según dónde están las caras. En otro escenario habría que ajustarlos.
