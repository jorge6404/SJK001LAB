# SJK001 Lab — Follow Line con pure pursuit, PD y velocidad adaptativa

Solución a la práctica *Follow Line* de Robotics Academy (JdeRobot / Unibotics). Un Fórmula 1 simulado recorre el circuito siguiendo una línea roja pintada en la pista, usando como único sensor la cámara frontal.

El controlador final combina:

- **Percepción por color**: segmentación HSV y centroides de la línea en dos zonas de la imagen.
- **Giro con pure pursuit + PD**: el término principal apunta a un punto adelantado de la línea; el PD corrige y amortigua.
- **Velocidad adaptativa**: frena según la curva que viene y acelera de forma progresiva al salir de ella.
- **Telemetría ROS 2**: todas las señales internas se publican para analizarlas en PlotJuggler y grabarlas con `ros2 bag`.

**Resultado: vuelta completa al circuito en unos 19 s** (19,00 s en la captura y 19,43 s en la vuelta grabada para el análisis), frente a los aproximadamente 28 s de las primeras versiones.

![Vuelta completa con el controlador final](docs/img/vuelta_final_tiempo.png)

---

## Índice

1. [Descripción del problema](#1-descripción-del-problema)
2. [Arquitectura del controlador](#2-arquitectura-del-controlador)
3. [Código completo del controlador](#3-código-completo-del-controlador)
4. [Explicación de cada parte](#4-explicación-de-cada-parte)
5. [Parámetros](#5-parámetros)
6. [Proceso de ajuste](#6-proceso-de-ajuste)
7. [Resultados](#7-resultados)
8. [Cómo ejecutarlo](#8-cómo-ejecutarlo)
9. [Limitaciones y trabajo futuro](#9-limitaciones-y-trabajo-futuro)
10. [Estructura del repositorio](#10-estructura-del-repositorio)

---

## 1. Descripción del problema

El coche recibe imágenes de 640 × 480 píxeles de una cámara frontal y se controla con dos órdenes:

- `HAL.setV(v)`: velocidad lineal.
- `HAL.setW(w)`: velocidad angular (giro).

El objetivo es completar la vuelta lo más rápido posible sin salirse de la línea. El circuito combina rectas, curvas cerradas de radio pequeño, una curva larga y abierta, y una chicane (tres curvas enlazadas en la parte inferior del mapa).

Dos características del sistema han condicionado todo el diseño:

- **La cámara va a unos 22 fps, mientras que el bucle de control gira a unos 88 Hz.** Solo una de cada cuatro iteraciones trae una imagen nueva.
- **En las curvas cerradas la parte baja de la línea se sale de la imagen**, como se ve en la captura de abajo. La única zona que mantiene la línea visible en todo el circuito es una franja cercana al horizonte (filas 240–280).

![Imagen de la cámara en una curva cerrada: la línea se sale por el borde derecho](docs/img/camara_curva.png)

---

## 2. Arquitectura del controlador

```mermaid
flowchart LR
    A[HAL.getImage] --> B[HSV + máscara roja]
    B --> C1[Centroide imagen completa<br/>cX → err]
    B --> C2[Centroide franja 240–280<br/>cX_sup → err_sup]
    C1 --> F{¿Frame nuevo?}
    C2 --> F
    F -- sí --> V[Control de velocidad<br/>v_obj = f de err y err_sup]
    F -- sí --> G[Ganancias escaladas<br/>y derivada limitada]
    V --> S1[HAL.setV]
    C2 --> PP[Pure pursuit<br/>K_PP · v · err_sup]
    G --> PD[PD<br/>kp · err + kd · D]
    PP --> W[w = PP + P + D]
    PD --> W
    W --> S2[HAL.setW]
    W --> T[Telemetría ROS 2]
```

La ley de giro es:

$$
w = \underbrace{K_{PP}\,\min(v, V_{PP,max})\,e_{sup}}_{\text{pure pursuit}} \;+\; \underbrace{k_p\,e}_{\text{P}} \;+\; \underbrace{k_d\,D}_{\text{D}}
$$

y la ley de velocidad:

$$
v_{obj} = \max\left(V_{min},\; V_{max} - K_V\,|e| - K_{V,sup}\,|e_{sup}|\right)
$$

donde $e = 320 - c_X$ es el error de la imagen completa y $e_{sup} = 320 - c_{X,sup}$ el error de la franja de anticipación.

---

## 3. Código completo del controlador

Es el contenido de [`code.py`](code.py), listo para pegar en el editor del ejercicio.

```python
import WebGUI
import HAL
import Frequency

import cv2

import rclpy
from std_msgs.msg import Float64

# --- Nodo para depurar en PlotJuggler ---
if not rclpy.ok():
    rclpy.init()
nodo_dbg = rclpy.create_node("pid_debug")
pub_ref = nodo_dbg.create_publisher(Float64, "/pid/ref", 10)
pub_pos = nodo_dbg.create_publisher(Float64, "/pid/pos", 10)
pub_err = nodo_dbg.create_publisher(Float64, "/pid/err", 10)
pub_w   = nodo_dbg.create_publisher(Float64, "/pid/w", 10)
pub_p   = nodo_dbg.create_publisher(Float64, "/pid/termino_p", 10)
pub_i   = nodo_dbg.create_publisher(Float64, "/pid/termino_i", 10)
pub_d   = nodo_dbg.create_publisher(Float64, "/pid/termino_d", 10)
pub_v   = nodo_dbg.create_publisher(Float64, "/pid/v", 10)
pub_sup = nodo_dbg.create_publisher(Float64, "/pid/pos_sup", 10)
pub_ff  = nodo_dbg.create_publisher(Float64, "/pid/termino_ff", 10)

def publicar(pub, valor):
    msg = Float64()
    msg.data = float(valor)
    pub.publish(msg)

def centroide_x(mascara):
    M = cv2.moments(mascara)
    return M["m10"] / M["m00"] if M["m00"] != 0 else None

# --- Velocidad ---
V_MAX = 35
V_MIN = 16
K_V = 0.01            # frenado por el error cercano
K_V_SUP = 0.1         # frenado por la curva que viene
ERR_ACEL = 240        # no acelerar mientras el error cercano supere esto (sigue en curva)

# --- Giro ---
REF = 320
V_REF = 10
K_PP = 0.0008         # pure pursuit: w = K_PP * v * err_sup (sigue la curva)
V_PP_MAX = 26         # por encima de esta velocidad el pure pursuit no gana más
KP_REF = 0.003        # corrección con la imagen completa
KD_REF = 0.005        # amortiguamiento
D_MAX = 100

# Franja lejana: nunca ha perdido la línea en los bags
FILA_SUP_INI = 240
FILA_SUP_FIN = 280

v = V_MIN
D = 0
err = 0
err_sup = 0
err_anterior = 0
cX = 0
cX_sup = None
cX_anterior = None
kp, kd = KP_REF, KD_REF

while True:
    Frequency.tick()

    imagen = HAL.getImage()
    hsv = cv2.cvtColor(imagen, cv2.COLOR_BGR2HSV)
    mascara = cv2.inRange(hsv, (0, 125, 125), (30, 255, 255))

    cX_nuevo = centroide_x(mascara)
    cX_sup_nuevo = centroide_x(mascara[FILA_SUP_INI:FILA_SUP_FIN, :])

    # El controlador solo se actualiza con un frame nuevo (cámara ~22 fps)
    if cX_nuevo is not None and cX_nuevo != cX_anterior:
        cX = cX_anterior = cX_nuevo
        err = REF - cX

        # si la franja lejana pierde la línea se mantiene el último valor
        if cX_sup_nuevo is not None:
            cX_sup = cX_sup_nuevo
            err_sup = REF - cX_sup

        # Velocidad: frena de golpe; acelera suave y solo al salir de la curva
        v_obj = max(V_MIN, V_MAX - K_V * abs(err) - K_V_SUP * abs(err_sup))
        if v_obj < v:
            v = v_obj
        elif abs(err) < ERR_ACEL:
            v = 0.8 * v + 0.2 * v_obj
        HAL.setV(v)

        escala = V_REF / v
        kp, kd = KP_REF * escala, KD_REF * escala

        D = max(-D_MAX, min(D_MAX, err - err_anterior))
        err_anterior = err

    PP_t = K_PP * min(v, V_PP_MAX) * err_sup
    P_t, D_t = kp * err, kd * D
    w = PP_t + P_t + D_t
    HAL.setW(w)

    # --- publicar para PlotJuggler ---
    publicar(pub_ref, REF)
    publicar(pub_pos, cX)
    publicar(pub_err, err)
    publicar(pub_w, w)
    publicar(pub_p, P_t)
    publicar(pub_i, 0)
    publicar(pub_d, D_t)
    publicar(pub_v, v)
    publicar(pub_sup, cX_sup if cX_sup is not None else 0)
    publicar(pub_ff, PP_t)

    WebGUI.showImage(imagen)
```

---

## 4. Explicación de cada parte

### 4.1 Telemetría ROS 2

Lo primero que hice fue crear un nodo de ROS 2 (`pid_debug`) que publica en cada iteración todas las señales internas del controlador como mensajes `std_msgs/Float64`. Sin esto habría estado ajustando a ciegas, mirando solo si el coche se salía o no. Con la telemetría puedo grabar cada vuelta con `ros2 bag record`, verla en PlotJuggler y analizarla después con Python.

| Tópico | Contenido |
| :--- | :--- |
| `/pid/ref` | Referencia: píxel central de la imagen (320) |
| `/pid/pos` | Centroide de la línea en la imagen completa ($c_X$) |
| `/pid/pos_sup` | Centroide de la línea en la franja de anticipación ($c_{X,sup}$) |
| `/pid/err` | Error de la imagen completa, $e = 320 - c_X$ |
| `/pid/termino_ff` | Término de pure pursuit |
| `/pid/termino_p` | Término proporcional |
| `/pid/termino_d` | Término derivativo |
| `/pid/termino_i` | Término integral (se publica a 0; la versión final no usa integral) |
| `/pid/w` | Velocidad angular enviada al coche |
| `/pid/v` | Velocidad lineal enviada al coche |

He mantenido los nombres de los tópicos de las primeras versiones (por ejemplo, `termino_ff`, que ahora contiene el pure pursuit) para poder comparar todos los bags con las mismas gráficas.

### 4.2 Percepción

Convierto la imagen a HSV y me quedo con los píxeles rojos (H entre 0 y 30, S y V por encima de 125). Trabajar en HSV en lugar de BGR hace que la segmentación dependa menos de la iluminación.

De la máscara saco el centroide horizontal con los momentos de imagen ($c_X = M_{10}/M_{00}$) en dos zonas:

- **Imagen completa → $c_X$**: es la medida de dónde está la línea respecto al coche. Es robusta porque usa todos los píxeles rojos, pero en las curvas cerradas se desplaza mucho, porque la parte baja de la línea se sale por el borde.
- **Franja de filas 240–280 → $c_{X,sup}$**: es una zona justo por debajo del horizonte, es decir, la pista que tengo por delante. Revisando los bags comprobé que esta franja no pierde la línea en ningún punto del circuito, así que es la que uso para anticipar las curvas.

La función `centroide_x` devuelve `None` si la máscara está vacía, y así distingo "no veo la línea" de "la línea está en el píxel 0".

### 4.3 Actualización solo con frame nuevo

El bucle gira a unos 88 Hz, pero la cámara solo entrega unos 22 fps. Al analizar el primer bag vi que, si el controlador se actualizaba en todas las iteraciones, la integral acumulaba cuatro veces el mismo error y la derivada valía 0 tres iteraciones de cada cuatro, para dar un pico en la cuarta.

Por eso el control de velocidad, las ganancias y la derivada solo se recalculan cuando el centroide cambia, es decir, cuando llega una imagen nueva. Entre imágenes, el bucle sigue enviando el mismo giro calculado con los últimos valores.

### 4.4 Error de anticipación

$e_{sup} = 320 - c_{X,sup}$ indica hacia dónde va la línea por delante del coche. Si en algún frame la franja no ve la línea, mantengo el último valor en vez de ponerlo a 0. En una versión anterior lo ponía a 0, y eso apagaba la anticipación justo en las curvas más cerradas, que es cuando más falta hace.

### 4.5 Control de velocidad

La velocidad objetivo baja cuanto mayores son los errores:

$$
v_{obj} = \max\left(V_{min},\; V_{max} - K_V\,|e| - K_{V,sup}\,|e_{sup}|\right)
$$

El peso grande está en el error de anticipación ($K_{V,sup} = 0.1$) y no en el error cercano ($K_V = 0.01$). Así el coche frena por la curva que ve venir, no por lo mal que va en ese momento. Al principio frenaba sobre todo por el error cercano, y como ese error es grande en cualquier curva, el coche pasaba mucho tiempo a la velocidad mínima.

La velocidad se actualiza de forma asimétrica:

- **Frenada inmediata**: si $v_{obj} < v$, se aplica directamente. Hay que reducir antes de entrar en la curva.
- **Aceleración progresiva**: si $v_{obj} > v$, se acerca con un filtro de primer orden, $v \leftarrow 0.8\,v + 0.2\,v_{obj}$, con una constante de tiempo de unos 0,2 s a 22 fps.
- **Sin acelerar en plena curva**: si $|e| \geq$ `ERR_ACEL` (240 px), la línea está casi en el borde de la imagen y el coche sigue girando. En ese caso mantengo la velocidad aunque la franja lejana ya parezca recta. Lo añadí después de ver en un bag que el coche aceleraba en mitad de una curva, volvía a frenar y entraba en una oscilación de dientes de sierra que lo sacaba de la pista.

### 4.6 Ganancias escaladas con la velocidad

$$
k_p = KP_{REF}\,\frac{V_{REF}}{v}, \qquad k_d = KD_{REF}\,\frac{V_{REF}}{v}
$$

A más velocidad, el mismo giro produce un desplazamiento lateral mayor, así que reduzco las ganancias del PD en proporción inversa a la velocidad. Las ganancias de referencia están definidas para $V_{REF} = 10$.

### 4.7 Derivada limitada

$$
D = \operatorname{clip}(e_k - e_{k-1},\; -D_{max},\; D_{max})
$$

Al entrar en una curva rápida, el centroide de la imagen completa puede saltar 250 px de un frame al siguiente. Sin límite, ese salto se convertía en un pico de giro de más de 1 rad/s solo del término derivativo, que se sumaba a los demás y provocaba un sobregiro. Con el límite de ±100 px, el término D sigue amortiguando pero ya no produce esos picos.

### 4.8 Control de giro: pure pursuit + PD

Esta es la parte que más ha mejorado el tiempo de vuelta. El giro tiene tres términos:

$$
w = K_{PP}\,\min(v, V_{PP,max})\,e_{sup} \;+\; k_p\,e \;+\; k_d\,D
$$

**Pure pursuit (término principal).** Para seguir una curva de radio $R$ a velocidad $v$, el coche necesita girar con $w = v/R$. Si el giro sale solo de un proporcional, $w = k_p\,e$, el error necesario para tomar la curva es $e = v/(k_p R)$: crece con la velocidad, y en las curvas cerradas acaba superando el ancho de la imagen. Eso es lo que me pasaba con el PID clásico, que no podía tomar las curvas a más de 13–14.

Con el pure pursuit, el giro es proporcional a la velocidad y al error del punto adelantado. Igualando $K_{PP}\,v\,e_{sup} = v/R$, la velocidad se cancela:

$$
e_{sup} = \frac{1}{K_{PP}\,R}
$$

El error que necesita el coche para tomar una curva ya no depende de la velocidad. Así puedo ir más rápido en las curvas sin que la línea se salga de la imagen.

**Límite de velocidad en el pure pursuit ($V_{PP,max} = 26$).** La ganancia efectiva del pure pursuit es $K_{PP}\,v$: cuanto más rápido, más agresivo es el giro. Al probar `V_MAX = 35`, limité la velocidad que entra en este término a 26 para que, en las rectas rápidas, el giro no gane más fuerza. Por debajo de 26 no cambia nada.

**PD (corrección y amortiguamiento).** El proporcional sobre la imagen completa corrige las desviaciones laterales que el punto adelantado no ve, y el derivativo amortigua los cambios bruscos. Tienen ganancias pequeñas porque su papel ya no es seguir la curva, sino corregir.

**Por qué quité la integral.** En las versiones con PID completo, la integral se quedaba casi siempre con el mismo signo, arrastraba lo acumulado en una curva a la siguiente y, cuando le di más peso, volvió a hacer oscilar al coche. El pure pursuit ya proporciona el giro que piden las curvas, así que la integral no aportaba nada.

---

## 5. Parámetros

| Parámetro | Valor | Función |
| :--- | :--- | :--- |
| `V_MAX` | 35 | Velocidad máxima en recta |
| `V_MIN` | 16 | Velocidad mínima en curva cerrada |
| `K_V` | 0.01 | Frenado por el error cercano |
| `K_V_SUP` | 0.1 | Frenado por el error de anticipación |
| `ERR_ACEL` | 240 px | Por encima de este error cercano no se acelera |
| `REF` | 320 px | Centro de la imagen |
| `K_PP` | 0.0008 | Ganancia del pure pursuit |
| `V_PP_MAX` | 26 | Velocidad máxima usada en el pure pursuit |
| `KP_REF` | 0.003 | Proporcional a `V_REF` |
| `KD_REF` | 0.005 | Derivativo a `V_REF` |
| `V_REF` | 10 | Velocidad de referencia de las ganancias |
| `D_MAX` | 100 px | Límite de la derivada por frame |
| `FILA_SUP_INI`, `FILA_SUP_FIN` | 240, 280 | Franja de anticipación |

---

## 6. Proceso de ajuste

Ajusté el controlador grabando cada vuelta con `ros2 bag record`, analizando los bags con Python (leyendo directamente el `.db3`) y revisándolos en PlotJuggler. Cada cambio de parámetros salió de lo que mostraban los datos de la vuelta anterior.

### 6.1 Punto de partida: PID clásico con oscilación

La primera versión era un PID sobre el centroide de la imagen completa, con $K_p = 0.011$. En PlotJuggler se ve una oscilación sostenida durante toda la vuelta: el error va de un lado a otro de la imagen (±250 px) con un periodo de unos 0,5 s, el error medio es de 173 px y el giro salta continuamente entre ±4 y ±6 rad/s.

![Vuelta inicial en PlotJuggler: oscilación sostenida del PID clásico](docs/img/plotjuggler_vuelta_inicial.png)

Además de unas ganancias demasiado altas para el retardo de la cámara, el código tenía tres fallos que encontré con la telemetría:

- La integral se sumaba dos veces por iteración, y también en las iteraciones sin imagen nueva.
- La derivada valía 0 en los frames repetidos y daba un pico cuando llegaba el siguiente.
- Algunas variables (`err`, `kp`, …) no estaban inicializadas antes del bucle, así que el programa fallaba si en el primer frame no se veía la línea.

### 6.2 Evolución

| Versión | Cambio principal | Tiempo de vuelta |
| :--- | :--- | :--- |
| 1 | PID clásico, $K_p = 0.011$ | — (oscilación continua, error medio de 173 px) |
| 2–6 | Corrección de fallos, $K_p$ a 0.005–0.006, pruebas con integral y feedforward | ≈ 28 s (estimado con el bag) |
| 7 | Código limpio, frenado principal por anticipación | 23,89 s |
| 8 | **Pure pursuit** como término principal de giro | 21,34 s |
| 9 | `V_MIN` 16, aceleración más rápida | 20,07 s |
| 10 | `K_V` 0.01 | 19,34 s |
| — | `V_MAX` 40 | Se sale en la primera curva |
| 11 | `V_MAX` 35, `ERR_ACEL` 150 | 20,17 s (umbral demasiado bajo) |
| **12** | **`ERR_ACEL` 240 (versión final)** | **19,43 s grabada; 19,00 s en la captura** |
| — | `V_MIN` 17 | 18,95 s en una vuelta, pero en otras se choca |
| — | `V_MIN` 18 | Se sale en la primera curva cerrada |

Lo que aprendí de las pruebas fallidas:

- **`V_MAX = 40`**: la franja de anticipación detecta la curva solo un frame antes de entrar en ella. A esa velocidad no da tiempo a frenar: en la gráfica se ve cómo el coche llega a 40, la línea aparece de golpe al borde de la imagen, el giro se satura y a los 3 s la línea se pierde del todo.
- **`ERR_ACEL = 150`**: el error cercano supera 150 px el 73 % del tiempo, así que el coche casi nunca podía acelerar. Con 240 px solo se bloquea en el 10 % de la vuelta, justo en los momentos en que la línea está al borde de la imagen.
- **`V_MIN` 17 y 18**: con más velocidad mínima, la primera curva cerrada pide más giro del que el coche puede dar. Con 17 a veces completa la vuelta y a veces no, así que me quedo con 16, que es fiable.

![Salida de pista con V_MAX = 40 en PlotJuggler](docs/img/plotjuggler_salida_v40.png)

---

## 7. Resultados

Con la configuración final, el coche completa la vuelta en **unos 19 s** sin salirse.

![Telemetría de la vuelta final en PlotJuggler](docs/img/plotjuggler_vuelta_final.png)

En la gráfica de arriba se ve la vuelta completa: posición de la línea en las dos zonas de la imagen, los términos de giro y la velocidad. Repartiendo la vuelta según la curvatura de la línea por delante ($|e_{sup}|$):

| Tramo | % del tiempo | Velocidad media |
| :--- | :--- | :--- |
| Recta ($|e_{sup}| < 40$) | 31 % | 27,4 |
| Curva suave (40–80) | 23 % | 24,7 |
| Curva media (80–120) | 16 % | 21,1 |
| Curva cerrada y chicane (> 120) | 30 % | 16,7 |

Velocidad media de la vuelta: 22,5; velocidad máxima: 34,8.

La gráfica siguiente amplía los primeros 4,5 s de la vuelta. El coche sale a 35 y, en cuanto la franja lejana (naranja) detecta la primera curva, frena a 16. A partir de ahí, el pure pursuit (`termino_ff`, verde) aporta casi todo el giro: unos −3,5 rad/s frente a −0,4 del proporcional (azul). La curva roja (`w`) prácticamente coincide con la verde.

![Detalle de la primera curva en PlotJuggler](docs/img/plotjuggler_curva.png)

**Lo que todavía no está bien.** En la gráfica de la vuelta completa se ve que entre los segundos 5 y 13 el coche zigzaguea: la posición de la línea en la imagen completa (azul) salta de un lado a otro con un periodo de unos 0,44 s, y el giro oscila en torno a ±3 rad/s, a unos 22–23 de velocidad. No llega a sacarlo de la pista, pero le cuesta tiempo y es lo primero que mejoraría (ver la sección 9).

---

## 8. Cómo ejecutarlo

### 8.1 Ejecutar el controlador

1. Arrancar el contenedor de Robotics Academy (RADI) en local:

   ```bash
   docker run --rm -it -p 7163:7163 -p 6080-6090:6080-6090 jderobot/robotics-backend:latest
   ```

2. Abrir el ejercicio *Follow Line* en [Unibotics](https://unibotics.org) y conectarlo al contenedor.
3. Pegar el contenido de [`code.py`](code.py) en el editor y pulsar **Play**.

### 8.2 Grabar una vuelta

Desde un entorno con ROS 2 Humble que vea los tópicos del simulador (en mi caso, un contenedor `distrobox` con ROS 2 Humble):

```bash
ros2 bag record -o pid_vuelta /pid/ref /pid/pos /pid/err /pid/w /pid/termino_p /pid/termino_i /pid/termino_d /pid/v /pid/pos_sup /pid/termino_ff
```

Hay que empezar a grabar antes de pulsar **Play** y parar con `Ctrl+C` al terminar la vuelta.

### 8.3 Visualizar en PlotJuggler

```bash
ros2 run plotjuggler plotjuggler
```

- **Con un bag grabado**: en el panel *File*, botón de carga junto a *Data*, y seleccionar el `metadata.yaml` de la grabación (el cargador de ROS 2 bags de PlotJuggler trabaja con este fichero, no con el `.db3`).
- **En directo**: en *Streaming*, elegir *ROS2 Topic Subscriber*, pulsar *Start* y seleccionar los tópicos `/pid/*`.

Las capturas de este README están hechas con tres paneles: posición de la línea (`/pid/pos`, `/pid/pos_sup`, `/pid/ref`), términos de giro (`/pid/termino_ff`, `/pid/termino_p`, `/pid/termino_d`, `/pid/w`) y velocidad (`/pid/v`).

---

## 9. Limitaciones y trabajo futuro

- **Zigzag en la curva larga.** Entre los segundos 5 y 13 de la vuelta, el coche oscila con un periodo de unos 0,44 s. La causa más probable es que, a 22–23 de velocidad, la ganancia efectiva del pure pursuit ($K_{PP}\,v$) es demasiado alta para el retardo de la cámara (22 fps). Lo siguiente que probaría: bajar `V_PP_MAX` de 26 a 22, o `K_PP` de 0.0008 a 0.0007, y comprobar en PlotJuggler si desaparece la oscilación sin perder giro en las curvas cerradas.
- **El límite está en las curvas cerradas.** Ocupan el 30 % de la vuelta a unos 16,7. Subir `V_MAX` apenas mejora el tiempo, porque las rectas no son lo bastante largas para aprovecharlo, y subir `V_MIN` hace que el coche se salga en la primera curva cerrada.
- **La anticipación es corta.** La franja de 240–280 está casi en el horizonte, así que no se puede mirar más lejos con esta cámara. A más de 35, la curva se detecta demasiado tarde.
- **Mejora posible:** estimar la curvatura de la línea con varias franjas (cerca, medio, lejos) y usarla como feedforward directo de giro ($w = v\,\kappa$). Así se separa la curvatura de la pista de la desviación del coche, y se podrían tomar las curvas cerradas más rápido sin aumentar la ganancia del lazo.

---

## 10. Estructura del repositorio

```text
.
├── code.py          # Controlador completo (percepción, velocidad, giro y telemetría)
├── README.md        # Esta documentación
└── docs/
    └── img/
        ├── vuelta_final_tiempo.png          # Unibotics: tiempo de vuelta del controlador final
        ├── camara_curva.png                 # Cámara en una curva cerrada
        ├── plotjuggler_vuelta_inicial.png   # PID clásico: oscilación sostenida
        ├── plotjuggler_vuelta_final.png     # Vuelta final completa
        ├── plotjuggler_curva.png            # Detalle de la primera curva
        └── plotjuggler_salida_v40.png       # Prueba fallida con V_MAX = 40
```
