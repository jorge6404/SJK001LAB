# SJK001 Lab — Follow Line con pure pursuit, PD y velocidad adaptativa

Solución a la práctica *Follow Line* de Robotics Academy (JdeRobot / Unibotics). Un Fórmula 1 simulado recorre el circuito siguiendo una línea roja pintada en la pista, usando como único sensor la cámara frontal. El controlador está en [`code.py`](code.py).

---

## Índice

1. [Instrucciones](#1-instrucciones)
2. [Cómo funciona](#2-cómo-funciona)
3. [Ejemplos](#3-ejemplos)
4. [Rendimiento](#4-rendimiento)

---

## 1. Instrucciones

### 1.1 Ejecutar el controlador

1. Arrancar el contenedor de Robotics Academy (RADI) en local:

   ```bash
   docker run --rm -it -p 7163:7163 -p 6080-6090:6080-6090 jderobot/robotics-backend:latest
   ```

2. Abrir el ejercicio *Follow Line* en [Unibotics](https://unibotics.org) y conectarlo al contenedor.
3. Pegar el contenido de [`code.py`](code.py) en el editor del ejercicio y pulsar **Play**.

### 1.2 Grabar la telemetría

El controlador publica sus señales internas en tópicos ROS 2 `/pid/*`. Para grabar una vuelta, desde un entorno con ROS 2 Humble que vea los tópicos del simulador:

```bash
ros2 bag record -o pid_vuelta /pid/ref /pid/pos /pid/err /pid/w /pid/termino_p /pid/termino_i /pid/termino_d /pid/v /pid/pos_sup /pid/termino_ff
```

Hay que empezar a grabar antes de pulsar **Play** y parar con `Ctrl+C` al terminar la vuelta.

### 1.3 Visualizar en PlotJuggler

```bash
ros2 run plotjuggler plotjuggler
```

- **Con un bag grabado**: en el panel *File*, usar el botón de carga junto a *Data* y seleccionar el `metadata.yaml` de la grabación (el cargador de ROS 2 bags de PlotJuggler trabaja con este fichero, no con el `.db3`).
- **En directo**: en *Streaming*, elegir *ROS2 Topic Subscriber*, pulsar *Start* y seleccionar los tópicos `/pid/*`.

---

## 2. Cómo funciona

### 2.1 Visión general

El coche recibe imágenes de 640 × 480 píxeles y se controla con `HAL.setV(v)` (velocidad lineal) y `HAL.setW(w)` (velocidad angular). En cada iteración, el controlador:

1. Segmenta la línea roja y calcula su posición en dos zonas de la imagen.
2. Decide la velocidad según la curva que viene.
3. Calcula el giro con un pure pursuit sobre un punto adelantado de la línea, más un PD que corrige y amortigua.
4. Publica todas las señales internas en ROS 2.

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

El controlador completo se resume en dos ecuaciones:

```math
w = \underbrace{K_{PP}\,\min(v, V_{PP,max})\,e_{sup}}_{\text{pure pursuit}} \;+\; \underbrace{k_p\,e}_{\text{P}} \;+\; \underbrace{k_d\,D}_{\text{D}}
```

```math
v_{obj} = \max\left(V_{min},\; V_{max} - K_V\,|e| - K_{V,sup}\,|e_{sup}|\right)
```

donde $e = 320 - c_X$ es el error de la imagen completa y $e_{sup} = 320 - c_{X,sup}$ el error de la franja de anticipación.

### 2.2 Percepción

Convierto la imagen a HSV y me quedo con los píxeles rojos (H entre 0 y 30, S y V por encima de 125). Trabajar en HSV en lugar de BGR hace que la segmentación dependa menos de la iluminación.

De la máscara saco el centroide horizontal con los momentos de imagen ($c_X = M_{10}/M_{00}$) en dos zonas:

- **Imagen completa → $c_X$**: es la medida de dónde está la línea respecto al coche. Es robusta porque usa todos los píxeles rojos, pero en las curvas cerradas se desplaza mucho, porque la parte baja de la línea se sale por el borde de la imagen.
- **Franja de filas 240–280 → $c_{X,sup}$**: es una zona justo por debajo del horizonte, es decir, la pista que tengo por delante. Revisando las grabaciones comprobé que esta franja no pierde la línea en ningún punto del circuito, así que es la que uso para anticipar las curvas.

![Imagen de la cámara en una curva cerrada: la línea se sale por el borde derecho](docs/img/camara_curva.png)

La función `centroide_x` devuelve `None` si la máscara está vacía, y así distingo "no veo la línea" de "la línea está en el píxel 0".

### 2.3 Actualización solo con frame nuevo

El bucle de control gira a unos 88 Hz, pero la cámara solo entrega unos 22 fps: solo una de cada cuatro iteraciones trae una imagen nueva. Si el controlador se actualizara en todas, la derivada valdría 0 tres iteraciones de cada cuatro y daría un pico en la cuarta.

Por eso el control de velocidad, las ganancias y la derivada solo se recalculan cuando el centroide cambia, es decir, cuando llega una imagen nueva. Entre imágenes, el bucle sigue enviando el giro calculado con los últimos valores.

### 2.4 Error de anticipación

$e_{sup} = 320 - c_{X,sup}$ indica hacia dónde va la línea por delante del coche. Si en algún frame la franja no ve la línea, mantengo el último valor en vez de ponerlo a 0. Así no se apaga la anticipación justo en las curvas más cerradas, que es cuando más falta hace.

### 2.5 Control de velocidad

La velocidad objetivo baja cuanto mayores son los errores. El peso grande está en el error de anticipación ($K_{V,sup} = 0.1$) y no en el error cercano ($K_V = 0.01$). Así el coche frena por la curva que ve venir, no por lo mal que va en ese momento: el error cercano es grande en cualquier curva, y si frenara por él pasaría demasiado tiempo a la velocidad mínima.

La velocidad se actualiza de forma asimétrica:

- **Frenada inmediata**: si $v_{obj} < v$, se aplica directamente. Hay que reducir antes de entrar en la curva.
- **Aceleración progresiva**: si $v_{obj} > v$, se acerca con un filtro de primer orden, $`v \leftarrow 0.8\,v + 0.2\,v_{obj}`$, con una constante de tiempo de unos 0,2 s a 22 fps.
- **Sin acelerar en plena curva**: si $`\lvert e\rvert \geq`$ `ERR_ACEL` (240 px), la línea está casi en el borde de la imagen y el coche sigue girando. En ese caso mantengo la velocidad aunque la franja lejana ya parezca recta. Sin esta condición, el coche aceleraba en mitad de la curva, volvía a frenar y entraba en una oscilación de dientes de sierra que lo sacaba de la pista.

### 2.6 Ganancias escaladas con la velocidad

```math
k_p = KP_{REF}\,\frac{V_{REF}}{v}, \qquad k_d = KD_{REF}\,\frac{V_{REF}}{v}
```

A más velocidad, el mismo giro produce un desplazamiento lateral mayor, así que reduzco las ganancias del PD en proporción inversa a la velocidad. Las ganancias de referencia están definidas para $V_{REF} = 10$.

### 2.7 Derivada limitada

```math
D = \mathrm{clip}(e_k - e_{k-1},\; -D_{max},\; D_{max})
```

Al entrar en una curva rápida, el centroide de la imagen completa puede saltar 250 px de un frame al siguiente. Sin límite, ese salto se convertía en un pico de giro de más de 1 rad/s solo del término derivativo, que provocaba un sobregiro. Con el límite de ±100 px, el término D sigue amortiguando, pero sin esos picos.

### 2.8 Control de giro: pure pursuit + PD

**Pure pursuit (término principal).** Para seguir una curva de radio $R$ a velocidad $v$, el coche necesita girar con $w = v/R$. Si el giro saliera solo de un proporcional, $`w = k_p\,e`$, el error necesario para tomar la curva sería $e = v/(k_p R)$: crece con la velocidad, y en las curvas cerradas acaba superando el ancho de la imagen.

Con el pure pursuit, el giro es proporcional a la velocidad y al error del punto adelantado. Igualando $`K_{PP}\,v\,e_{sup} = v/R`$, la velocidad se cancela:

```math
e_{sup} = \frac{1}{K_{PP}\,R}
```

El error que necesita el coche para tomar una curva ya no depende de la velocidad. Así puedo ir más rápido en las curvas sin que la línea se salga de la imagen.

**Límite de velocidad en el pure pursuit ($V_{PP,max} = 26$).** La ganancia efectiva del pure pursuit es $`K_{PP}\,v`$: cuanto más rápido, más agresivo es el giro. Limito la velocidad que entra en este término a 26 para que, en las rectas rápidas, el giro no gane más fuerza.

**PD (corrección y amortiguamiento).** El proporcional sobre la imagen completa corrige las desviaciones laterales que el punto adelantado no ve, y el derivativo amortigua los cambios bruscos. Tienen ganancias pequeñas porque su papel no es seguir la curva, sino corregir.

**Sin término integral.** El pure pursuit ya proporciona el giro que piden las curvas. Una integral arrastraría lo acumulado en una curva a la siguiente y empeoraría la estabilidad, así que no la uso.

### 2.9 Telemetría ROS 2

El controlador crea un nodo de ROS 2 (`pid_debug`) que publica en cada iteración todas las señales internas como mensajes `std_msgs/Float64`. Es lo que he usado para ajustar los parámetros: grabar cada vuelta, verla en PlotJuggler y analizarla.

| Tópico | Contenido |
| :--- | :--- |
| `/pid/ref` | Referencia: píxel central de la imagen (320) |
| `/pid/pos` | Centroide de la línea en la imagen completa ($c_X$) |
| `/pid/pos_sup` | Centroide de la línea en la franja de anticipación ($c_{X,sup}$) |
| `/pid/err` | Error de la imagen completa, $e = 320 - c_X$ |
| `/pid/termino_ff` | Término de pure pursuit |
| `/pid/termino_p` | Término proporcional |
| `/pid/termino_d` | Término derivativo |
| `/pid/termino_i` | Término integral (siempre 0) |
| `/pid/w` | Velocidad angular enviada al coche |
| `/pid/v` | Velocidad lineal enviada al coche |

---

## 3. Ejemplos

### 3.1 Vuelta completa

Telemetría de una vuelta completa en PlotJuggler. Arriba, la posición de la línea en la imagen completa (azul) y en la franja de anticipación (naranja), con la referencia de 320 px (gris). En medio, los términos de giro: pure pursuit (verde), proporcional (azul), derivativo (morado) y giro total (rojo). Abajo, la velocidad.

![Telemetría de una vuelta completa en PlotJuggler](docs/img/plotjuggler_vuelta_final.png)

Se ve cómo funciona el controlador en todo el circuito: el giro total (rojo) sigue casi exactamente al pure pursuit (verde), mientras que el P y el D se quedan en valores pequeños. La velocidad sube hasta 30–35 en las rectas y baja a 16 cada vez que la franja de anticipación detecta una curva cerrada.

### 3.2 Detalle de la primera curva

Los primeros 4,5 s de la vuelta. El coche sale a 35 y, en cuanto la franja lejana (naranja) detecta la primera curva, frena a 16. A partir de ahí, el pure pursuit (verde) aporta casi todo el giro: unos −3,5 rad/s frente a −0,4 del proporcional (azul).

![Detalle de la primera curva en PlotJuggler](docs/img/plotjuggler_curva.png)

---

## 4. Rendimiento
![Vuelta completa con el controlador final](docs/img/vuelta_final_tiempo.png)

- **Tiempo de vuelta: unos 19 s** (19,00 s en la captura del principio y 19,43 s en la vuelta grabada para la telemetría), sin salirse de la pista.
- **Velocidad media: 22,5; velocidad máxima: 34,8.**

Repartiendo la vuelta según la curvatura de la línea por delante, medida con el valor absoluto del error de anticipación:

| Tramo | Error de anticipación | % del tiempo | Velocidad media |
| :--- | :--- | :--- | :--- |
| Recta | menos de 40 px | 31 % | 27,4 |
| Curva suave | 40–80 px | 23 % | 24,7 |
| Curva media | 80–120 px | 16 % | 21,1 |
| Curva cerrada y chicane | más de 120 px | 30 % | 16,7 |

**Limitaciones:**

- **Zigzag en la curva larga.** Entre los segundos 5 y 13 de la vuelta (gráfica 3.1), el coche oscila con un periodo de unos 0,44 s y un giro de ±3 rad/s, a unos 22–23 de velocidad. No llega a sacarlo de la pista, pero le cuesta tiempo. La causa más probable es que, a esa velocidad, la ganancia efectiva del pure pursuit es demasiado alta para el retardo de la cámara. Se podría corregir bajando `V_PP_MAX` a 22 o `K_PP` a 0.0007.
- **El límite está en las curvas cerradas.** Ocupan el 30 % de la vuelta a unos 16,7. Con `V_MIN` por encima de 16, el coche no siempre completa la primera curva cerrada.
- **La anticipación es corta.** La franja de 240–280 está casi en el horizonte, así que con esta cámara no se puede mirar más lejos. Con más de 35 de velocidad máxima, la curva se detecta demasiado tarde para frenar.
