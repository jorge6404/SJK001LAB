# 🏎️ Autonomous Formula 1 Line Follower — Robotics Academy

Solución avanzada para la práctica de seguimiento de línea (*Follow Line*) de **Robotics Academy** (JdeRobot / Unibotics) utilizando visión por computador con OpenCV, control adaptativo mediante un algoritmo **PID con Anti-Windup**, **Prealimentación de la Entrada (Feedforward)** basada en horizonte de visión (*look-ahead*), y telemetría en tiempo real mediante **ROS 2** integrada con **PlotJuggler**.

---

<!-- ========================================================================= -->
<!-- FOTO RECOMENDADA 1: VISTA GENERAL DEL SIMULADOR                           -->
<!-- ========================================================================= -->
> [!TIP]
> **📸 Foto recomendada aquí (`docs/img/circuito_f1_simulador.png`)**:
> Captura general del coche de Fórmula 1 en el simulador 3D (WebGUI / Gazebo) recorriendo el circuito y siguiendo la línea roja.

![Vista general del F1 en el simulador de Robotics Academy](docs/img/circuito_f1_simulador.png)

---

## 📋 Tabla de Contenidos

- [Visión General del Sistema](#-visión-general-del-sistema)
- [Pipeline de Visión por Computador](#-pipeline-de-visión-por-computador)
- [Fundamentos de Control](#-fundamentos-de-control)
  - [1. Controlador PID](#1-controlador-pid)
  - [2. Saturación Integral y Anti-Windup](#2-saturación-integral-y-anti-windup)
  - [3. Prealimentación de la Entrada (Feedforward / Anticipación)](#3-prealimentación-de-la-entrada-feedforward--anticipación)
  - [4. Velocidad Adaptativa y Escalado de Ganancias](#4-velocidad-adaptativa-y-escalado-de-ganancias)
- [Integración con ROS 2 y Telemetría en PlotJuggler](#-integración-con-ros-2-y-telemetría-en-plotjuggler)
- [Estructura del Código](#-estructura-del-código)
- [Cómo Ejecutar y Depurar](#-cómo-ejecutar-y-depurar)

---

## 🚀 Visión General del Sistema

El objetivo de esta práctica es guiar de forma totalmente autónoma un vehículo de competición monoplaza a lo largo de un circuito trazado en el suelo mediante una línea roja continua. El coche debe circular a la máxima velocidad posible manteniendo la estabilidad tanto en rectas de alta aceleración como en curvas cerradas y enlazadas.

El flujo continuo de ejecución por iteración (`Frequency.tick()`) comprende:
1. **Adquisición sensorial**: Captura de frames de la cámara frontal embarcada a través del `HAL`.
2. **Procesamiento de imagen**: Conversión del espacio de color a HSV, umbralización de la línea roja y extracción de centroides espacialmente diferenciados mediante momentos de imagen.
3. **Estimación del error**: Determinación del error lateral inmediato ($e$) y del error predictivo o a mayor distancia ($e_{sup}$).
4. **Cálculo de control**: Determinación de la velocidad angular ($w$) sumando la acción PID adaptativa y la acción prealimentada (*feedforward*), junto con una modulación suave de la velocidad lineal ($v$).
5. **Actuación**: Envío de comandos de velocidad al vehículo (`HAL.setV`, `HAL.setW`).
6. **Telemetría**: Publicación de variables internas en tópicos de **ROS 2** para análisis y ajuste en **PlotJuggler**.

---

## 👁️ Pipeline de Visión por Computador

Para guiar el monoplaza se extrae la información geométrica de la línea roja a partir de la imagen provista por la cámara frontal:

1. **Transformación a HSV**: Se convierte la imagen BGR a HSV para robustecer la detección frente a variaciones de iluminación:
   $$\text{HSV} = \text{cvtColor}(\text{BGR}, \text{COLOR\_BGR2HSV})$$
2. **Segmentación por color (Mask)**: Se aísla el canal rojo de la pista mediante un rango umbral:
   $$M_{\text{red}}(x, y) = \begin{cases} 255 & \text{si } H \in [0, 30] \land S \in [125, 255] \land V \in [125, 255] \\ 0 & \text{en otro caso} \end{cases}$$
3. **Cálculo de Centroides mediante Momentos**:
   Se calculan los momentos espaciales $M_{ij} = \sum_x \sum_y x^i y^j I(x, y)$:
   $$cX = \frac{M_{10}}{M_{00}}, \quad cY = \frac{M_{01}}{M_{00}}$$
   - **Centroide Inmediato ($cX$)**: Calculado sobre la máscara completa, representa la posición de la línea justo delante del frontal del monoplaza.
   - **Centroide Superior / Horizonte Lejano ($cX_{sup}$)**: Calculado limitando la región de interés (ROI) a las filas superiores ($y \in [240, 280]$), lo que permite "anticipar" la curvatura de la pista antes de que llegue al vehículo.

---

<!-- ========================================================================= -->
<!-- FOTO RECOMENDADA 2: PROCESAMIENTO DE IMAGEN Y DETECCIÓN DE LÍNEA          -->
<!-- ========================================================================= -->
> [!TIP]
> **📸 Foto recomendada aquí (`docs/img/deteccion_linea_hsv.png`)**:
> Comparativa lado a lado entre la imagen original de la cámara y la máscara binaria resultante, con una cruz o círculo dibujado en el centroide inmediato ($cX$) y en la franja superior ($cX_{sup}$).

![Detección de la línea roja y centroides en OpenCV](docs/img/deteccion_linea_hsv.png)

---

## 📐 Fundamentos de Control

### 1. Controlador PID

El error de posición horizontal respecto al centro de la imagen (resolución de 640 px de ancho, con referencia en el píxel $REF = 320$) se define como:

$$e(t) = REF - cX(t)$$

El controlador PID continuo clásico se expresa como:

$$u(t) = K_p \, e(t) + K_i \int_0^t e(\tau) \, d\tau + K_d \, \frac{de(t)}{dt}$$

En nuestra implementación, el sistema opera en tiempo discreto en cada ciclo de muestreo ($k$), con la siguiente formulación:

$$\begin{aligned}
P_k &= K_p \cdot e_k \\
I_k &= I_{k-1} + e_k \\
D_k &= K_d \cdot (e_k - e_{k-1}) \\
w_{\text{PID}} &= P_k + K_i \cdot I_k + D_k
\end{aligned}$$

Donde:
- **Término Proporcional ($P_k$)**: Aporta una respuesta correctora instantánea y proporcional a la desviación actual.
- **Término Integral ($I_k$)**: Acumula el error histórico para eliminar el error en régimen permanente (por ejemplo, derivas por inercias en curvas prolongadas).
- **Término Derivativo ($D_k$)**: Reacciona a la velocidad con la que cambia el error ($e_k - e_{k-1}$), ejerciendo un efecto amortiguador que frena las oscilaciones y sobrepasos (*overshoot*).

---

### 2. Saturación Integral y Anti-Windup

#### ¿Qué es el fenómeno de *Integrator Windup*?
Cuando el vehículo experimenta un error sostenido (por ejemplo, al negociar una curva muy larga o cuando los límites físicos del ángulo de giro saturan la capacidad de viraje), el término acumulador $\sum e_k$ sigue creciendo de forma descontrolada. 

Cuando el monoplaza por fin entra de nuevo en una recta y el error cambia de signo, el acumulador almacena un valor tan desorbitado que tarda muchos ciclos en descargarse, provocando que el coche siga girando violentamente hacia el lado contrario, oscile de manera inestable o directamente se salga de la pista.

#### Solución: Clamping / Saturación de Estado Integral
Para prevenir este problema, se implementa una técnica de **Anti-Windup por limitación de límites duros (*clamping*)** sobre la variable acumuladora $I$:

$$I_k = \text{clip}\left(I_{k-1} + e_k, -I_{\max}, I_{\max}\right)$$

En el código:
```python
I += err
I = max(-20000, min(20000, I))
```
Esto acota el impacto del término integral $I_t = K_i \cdot I$, garantizando que nunca exceda un umbral que desestabilice la dirección en las transiciones de curva a recta.

---

### 3. Prealimentación de la Entrada (Feedforward / Anticipación)

#### ¿Por qué el control por retroalimentación (PID) no es suficiente a alta velocidad?
El control puramente reactivo (feedback / PID) tiene una limitación fundamental de causa-efecto: **solo puede actuar cuando el error ya ha ocurrido**. Si el bólido circula a $30\text{ km/h}$ y se topa con una curva pronunciada, para cuando el centroide inmediato $cX$ se desvía del centro, la inercia del vehículo ya hace casi imposible evitar salirse de la trazada.

#### Concepto y Formulación del *Feedforward*
La **prealimentación (*feedforward*)** calcula una acción de control anticipatoria basándose en el conocimiento previo de la trayectoria o perturbación futura, antes de que afecte a la posición inmediata del vehículo.

Aprovechando la perspectiva de la cámara, analizamos una franja de píxeles superior en la imagen ($y \in [240, 280]$), correspondiente a la pista situada varios metros por delante del morro:

$$e_{sup} = REF - cX_{sup}$$

El término de prealimentación se formula proporcional a este error lejano y a la velocidad lineal actual del monoplaza:

$$FF_t = K_{FF} \cdot v \cdot e_{sup}$$

La velocidad angular final comandada al actuador de dirección resulta de la suma coordinada de la acción reactiva y la acción predictiva:

$$w = w_{\text{PID}} + FF_t$$

> [!NOTE]
> Gracias a este término, si a lo lejos se aproxima una curva cerrada a la izquierda ($e_{sup} > 0$), el coche empieza a inducir un giro angular preventivo ($FF_t > 0$) antes de que la línea bajo sus ruedas empiece a desplazarse, emulando la mirada de un piloto de carreras humano.

---

### 4. Velocidad Adaptativa y Escalado de Ganancias

Para maximizar el tiempo de vuelta sin comprometer la estabilidad, la velocidad lineal $v$ y las ganancias del PID no son estáticas, sino adaptativas:

1. **Modulación de Velocidad según Curvatura**:
   $$v_{\text{objetivo}} = \max\left(V_{\min}, \; V_{\max} - K_v |e| - K_{v,sup} |e_{sup}|\right)$$
   - En rectas ($e \approx 0, e_{sup} \approx 0$), la velocidad sube hacia $V_{\max} = 30$.
   - Al detectar una curva próxima ($e_{sup}$ grande) o inmediata ($e$ grande), reduce drásticamente hacia $V_{\min} = 10$.

2. **Frenada Asimétrica vs. Aceleración Suave**:
   - **Frenada inmediata**: Si $v_{\text{objetivo}} < v$, se asigna inmediatamente $v = v_{\text{objetivo}}$ para asegurar la entrada en curva.
   - **Aceleración con filtro paso bajo**: Si $v_{\text{objetivo}} \ge v$, se incrementa suavemente ($v = 0.9 v + 0.1 v_{\text{objetivo}}$) para evitar pérdidas de tracción o movimientos bruscos.

3. **Escalado Dinámico de Ganancias ($K_p, K_i, K_d$)**:
   A alta velocidad, una misma corrección de dirección produce un desplazamiento lateral mucho más violento que a baja velocidad. Por ello, las ganancias se reescalan inversamente con la velocidad:
   $$\text{escala} = \frac{V_{\text{ref}}}{v}, \quad K_p = KP_{\text{ref}} \cdot \text{escala}, \quad K_i = KI_{\text{ref}} \cdot \text{escala}, \quad K_d = KD_{\text{ref}} \cdot \text{escala}$$

---

## 📡 Integración con ROS 2 y Telemetría en PlotJuggler

La plataforma Robotics Academy corre sobre un backend nativo en **ROS 2**. Sabiendo esto, el script no se limita a ser un bucle aislado, sino que inicializa un nodo de ROS 2 (`rclpy`) denominado `pid_debug` para publicar en tiempo real todas las señales internas del sistema de control.

### Tópicos Publicados (`std_msgs/msg/Float64`)

| Tópico | Descripción | Tipo |
| :--- | :--- | :--- |
| `/pid/ref` | Consigna de posición deseada (píxel central: 320) | `Float64` |
| `/pid/pos` | Posición detectada del centroide inmediato ($cX$) | `Float64` |
| `/pid/err` | Error lateral inmediato ($e = \text{ref} - cX$) | `Float64` |
| `/pid/pos_sup` | Posición del centroide adelantado (*look-ahead* $cX_{sup}$) | `Float64` |
| `/pid/termino_p` | Contribución del término Proporcional ($P_t$) | `Float64` |
| `/pid/termino_i` | Contribución del término Integral ($I_t$) con Anti-Windup | `Float64` |
| `/pid/termino_d` | Contribución del término Derivativo ($D_t$) | `Float64` |
| `/pid/termino_ff`| Contribución del término Feedforward ($FF_t$) | `Float64` |
| `/pid/w` | Salida total de velocidad angular comandada al robot ($w$) | `Float64` |
| `/pid/v` | Velocidad lineal actual comandada ($v$) | `Float64` |

### Visualización con PlotJuggler

Esta instrumentación permite utilizar **PlotJuggler**, una de las herramientas de telemetría y diagnóstico más potentes del ecosistema ROS 2:

1. Permite observar el comportamiento transitorio y estacionario del error en diferentes sectores del circuito.
2. Facilita la comprobación gráfica del efecto del **Anti-Windup**, verificando que el término integral se satura en meseta plana y se recupera instantáneamente al salir de la curva.
3. Permite contrastar cómo el término **Feedforward** ($FF_t$) reacciona fracciones de segundo antes que el término proporcional ($P_t$).

---

<!-- ========================================================================= -->
<!-- FOTO RECOMENDADA 3: TELEMETRÍA EN PLOTJUGGLER                             -->
<!-- ========================================================================= -->
> [!TIP]
> **📸 Foto recomendada aquí (`docs/img/plotjuggler_telemetria.png`)**:
> Captura de pantalla de la interfaz de **PlotJuggler** con varias curvas superpuestas: el error `/pid/err`, los términos `/pid/termino_p`, `/pid/termino_i`, `/pid/termino_d`, el término prealimentado `/pid/termino_ff` y la velocidad `/pid/v`.

![Telemetría de señales PID y Feedforward en PlotJuggler](docs/img/plotjuggler_telemetria.png)

---

## 📁 Estructura del Código

```text
.
├── code.py              # Script principal con visión OpenCV, PID adaptativo, Anti-Windup, FF y nodo ROS 2
├── docs/
│   └── img/             # Directorio para capturas y diagramas recomendados
│       ├── circuito_f1_simulador.png
│       ├── deteccion_linea_hsv.png
│       └── plotjuggler_telemetria.png
└── README.md            # Documentación técnica completa
```

---

## 🛠️ Cómo Ejecutar y Depurar

### 1. Ejecución del Controlador en Robotics Academy
Pega o carga el contenido de [code.py](code.py) en el editor del ejercicio de seguimiento de línea de Robotics Academy y pulsa en **Play**.

### 2. Monitorización con PlotJuggler
Desde una terminal con el entorno de ROS 2 configurado en la misma máquina o contenedor:

```bash
# Lanzar PlotJuggler con el plugin de ROS 2
ros2 run plotjuggler plotjuggler
```

1. En la barra superior de PlotJuggler, selecciona **Streaming** -> **ROS2 Topic Re-Publisher** (o selecciona el plugin de ROS 2).
2. Haz clic en **Start**.
3. Selecciona los tópicos con prefijo `/pid/*` que desees inspeccionar.
4. Arrastra las variables deseadas (como `/pid/err`, `/pid/w`, `/pid/termino_ff`) al panel central para observar la evolución temporal en directo.
