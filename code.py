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
