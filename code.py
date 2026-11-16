import WebGUI
import HAL
import Frequency

import cv2
import time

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

# initial velocities
V_MAX = 30
V_MIN = 10
K_V = 0.06
K_V_SUP = 0.06
V_REF = 10
v = V_MIN
w = 0

CONTROLADOR = "PID"
REF = 320

KP_REF = 0.011
KI_REF = 0.0001
KD_REF = 0.008

K_FF = 0.0003
FILA_SUP_INI = 240
FILA_SUP_FIN = 280

I = 0
err_anterior = 0
cX_anterior = None

while True:
    Frequency.tick()

    imagen = HAL.getImage()
    hsv = cv2.cvtColor(imagen, cv2.COLOR_BGR2HSV)
    red_mask = cv2.inRange(hsv, (0, 125, 125), (30, 255, 255))

    M = cv2.moments(red_mask)
    if M["m00"] != 0:
        cX = M["m10"] / M["m00"]
        cY = M["m01"] / M["m00"]
    else:
        cX, cY = 0, 0

    M_sup = cv2.moments(red_mask[FILA_SUP_INI:FILA_SUP_FIN, :])
    if M_sup["m00"] != 0:
        cX_sup = M_sup["m10"] / M_sup["m00"]
    else:
        cX_sup = None

    if cX > 0 and cX != cX_anterior:
        cX_anterior = cX
        err = REF - cX

        if cX_sup is not None:
            err_sup = REF - cX_sup
        else:
            err_sup = 0

        v_obj = max(V_MIN, V_MAX - K_V * abs(err) - K_V_SUP * abs(err_sup))
        if v_obj < v:
            v = v_obj
        else:
            v = 0.9 * v + 0.1 * v_obj
        escala = V_REF / v
        kp = KP_REF * escala
        ki = KI_REF * escala
        kd = KD_REF * escala
        HAL.setV(v)

        I += err
        I = max(-20000, min(20000, I))
    I += err
    I = max(-20000, min(20000, I))
    D = err - err_anterior
    err_anterior = err

    P_t, I_t, D_t = kp * err, ki * I, kd * D

    FF_t = K_FF * v * err_sup

    match CONTROLADOR:
        case "P":   w = P_t
        case "PD":  w = P_t + D_t
        case "PI":  w = P_t + I_t
        case "PID": w = P_t + I_t + D_t

    w = w + FF_t

    HAL.setW(w)

    # --- publicar para PlotJuggler ---
    publicar(pub_ref, REF)
    publicar(pub_pos, cX)
    publicar(pub_err, err)
    publicar(pub_w, w)
    publicar(pub_p, P_t)
    publicar(pub_i, I_t)
    publicar(pub_d, D_t)
    publicar(pub_v, v)
    publicar(pub_sup, cX_sup if cX_sup is not None else 0)
    publicar(pub_ff, FF_t)

    WebGUI.showImage(imagen)
