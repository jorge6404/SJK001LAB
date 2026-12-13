import WebGUI
import HAL
import Frequency
import math
import cv2

# establecemos el x e y inicial
x_home, y_home, z_home = HAL.get_position()
_, _, yaw = HAL.get_orientation()

# establecemos x e y del sitio al que queremos empezar a buscar.
x_obj = 33.0
y_obj = -35.0

# Definimos un radio máximo al que hay que llegar
r = 0
r_max = 12.0

# Largo del cuadrado que quiero ver con pitagoras
L = 4 # metros
# Angulo de apertura camara
alpha = math.radians(60)
# Altura a la que despegamos
h = (L/2) / math.tan(alpha/2)

# Parametros de circulo de pitagoras
b_prima = 1.5      # separacion entre vueltas
theta = 0.0
paso = 1.0         # metros que avanzamos sobre la espiral en cada punto

# Detector de caras (Haar cascade del enunciado)
cascade = cv2.CascadeClassifier('/resources/exercises/rescue_people/haarcascade_frontalface_default.xml')

# cada superviviente es [x, y, veces_visto]
supervivientes = []
# solo aceptamos caras a menos de r_centro metros del centro de la imagen,
# asi la posicion del dron es casi la de la persona
r_centro = 1.0
# por eso dos detecciones de la misma persona estan como mucho a 2 * r_centro
d_min_entre = 2 * r_centro


def dist(x, y):
    x_ini, y_ini, _ = HAL.get_position()
    return math.sqrt((x - x_ini)**2 + (y - y_ini)**2)


def guardar_cara(x, y):
    # miramos si ya tenemos a alguien cerca
    for s in supervivientes:
        if math.sqrt((x - s[0])**2 + (y - s[1])**2) < d_min_entre:
            # es la misma persona: actualizamos su posicion con la media
            n = s[2]
            s[0] = (s[0] * n + x) / (n + 1)
            s[1] = (s[1] * n + y) / (n + 1)
            s[2] = n + 1
            return
    # nadie cerca: superviviente nuevo
    supervivientes.append([x, y, 1])
    print("Superviviente nuevo en:", x, y)


def buscar_caras():
    img = HAL.get_ventral_image()
    WebGUI.showImage(img)
    gris = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    alto, ancho = gris.shape
    centro = (ancho / 2, alto / 2)
    # metros que mide un pixel en el suelo (la imagen cubre L metros de ancho)
    m_por_pixel = L / ancho

    # las caras desde arriba pueden estar giradas, probamos varios angulos
    cara = False
    for angulo in range(0, 360, 30):
        M = cv2.getRotationMatrix2D(centro, angulo, 1.0)
        rotada = cv2.warpAffine(gris, M, (ancho, alto))
        caras = cascade.detectMultiScale(rotada, 1.1, 5)
        for (cx, cy, w, hh) in caras:
            cv2.rectangle(rotada, (cx, cy), (cx + w, cy + hh), 255, 2)
            # distancia del centro de la cara al centro de la imagen
            # (no cambia al rotar porque rotamos respecto al centro)
            px = cx + w / 2 - centro[0]
            py = cy + hh / 2 - centro[1]
            if math.sqrt(px**2 + py**2) * m_por_pixel < r_centro:
                cara = True
        if len(caras) > 0:
            WebGUI.showLeftImage(rotada)
        if cara:
            break

    if cara:
        x, y, _ = HAL.get_position()
        guardar_cara(x, y)


# depegamos
HAL.takeoff(h)
HAL.set_cmd_pos(x_obj, y_obj, h, yaw)

d = dist(x_obj, y_obj)
while d > 0.3:
    Frequency.tick()
    d = dist(x_obj, y_obj)


while r < r_max:
    Frequency.tick()

    # avanzamos theta de forma que el paso sobre la espiral sea mas o menos constante
    theta += paso / max(r, paso)
    r = (b_prima / (math.pi * 2)) * theta

    # calculamos pos x e y a las que ir para hacer espiral (respecto al centro de busqueda)
    x = x_obj + r * math.cos(theta)
    y = y_obj + r * math.sin(theta)

    # vamos a la coordenada calculada
    HAL.set_cmd_pos(x, y, h, yaw)
    d = dist(x, y)
    while d > 0.2:
        Frequency.tick()
        buscar_caras()
        d = dist(x, y)


# hemos terminado la busqueda
print("Supervivientes encontrados:", len(supervivientes))
for s in supervivientes:
    print("  ", s[0], s[1], "(visto", s[2], "veces)")

# volvemos al barco y aterrizamos
HAL.set_cmd_pos(x_home, y_home, h, yaw)
d = dist(x_home, y_home)
while d > 0.3:
    Frequency.tick()
    d = dist(x_home, y_home)

HAL.land()