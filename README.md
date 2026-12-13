# SJK001 Lab

Soluciones a las prácticas de Robotics Academy (JdeRobot / Unibotics). Cada práctica está en su propia carpeta, con su código y su README.

| Práctica | Robot | Descripción |
| :--- | :--- | :--- |
| [Follow Line](follow_line/) | Fórmula 1 | Sigue una línea roja con la cámara frontal: pure pursuit, PD y velocidad adaptativa, con telemetría en ROS 2. |
| [Rescue People](rescue_people/) | Dron | Barre la zona de un naufragio en espiral, detecta las caras con un clasificador de Haar y guarda la posición de cada superviviente. |

Para ejecutar cualquiera de ellas, arrancar el contenedor de Robotics Academy (RADI) en local:

```bash
docker run --rm -it -p 7163:7163 -p 6080-6090:6080-6090 jderobot/robotics-backend:latest
```

Después, abrir el ejercicio en [Unibotics](https://unibotics.org), pegar el `code.py` de la carpeta correspondiente y pulsar **Play**.
