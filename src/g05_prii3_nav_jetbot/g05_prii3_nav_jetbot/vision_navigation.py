#!/usr/bin/env python3
# PBI 4.3: navegacion guiada por vision (Jetbot real, laboratorio I3L7).
# Lleva el robot a los 4 ArUcos del tablero y lo devuelve al centro usando solo la camara
# cenital: el error se mide en pixeles entre el ArUco del robot y el ArUco de destino.
#
# Se lanza en el Jetbot con vision_jetbot.launch.py (ROS_DOMAIN_ID 28, el de la camara).
# Nuestro robot va en el espacio de nombres robot5: escucha /robot5/cmd_vel.
#
# La camara de clase publica /overhead_camera/aruco_<ID> como texto (std_msgs/String) en JSON:
#   {"id": 52, "x": 0.589, "y": 1.237, "yaw": -3.123, "u": 1727.8, "v": 436.6}
#   x, y, yaw = posicion (m) y orientacion (rad) en el tablero;  u, v = centro en la imagen (px)
# Si un ArUco deja de verse (por ejemplo porque el robot lo tapa) deja de llegar su mensaje.
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

ARUCO_ROBOT = 52             # ArUco que lleva nuestro robot (grupo G05)
ROBOT = 'robot5'             # espacio de nombres de nuestro robot
RUTA = [22, 20, 21, 23]      # sentido horario visto desde arriba; al final, el centro

K_W = 1.5           # giro proporcional al error de rumbo
K_V = 0.0005        # avance proporcional al error en pixeles
MAX_W = 1.0         # rad/s
MAX_V = 0.15        # m/s
MIN_V = 0.08        # m/s: mas despacio los motores del Jetbot no se mueven
MIN_W = 0.5         # rad/s: igual para el giro
UMBRAL = 100        # px: a esta distancia el objetivo esta alcanzado
CERCA = 250         # px: a esta distancia, si el objetivo se tapa o queda detras, ha llegado
SIN_DATOS = 0.5     # s: si en este tiempo no llega un ArUco es que no se ve

# Paralaje: el ArUco del robot esta mas alto que los del suelo, asi que la camara lo ve
# desplazado hacia fuera (lejos del punto que tiene justo debajo). MEDIR CON UNA REGLA:
ALTURA_ARUCO = 0.15     # m: altura del ArUco del robot sobre el suelo
ALTURA_CAMARA = 2.0     # m: altura de la camara sobre el suelo

# Se calculan al empezar (calibrar), asi da igual como este pegado el ArUco en el robot.
# Si la calibracion no sale clara se quedan estos valores, que funcionan con nuestro ArUco
frente = 0.0        # angulo entre el yaw del ArUco y el frente del robot
factor_giro = 1     # 1 si con angular.z positivo el yaw sube, -1 si baja

arucos = {}         # id -> ultimo mensaje de la camara (x, y, yaw, u, v) y cuando llego


def centro_tablero():
    # punto medio de los 4 ArUcos del suelo (la camara esta encima del centro del tablero)
    return {k: sum(arucos[i][k] for i in RUTA) / 4 for k in ('x', 'y', 'u', 'v')}


def robot_corregido():
    # Posicion real del robot: se acerca la que ve la camara hacia el punto de debajo de la
    # camara, en proporcion a la altura (regla de tres de los triangulos semejantes)
    r = dict(arucos[ARUCO_ROBOT])
    c = centro_tablero()
    k = 1 - ALTURA_ARUCO / ALTURA_CAMARA
    for eje in ('x', 'y', 'u', 'v'):
        r[eje] = c[eje] + (r[eje] - c[eje]) * k
    return r


def guardar(msg):
    datos = json.loads(msg.data)
    datos['hora'] = time.time()
    arucos[datos['id']] = datos


def se_ve(marker_id):
    return marker_id in arucos and time.time() - arucos[marker_id]['hora'] < SIN_DATOS


def normalizar(angulo):
    # deja el angulo entre -pi y pi
    return math.atan2(math.sin(angulo), math.cos(angulo))


def mover(nodo, pub, v, w, segundos):
    # manda la velocidad durante unos segundos y luego para
    vel = Twist()
    vel.linear.x = v
    vel.angular.z = w
    fin = time.time() + segundos
    while time.time() < fin:
        pub.publish(vel)
        rclpy.spin_once(nodo, timeout_sec=0.05)
    pub.publish(Twist())


def posicion_media(nodo):
    # media de la posicion del robot durante 1 s: una sola lectura de la camara tiene ruido
    xs, ys = [], []
    fin = time.time() + 1.0
    while time.time() < fin:
        rclpy.spin_once(nodo, timeout_sec=0.05)
        xs.append(arucos[ARUCO_ROBOT]['x'])
        ys.append(arucos[ARUCO_ROBOT]['y'])
    return sum(xs) / len(xs), sum(ys) / len(ys), arucos[ARUCO_ROBOT]['yaw']


def calibrar(nodo, pub):
    global frente, factor_giro
    mover(nodo, pub, 0.0, 0.0, 3.0)      # el driver tarda un poco en aceptar ordenes

    # Fase 1: una vuelta entera sobre si mismo con angular.z positivo, hasta quedar mirando
    # como al empezar. Si el yaw de la camara sube al girar, factor_giro = 1; si baja, -1
    vel = Twist()
    anterior = arucos[ARUCO_ROBOT]['yaw']
    girado = 0.0                         # lo que lleva girado, sumando cada pasito
    inicio = time.time()
    while abs(girado) < 2 * math.pi and time.time() - inicio < 20:
        rclpy.spin_once(nodo, timeout_sec=0.05)
        if not se_ve(ARUCO_ROBOT):       # no se ve el robot: parar
            pub.publish(Twist())
            continue
        yaw = arucos[ARUCO_ROBOT]['yaw']
        girado += normalizar(yaw - anterior)
        anterior = yaw
        # al final de la vuelta mas despacio, para pararse cerca de la posicion inicial
        vel.angular.z = 0.8 if abs(girado) < 2 * math.pi - 0.5 else MIN_W
        pub.publish(vel)
    pub.publish(Twist())
    if abs(girado) > 0.3:
        factor_giro = 1 if girado > 0 else -1

    # Fase 2: avanzar un poco y volver atras lo mismo. La direccion en la que se ha movido
    # es el frente del robot; al volver atras se queda donde estaba
    x0, y0, _ = posicion_media(nodo)
    mover(nodo, pub, 0.12, 0.0, 2.0)
    x1, y1, yaw1 = posicion_media(nodo)
    mover(nodo, pub, -0.12, 0.0, 2.0)
    avance = math.hypot(x1 - x0, y1 - y0)
    if avance > 0.05:
        frente = normalizar(math.atan2(y1 - y0, x1 - x0) - yaw1)

    nodo.get_logger().info(f'Calibrado: ha girado {math.degrees(girado):.0f} grados y avanzado '
                           f'{avance * 100:.0f} cm -> factor_giro {factor_giro}, frente '
                           f'{math.degrees(frente):.0f} grados')


def ir_a(nodo, pub, objetivo):
    # Lleva el robot al ArUco "objetivo" (o al centro del tablero si objetivo es None)
    while True:
        rclpy.spin_once(nodo, timeout_sec=0.05)
        if not se_ve(ARUCO_ROBOT):           # no se ve el robot: parar y esperar
            pub.publish(Twist())
            continue

        # Posicion del objetivo: la ultima que ha dado la camara (si lo mueven, lo sigue)
        if objetivo is None:
            o = centro_tablero()
        else:
            o = arucos[objetivo]
        r = robot_corregido()                # robot sin el error de paralaje

        # Error visual en pixeles: del centro del robot al centro del objetivo
        distancia = math.hypot(o['u'] - r['u'], o['v'] - r['v'])
        # Rumbo: direccion hacia el objetivo menos hacia donde mira el robot (en el tablero)
        rumbo = normalizar(math.atan2(o['y'] - r['y'], o['x'] - r['x']) - (r['yaw'] + frente))
        nodo.get_logger().info(f'error {distancia:.0f} px, rumbo {math.degrees(rumbo):.0f} grados',
                               throttle_duration_sec=0.5)

        # Llegada: error menor que el umbral. Por si las alturas no estan bien medidas,
        # tambien cuenta si, estando cerca, el objetivo le queda detras o el robot lo tapa
        if distancia < UMBRAL:
            return
        if distancia < CERCA and abs(rumbo) > math.pi / 2:
            return
        if objetivo is not None and not se_ve(objetivo):
            if distancia < CERCA:
                return                       # lo tapa el robot: ha llegado
            pub.publish(Twist())             # lejos y no se ve: parar hasta que se vea
            continue

        # Ley de control: girar hacia el objetivo y, si ya lo encara, avanzar
        vel = Twist()
        vel.angular.z = max(-MAX_W, min(MAX_W, factor_giro * K_W * rumbo))
        if abs(rumbo) < 0.4:
            vel.linear.x = max(MIN_V, min(MAX_V, K_V * distancia))
        elif abs(vel.angular.z) < MIN_W:       # girando en el sitio
            vel.angular.z = math.copysign(MIN_W, vel.angular.z)
        pub.publish(vel)


def main():
    # Sin los manejadores de senales de ROS, al pulsar Ctrl+C se puede mandar la orden de parar
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = rclpy.create_node('vision_navigation')
    pub = nodo.create_publisher(Twist, f'/{ROBOT}/cmd_vel', 10)
    for marker_id in RUTA + [ARUCO_ROBOT]:
        nodo.create_subscription(String, f'/overhead_camera/aruco_{marker_id}', guardar, 10)

    try:
        # 1. Esperar a ver los 4 ArUcos del tablero y el robot
        nodo.get_logger().info('Esperando a ver los ArUcos...')
        while not all(se_ve(i) for i in RUTA + [ARUCO_ROBOT]):
            rclpy.spin_once(nodo, timeout_sec=0.1)

        # 2. Calibrar: una vuelta sobre si mismo y avanzar y volver atras
        calibrar(nodo, pub)

        # 3. Ir a cada ArUco y al final al centro (None)
        for objetivo in RUTA + [None]:
            nombre = 'centro' if objetivo is None else f'ArUco = {objetivo}'
            nodo.get_logger().info(f'Yendo a {nombre}...')
            ir_a(nodo, pub, objetivo)
            pub.publish(Twist())
            nodo.get_logger().info(f'{nombre} alcanzado')

        nodo.get_logger().info('Recorrido completado')
    except KeyboardInterrupt:
        pass
    finally:
        pub.publish(Twist())     # parar el robot
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
