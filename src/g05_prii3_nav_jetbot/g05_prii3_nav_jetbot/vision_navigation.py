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

# FRENTE (angulo entre el ArUco y el frente del robot) y FACTOR_GIRO (sentido del giro) se
# calculan solos al empezar (calibrar), asi da igual como este pegado el ArUco en el robot
frente = 0.0
factor_giro = 1
K_W = 1.5           # giro proporcional al error de rumbo
K_V = 0.0005        # avance proporcional al error en pixeles
MAX_W = 1.0         # rad/s
MAX_V = 0.15        # m/s
UMBRAL = 100        # pixeles: a esta distancia se da el objetivo por alcanzado
CERCA = 250         # pixeles: si esta asi de cerca y el objetivo queda detras, ya lo ha pasado
MIN_V = 0.08        # m/s: mas despacio los motores del Jetbot no se mueven
MIN_W = 0.5         # rad/s: igual para el giro
SIN_DATOS = 0.5     # s: si en este tiempo no llega un ArUco es que no se ve

arucos = {}         # id -> ultimo mensaje de la camara (diccionario) y cuando llego


def guardar(msg):
    datos = json.loads(msg.data)
    datos['hora'] = time.time()
    arucos[int(datos['id'])] = datos


def se_ve(marker_id):
    return marker_id in arucos and time.time() - arucos[marker_id]['hora'] < SIN_DATOS


def esperar(nodo, segundos):
    fin = time.time() + segundos
    while time.time() < fin:
        rclpy.spin_once(nodo, timeout_sec=0.05)


def mover(nodo, pub, v, w, segundos):
    vel = Twist()
    vel.linear.x = v
    vel.angular.z = w
    fin = time.time() + segundos
    while time.time() < fin:
        pub.publish(vel)
        rclpy.spin_once(nodo, timeout_sec=0.05)
    pub.publish(Twist())
    esperar(nodo, 0.5)       # que el robot se pare y la camara lo vea quieto


def calibrar(nodo, pub):
    # Si la calibracion no sale clara se quedan estos valores, que ya funcionaron en clase
    # (el yaw de la camara es hacia donde mira el robot y con angular.z positivo sube)
    global frente, factor_giro
    frente = 0.0
    factor_giro = 1
    esperar(nodo, 3.0)       # el driver tarda un poco en aceptar ordenes al arrancar

    # Fase 1: avanzar recto. La direccion en la que se mueve el ArUco es el frente del robot
    antes = dict(arucos[ARUCO_ROBOT])
    mover(nodo, pub, 0.12, 0.0, 2.0)
    despues = dict(arucos[ARUCO_ROBOT])
    avance = math.hypot(despues['x'] - antes['x'], despues['y'] - antes['y'])
    if avance > 0.08:
        direccion = math.atan2(despues['y'] - antes['y'], despues['x'] - antes['x'])
        frente = direccion - despues['yaw']
        frente = math.atan2(math.sin(frente), math.cos(frente))
    else:
        nodo.get_logger().warn(f'Solo ha avanzado {avance * 100:.0f} cm: uso frente 0')

    # Fase 2: girar con angular.z positivo. Si el yaw sube, factor_giro = 1; si baja, -1
    mover(nodo, pub, 0.0, 0.8, 1.0)
    giro = arucos[ARUCO_ROBOT]['yaw'] - despues['yaw']
    giro = math.atan2(math.sin(giro), math.cos(giro))
    if abs(giro) > 0.3:
        factor_giro = 1 if giro > 0 else -1
    else:
        nodo.get_logger().warn(f'Solo ha girado {math.degrees(giro):.0f} grados: uso factor_giro 1')

    nodo.get_logger().info(f'Calibrado: avance {avance * 100:.0f} cm, giro '
                           f'{math.degrees(giro):.0f} grados -> frente '
                           f'{math.degrees(frente):.0f} grados, factor_giro {factor_giro}')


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

        # 2. Calibrar: el robot avanza un poco y gira un poco
        calibrar(nodo, pub)

        # 3. Ir a cada ArUco y al final al centro (None)
        for objetivo in RUTA + [None]:
            nombre = 'centro' if objetivo is None else f'ArUco {objetivo}'
            nodo.get_logger().info(f'Yendo a {nombre}...')
            while True:
                rclpy.spin_once(nodo, timeout_sec=0.05)
                if not se_ve(ARUCO_ROBOT):           # no se ve el robot: parar
                    pub.publish(Twist())
                    continue

                # Posicion del objetivo en este momento (si mueven el ArUco, el robot lo sigue)
                if objetivo is None:
                    # el centro del tablero es el punto medio de los 4 ArUcos
                    o = {k: sum(arucos[i][k] for i in RUTA) / 4 for k in ('x', 'y', 'u', 'v')}
                elif not se_ve(objetivo):
                    break                            # el robot lo tapa: ha llegado
                else:
                    o = arucos[objetivo]
                r = arucos[ARUCO_ROBOT]

                # Error visual en pixeles: del centro del robot al centro del objetivo
                distancia = math.hypot(o['u'] - r['u'], o['v'] - r['v'])
                # Rumbo: direccion hacia el objetivo menos hacia donde mira el robot. Se calcula
                # con x, y, yaw de la camara porque el yaw esta en los ejes del tablero
                rumbo = math.atan2(o['y'] - r['y'], o['x'] - r['x']) - (r['yaw'] + frente)
                rumbo = math.atan2(math.sin(rumbo), math.cos(rumbo))   # entre -pi y pi
                nodo.get_logger().info(f'error {distancia:.0f} px, rumbo '
                                       f'{math.degrees(rumbo):.0f} grados',
                                       throttle_duration_sec=0.5)

                if distancia < UMBRAL:
                    break
                # Por el paralaje (el ArUco del robot esta en lo alto) el error en pixeles no
                # llega a bajar del umbral: si esta cerca y el objetivo queda detras, ha llegado
                if distancia < CERCA and abs(rumbo) > math.pi / 2:
                    break

                # Ley de control: girar hacia el objetivo y, si ya lo encara, avanzar
                vel = Twist()
                vel.angular.z = max(-MAX_W, min(MAX_W, factor_giro * K_W * rumbo))
                if abs(rumbo) < 0.4:
                    vel.linear.x = max(MIN_V, min(MAX_V, K_V * distancia))
                elif abs(vel.angular.z) < MIN_W:       # girando en el sitio
                    vel.angular.z = math.copysign(MIN_W, vel.angular.z)
                pub.publish(vel)

            pub.publish(Twist())
            nodo.get_logger().info(f'He llegado a {nombre}')

        nodo.get_logger().info('Recorrido terminado')
    except KeyboardInterrupt:
        pass
    finally:
        pub.publish(Twist())     # parar el robot
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
