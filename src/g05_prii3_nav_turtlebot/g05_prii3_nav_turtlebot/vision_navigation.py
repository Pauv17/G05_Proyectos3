#!/usr/bin/env python3
# PBI 4.3: navegacion guiada por vision (simulacion).
# Lleva el robot a los 4 ArUcos del tablero y lo devuelve al centro usando solo la camara
# cenital: el error se mide en pixeles entre el ArUco del robot y el ArUco de destino.
#
#   ros2 launch eurobot_gazebo eurobot_world.launch.py aruco:=55
#   ros2 run g05_prii3_aruco aruco_coordenadas_sim
#   ros2 run g05_prii3_nav_turtlebot vision_navigation
#
# La camara publica /overhead_camera/aruco_<ID> = [id, x, y, angulo del eje x del ArUco]
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32MultiArray

ARUCO_ROBOT = 55             # nuestro robot (grupo G05)
RUTA = [22, 20, 21, 23]      # sentido horario visto desde arriba; al final, el centro

FRENTE = math.pi    # el frente del robot es contrario al eje x de su ArUco
FACTOR_GIRO = -1    # en la imagen el eje y va hacia abajo: el giro sale al reves
K_W = 1.5           # giro proporcional al error de rumbo
K_V = 0.002         # avance proporcional al error en pixeles
MAX_W = 1.0         # rad/s
MAX_V = 0.15        # m/s
UMBRAL = 25         # pixeles: a esta distancia se da el objetivo por alcanzado

arucos = {}         # ultima posicion vista de cada ArUco del tablero: id -> (x, y)
visto = {}          # id -> True si la camara lo ve ahora, False si esta tapado
robot = None        # posicion del robot: (x, y, angulo), None si no se ve


def guardar_aruco(marker_id, msg):
    if len(msg.data) >= 3:
        arucos[marker_id] = (msg.data[1], msg.data[2])
        visto[marker_id] = True
    else:
        visto[marker_id] = False


def guardar_robot(msg):
    global robot
    if len(msg.data) >= 4:
        robot = (msg.data[1], msg.data[2], msg.data[3])
    else:
        robot = None


def main():
    # Sin los manejadores de senales de ROS, al pulsar Ctrl+C se puede mandar la orden de parar
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = rclpy.create_node('vision_navigation')
    pub = nodo.create_publisher(Twist, '/cmd_vel', 10)
    for marker_id in RUTA:
        nodo.create_subscription(Float32MultiArray, f'/overhead_camera/aruco_{marker_id}',
                                 lambda msg, i=marker_id: guardar_aruco(i, msg), 10)
    nodo.create_subscription(Float32MultiArray, f'/overhead_camera/aruco_{ARUCO_ROBOT}',
                             guardar_robot, 10)

    try:
        # 1. Esperar a ver los 4 ArUcos del tablero y el robot
        nodo.get_logger().info('Esperando a ver los ArUcos...')
        while not all(i in arucos for i in RUTA) or robot is None:
            rclpy.spin_once(nodo, timeout_sec=0.1)

        # 2. Ir a cada ArUco y al final al centro (None)
        for objetivo in RUTA + [None]:
            nombre = 'centro' if objetivo is None else f'ArUco {objetivo}'
            nodo.get_logger().info(f'Yendo a {nombre}...')
            while True:
                rclpy.spin_once(nodo, timeout_sec=0.1)
                if robot is None:                    # no se ve el robot: parar
                    pub.publish(Twist())
                    continue

                # Posicion del objetivo en este momento (si mueven el ArUco, el robot lo sigue)
                if objetivo is None:
                    # el centro del tablero es el punto medio de los 4 ArUcos
                    ox = sum(arucos[i][0] for i in RUTA) / 4
                    oy = sum(arucos[i][1] for i in RUTA) / 4
                elif not visto[objetivo]:
                    break                            # el robot lo tapa: ha llegado
                else:
                    ox, oy = arucos[objetivo]

                # Error visual: vector en pixeles del robot al objetivo
                rx, ry, angulo = robot
                distancia = math.hypot(ox - rx, oy - ry)
                rumbo = math.atan2(oy - ry, ox - rx) - (angulo + FRENTE)
                rumbo = math.atan2(math.sin(rumbo), math.cos(rumbo))   # entre -pi y pi
                nodo.get_logger().info(f'error {distancia:.0f} px', throttle_duration_sec=0.5)

                if distancia < UMBRAL:
                    break

                # Ley de control: girar hacia el objetivo y, si ya lo encara, avanzar
                vel = Twist()
                vel.angular.z = max(-MAX_W, min(MAX_W, FACTOR_GIRO * K_W * rumbo))
                if abs(rumbo) < 0.4:
                    vel.linear.x = min(MAX_V, K_V * distancia)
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
