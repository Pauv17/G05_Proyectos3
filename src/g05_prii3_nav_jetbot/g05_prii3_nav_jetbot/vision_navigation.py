#!/usr/bin/env python3
# PBI 4.3: navegacion guiada por vision con el Jetbot real.
# Con la informacion de la camara cenital (topics /overhead_camera/aruco_<ID> que publica
# aruco_coordenadas, con la camara USB conectada al PC) lleva el robot a los 4 ArUcos del
# tablero, uno detras de otro, y al final lo devuelve al centro. Solo usa la camara.
#
# En el laboratorio la camara cenital (otra Jetson) publica los topics por el WiFi en el
# ROS_DOMAIN_ID 28. Se lanza en el Jetbot con vision_jetbot.launch.py, que mete el driver y
# este nodo en el espacio de nombres de nuestro robot (p. ej. /robot5/cmd_vel) para no mover
# los robots de los demas grupos.
#
# Como la camara ve el tablero en perspectiva, los pixeles se pasan a metros del tablero con
# una homografia calculada con los 4 ArUcos fijos (sabemos donde estan en el tablero).
import math

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

# Posicion de los ArUcos del tablero (m), coordenadas del reglamento Eurobot
ARUCOS_TABLERO = {20: (0.6, 1.4), 21: (2.4, 1.4), 22: (0.6, 0.6), 23: (2.4, 0.6)}
ARUCO_ROBOT = 51    # CAMBIAR: id del ArUco (51-59) que lleva nuestro Jetbot

# Recorrido: nombre, x, y
OBJETIVOS = [
    ('ArUco 20', 0.6, 1.4),
    ('ArUco 21', 2.4, 1.4),
    ('ArUco 23', 2.4, 0.6),
    ('ArUco 22', 0.6, 0.6),
    ('centro', 1.5, 1.0),
]

# MEDIR EN CLASE: posicion de la camara cenital en el tablero (m), con el metro, desde la
# esquina (0, 0) del tablero; CAMARA_Z = altura de la camara sobre el tablero.
# Como el ArUco del robot esta elevado, la camara lo ve un poco desplazado y hay que corregirlo.
CAMARA_X, CAMARA_Y, CAMARA_Z = 1.5, 2.0, 1.5
ALTURA_ARUCO_ROBOT = 0.15     # MEDIR: altura del ArUco del Jetbot sobre el tablero (m)
# COMPROBAR: angulo entre el lado de arriba del ArUco y el frente del robot. Pon el robot en el
# centro mirando al lado amarillo: al arrancar tiene que decir "mirando a 180 grados" (o -180).
# Si dice 90 -> suma math.pi / 2; si dice -90 -> resta math.pi / 2; si dice 0 -> suma math.pi.
GIRO_ARUCO = math.pi / 2
ARUCO_DETRAS = 0.0            # MEDIR: cuanto esta el ArUco por detras del centro del robot (m)

TOLERANCIA = 0.10    # m: distancia a la que se da el objetivo por alcanzado
VELOCIDAD = 0.15     # m/s
K_GIRO = 1.5         # ganancia del giro
GIRO_MINIMO = 0.5    # rad/s: por debajo de esto los motores del Jetbot no llegan a girar
TIEMPO_MAXIMO = 60.0  # s por objetivo; si se pasa, se da por fallado


def normalizar(angulo):
    return math.atan2(math.sin(angulo), math.cos(angulo))


class VisionNavigation(Node):
    def __init__(self):
        super().__init__('vision_navigation')
        # 'cmd_vel' sin barra: queda dentro del espacio de nombres del robot (/robotX/cmd_vel).
        # Los topics de la camara llevan barra porque son comunes para todos los robots.
        self.pub_vel = self.create_publisher(Twist, 'cmd_vel', 10)

        self.pixeles = {}      # id -> [id, x, y, angulo] de la camara (en pixeles)
        for marker_id in list(ARUCOS_TABLERO) + [ARUCO_ROBOT]:
            self.create_subscription(
                Float32MultiArray, f'/overhead_camera/aruco_{marker_id}',
                lambda msg, i=marker_id: self.guardar(i, msg), 10)

        self.homografia = None
        self.objetivo = 0
        self.inicio_objetivo = None
        self.create_timer(0.1, self.control)

    def guardar(self, marker_id, msg):
        if len(msg.data) == 4:
            self.pixeles[marker_id] = list(msg.data)
        elif marker_id == ARUCO_ROBOT:
            # Si se deja de ver el robot hay que pararlo; los del tablero se quedan guardados
            # (no se mueven y el robot los tapa al llegar)
            self.pixeles.pop(marker_id, None)

    def a_metros(self, px, py):
        punto = np.array([[[px, py]]], dtype=np.float32)
        x, y = cv2.perspectiveTransform(punto, self.homografia)[0][0]
        # Correccion por la altura del ArUco del robot (la camara lo ve mas lejos de lo que esta)
        factor = (CAMARA_Z - ALTURA_ARUCO_ROBOT) / CAMARA_Z
        return CAMARA_X + (x - CAMARA_X) * factor, CAMARA_Y + (y - CAMARA_Y) * factor

    def pose_robot(self):
        _, px, py, angulo_px = self.pixeles[ARUCO_ROBOT]
        x, y = self.a_metros(px, py)
        # Un punto un poco por encima del ArUco en la imagen, para sacar su orientacion
        ax, ay = self.a_metros(px + 20 * math.cos(angulo_px), py + 20 * math.sin(angulo_px))
        theta = normalizar(math.atan2(ay - y, ax - x) + GIRO_ARUCO)
        # Centro del robot
        x += ARUCO_DETRAS * math.cos(theta)
        y += ARUCO_DETRAS * math.sin(theta)
        return x, y, theta

    def parar(self):
        self.pub_vel.publish(Twist())

    def control(self):
        if self.objetivo >= len(OBJETIVOS):
            return

        # 1. Homografia pixeles -> metros con los 4 ArUcos del tablero (una sola vez)
        if self.homografia is None:
            if not all(i in self.pixeles for i in ARUCOS_TABLERO):
                self.get_logger().info('Esperando a ver los 4 ArUcos del tablero...',
                                       throttle_duration_sec=2.0)
                return
            origen = np.array([self.pixeles[i][1:3] for i in ARUCOS_TABLERO], dtype=np.float32)
            destino = np.array([ARUCOS_TABLERO[i] for i in ARUCOS_TABLERO], dtype=np.float32)
            self.homografia, _ = cv2.findHomography(origen, destino)
            self.get_logger().info('Homografia calculada, empezamos el recorrido')

        # 2. Posicion del robot vista por la camara
        if ARUCO_ROBOT not in self.pixeles:
            self.get_logger().warn('No veo el ArUco del robot', throttle_duration_sec=2.0)
            self.parar()
            return
        x, y, theta = self.pose_robot()

        nombre, ox, oy = OBJETIVOS[self.objetivo]
        if self.inicio_objetivo is None:
            self.inicio_objetivo = self.get_clock().now()
            self.get_logger().info(f'Robot visto en ({x:.2f}, {y:.2f}), '
                                   f'mirando a {math.degrees(theta):.0f} grados')
            self.get_logger().info(f'Yendo a {nombre} ({ox}, {oy})...')

        distancia = math.hypot(ox - x, oy - y)
        error = normalizar(math.atan2(oy - y, ox - x) - theta)
        tiempo = (self.get_clock().now() - self.inicio_objetivo).nanoseconds / 1e9

        # 3. Llegada o fallo -> siguiente objetivo
        if distancia < TOLERANCIA or tiempo > TIEMPO_MAXIMO:
            self.parar()
            if distancia < TOLERANCIA:
                self.get_logger().info(f'He llegado a {nombre}')
            else:
                self.get_logger().error(f'No he podido llegar a {nombre}')
            self.objetivo += 1
            self.inicio_objetivo = None
            if self.objetivo == len(OBJETIVOS):
                self.get_logger().info('Recorrido terminado')
            return

        # 4. Si no mira hacia el objetivo, gira en el sitio; si mira, avanza corrigiendo
        vel = Twist()
        vel.angular.z = max(-1.0, min(1.0, K_GIRO * error))
        if abs(error) < 0.4:
            vel.linear.x = VELOCIDAD
        elif abs(vel.angular.z) < GIRO_MINIMO:
            # girando en el sitio: si el giro es muy lento el Jetbot no se mueve
            vel.angular.z = math.copysign(GIRO_MINIMO, error)
        self.pub_vel.publish(vel)


def main():
    rclpy.init()
    node = VisionNavigation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.parar()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
