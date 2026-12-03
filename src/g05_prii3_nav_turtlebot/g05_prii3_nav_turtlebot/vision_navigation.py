#!/usr/bin/env python3
# PBI 4.3: navegacion guiada por vision (visual servoing con la camara cenital), simulacion.
# Lleva el robot a los 4 ArUcos del tablero, uno detras de otro, y al final lo devuelve al
# centro, usando solo la imagen de la camara: sin odometria y sin Nav2. El error se mide en
# pixeles, entre el centro del ArUco del robot y el centro del ArUco de destino.
#
#   ros2 launch eurobot_gazebo eurobot_world.launch.py aruco:=55
#   ros2 run g05_prii3_aruco aruco_coordenadas_sim
#   ros2 run g05_prii3_nav_turtlebot vision_navigation
#
# Los datos llegan por /overhead_camera/aruco_<ID> = [id, x, y, angulo del eje x del ArUco].
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

ARUCO_ROBOT = 55                  # nuestro robot (grupo G05)
RUTA = [22, 20, 21, 23]           # sentido horario visto desde arriba; al final, el centro

FRENTE = math.pi    # el frente del robot es contrario al eje x de su ArUco (simulacion)
FACTOR_GIRO = -1    # en la imagen el eje y va hacia abajo: el giro sale al reves

K_W = 1.5           # ganancia del giro
MAX_W = 1.0         # rad/s
K_V = 0.002         # (m/s) por pixel de error
MAX_V = 0.15        # m/s
GIRAR_EN_EL_SITIO = 0.4   # rad: si el error de rumbo es mayor, gira sin avanzar
UMBRAL = 25         # pixeles: distancia a la que se da el objetivo por alcanzado


def normalizar(angulo):
    return math.atan2(math.sin(angulo), math.cos(angulo))


class VisionNavigation(Node):
    def __init__(self):
        super().__init__('vision_navigation')
        self.pub_vel = self.create_publisher(Twist, '/cmd_vel', 10)

        # Ultima posicion vista de cada ArUco (en pixeles). Los del tablero no se mueven, asi
        # que se guardan aunque el robot los tape al llegar.
        self.arucos = {}
        self.ultimo_robot = None   # cuando llego el ultimo dato del ArUco del robot
        for marker_id in RUTA + [ARUCO_ROBOT]:
            self.create_subscription(
                Float32MultiArray, f'/overhead_camera/aruco_{marker_id}',
                lambda msg, i=marker_id: self.guardar(i, msg), 10)

        self.paso = 0          # objetivo actual (0-3 ArUcos, 4 centro)
        self.create_timer(0.1, self.control)

    def guardar(self, marker_id, msg):
        if len(msg.data) >= 3:
            self.arucos[marker_id] = list(msg.data)
            if marker_id == ARUCO_ROBOT:
                self.ultimo_robot = self.get_clock().now()
        elif marker_id == ARUCO_ROBOT:
            self.arucos.pop(marker_id, None)   # si no se ve el robot, hay que pararlo

    def objetivo(self):
        """Nombre y pixel (x, y) del objetivo actual."""
        if self.paso < len(RUTA):
            marker_id = RUTA[self.paso]
            return f'ArUco {marker_id}', self.arucos[marker_id][1], self.arucos[marker_id][2]
        # Centro del tablero: el punto medio de los 4 ArUcos en la imagen
        x = sum(self.arucos[i][1] for i in RUTA) / len(RUTA)
        y = sum(self.arucos[i][2] for i in RUTA) / len(RUTA)
        return 'centro', x, y

    def control(self):
        if self.paso > len(RUTA):
            return

        if not all(i in self.arucos for i in RUTA):
            self.get_logger().info('Esperando a ver los 4 ArUcos del tablero...',
                                   throttle_duration_sec=2.0)
            return
        # Si no se ve el robot o la camara ha dejado de enviar datos, se para
        if ARUCO_ROBOT not in self.arucos or \
                (self.get_clock().now() - self.ultimo_robot).nanoseconds > 0.5e9:
            self.get_logger().warn('No veo el ArUco del robot', throttle_duration_sec=2.0)
            self.pub_vel.publish(Twist())
            return

        nombre, ox, oy = self.objetivo()
        _, rx, ry, angulo = self.arucos[ARUCO_ROBOT]

        # Error visual: vector en pixeles del robot al objetivo
        ex, ey = ox - rx, oy - ry
        distancia = math.hypot(ex, ey)
        error_rumbo = normalizar(math.atan2(ey, ex) - (angulo + FRENTE))

        self.get_logger().info(f'{nombre}: error {distancia:.0f} px, rumbo '
                               f'{math.degrees(error_rumbo):.0f} grados',
                               throttle_duration_sec=0.5)

        if distancia < UMBRAL:
            self.pub_vel.publish(Twist())
            self.get_logger().info(f'He llegado a {nombre}')
            self.paso += 1
            if self.paso > len(RUTA):
                self.get_logger().info('Recorrido terminado')
            return

        # Ley de control: gira hacia el objetivo y avanza proporcional al error
        vel = Twist()
        vel.angular.z = max(-MAX_W, min(MAX_W, FACTOR_GIRO * K_W * error_rumbo))
        if abs(error_rumbo) < GIRAR_EN_EL_SITIO:
            vel.linear.x = min(MAX_V, K_V * distancia)
        self.pub_vel.publish(vel)


def main():
    # Sin los manejadores de senales de ROS, al pulsar Ctrl+C ROS sigue activo y se puede
    # mandar la orden de parar; si no, el robot se quedaria con la ultima velocidad
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = VisionNavigation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub_vel.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
