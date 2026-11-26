#!/usr/bin/env python3
# PBI 3.4: navegacion autonoma con ArUcos.
#   1. El robot sale del pasillo y va a la puerta del laboratorio.
#   2. En la puerta lee el ArUco (topic /g05/aruco_id del nodo aruco_detector).
#   3. Va a la pose del laboratorio que corresponde a ese ArUco.
# Coordenadas en el frame "map": el (0, 0) es donde arranca el robot en el pasillo.
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.parameter import Parameter
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from std_msgs.msg import Int32

INICIO = (0.0, 0.0, 0.0)            # x, y, angulo (rad) -> pasillo
PUERTA = (3.3, 0.6, math.pi / 2)    # delante de la puerta, mirando al ArUco

# ArUco -> destino dentro del laboratorio
DESTINOS = {
    5: (3.8, 6.6, math.pi / 2),     # junto a la entrada
    6: (-1.0, 7.6, math.pi),        # zona delantera
    17: (-1.0, 13.9, math.pi),      # fondo del laboratorio
}

aruco_visto = None


def aruco_callback(msg):
    global aruco_visto
    aruco_visto = msg.data


def crear_pose(nav, x, y, angulo):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(angulo / 2)
    pose.pose.orientation.w = math.cos(angulo / 2)
    return pose


def ir_a(nav, nombre, destino):
    nav.get_logger().info(f'Yendo a {nombre}...')
    nav.goToPose(crear_pose(nav, *destino))
    while not nav.isTaskComplete():
        pass
    if nav.getResult() == TaskResult.SUCCEEDED:
        nav.get_logger().info(f'He llegado a {nombre}')
        return True
    nav.get_logger().error(f'No he podido llegar a {nombre}')
    return False


def main():
    global aruco_visto
    rclpy.init()
    nav = BasicNavigator()
    nav.set_parameters([Parameter('use_sim_time', value=True)])   # usamos el reloj de Gazebo
    nav.create_subscription(Int32, '/g05/aruco_id', aruco_callback, 10)

    nav.setInitialPose(crear_pose(nav, *INICIO))
    nav.waitUntilNav2Active()

    # 1. Pasillo -> puerta del laboratorio
    if not ir_a(nav, 'la puerta del laboratorio', PUERTA):
        rclpy.shutdown()
        return

    # 2. Esperar a leer un ArUco conocido
    nav.get_logger().info('Buscando ArUco en la puerta...')
    aruco_visto = None
    while aruco_visto not in DESTINOS:
        rclpy.spin_once(nav, timeout_sec=0.5)
    nav.get_logger().info(f'ArUco {aruco_visto} detectado')

    # 3. Puerta -> destino de ese ArUco
    ir_a(nav, f'la pose del ArUco {aruco_visto}', DESTINOS[aruco_visto])
    rclpy.shutdown()


if __name__ == '__main__':
    main()
