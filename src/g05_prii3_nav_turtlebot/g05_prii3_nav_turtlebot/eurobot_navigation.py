#!/usr/bin/env python3
# Sprint 4: lleva el robot a los 4 ArUcos del tablero Eurobot, uno detras de otro,
# y al final lo devuelve al centro. Simulacion (Gazebo).
# Coordenadas en el frame "map" = las del reglamento Eurobot (tablero de 3 x 2 m,
# origen en la esquina inferior izquierda).
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.parameter import Parameter
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

# Recorrido en sentido horario visto desde arriba. Con el robot en el centro mirando al lado
# amarillo: primero el amarillo de su izquierda y el ultimo el azul de su izquierda.
# x, y, angulo (rad). En cada ArUco el robot llega mirando hacia el siguiente punto,
# asi no tiene que girar en el sitio al llegar y otra vez al salir.
OBJETIVOS = [
    ('ArUco 22 (amarillo)', 0.6, 0.6, math.pi / 2),     # mirando al 20
    ('ArUco 20 (amarillo)', 0.6, 1.4, 0.0),             # mirando al 21
    ('ArUco 21 (azul)', 2.4, 1.4, -math.pi / 2),        # mirando al 23
    ('ArUco 23 (azul)', 2.4, 0.6, 2.72),                # mirando al centro
    ('centro', 1.5, 1.0, math.pi),                      # como al empezar
]


def crear_pose(nav, x, y, angulo):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(angulo / 2)
    pose.pose.orientation.w = math.cos(angulo / 2)
    return pose


def main():
    rclpy.init()
    nav = BasicNavigator()
    nav.set_parameters([Parameter('use_sim_time', value=True)])   # usamos el reloj de Gazebo

    # No hay AMCL (navigation.launch.py de eurobot_gazebo), asi que no se fija la pose inicial
    # y esperamos al controller_server en vez de a AMCL
    nav.waitUntilNav2Active(localizer='controller_server')

    for nombre, x, y, angulo in OBJETIVOS:
        nav.get_logger().info(f'Yendo a {nombre} ({x}, {y})...')
        nav.goToPose(crear_pose(nav, x, y, angulo))
        while not nav.isTaskComplete():
            pass

        if nav.getResult() == TaskResult.SUCCEEDED:
            nav.get_logger().info(f'He llegado a {nombre}')
        else:
            nav.get_logger().error(f'No he podido llegar a {nombre}')

    rclpy.shutdown()


if __name__ == '__main__':
    main()
