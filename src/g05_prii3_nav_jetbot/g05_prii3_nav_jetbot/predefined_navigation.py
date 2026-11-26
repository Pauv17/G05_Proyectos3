#!/usr/bin/env python3
# PBI 3.3: lleva el robot desde un punto del pasillo hasta un punto dentro del laboratorio.
# Robot real (Jetbot). Coordenadas en el frame "map" del mapa de clase.
# CAMBIAR EN CLASE: sacarlas en RViz con "Publish Point" y  ros2 topic echo /clicked_point
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

INICIO = (0.0, 0.0, 0.0)          # x, y, angulo (rad) -> pasillo  (CAMBIAR)
FINAL = (1.0, 0.0, 0.0)           # dentro del laboratorio  (CAMBIAR)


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

    # Igual que "2D Pose Estimate" en RViz
    nav.setInitialPose(crear_pose(nav, *INICIO))
    nav.waitUntilNav2Active()

    nav.get_logger().info('Yendo al punto final del laboratorio...')
    nav.goToPose(crear_pose(nav, *FINAL))
    while not nav.isTaskComplete():
        pass

    if nav.getResult() == TaskResult.SUCCEEDED:
        nav.get_logger().info('He llegado al punto final')
    else:
        nav.get_logger().error('No he podido llegar al punto final')

    rclpy.shutdown()


if __name__ == '__main__':
    main()
