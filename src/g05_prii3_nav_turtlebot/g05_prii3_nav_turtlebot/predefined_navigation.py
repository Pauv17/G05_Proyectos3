#!/usr/bin/env python3
# PBI 3.3: lleva el robot desde un punto del pasillo hasta un punto dentro del laboratorio.
# Coordenadas en el frame "map": el (0, 0) es donde arranca el robot en el pasillo.
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.parameter import Parameter
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

INICIO = (0.0, 0.0, 0.0)          # x, y, angulo (rad) -> pasillo
FINAL = (0.0, 14.2, math.pi / 2)   # al final del laboratorio, junto a la pared del fondo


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
