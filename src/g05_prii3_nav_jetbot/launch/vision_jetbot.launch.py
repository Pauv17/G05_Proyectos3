# PBI 4.3 con el Jetbot real en el laboratorio I3L7. Se lanza en el Jetbot:
#
#   export ROS_DOMAIN_ID=28
#   source ~/ros2_ws/install/setup.bash
#   source ~/g05_proyectos3PAU/install/setup.bash
#   ros2 launch g05_prii3_nav_jetbot vision_jetbot.launch.py
#
# La camara cenital (otra Jetson) publica /overhead_camera/aruco_<id> por el WiFi en el
# ROS_DOMAIN_ID 28. Este launch arranca el driver del robot y el nodo que lo lleva a los
# 4 ArUcos con esa informacion.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    driver = os.path.join(get_package_share_directory('jetbot_pro_ros2'),
                          'launch', 'jetbot.py')

    return LaunchDescription([
        # Driver del robot: motores (/cmd_vel)
        IncludeLaunchDescription(PythonLaunchDescriptionSource(driver)),

        # Nodo que lleva el robot a los 4 ArUcos con la camara cenital
        Node(package='g05_prii3_nav_jetbot', executable='vision_navigation', output='screen'),
    ])
