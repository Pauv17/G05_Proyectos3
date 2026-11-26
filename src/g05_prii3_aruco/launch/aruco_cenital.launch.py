# Deteccion de arucos con la camara cenital
#   ros2 launch g05_prii3_aruco aruco_cenital.launch.py
# para ver lo que publica: ros2 topic echo /g05/arucos_coordenadas

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='g05_prii3_aruco',
            executable='aruco_coordenadas',
            name='aruco_coordenadas',
            output='screen',
        ),
    ])
