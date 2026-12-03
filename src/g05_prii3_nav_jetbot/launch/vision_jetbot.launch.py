# PBI 4.3 con el Jetbot real en el laboratorio I3L7. Se lanza en el Jetbot:
#
#   export ROS_DOMAIN_ID=28
#   source ~/ros2_ws/install/setup.bash
#   source ~/g05_proyectos3PAU/install/setup.bash
#   ros2 launch g05_prii3_nav_jetbot vision_jetbot.launch.py
#
# La camara cenital publica /overhead_camera/aruco_<id> para todos los robots. Para no mover
# los robots de los demas grupos, el driver y nuestro nodo van dentro de nuestro espacio de
# nombres: el robot escucha /<ROBOT>/cmd_vel y nuestro nodo publica ahi.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, PushRosNamespace

ROBOT = 'robot5'    # CAMBIAR: nombre que nos diga el profesor para nuestro robot


def generate_launch_description():
    driver = os.path.join(get_package_share_directory('jetbot_pro_ros2'),
                          'launch', 'jetbot.py')

    return LaunchDescription([
        GroupAction([
            PushRosNamespace(ROBOT),

            # Driver del robot: motores (cmd_vel)
            IncludeLaunchDescription(PythonLaunchDescriptionSource(driver)),

            # Nodo que lleva el robot a los 4 ArUcos con la camara cenital
            Node(package='g05_prii3_nav_jetbot', executable='vision_navigation',
                 output='screen'),
        ]),
    ])
