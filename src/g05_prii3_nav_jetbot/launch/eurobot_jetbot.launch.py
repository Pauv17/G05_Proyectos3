# Sprint 4 con el Jetbot real en el tablero Eurobot.
# Antes hay que tener el Jetbot encendido con su odometria (/odom y TF odom -> base_link).
#
#   ros2 launch g05_prii3_nav_jetbot eurobot_jetbot.launch.py
#   ros2 run g05_prii3_nav_jetbot eurobot_navigation
#
# Usa el mapa y Nav2 de eurobot_gazebo (sin AMCL). En Gazebo la TF map -> odom es la identidad,
# pero en el robot real la odometria empieza en (0, 0) donde se enciende el robot.
# Por eso el robot se pone SIEMPRE en el centro del tablero mirando al lado amarillo
# (igual que en la simulacion) y aqui publicamos map -> odom con esa posicion.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

# Donde se coloca el robot al empezar (m, m, rad)
X_INICIO = '1.5'
Y_INICIO = '1.0'
ANGULO_INICIO = '3.14159'


def generate_launch_description():
    navigation = os.path.join(get_package_share_directory('eurobot_gazebo'),
                              'launch', 'navigation.launch.py')

    return LaunchDescription([
        # Mapa del tablero + Nav2 + RViz, con el reloj real y sin su TF fija
        IncludeLaunchDescription(PythonLaunchDescriptionSource(navigation),
                                 launch_arguments={'use_sim_time': 'false',
                                                   'localization': 'false'}.items()),

        # map -> odom: la odometria empieza donde esta el robot (centro del tablero)
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', X_INICIO, '--y', Y_INICIO, '--yaw', ANGULO_INICIO,
                        '--frame-id', 'map', '--child-frame-id', 'odom']),
    ])
