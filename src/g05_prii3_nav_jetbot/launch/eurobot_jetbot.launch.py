# Sprint 4 con el Jetbot real en el tablero Eurobot. Se lanza en el robot:
#
#   export ROS_DOMAIN_ID=5
#   source ~/ros2_ws/install/setup.bash
#   source ~/g05_proyectos3PAU/install/setup.bash
#   ros2 launch g05_prii3_nav_jetbot eurobot_jetbot.launch.py
#
# Arranca el driver del robot (jetbot_pro_ros2), el mapa y Nav2 de eurobot_gazebo (sin AMCL)
# y el nodo que recorre los ArUcos.
# En Gazebo la TF map -> odom es la identidad, pero en el robot real la odometria empieza
# en (0, 0) donde se arranca el driver. Por eso el robot se pone SIEMPRE en el centro del
# tablero mirando al lado amarillo (igual que en la simulacion) ANTES de lanzar, y aqui
# publicamos map -> odom con esa posicion.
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
    driver = os.path.join(get_package_share_directory('jetbot_pro_ros2'),
                          'launch', 'jetbot.py')
    navigation = os.path.join(get_package_share_directory('eurobot_gazebo'),
                              'launch', 'navigation.launch.py')
    # Copia de los parametros de eurobot_gazebo con tolerancias mas grandes para el robot real
    params = os.path.join(get_package_share_directory('g05_prii3_nav_jetbot'),
                          'config', 'nav2_params_jetbot.yaml')

    return LaunchDescription([
        # Driver del robot: motores (/cmd_vel) y odometria (/odom)
        IncludeLaunchDescription(PythonLaunchDescriptionSource(driver)),

        # Mapa del tablero + Nav2, con el reloj real, sin su TF fija y sin RViz (no hay pantalla)
        IncludeLaunchDescription(PythonLaunchDescriptionSource(navigation),
                                 launch_arguments={'use_sim_time': 'false',
                                                   'localization': 'false',
                                                   'rviz': 'false',
                                                   'params_file': params}.items()),

        # map -> odom: la odometria empieza donde esta el robot (centro del tablero)
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', X_INICIO, '--y', Y_INICIO, '--yaw', ANGULO_INICIO,
                        '--frame-id', 'map', '--child-frame-id', 'odom']),

        # Nodo que lleva el robot a los 4 ArUcos y vuelve al centro
        Node(package='g05_prii3_nav_jetbot', executable='eurobot_navigation', output='screen'),
    ])
