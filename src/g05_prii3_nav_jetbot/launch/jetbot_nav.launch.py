# Launch unico del Sprint 3 con el Jetbot real (laboratorio F1L3)
# Antes hay que tener el Jetbot encendido con su lidar (/scan), odometria (/odom) y camara.
#
#   ros2 launch g05_prii3_nav_jetbot jetbot_nav.launch.py mapear:=true       -> hacer el mapa (SLAM)
#   ros2 launch g05_prii3_nav_jetbot jetbot_nav.launch.py                    -> navegacion guiada (Nav2 Goal en RViz)
#   ros2 launch g05_prii3_nav_jetbot jetbot_nav.launch.py predefinida:=true  -> navegacion predefinida
#   ros2 launch g05_prii3_nav_jetbot jetbot_nav.launch.py autonoma:=true     -> navegacion autonoma con ArUcos
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mapear = LaunchConfiguration('mapear')
    predefinida = LaunchConfiguration('predefinida')
    autonoma = LaunchConfiguration('autonoma')

    slam_toolbox = os.path.join(get_package_share_directory('slam_toolbox'),
                                'launch', 'online_async_launch.py')
    nav2 = os.path.join(get_package_share_directory('nav2_bringup'),
                        'launch', 'bringup_launch.py')
    rviz_config = os.path.join(get_package_share_directory('nav2_bringup'),
                               'rviz', 'nav2_default_view.rviz')
    mapa = os.path.join(get_package_share_directory('g05_prii3_nav_jetbot'),
                        'maps', 'mapa_clase.yaml')
    # Parametros de Nav2 del turtlebot3 burger: robot pequeño (radio 10 cm) como el Jetbot
    params_nav2 = os.path.join(get_package_share_directory('turtlebot3_navigation2'),
                               'param', 'humble', 'burger.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('mapear', default_value='false'),
        DeclareLaunchArgument('predefinida', default_value='false'),
        DeclareLaunchArgument('autonoma', default_value='false'),

        # mapear:=true -> SLAM con slam_toolbox
        IncludeLaunchDescription(PythonLaunchDescriptionSource(slam_toolbox),
                                 launch_arguments={'use_sim_time': 'false'}.items(),
                                 condition=IfCondition(mapear)),

        # si no estamos mapeando -> Nav2 con el mapa de clase
        IncludeLaunchDescription(PythonLaunchDescriptionSource(nav2),
                                 launch_arguments={'map': mapa,
                                                   'params_file': params_nav2}.items(),
                                 condition=UnlessCondition(mapear)),

        # RViz (siempre)
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config]),

        # predefinida:=true -> del pasillo al punto final del laboratorio
        Node(package='g05_prii3_nav_jetbot', executable='predefined_navigation',
             output='screen', condition=IfCondition(predefinida)),

        # autonoma:=true -> detector de ArUcos + navegacion autonoma
        Node(package='g05_prii3_nav_jetbot', executable='aruco_detector',
             output='screen', condition=IfCondition(autonoma)),
        Node(package='g05_prii3_nav_jetbot', executable='autonomous_navigation',
             output='screen', condition=IfCondition(autonoma)),
    ])
