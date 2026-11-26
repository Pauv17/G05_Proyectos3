# Launch unico del Sprint 3 en simulacion (mundo F1L3)
#
#   ros2 launch g05_prii3_nav_turtlebot f1l3.launch.py                    -> navegacion guiada (Nav2 Goal en RViz)
#   ros2 launch g05_prii3_nav_turtlebot f1l3.launch.py predefinida:=true  -> navegacion predefinida
#   ros2 launch g05_prii3_nav_turtlebot f1l3.launch.py autonoma:=true     -> navegacion autonoma con ArUcos
#   ros2 launch g05_prii3_nav_turtlebot f1l3.launch.py mapear:=true       -> hacer el mapa (SLAM)
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

os.environ['TURTLEBOT3_MODEL'] = 'waffle_pi'   # el robot del mundo F1L3


def generate_launch_description():
    mapear = LaunchConfiguration('mapear')
    predefinida = LaunchConfiguration('predefinida')
    autonoma = LaunchConfiguration('autonoma')

    gazebo = os.path.join(get_package_share_directory('f1l3_gazebo'),
                          'launch', 'f1l3_world.launch.py')
    cartographer = os.path.join(get_package_share_directory('turtlebot3_cartographer'),
                                'launch', 'cartographer.launch.py')
    nav2 = os.path.join(get_package_share_directory('turtlebot3_navigation2'),
                        'launch', 'navigation2.launch.py')
    mapa = os.path.join(get_package_share_directory('g05_prii3_nav_turtlebot'),
                        'maps', 'mapa_f1l3.yaml')
    params_nav2 = os.path.join(get_package_share_directory('turtlebot3_navigation2'),
                               'param', 'humble', 'waffle_pi.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('mapear', default_value='false'),
        DeclareLaunchArgument('predefinida', default_value='false'),
        DeclareLaunchArgument('autonoma', default_value='false'),

        # Gazebo con el mundo F1L3 (siempre)
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gazebo)),

        # mapear:=true -> Cartographer + RViz para hacer el mapa
        IncludeLaunchDescription(PythonLaunchDescriptionSource(cartographer),
                                 launch_arguments={'use_sim_time': 'True'}.items(),
                                 condition=IfCondition(mapear)),

        # si no estamos mapeando -> Nav2 + RViz con nuestro mapa
        IncludeLaunchDescription(PythonLaunchDescriptionSource(nav2),
                                 launch_arguments={'use_sim_time': 'True', 'map': mapa,
                                                   'params_file': params_nav2}.items(),
                                 condition=UnlessCondition(mapear)),

        # predefinida:=true -> del pasillo al final del laboratorio
        Node(package='g05_prii3_nav_turtlebot', executable='predefined_navigation',
             output='screen', condition=IfCondition(predefinida)),

        # autonoma:=true -> detector de ArUcos + navegacion autonoma
        Node(package='g05_prii3_nav_turtlebot', executable='aruco_detector',
             output='screen', condition=IfCondition(autonoma)),
        Node(package='g05_prii3_nav_turtlebot', executable='autonomous_navigation',
             output='screen', condition=IfCondition(autonoma)),
    ])
