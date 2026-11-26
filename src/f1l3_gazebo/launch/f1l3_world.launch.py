#!/usr/bin/env python3
# Lanza el mundo F1L3 en Gazebo con el waffle_pi (el robot ya va dentro del .world)
#   ros2 launch f1l3_gazebo f1l3_world.launch.py
#   ros2 launch f1l3_gazebo f1l3_world.launch.py gui:=false   (sin gzclient)

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# el robot del world es un waffle_pi, si no esta exportado lo ponemos nosotros
# (antes petaba con KeyError si no se hacia el export)
if 'TURTLEBOT3_MODEL' not in os.environ:
    os.environ['TURTLEBOT3_MODEL'] = 'waffle_pi'


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')

    world = os.path.join(get_package_share_directory('f1l3_gazebo'), 'worlds', 'f1l3.world')
    gazebo_ros = get_package_share_directory('gazebo_ros')
    tb3_launch = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch')

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world}.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzclient.launch.py')),
        condition=IfCondition(gui),
    )

    # publica las tf del robot (base_footprint -> base_link -> base_scan ...)
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(tb3_launch, 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # modelos de los ArUco (y del turtlebot3) para que el profe no tenga que copiarlos a ~/.gazebo
    model_paths = [
        AppendEnvironmentVariable(
            'GAZEBO_MODEL_PATH', os.path.join(get_package_share_directory('f1l3_gazebo'), 'models')),
        AppendEnvironmentVariable(
            'GAZEBO_MODEL_PATH', os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')),
    ]

    return LaunchDescription(model_paths + [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        gzserver,
        gzclient,
        rsp,
    ])
