import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo, 'launch', 'empty_world.launch.py')))

    collision_node = Node(
        package='g05_prii3_move_turtlebot',
        executable='collision',
        name='collision_avoidance_node',
        output='screen',
    )

    return LaunchDescription([
        SetEnvironmentVariable('TURTLEBOT3_MODEL',
                               os.environ.get('TURTLEBOT3_MODEL', 'burger')),
        gazebo,
        # Esperamos a que Gazebo y el robot esten listos
        TimerAction(period=5.0, actions=[collision_node]),
    ])
