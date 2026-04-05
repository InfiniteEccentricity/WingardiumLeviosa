from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    pkg_path = get_package_share_directory('dynamic_obstacles')

    world_path = os.path.join(
        pkg_path,
        'worlds',
        'dynamic_world.world'
    )

    return LaunchDescription([

        ExecuteProcess(
            cmd=[
            'gzserver',
            '--verbose',
            world_path,
            '-s', 'libgazebo_ros_init.so',
            '-s', 'libgazebo_ros_factory.so',
        ],
            output='screen'
        ),

        ExecuteProcess(
            cmd=['gzclient'],
            output='screen'
        ),

        Node(
            package='dynamic_obstacles',
            executable='obstacle_spawner',
            output='screen'
        ),

        # Node(
        #     package='dynamic_obstacles',
        #     executable='obstacle_mover',
        #     output='screen'
        # ),
    ])