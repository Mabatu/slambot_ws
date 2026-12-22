import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('cspc_lidar'),
        'params', 'cspc_lidar.yaml')

    return LaunchDescription([
        Node(
            package='cspc_lidar',
            executable='cspc_lidar',
            name='cspc_lidar',
            output='screen',
            emulate_tty=True,
            parameters=[params],
        ),
    ])
