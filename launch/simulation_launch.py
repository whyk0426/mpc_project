from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    package_path = get_package_share_directory('mpc_project')
    rviz_path = os.path.join(package_path, "rviz", "project.rviz")

    return LaunchDescription([
        Node(
            package='mpc_project',
            namespace= 'mpc_project',
            executable='agent_node',
            output='screen',
            parameters=[
            ]
        ),
        Node(
            package='rviz2',
            namespace='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_path],
        )
    ])