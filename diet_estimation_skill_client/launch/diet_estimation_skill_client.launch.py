from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='diet_estimation_skill_client',
            namespace='',
            executable='diet_estimation_skill_client',
            name='diet_estimation_skill_client'
        )
    ])
