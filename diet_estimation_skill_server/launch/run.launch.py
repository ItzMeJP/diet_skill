from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():

    # Server configuration file
    server_config = PathJoinSubstitution([
        FindPackageShare('diet_estimation_skill_server'),
        'config',
        'server_config.yaml'
    ])

    # Pipeline for patient "fulano"
    fulano_pipeline = PathJoinSubstitution([
        FindPackageShare('diet_estimation_skill_server'),
        'config',
        'fulano_pipeline.yaml'
    ])

    # Food candidates for patient "fulano"
    fulano_candidates = PathJoinSubstitution([
        FindPackageShare('diet_estimation_skill_server'),
        'config',
        'fulano_candidates.yaml'
    ])

    # Node with the configuraiton files
    diet_estimation_skill_node = Node(
        package='diet_estimation_skill_server',
        executable='diet_estimation_skill_server_node',
        name='diet_estimation_skill_server',  # This name overrides the one defined inside server_node implementation
        output='screen',
        parameters=[
            server_config,        # Server configuration file
            fulano_pipeline,      # Pipeline for patient "Fulano"
            fulano_candidates     # Food candidates for patient "Fulano"
        ]
    )

    return LaunchDescription([
        diet_estimation_skill_node
    ])