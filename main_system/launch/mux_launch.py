import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    config_path = os.path.join(
        get_package_share_directory('main_system'),
        'config',
        'twist_mux.yaml'
    )

    return LaunchDescription([
        # --- Twist Mux Node ---
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            parameters=[config_path],
            remappings=[('/cmd_vel_out', '/cmd_vel')]
        )


    ])