import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    

    # --- Arm Control Node ---
    arm_control = Node(
        package='image_processing',
        executable='arm_control',
        name='arm_control',
        output='log'
    )

    tag_detector = Node(
        package='image_processing',
        executable='tag_detect',
        name='tag_detector',
        output='log'
    )

    sequence_move = Node(
        package='main_control',
        executable='sequence_move',
        name='sequence_move',
        output='log'
    )

    return LaunchDescription([

        arm_control,
        tag_detector,
        sequence_move
    ])