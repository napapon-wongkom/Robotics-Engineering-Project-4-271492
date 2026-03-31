from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # This configuration forces the node to only allow the compressed plugin
    # and sets the JPEG quality to reduce network load.
    compressed_params = {
        'enabled_plugins': ['image_transport/compressed'],
        'compressed.jpeg_quality': 60,
    }

    return LaunchDescription([
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='robot_camera_node',
            namespace='robot_cam',
            respawn=True,
            respawn_delay=2.0,
            parameters=[
                {'video_device': '/dev/cam_ugreen'},
                {'pixel_format': 'mjpeg2rgb'},
                {'framerate': 30.0},
                {'image_width': 640},
                {'image_height': 480},
                {'brightness': 150}, #default 150 , noon 200
                {'exposure_auto': 1},
                {'exposure_absolute': 1000},
                compressed_params
            ],
            # REMAP: This hides the raw topic from the PC to save bandwidth.
            # The compressed topic will still be available at /robot_cam/image_raw/compressed
            remappings=[
                ('image_raw', 'image_raw_local')
            ]
        ),

        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='arm_camera_node',
            namespace='arm_cam',
            respawn=True,
            respawn_delay=2.0,
            parameters=[
                {'video_device': '/dev/cam_internal'},
                {'pixel_format': 'mjpeg2rgb'},
                {'framerate':30.0},
                {'image_width': 640},
                {'image_height': 480},
                {'brightness': 200},
                {'exposure_auto': 1},
                {'exposure_absolute': 1000},
                compressed_params
            ],
            # REMAP: Prevents 17MB/s flood on the arm camera topic as well.
            remappings=[
                ('image_raw', 'image_raw_local')
            ]
        )
    ])