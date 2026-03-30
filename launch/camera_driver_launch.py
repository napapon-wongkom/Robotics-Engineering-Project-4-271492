from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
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
                {'camera_info_url': ''},
                {'framerate': 30.0},
                {'image_width': 640},
                {'image_height': 480},
                {'brightness': 150},
                {'exposure_auto': 1},
                {'exposure_absolute': 1000}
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
                {'camera_info_url': ''},
                {'framerate': 30.0},
                {'image_width': 640},
                {'image_height': 480},
                {'brightness': 0},
                {'exposure_auto': 1},
                {'exposure_absolute': 1000} #RTT 1000 | Project 200
            ]
        )
    ])