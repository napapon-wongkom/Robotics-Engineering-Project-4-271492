import os
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import Int32MultiArray, Int32
from cv_bridge import CvBridge
from sensor_msgs.msg import LaserScan
import cv2
from pupil_apriltags import Detector
# from ultralytics import YOLO
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist
from enum import Enum
from rclpy.duration import Duration
from nav_msgs.msg import Odometry
import math


class COLOR():
    RED = '\033[91m'
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    BLUE = '\033[94m'
    MAGENTA = '\033[95m'
    CYAN = '\033[96m'
    END = '\033[0m'

class State(Enum):
    IDLE = 0
    MOVE = 90
    FINISH = 99

class ElevatorTask(Node):
    def __init__(self):
        super().__init__('elevator_task_node')

        self.color = COLOR()
        # self.human_model = YOLO('src/image_processing/image_processing/yolo11n_ncnn_model', task='detect')

        self.state_sub = self.create_subscription(
            Int32,
            'robot_state',
            self.state_callback,
            10
        )

        self.state_pub = self.create_publisher(
            Int32,
            'robot_state',
            10
        )

        self.video_pub = self.create_publisher(
            Image,
            '/task_image_processed',
            10
        )

        self.video_sub = self.create_subscription(
            CompressedImage,
            '/robot_cam/image_raw/compressed',
            self.cam_callback,
            qos_profile_sensor_data
        )

        self.cmd_vel_pub = self.create_publisher(
            Twist,
            '/cmd_vel_command',
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.timer = self.create_timer(
            0.1,
            self.main_loop
        )

        self.bridge = CvBridge()
        self.ap_detector = Detector(families='tag36h11')

        # --- State Variable ---
        self.state = State.IDLE
        self.state_in = 0
        self.start_flow = 1
        
        # --- Global Variable ---
        self.TARGET_CLASS = 0
        self.lidar_min_dist = None
        self.human_detected = False
        self.current_pose = None
        self.start_pose = None
        self.target_id = 0
        self.tag_detected = False

        self.get_logger().info(self.color.GREEN + "Kick Starter Node Started!" + self.color.END)

    def odom_callback(self ,msg):
        self.current_pose = msg.pose.pose.position

 

    def cam_callback(self, msg):

        frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        fx = 500.0
        fy = 500.0
        cx = 320.0
        cy = 240.0
        camera_params = (fx, fy, cx, cy)
        tag_size = 0.11
        center_img = (256, 256)


        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if self.target_id is None:
            return

        results = self.ap_detector.detect(gray,
                                            estimate_tag_pose=True,
                                            camera_params=camera_params,
                                            tag_size=tag_size
                                            )

        r = next((tag for tag in results if tag.tag_id == self.target_id), None)

        if r:
            (ptA, ptB, ptC, ptD) = r.corners
            ptA = (int(ptA[0]), int(ptA[1]))
            ptB = (int(ptB[0]), int(ptB[1]))
            ptC = (int(ptC[0]), int(ptC[1]))
            ptD = (int(ptD[0]), int(ptD[1]))

            curr_x = float(r.pose_t[0]) # left/right error
            curr_z = float(r.pose_t[2]) # Distance error
            self.tag_distance = curr_z

            cv2.line(frame, ptA, ptB, (0, 0, 255), 2)
            cv2.line(frame, ptB, ptC, (0, 0, 255), 2)
            cv2.line(frame, ptC, ptD, (0, 0, 255), 2)
            cv2.line(frame, ptD, ptA, (0, 0, 255), 2)


            cX, cY = int(r.center[0]), int(r.center[1])

            # self.get_logger().info(self.color.YELLOW + f"Detected Tag ID: {r.tag_id} at Pixel: {cX}, {cY}" + self.color.END)
            # self.get_logger().info(self.color.YELLOW + f"L/R error: {curr_x} | Distance error: {curr_z}" + self.color.END)

            cv2.circle(frame, 
                        (cX,cY), 
                        2, 
                        (0, 255, 0), 
                        -1
                        )

            cv2.putText(frame, 
                        f"ID: {r.tag_id}", 
                        (cX, cY - (10 + (int(ptA[1]) - cY))),
                        cv2.FONT_HERSHEY_SIMPLEX, 
                        0.5, 
                        (0, 255, 0), 
                        2
                        )

            if self.target_id == 0 and curr_z < 0.8:
                self.tag_detected = True
        else:
            self.tag_detected = False
            # self.get_logger().warn("No tag detected")

        

        cv2.drawMarker(frame, center_img, (255, 0, 0), cv2.MARKER_CROSS, 20, 2)


        processed_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        self.video_pub.publish(processed_msg)


    def state_callback(self, msg):
        self.state_in = msg.data

    def state_publish(self, send_data):

        if type(send_data) is not int:
            self.get_logger().error("Invalid state publish type!")
            return 

        state_out = Int32()
        state_out.data = send_data
        self.state_pub.publish(state_out)

    def get_distance_traveled(self):
        if self.start_pose is None or self.current_pose is None:
            return 0.0
        
        # Euclidean distance: sqrt((x2-x1)^2 + (y2-y1)^2)
        dx = self.current_pose.x - self.start_pose.x
        dy = self.current_pose.y - self.start_pose.y
        return math.sqrt(dx**2 + dy**2)

    def main_loop(self):
        

        if self.state == State.IDLE:
            # --- State Idle Wait For Start ---
            self.get_logger().info(self.color.BLUE + "Idling..." + self.color.END)
            if self.start_flow == 1:
                self.state = State.MOVE
                self.start_flow = 0
        
        elif self.state == State.MOVE:
            self.get_logger().info(self.color.CYAN + "Moving..." + self.color.END)
            if self.start_pose is None:
                    self.start_pose = self.current_pose

            distance_moved = self.get_distance_traveled()

            if self.tag_detected:
                self.cmd_vel_pub.publish(Twist())
                self.state_publish(2)
            else:

                if distance_moved < 2.0:
                    move_msg = Twist()
                    move_msg.linear.x = 0.2
                    self.cmd_vel_pub.publish(move_msg)
                else:
                    self.cmd_vel_pub.publish(Twist()) # Stop
                    self.start_pose = None
                    self.state_publish(2)
                    self.state = State.IDLE                    

def main(args=None):
    rclpy.init(args=args)
    node = ElevatorTask()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()