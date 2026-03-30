#!/usr/bin/env python3
import os
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import Int32MultiArray, Int32
from cv_bridge import CvBridge
import cv2
from pupil_apriltags import Detector
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from enum import Enum

class State(Enum):
    IDLE = 0
    START = 1
    FINISH = 11


class COLOR():
    RED = '\033[91m'
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    BLUE = '\033[94m'
    MAGENTA = '\033[95m'
    CYAN = '\033[96m'
    END = '\033[0m'

class AprilTag(Node):
    def __init__(self):
        super().__init__('apriltag_aligner')

        self.video_pub = self.create_publisher(
            Image,
            '/ap_tag_image_processed',
            10
        )

        self.video_sub = self.create_subscription(
            CompressedImage,
            '/robot_cam/image_raw/compressed',
            self.main_loop,
            qos_profile_sensor_data
        )

        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel_command',
            10
        )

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

        self.color = COLOR()

        self.bridge = CvBridge()

        self.ap_detector = Detector(families='tag36h11')

        self.robot_state = State.IDLE
        self.state_in = 0
        self.state_flow = 0

        self.target_id = None

        # --- Variable ---
        self.TARGET_DIST_1 = 0.43
        self.TARGET_DIST_2 = 0.7
        self.TARGET_DIST_3 = 0.348
        self.TARGET_DIST_4 = 0.19
        self.x_error_threshold = 0.03
        self.x_errpr_threshold2 = 0.1
        self.Kp_linear = 0.5 # 0.05
        self.Kp_angular = 0.1 # No load 0.001
        self.OFFSET_X = 0.23
        self.OFFSET_X2 = 0.1



        # --- ---

        self.get_logger().info(self.color.GREEN + "April Tag Detector Node Started." + self.color.END)

    def state_callback(self, msg):
        self.state_in = msg.data
        if self.state_in == 2 and self.robot_state == State.IDLE:
            # --- Align elevator button
            self.target_id = 0
            self.state_flow = 1
        elif self.state_in == 5 and self.robot_state == State.IDLE:
            # --- Align to enter ---
            self.target_id = 0
            self.state_flow = 1
        elif self.state_in == 7 and self.robot_state == State.IDLE:
            # --- Align to center of elevator ---
            self.target_id = 1
            self.state_flow = 1
        elif self.state_in == 9 and self.robot_state == State.IDLE:
            # --- Align to inner elevator button ---
            self.target_id = 2
            self.state_flow = 1

    def state_publish(self, send_data):

        if type(send_data) is not int:
            self.get_logger().error("Invalid state publish type!")
            return 

        state_out = Int32()
        state_out.data = send_data
        self.state_pub.publish(state_out)

    def main_loop(self, msg):
        center_img = (int(640/2), int(480/2))
        frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        cv2.drawMarker(frame, center_img, (255, 0, 0), cv2.MARKER_CROSS, 20, 2)
        fx = 500.0
        fy = 500.0
        cx = 320.0
        cy = 240.0
        camera_params = (fx, fy, cx, cy)
        tag_size = 0.11 # 0.053

        if self.robot_state == State.IDLE:
            self.get_logger().info(self.color.YELLOW + "Idling..." + self.color.END)
            if self.state_flow == 1:
                self.get_logger().info(self.color.GREEN + "Start Taging..." + self.color.END)
                self.robot_state = State.START
                self.state_flow = 0

        elif self.robot_state == State.START:

            if self.target_id is None:
                return

            results = self.ap_detector.detect(gray,
                                            estimate_tag_pose=True,
                                            camera_params=camera_params,
                                            tag_size=tag_size
                                            )


            r = next((tag for tag in results if tag.tag_id == self.target_id), None)

            if r is not None:

                (ptA, ptB, ptC, ptD) = r.corners
                ptA = (int(ptA[0]), int(ptA[1]))
                ptB = (int(ptB[0]), int(ptB[1]))
                ptC = (int(ptC[0]), int(ptC[1]))
                ptD = (int(ptD[0]), int(ptD[1]))

                curr_x = float(r.pose_t[0]) # left/right error
                curr_z = float(r.pose_t[2]) # Distance error

                
                if self.state_in == 5:
                    lateral_error = curr_x - self.OFFSET_X
                    distance_error = curr_z - self.TARGET_DIST_2
                elif self.state_in == 2:
                    lateral_error = curr_x
                    distance_error = curr_z - self.TARGET_DIST_1
                elif self.state_in == 7:
                    lateral_error = curr_x
                    distance_error = curr_z - self.TARGET_DIST_3
                elif self.state_in == 9:
                    lateral_error = curr_x
                    distance_error = curr_z - self.TARGET_DIST_4
                else:
                    lateral_error = curr_x


                drive_msg = Twist()
                if abs(lateral_error) > self.x_errpr_threshold2:
                    drive_msg.angular.z = -self.Kp_angular * lateral_error
                    self.get_logger().info(self.color.CYAN + "Rotating..." + self.color.END)
                elif abs(lateral_error) > self.x_error_threshold:
                    drive_msg.angular.z = -0.0001 * lateral_error 
                    self.get_logger().info(self.color.CYAN + "Slow_Rotating..." + self.color.END)
                else:
                    drive_msg.angular.z = 0.0
                    if distance_error > 0.02:
                        self.get_logger().info(self.color.CYAN + "Drive..." + self.color.END)
                        drive_msg.linear.x = self.Kp_linear * distance_error
                    else:
                        drive_msg.linear.x = 0.0
                        self.robot_state = State.FINISH
                        

                cv2.line(frame, ptA, ptB, (0, 0, 255), 2)
                cv2.line(frame, ptB, ptC, (0, 0, 255), 2)
                cv2.line(frame, ptC, ptD, (0, 0, 255), 2)
                cv2.line(frame, ptD, ptA, (0, 0, 255), 2)


                cX, cY = int(r.center[0]), int(r.center[1])

                # self.get_logger().info(self.color.YELLOW + f"Detected Tag ID: {r.tag_id} at Pixel: {cX}, {cY}" + self.color.END)
                self.get_logger().info(self.color.YELLOW + f"L/R error: {curr_x} | Distance error: {curr_z}" + self.color.END)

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
                self.cmd_pub.publish(drive_msg)

        elif self.robot_state == State.FINISH:
            self.get_logger().info(self.color.GREEN + "Robot Aligned" + self.color.END)
            if self.state_in == 2:
                self.state_publish(3)
            elif self.state_in == 5:
                self.state_publish(6)
            elif self.state_in == 7:
                self.state_publish(8)
            elif self.state_in == 9:
                self.state_publish(10)
                
            self.robot_state = State.IDLE

        processed_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        self.video_pub.publish(processed_msg)
        
        

def main(args=None):
    rclpy.init(args=args)
    node = AprilTag()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()