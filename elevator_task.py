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
from ultralytics import YOLO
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
    CHECK = 1
    ENTER = 2
    ALIGN = 3
    ROTATE = 4
    ALIGN2 = 5
    EXIT = 6
    FINISH = 7

class ElevatorTask(Node):
    def __init__(self):
        super().__init__('elevator_task_node')

        self.color = COLOR()
        self.human_model = YOLO('src/image_processing/image_processing/yolo11n_ncnn_model', task='detect')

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

        self.lidar_sub = self.create_subscription(
            LaserScan,
            '/filtered_scan',
            self.lidar_callback,
            10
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
        self.start_flow = 0
        
        # --- Global Variable ---
        self.TARGET_CLASS = 0
        self.lidar_min_dist = None
        self.human_detected = False
        self.current_pose = None
        self.start_pose = None
        self.target_id = None
        self.inner_id = 1 # <----------------------------------------------------------- Change ID
        self.inner_btn_id = 2  # <-------------------------------------------------------------- Change ID
        self.inner_tag_detected = False
        self.inner_btn_tag_detected = False
        self.tag_distance = None
        self.Inner_tag_dist = 0.5 # <---------------------------------------------------------------- Change Distance
        self.tag_2_counter = 0

        self.get_logger().info(self.color.GREEN + "Elevator Task Node Started!" + self.color.END)

    def odom_callback(self ,msg):
        self.current_pose = msg.pose.pose.position

    def lidar_callback(self, msg):
        ranges = list(msg.ranges)
        
        self.sweep_angle = [
            [-20, 20]
        ]
        
        angle_min = msg.angle_min
        angle_inc = msg.angle_increment

        front_distance = []
        out_of_range_count = 0
        total_sweep_points = 0

        for i in range(len(ranges)):
            
            angle_rad = angle_min + (i * angle_inc) # 1. Get angle in RADIANS (Standard ROS ranges from -3.14 to +3.14)
            angle_deg = angle_rad * (180.0 / math.pi) # 2. Convert to DEGREES (-180 to 180)

            for start_deg, end_deg in self.sweep_angle:
                if start_deg <= angle_deg <= end_deg: # Check if angle falls between start and end
                    total_sweep_points += 1
                    dist = ranges[i]

                    if math.isinf(dist) or dist >= msg.range_max or dist > 11.9:
                        out_of_range_count += 1

                    elif msg.range_min < dist < msg.range_max:
                        front_distance.append(dist)
                        # self.get_logger().info(self.color.YELLOW + f"Angle {angle_deg}:" + self.color.END + self.color.CYAN + f"{dist:.2f} m" + self.color.END)

        if total_sweep_points > 0:
            clear_ratio = out_of_range_count / total_sweep_points

            if clear_ratio > 0.9:
                self.lidar_min_dist = 99.9
            elif front_distance:
                self.lidar_min_dist = min(front_distance)
            else:
                self.get_logger().error("Lidar scan error!!!")
                self.lidar_min_dist = 0.0
            
            # self.get_logger().info(self.color.YELLOW + f"Closet Distance: {self.lidar_min_dist:.2f} m" + self.color.END)

    def cam_callback(self, msg):

        frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        fx = 500.0
        fy = 500.0
        cx = 320.0
        cy = 240.0
        camera_params = (fx, fy, cx, cy)
        tag_size = 0.11
        center_img = (int(640/2), int(480/2))
        

        self.human_detected = False

        if self.state == State.CHECK:
            h_results = self.human_model.predict(
                            source=frame,
                            save=False,
                            conf=0.7,
                            verbose=False
            )

            if h_results[0].boxes:
                self.human_detected = any(int(box.cls[0]) == self.TARGET_CLASS for box in h_results[0].boxes)
            frame = h_results[0].plot()

        elif self.state in [State.ENTER, State.ROTATE]:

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

                if self.target_id == self.inner_id:
                    self.inner_tag_detected = True
                    self.get_logger().info(self.color.YELLOW + "Detected tag inside elevator!" + self.color.END)
                elif self.target_id == self.inner_btn_id:
                    self.get_logger().info(self.color.YELLOW + "Detected tag inside elevator button!" + self.color.END)
                    self.inner_btn_tag_detected = True
            else:
                self.inner_tag_detected = False
                self.inner_btn_tag_detected = False
                # self.get_logger().warn("No tag detected")

        

        cv2.drawMarker(frame, center_img, (255, 0, 0), cv2.MARKER_CROSS, 20, 2)


        processed_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        self.video_pub.publish(processed_msg)


    def state_callback(self, msg):
        self.state_in = msg.data
        if self.state_in == 6 and self.state == State.IDLE:
            self.start_flow = 1
            self.target_id = self.inner_id
        elif self.state_in == 99 and self.state == State.IDLE:
            self.start_flow = 1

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
                if self.state_in == 99:
                    self.state = State.EXIT
                else:
                    self.state = State.CHECK
                self.start_flow = 0
        
        elif self.state == State.CHECK:
            # --- State Check Human ---
            self.get_logger().info(self.color.YELLOW + "Checking..." + self.color.END)
       
            if self.lidar_min_dist is None or self.current_pose is None:
                self.get_logger().error("Lidar or Pose is error!")
                return
            
            if self.lidar_min_dist < 0.5: # Default 1.5
                self.get_logger().info("Doors still closed/opening. Holding position.")
                self.cmd_vel_pub.publish(Twist()) # Stay still
                return # Exit the function and wait for the next loop/callback

            if self.human_detected:
                # if self.start_pose is None:
                #     self.start_pose = self.current_pose
                #     self.get_logger().info(self.color.RED + "Human detected! Backing up 0.75m..." + self.color.END)
                
                # distance_moved = self.get_distance_traveled()

                # if distance_moved < 1.0:
                #     move_msg = Twist()
                #     move_msg.linear.x = -0.15
                #     self.cmd_vel_pub.publish(move_msg)
                # else:
                #     self.cmd_vel_pub.publish(Twist()) # Stop
                #     self.start_pose = None
                #     self.human_detected = False
                #     return
                self.state = State.ENTER
            else:
                self.state = State.ENTER

        elif self.state == State.ENTER:
            # --- State Enter Elevator ---
            self.get_logger().info(self.color.CYAN + "Entering..." + self.color.END)
            if self.inner_tag_detected:
                if self.tag_distance > self.Inner_tag_dist:
                    move_msg = Twist()
                    self.get_logger().info(self.color.YELLOW + "Move into elevator!" + self.color.END)
                    if (self.tag_distance - self.Inner_tag_dist) < 0.6:
                        move_msg.linear.x = 0.1
                    else:
                        move_msg.linear.x = 0.3
                    self.cmd_vel_pub.publish(move_msg)
                else:
                    # 2. TARGET REACHED: FORCE STOP
                    stop_msg = Twist()
                    stop_msg.linear.x = 0.0
                    stop_msg.angular.z = 0.0
                    self.cmd_vel_pub.publish(stop_msg)
                    
                    self.get_logger().info(self.color.GREEN + "STOPPED! Threshold reached." + self.color.END)
                    
                    # 3. PREPARE NEXT STATE
                    self.target_id = self.inner_btn_id
                    self.inner_tag_detected = False
                    self.state_publish(7)
                    self.state = State.ALIGN
            else:
                self.cmd_vel_pub.publish(Twist())

        elif self.state == State.ALIGN:
            self.get_logger().info(self.color.CYAN + "Aligning Tag..." + self.color.END)
            if self.state_in == 8:
                self.state = State.ROTATE

        elif self.state == State.ROTATE:
            move_msg = Twist()
            if self.inner_btn_tag_detected:
                self.tag_2_counter += 1
                self.get_logger().info(f"Tag 2 candidate detected... frame {self.tag_2_counter}")
                
                if self.tag_2_counter > 10:  # Must see it for ~1 seconds (at 10Hz)
                    move_msg.angular.z = 0.0
                    self.state_publish(9)
                    self.state = State.ALIGN2
                    self.tag_2_counter = 0
                    self.cmd_vel_pub.publish(move_msg)
                else:
                    # Keep rotating slowly while "verifying" the tag
                    move_msg.angular.z = -0.4
                    self.cmd_vel_pub.publish(move_msg)
            else:
                self.tag_2_counter = 0 # Reset if we lose the tag
                move_msg.angular.z = -0.4
                self.cmd_vel_pub.publish(move_msg)
            
            

        elif self.state == State.ALIGN2:
            self.get_logger().info(self.color.CYAN + "Aligning with inner elevator buttton..." + self.color.END)
            if self.state_in == 12:
                self.state = State.EXIT

        elif self.state == State.EXIT:
            # --- State Wait And Exit The Elevator ---
            self.get_logger().info(self.color.CYAN + "Exiting..." + self.color.END)

            if self.lidar_min_dist is None or self.current_pose is None:
                self.get_logger().error("Lidar or Pose is error!")
                return

            if self.lidar_min_dist < 1.5:
                self.get_logger().info("Doors still closed/opening. Holding position.")
                self.cmd_vel_pub.publish(Twist()) # Stay still
                return # Exit the function and wait for the next loop/callback

            if self.human_detected:
                self.cmd_vel_pub.publish(Twist())
            else:

                if self.start_pose is None:
                        self.start_pose = self.current_pose

                distance_moved = self.get_distance_traveled()

                if distance_moved < 5.0:
                    move_msg = Twist()
                    move_msg.linear.x = 0.3
                    self.cmd_vel_pub.publish(move_msg)
                else:
                    self.cmd_vel_pub.publish(Twist()) # Stop
                    self.start_pose = None
                    self.state_publish(13)
                    self.state = State.IDLE
                        

def main(args=None):
    rclpy.init(args=args)
    node = ElevatorTask()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()