import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import Int32MultiArray, Int32
from cv_bridge import CvBridge
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
import cv2
from ultralytics import YOLO
from geometry_msgs.msg import Twist
import math

class COLOR():
    RED = '\033[91m'
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    BLUE = '\033[94m'
    MAGENTA = '\033[95m'
    CYAN = '\033[96m'
    END = '\033[0m'

class RobotDetect(Node):
    def __init__(self):
        super().__init__('robot_image_processing')

        # self.model = YOLO('src/image_processing/image_processing/elevator_best_ncnn_model', task='detect')
        self.human_model = YOLO('src/image_processing/image_processing/yolo11n_ncnn_model', task='detect')

        self.state_sub = self.create_subscription(
            Int32,
            '/robot_state',
            self.state_callback,
            10
        )

        self.state_pub = self.create_publisher(
            Int32,
            '/robot_state',
            10
        )
    
        self.video_pub = self.create_publisher(
            Image,
            '/robot_image_processed',
            10
        )

        self.video_sub = self.create_subscription(
            CompressedImage,
            '/robot_cam/image_raw/compressed',
            self.main_loop,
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

        self.cmd_emergency_pub = self.create_publisher(
            Twist,
            '/cmd_vel_emergency',
            10
        )

        self.bridge = CvBridge()

        # self.timer = self.create_timer(
        #     0.1,
        #     self.main_loop
        # )

        self.color = COLOR()

        # --- Global Variable ---
        self.SAFETY_DISTANCE = 1.0 # meters
        self.OBSTACLE_DETECTED = False


        # --- State Variable ---
        self.state_in = 0


        self.TARGET_CLASS = 0
        self.IMG_SIZE = 512
        self.CENTER = self.IMG_SIZE  // 2
        
        self.get_logger().info(self.color.GREEN + "Navigation Detect Node Started." + self.color.END)

    def state_callback(self, msg):
        self.state_in = msg.data
        

    def stop_robot(self):
        command = Twist()
        command.linear.x = 0.0
        command.linear.y = 0.0
        command.angular.z = 0.0
        self.cmd_emergency_pub.publish(command)
        # self.get_logger().info(self.color.RED + "Emergency Stop: Human in path!" + self.color.END)

    def lidar_callback(self, msg):
        ranges = list(msg.ranges)

        self.OBSTACLE_DETECTED = False
        
        self.sweep_angle = [
            [-40, 40]
        ]
        
        angle_min = msg.angle_min
        angle_inc = msg.angle_increment

        front_distance = []

        for i in range(len(ranges)):
            
            angle_rad = angle_min + (i * angle_inc) # 1. Get angle in RADIANS (Standard ROS ranges from -3.14 to +3.14)
            angle_deg = angle_rad * (180.0 / math.pi) # 2. Convert to DEGREES (-180 to 180)

            # 3. Check against cutoff list
            # We NO LONGER need to add 360. We use the raw negative values.
            for start_deg, end_deg in self.sweep_angle:
                
                if start_deg <= angle_deg <= end_deg: # Check if angle falls between start and end
                    dist = ranges[i]

                    if msg.range_min < dist < msg.range_max:
                        front_distance.append(dist)
                        # self.get_logger().info(self.color.YELLOW + f"Angle {angle_deg}:" + self.color.END + self.color.CYAN + f"{dist:.2f} m" + self.color.END)

        if front_distance:
            min_dist = min(front_distance)
            self.get_logger().info(self.color.YELLOW + f"Closet Distance: {min_dist:.2f} m" + self.color.END)

            if min_dist < self.SAFETY_DISTANCE:
                self.OBSTACLE_DETECTED = True
                self.get_logger().info(self.color.RED + f"STOP! Object detected at {min_dist} m" + self.color.END)
                    
        self.get_logger().info("--------------------------------------------")

        

    def debug(self, msg):
        """
            Debug function to print all LIDAR data points.
        """
        for j in range(len(msg.ranges)):
            self.get_logger().info(f"Data {j} : {msg.ranges[j]}")
        self.get_logger().info("--------------------------------------------")

    def main_loop(self, msg):
        frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        
        # --- Put code here ---
        if self.TARGET_CLASS is None:
            self.get_logger().error("No class to be detect!")
            return

        # results = self.model.predict(
        #     source=frame,
        #     save=False,
        #     conf=0.6,
        #     verbose=False
        # )

        h_results = self.human_model.predict(
                            source=frame,
                            save=False,
                            conf=0.7,
                            verbose=False
        )

        center_img = (256, 256)
        # annotated_frame = results[0].plot()
        annotated_frame = h_results[0].plot()

        human_detected = False
        


        cv2.drawMarker(annotated_frame, center_img, (255, 0, 0), cv2.MARKER_CROSS, 20, 2)
        # for result in results:
        #         for box in result.boxes:
        #             class_id = int(box.cls[0])
        #             if class_id == self.TARGET_CLASS:
        #                 x, y, w, h = box.xywh[0].tolist()

        #                 target_center = (int(x), int(y))

        #                 cv2.arrowedLine(
        #                     annotated_frame,
        #                     self.CENTER,
        #                     target_center,
        #                     (0, 0, 255),
        #                     2,
        #                     tipLength = 0.2
        #                 )


        #                 err_x = x - 256
        #                 err_y = -(y - 256)

        for h_r in h_results:
            for box in h_r.boxes:
                class_id = int(box.cls[0])

                if class_id == self.TARGET_CLASS:
                    human_detected = True

                    
        if human_detected and self.OBSTACLE_DETECTED:
            self.stop_robot()
            cv2.putText(
                        annotated_frame, 
                        "HUMAN DETECTED - STOPPING", 
                        (50, 50), 
                        cv2.FONT_HERSHEY_SIMPLEX, 
                        1, 
                        (0, 0, 255), 
                        3
                        )
        
        # --- End code ---
        # cv2.putText(frame, 'PROCESSED', (10, 30), cv2.FONT_HERSHEY_SIMPLEX,1,(0,0,255),2)
        processed_msg = self.bridge.cv2_to_imgmsg(annotated_frame, encoding='bgr8')
        self.video_pub.publish(processed_msg)
        
def main(args=None):
    rclpy.init(args=args)
    node = RobotDetect()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()