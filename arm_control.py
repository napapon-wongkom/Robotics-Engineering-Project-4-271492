import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import Int32MultiArray, Float32MultiArray, String, Int32
from cv_bridge import CvBridge
from enum import Enum
import cv2
from ultralytics import YOLO
from rclpy.qos import qos_profile_sensor_data
import time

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
    HOME = 1
    SETTING = 2
    MOVE = 3
    PRESS = 4

class ArmDetect(Node):
    def __init__(self):
        super().__init__('arm_control_node')

        self.model = YOLO('src/image_processing/image_processing/elevator_btn_4_best_ncnn_model', task='detect')


        # --- STATE PUB/SUB --- 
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

        # --- ROS2 Communication ---

        self.video_pub = self.create_publisher(
            Image,
            '/arm_image_processed',
            qos_profile_sensor_data

        )

        self.video_sub = self.create_subscription(
            CompressedImage,
            '/arm_cam/image_raw/compressed',
            self.main_loop,
            qos_profile_sensor_data
        )

        self.arm_command_pub = self.create_publisher(
            Float32MultiArray,
            'arm_command',
            10
        )
        
        # --- ARM POSITION FEEDBACK SUBSCRIPTION ***
        self.arm_feedback_sub = self.create_subscription(
            Float32MultiArray,
            'arm_feedback',
            self.arm_feedback_callback,
            10
        )

        self.target_floor_sub = self.create_subscription(
            Int32,
            'target_floor',
            self.target_floor_callback,
            10
        )

        self.floor_sub = self.create_subscription(
            Int32,
            'current_floor',
            self.floor_callback,
            10
        )

        self.color = COLOR()
        
        self.target_floor = None
        self.current_floor = None

        # --- Arm Control Variables ---
        self.up_arm_cmd = 0.0
        self.down_arm_cmd = 0.0
        self.endeffector_cmd = 0.0


        self.home_status = 0
        self.up_step_pos = None
        self.down_step_pos = None

        self.is_centered = False
        self.pressing_start_time = None
        self.actuation_start_time = None
        self.is_pressing = False
        self.press_finished = False

        self.arm_state = State.HOME
        self.start_command = 0

        self.state_in = 0

        # --- Parameters & Constants ---
        self.TARGET_CLASS = None
        self.ERROR_THRESHOLD = 15
        self.IMG_SIZE = 512
        self.CENTER = self.IMG_SIZE  // 2
        self.PRESS_TIME = 0.5
        self.LOCKED_TIME = 1.0

        # --- Class Target ---
        self.btn_class = {0: 'btn', 1: 'btn_1', 2: 'btn_2', 3: 'btn_3', 4: 'btn_4', 5: 'btn_close', 6: 'btn_down', 7: 'btn_open', 8: 'btn_up', 9: 'btn_up_light'}
        
        ### WEBCAM Config #########################################################
        # self.cap = self.setup_camera()
        self.bridge = CvBridge()
        ############################################################################
 


        self.get_logger().info(self.color.GREEN + "Arm Image Processing Node Started." + self.color.END)

    def state_publish(self, send_data):

        if type(send_data) is not int:
            self.get_logger().error("Invalid state publish type!")
            return 

        state_out = Int32()
        state_out.data = send_data
        self.state_pub.publish(state_out)

    # def setup_camera(self):
    #     cap = cv2.VideoCapture("/dev/cam_internal", cv2.CAP_V4L2)
    #     cap.set(cv2.CAP_PROP_FRAME_WIDTH, 512)
    #     cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 512)

    #     cap.set(cv2.CAP_PROP_FPS, 30)

    #     cap.set(cv2.CAP_PROP_BRIGHTNESS, 150) 
    #     cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
    #     cap.set(cv2.CAP_PROP_EXPOSURE, 1000) #Project room:200 | RTT: 1000
    #     return cap

    def state_callback(self, msg):
        self.state_in = msg.data
        if self.state_in == 3 and self.arm_state == State.IDLE:
            self.start_command = 1
            self.TARGET_CLASS = 8
        elif self.state_in == 50 and self.arm_state == State.IDLE:
            self.start_command = 1
            self.TARGET_CLASS = 3

    def floor_callback(self, msg):
        self.current_floor = msg.data

    def target_floor_callback(self, msg):
        self.target_floor = msg.data

    def arm_feedback_callback(self, msg):
        feedback = msg.data
        self.home_status = feedback[0]
        self.down_step_pos = feedback[1]
        self.up_step_pos = feedback[2]
        
    def get_control_logic(self, target_x, target_y):
        cmd_x = 0
        cmd_y = 0

        err_x = target_x - self.CENTER
        err_y = -(target_y - self.CENTER)
        if abs(err_x) > self.ERROR_THRESHOLD:
            cmd_x = 1 if err_x > 0 else -1
        if abs(err_y) > self.ERROR_THRESHOLD:
            cmd_y = 1 if err_y > 0 else -1


        if abs(err_x) <= self.ERROR_THRESHOLD and abs(err_y) <= self.ERROR_THRESHOLD:
            if not self.is_centered:
                self.pressing_start_time = self.get_clock().now()
                self.is_centered = True
            self.arm_state = State.PRESS

        else:
            self.is_centered = False
            self.pressing_start_time = None
                
        return cmd_x, cmd_y

    def main_loop(self, msg):
        arm_cmd = Float32MultiArray()
        frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        frame = cv2.resize(frame, (512, 512))
        center_img = (256, 256)

        ########################################
        

        if frame is None:
            return

        # if ret:
            # process the frame
        results = self.model.predict(
            source=frame,
            save=False,
            conf=0.7,
            verbose=False
        )

        annotated_frame = results[0].plot()
        cv2.drawMarker(annotated_frame, center_img, (255, 0, 0), cv2.MARKER_CROSS, 20, 2)

        if self.start_command == 1 and self.arm_state == State.IDLE:
            self.arm_state = State.SETTING
            self.start_command = 0

        if self.arm_state == State.HOME:
            self.get_logger().info(self.color.CYAN + "Moving to HOME..." + self.color.END)
            self.endeffector_cmd = -1.0
            if self.home_status == 1 and self.up_step_pos == 0 and self.down_step_pos == 0:
                self.endeffector_cmd = 0.0
                self.arm_state = State.IDLE

        elif self.arm_state == State.IDLE:
            self.get_logger().info(self.color.YELLOW + "Idling..." + self.color.END)
            if self.TARGET_CLASS is None:
                return
            if self.start_command == 1:
                self.start_command = 0
                self.arm_state = State.SETTING

        elif self.arm_state == State.SETTING:
            self.get_logger().info(self.color.YELLOW + "Setting Init Position..." + self.color.END)
            if self.up_step_pos > -27000:
                self.up_arm_cmd = 1.0
            else:
                self.up_arm_cmd = 0.0
                self.arm_state = State.MOVE

        elif self.arm_state == State.MOVE:
            self.get_logger().info(self.color.YELLOW + "Moving Arm to Target..." + self.color.END)
            target_detected = False

            for box in results[0].boxes:
                if int(box.cls[0] == self.TARGET_CLASS):
                    target_detected = True

                    x, y, w, h = box.xywh[0].tolist()
                    target_center = (int(x), int(y))
                    cv2.arrowedLine(
                            annotated_frame,
                            center_img,
                            target_center,
                            (0, 0, 255),
                            2,
                            tipLength = 0.2
                        )

                    cmd_x, cmd_y = self.get_control_logic(x, y)
                    self.down_arm_cmd = float(cmd_x)
                    self.up_arm_cmd = float(cmd_y)
                
            if not target_detected:
                self.down_arm_cmd = 1.0
        
        elif self.arm_state == State.PRESS:
            self.get_logger().info(self.color.GREEN + "End effector pressing..." + self.color.END)
            now = self.get_clock().now()

            if self.actuation_start_time is None:
                if self.pressing_start_time is None:
                    self.arm_state = State.MOVE
                    return

                wait_elapsed = (now - self.pressing_start_time).nanoseconds  / 1e9 
                
                if wait_elapsed >= self.LOCKED_TIME: # Check Target Lock Time
                    self.endeffector_cmd = 1.0
                    self.actuation_start_time = now
                else:
                    self.down_arm_cmd = 0.0
                    self.up_arm_cmd = 0.0
                    self.endeffector_cmd = 0.0
            else:
                press_elapsed = (now - self.actuation_start_time).nanoseconds  / 1e9 

                if press_elapsed >= self.PRESS_TIME: # Check Actuator Hold Time
                    self.endeffector_cmd = 0.0
                    # At this point actuator pressed
                    self.actuation_start_time = None
                    self.pressing_start_time = None
                    self.is_centered = False
                    # --- To next state ---
                    if self.state_in == 3:
                        self.state_publish(4)
                    elif self.state_in == 50:
                        self.state_publish(11)
                    # --- Back to home ---
                    self.arm_state = State.HOME
                else:
                    self.endeffector_cmd = 1.0
                    self.down_arm_cmd = 0.0
                    self.up_arm_cmd = 0.0
                    

        # --- Send Command to ESP32 --- 
        arm_cmd.data = [self.down_arm_cmd, self.up_arm_cmd, self.endeffector_cmd]
        self.arm_command_pub.publish(arm_cmd)

        if annotated_frame is not None:
            processed_msg = self.bridge.cv2_to_imgmsg(annotated_frame, encoding='bgr8')
            self.video_pub.publish(processed_msg)

        
    
def main(args=None):
    rclpy.init(args=args)
    node = ArmDetect()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()