import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, String
import math
import time

class COLOR():
    RED = '\033[91m'
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    BLUE = '\033[94m'
    MAGENTA = '\033[95m'
    CYAN = '\033[96m'
    END = '\033[0m'

class Sequence_Move(Node):
    def __init__(self):
        super().__init__('sequence_move')

        self.group = ReentrantCallbackGroup()

        self.state_sub = self.create_subscription(
            Int32,
            'robot_state',
            self.state_in_callback,
            10,
            callback_group=self.group
        )

        self.state_pub = self.create_publisher(
            Int32,
            'robot_state',
            10
        )

        self.twist_pub = self.create_publisher(
            Twist, 
            'cmd_vel', 
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            'odom',
            self.odom_callback,
            10,
            callback_group=self.group
        )


        # State variables
        self.current_pose = Point()
        self.current_yaw = 0.0
        self.odom_initialized = False

        self.state_in = 0

        self.color = COLOR()
        
        self.get_logger().info(self.color.GREEN + "Sequence move Node Started!" + self.color.END)

    def state_publish(self, send_data):

        if type(send_data) is not int:
            self.get_logger().error("Invalid state publish type!")
            return 

        state_out = Int32()
        state_out.data = send_data
        self.state_pub.publish(state_out)
        
    def state_in_callback(self, msg):
        self.state_in = msg.data
        if self.state_in == 1:
            self.start_sequence()
        elif self.state_in == 4:
            self.run_sequence()
        elif self.state_in == 10:
            self.inner_rotate_alignment()
        elif self.state_in == 11:
            self.inner_sequence()

    def odom_callback(self, msg):
        self.current_pose = msg.pose.pose.position

        q = msg.pose.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)
        # self.get_logger().info(f"{self.current_yaw}")

        self.odom_initialized = True

    def move_distance(self, linear_x, target_distance):
        while not self.odom_initialized:
            rclpy.spin_once(self)

        start_pose = Point()
        start_pose.x = self.current_pose.x
        start_pose.y = self.current_pose.y

        msg = Twist()
        msg.linear.x = float(linear_x)
        self.get_logger().info(self.color.YELLOW + f"MOVING {target_distance} m..." + self.color.END)

        dist = 0.0
        rate = self.create_rate(10)
        while dist < target_distance:
            dist = math.sqrt((self.current_pose.x - start_pose.x)**2 +
                            (self.current_pose.y - start_pose.y)**2)
            self.twist_pub.publish(msg)
            time.sleep(0.05)
        self.stop_robot()

    def rotate_angle(self, speed, angle_degrees):
        while not self.odom_initialized:
            time.sleep(0.1)

        target_rad = math.radians(angle_degrees)
        start_yaw = self.current_yaw

        msg = Twist()
        msg.angular.z = float(speed) if angle_degrees > 0 else -float(speed)
        self.get_logger().info(self.color.YELLOW + f"ROTATING {angle_degrees} degree..." + self.color.END)

        relative_angle = 0.0          

        while abs(relative_angle) < abs(target_rad):
            relative_angle = self.current_yaw - start_yaw
            while relative_angle > math.pi: relative_angle -= 2*math.pi
            while relative_angle < -math.pi: relative_angle += 2*math.pi

            self.twist_pub.publish(msg)
            time.sleep(0.05)
        self.stop_robot()
        time.sleep(1.0)

    def stop_robot(self):
        self.twist_pub.publish(Twist())

    def rotate_to_absolute_yaw(self, target_yaw, speed=0.5):
        """
        Rotates the robot to a specific global orientation (in radians).
        """
        self.get_logger().info(f"Aligning to absolute yaw: {target_yaw} rad")
        
        msg = Twist()
        rate = self.create_rate(10)
        
        while rclpy.ok():
            # 1. Calculate the steering error
            error = target_yaw - self.current_yaw
            
            # 2. Normalize the error to stay within [-pi, pi]
            # This ensures the robot takes the shortest path to the target
            while error > math.pi: error -= 2 * math.pi
            while error < -math.pi: error += 2 * math.pi
            
            # 3. Check if we are close enough (tolerance of ~1 degree)
            if abs(error) < 0.02: 
                break
                
            # 4. Set rotation speed based on direction of error
            msg.angular.z = speed if error > 0 else -speed
            self.twist_pub.publish(msg)
            
            # Small sleep to let the odom_callback update current_yaw
            time.sleep(0.05)

        self.stop_robot()
        self.get_logger().info(self.color.GREEN + "Alignment Complete!" + self.color.END)

    def start_sequence(self): # For experiment only!!!
        self.get_logger().info(self.color.CYAN + "STARTING SEQUENCE" + self.color.END)
        self.move_distance(0.2,2.3)
        self.get_logger().info(self.color.GREEN + "ON TAGGING POSITION" + self.color.END)
        self.state_publish(2)

    def run_sequence(self):
        self.get_logger().info(self.color.CYAN + "STARTING SEQUENCE" + self.color.END)

        self.move_distance(-0.2, 0.6)
        self.rotate_angle(0.5,45)
        self.move_distance(0.2,0.16)
        self.rotate_angle(0.5,-50)
        # self.move_distance(0.1, 0.5)
        self.rotate_to_absolute_yaw(1.5)



        # self.rotate_angle(0.05,45)
        # self.move_distance(0.05,0.40)
        # self.rotate_angle(0.05,-38)
        self.get_logger().info(self.color.GREEN + "FINISH SEQUENCE" + self.color.END)

        self.state_publish(5)

    def inner_rotate_alignment(self):
        self.get_logger().info(self.color.CYAN + "ALIGNING..." + self.color.END)
        self.rotate_angle(0.5,3)

        self.get_logger().info(self.color.GREEN + "FINISH SEQUENCE" + self.color.END)
        self.state_publish(50)

    def inner_sequence(self):
        self.get_logger().info(self.color.CYAN + "STARTING INNER SEQUENCE" + self.color.END)
        self.rotate_angle(0.5,-20)
        self.move_distance(-0.2,0.12)
        self.rotate_angle(0.5,20)

        self.get_logger().info(self.color.GREEN + "FINISH SEQUENCE" + self.color.END)
        self.state_publish(12)


def main(args=None):
    rclpy.init(args=args)
    node = Sequence_Move()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass


    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()