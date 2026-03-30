import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Int32, String
import math
import threading
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import yaml
from nav2_msgs.srv import LoadMap
from enum import Enum
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy

class State(Enum):
    IDLE = 0
    START = 1
    NAVIGATING = 2
    APPORCH_ELEVATOR = 3
    USE_ELEVATOR = 4
    WAIT = 99

class COLOR():
    RED = '\033[91m'
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    BLUE = '\033[94m'
    MAGENTA = '\033[95m'
    CYAN = '\033[96m'
    END = '\033[0m'

class Command(Node):
    def __init__(self):
        super().__init__('Command_Terminal')

        qos_profile = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.color = COLOR()
        self.get_logger().info(self.color.GREEN + "Robot Command Terminal" + self.color.END)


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

        # ---------------------

        self.target_floor_pub = self.create_publisher(
            Int32,
            'target_floor',
            10
        )

        self.current_floor_sub = self.create_subscription(
            Int32,
            'current_floor',
            self.floor_callback,
            10
        )

        self.timer = self.create_timer(0.1, self.Sequence_loop)

        self.floor_datas = ['floor_1', 'floor_2', 'floor_3']
        self.point_datas = [
            ['home_point_1', 'home_point_2', 'home_point_3'],
            ['elevator1', 'elevator2', 'elevator3']
            ]

        self.map_files = {
            1: 'src/main_system/maps/floor_1.yaml',
            2: 'src/main_system/maps/floor_2.yaml',
            3: 'src/main_system/maps/floor_3.yaml'
        }

        self.waypoints = self.load_waypoints('src/main_system/config/waypoints.yaml')
        self.arrival_goal = threading.Event()
        self.nav = BasicNavigator()
        self.nav.waitUntilNav2Active()

        self.robot_state = State.IDLE
        self.state_in = None
        
        self.target_floor = None
        self.current_floor = 1
        self.start_flow = 0

        self.arrival_goal.set()


        # self.input_thread = threading.Thread(target=self.get_user_input)
        # self.input_thread.daemon = True
        # self.input_thread.start()

    def state_publish(self, send_data):
        if type(send_data) is not int:
            self.get_logger().error("Invalid state publish type!")
            return 

        state_out = Int32()
        state_out.data = send_data
        self.state_pub.publish(state_out)

    def load_waypoints(self, file_path):
        try:
            with open(file_path, 'r') as f:
                return yaml.safe_load(f)['points']
        except FileNotFoundError:
            self.get_logger().error(f"File {file_path} not found!")
            return None

    def create_pose(self, data):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.nav.get_clock().now().to_msg()
        pose.pose.position.x = data['x']
        pose.pose.position.y = data['y']
        pose.pose.orientation.z = data['z_orient']
        pose.pose.orientation.w = data['w_orient']
        return pose

    def floor_callback(self, msg):
        # self.current_floor = msg.data
        return

    def state_callback(self, msg):
        self.state_in = msg.data
        if self.state_in == 13:
            self.get_logger().info(self.color.GREEN + "Start!" + self.color.END)
            self.current_floor = 3
            self.arrival_goal.clear()
            self.target_floor = 3
            self.start_flow = 1

    def get_user_input(self):
        """
            Function to receive input command from user
        """
        while rclpy.ok():
            self.arrival_goal.wait()
            command = input(self.color.BLUE + "Select Target Floor (1-3): " + self.color.END)

            if command in ['1', '2', '3']:
                self.target_floor = int(command)

                self.arrival_goal.clear()

                msg = Int32()
                msg.data = self.target_floor
                self.start_flow = 1
                self.get_logger().info(self.color.YELLOW + f"Target set to Floor {self.target_floor}" + self.color.END)

                self.target_floor_pub.publish(msg)
            else:
                self.get_logger().error("Invalid input.")

    def switch_floor_map(self, floor_number):
        map_path = self.map_files.get(floor_number)
        if map_path:
            self.nav.changeMap(map_path)
        else:
            self.get_logger().error(f"No map file found for floor {floor_number}")



    def Sequence_loop(self):
        if self.current_floor is None or self.target_floor is None:
            return

        if self.robot_state == State.IDLE:
            self.get_logger().info(self.color.CYAN + "Idling" + self.color.END)
            if self.start_flow == 1:
                if self.state_in == 13:
                    self.get_logger().info(self.color.YELLOW + f"Target set to Floor {self.target_floor}" + self.color.END)
                else:
                    self.state_publish(1)
                self.robot_state = State.START
                self.start_flow = 0
        # --- PHASE 1: START MOVING ---
        elif self.robot_state == State.START:
            self.switch_floor_map(self.current_floor)
            if self.current_floor == self.target_floor:
                # Same floor: Target is Home Point
                goal_data = self.waypoints[self.floor_datas[self.target_floor-1]][self.point_datas[0][self.target_floor-1]]
                self.get_logger().info(self.color.CYAN + "Moving to Target..." + self.color.END)
            else:
                # Different floor: Target is Elevator
                goal_data = self.waypoints[self.floor_datas[self.current_floor-1]][self.point_datas[1][self.current_floor-1]]
                self.get_logger().info(self.color.CYAN + "Moving to Elevator..." + self.color.END)

            # Always set state to NAVIGATING when moving
            
            goal_pose = self.create_pose(goal_data)
            self.nav.goToPose(goal_pose)
            self.robot_state = State.NAVIGATING
            
            return

        # --- PHASE 2: MONITOR MOVEMENT ---
        elif self.robot_state == State.NAVIGATING:
            if not self.nav.isTaskComplete():
                return
            
            result = self.nav.getResult()
            if result == TaskResult.SUCCEEDED:
                # DECISION: Where did we just arrive?
                if self.current_floor != self.target_floor:
                    # We arrived at the elevator, now we must wait
                    self.get_logger().info(self.color.MAGENTA + "Arrived at Elevator." + self.color.END)
                    self.robot_state = State.APPORCH_ELEVATOR
                    
                    
                else:
                    # We arrived at the final home point
                    self.get_logger().info(self.color.GREEN + "Arrived at Destination!" + self.color.END)
                    self.target_floor = NoneAPPORCH_ELEVATOR
                    self.arrival_goal.set()
                    self.robot_state = State.IDLE
            else:
                self.get_logger().error("Navigation failed.")
                self.arrival_goal.set()
                self.robot_state =  State.IDLE

        # --- PHASE 3: WAIT AT ELEVATOR ---
        elif self.robot_state == State.APPORCH_ELEVATOR:
            self.state_publish(2)
            self.robot_state =  State.IDLE


        
                



def main(args=None):
    rclpy.init(args=args)
    node = Command()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()