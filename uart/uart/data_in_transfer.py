import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32, Float32
import math

class COLOR():
    RED = '\033[91m'
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    BLUE = '\033[94m'
    MAGENTA = '\033[95m'
    CYAN = '\033[96m'
    END = '\033[0m'

class DataProcessorNode(Node):
    def __init__(self):
        super().__init__('data_processor_node')

        self.subscription = self.create_subscription(
            Float32MultiArray,
            'uart_receive_data',
            self.data_callback,
            10
        )

        self.cmd_subscription = self.create_subscription(
            Float32MultiArray,
            'processed_cmd',
            self.cmd_callback,
            10
        )

        self.physical_publish = self.create_publisher(
            Float32MultiArray,
            'physical_data',
            10
        )

        self.cur_floor_pub = self.create_publisher(
            Float32,
            'current_floor',
            10
        )

        self.arm_cmd_sub = self.create_subscription(
            Float32MultiArray,
            'arm_command',
            self.arm_cmd_callback,
            10
        )

        self.arm_feedback_pub = self.create_publisher(
            Float32MultiArray,
            'arm_feedback',
            10
        )

        self.cmd_data_publish = self.create_publisher(
            Float32MultiArray,
            'uart_send_data',
            10
        )
        
        self.timer = self.create_timer(
            0.01,
            self.uart_sender
        )

        # --- UART Data Cache ---
        self.data1 = 0.0
        self.data2 = 0.0
        self.data3 = 0.0
        self.data4 = 0.0
        self.data5 = 0.0



        self.color = COLOR()
        self.get_logger().info(self.color.GREEN + "Data Processor Node Started." + self.color.END)

    def data_callback(self, msg):
        incoming_data = msg.data

        physical_datas = Float32MultiArray()
        physical_datas.data = [incoming_data[1], incoming_data[2], incoming_data[3]]

        current_floor = Float32()
        current_floor.data = incoming_data[4]

        arm_feedback = Float32MultiArray()
        arm_feedback.data = [incoming_data[5], incoming_data[6], incoming_data[7]]

        self.arm_feedback_pub.publish(arm_feedback)
        self.physical_publish.publish(physical_datas)

    def uart_sender(self):
        uart_data = Float32MultiArray()
        uart_data.data = [self.data1, self.data2, self.data3, self.data4, self.data5]

        self.cmd_data_publish.publish(uart_data)


    def cmd_callback(self, cmd):
        incoming_data = cmd.data

        self.data1 = incoming_data[0]
        self.data2 = incoming_data[1]


    def arm_cmd_callback(self, cmd):
        incoming_data = cmd.data

        self.data3 = incoming_data[0]
        self.data4 = incoming_data[1]
        self.data5 = incoming_data[2]



def main(args=None):
    rclpy.init(args=args)
    node = DataProcessorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
