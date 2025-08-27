import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
import random

class RandomValuePublisher(Node):

    def __init__(self):
        super().__init__('RandomValuePublisher')
        self.publisher_ = self.create_publisher(Int32, '/motor1/target', 10)
        timer_period = 1.5  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)

    def timer_callback(self):
        msg = Int32()
        msg.data = random.randint(301, 2999)
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publishing: "{msg.data}"')

def main(args=None):
    rclpy.init(args=args)
    minimal_publisher = RandomValuePublisher()
    rclpy.spin(minimal_publisher)
    minimal_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
