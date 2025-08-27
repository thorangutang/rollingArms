import rclpy
from rclpy.node import Node

from std_msgs.msg import Int32MultiArray
from std_msgs.msg import Float32MultiArray

from pythonosc.udp_client import SimpleUDPClient

ip = "192.168.71.133"
port = 8080

class MinimalSubscriber(Node):

    def __init__(self):
        super().__init__('minimal_subscriber')
        self.client = SimpleUDPClient(ip, port)

        # Subscription to /ros_osc/filter
        self.subscription_filter = self.create_subscription(
            Float32MultiArray,
            '/ros_osc/filter',
            self.listener_callback_filter,
            10)
        self.subscription_filter  # prevent unused variable warning

        # Subscription to /ros_osc/gain
        self.subscription_gain = self.create_subscription(
            Float32MultiArray,
            '/ros_osc/gain',
            self.listener_callback_gain,
            10)
        self.subscription_gain  # prevent unused variable warning
        
        # Subscription to /ros_osc/foo
        self.subscription_foo = self.create_subscription(
            Float32MultiArray,
            '/ros_osc/foo',
            self.listener_callback_foo,
            10)
        self.subscription_foo  # prevent unused variable warning

        # Subscription to /ros_osc/fooBar
        self.subscription_fooBar = self.create_subscription(
            Float32MultiArray,
            '/ros_osc/fooBar',
            self.listener_callback_fooBar,
            10)
        self.subscription_fooBar  # prevent unused variable warning

    def listener_callback_filter(self, msg):
        osc_address = "/ros_osc/filter"
        self.client.send_message(osc_address, msg.data) 
        self.get_logger().info(f'1 Received message for OSC address {osc_address}: "{msg.data}"')

    def listener_callback_gain(self, msg):
        osc_address = "/ros_osc/gain"
        self.client.send_message(osc_address, msg.data) 
        self.get_logger().info(f'2 Received message for OSC address {osc_address}: "{msg.data}"')

    def listener_callback_foo(self, msg):
        osc_address = "/ros_osc/foo"
        self.client.send_message(osc_address, msg.data) 
        self.get_logger().info(f'3 Received message for OSC address {osc_address}: "{msg.data}"')

    def listener_callback_fooBar(self, msg):
        osc_address = "/ros_osc/fooBar"
        self.client.send_message(osc_address, msg.data) 
        self.get_logger().info(f'4 Received message for OSC address {osc_address}: "{msg.data}"')




def main(args=None):
    rclpy.init(args=args)

    minimal_subscriber = MinimalSubscriber()

    rclpy.spin(minimal_subscriber)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    minimal_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

