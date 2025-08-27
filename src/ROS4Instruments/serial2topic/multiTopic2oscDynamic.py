import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32MultiArray 
from std_msgs.msg import Int32 


from pythonosc.udp_client import SimpleUDPClient

ip = "192.168.71.133"
port = 8080


class MinimalSubscriber(Node):

    def __init__(self):
        super().__init__('minimal_subscriber')
        self.client = SimpleUDPClient(ip, port)

        # Dictionary of topics and corresponding OSC addresses
        self.topic_to_osc = {
            '/ros_osc/filter': '/from_ros/sensors',
            '/ros_osc/gain': '/from_ros/gain',
            '/ros_osc/foo' : '/from_ros/foo',
            '/ros_osc/fooBar' : '/from_ros/fooBar',
            '/motor1/target' : '/from_ros/motor1/target'


        }

        # Create subscriptions for each topic
        for topic in self.topic_to_osc.keys():
            self.create_subscription(
                Int32,
                topic,
                self.create_callback(topic),
                10
            )

    def create_callback(self, topic):
        # Create a callback function specific to the topic
        def callback(msg):
            osc_address = self.topic_to_osc[topic]
            self.client.send_message(osc_address, msg.data)
            self.get_logger().info(f'I heard from {topic}: "{msg.data}"')

        return callback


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
