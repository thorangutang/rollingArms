import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Float32, String  # Import other message types as needed
from pythonosc.dispatcher import Dispatcher
from typing import List, Any, Type
from pythonosc.osc_server import BlockingOSCUDPServer

class OSCPublisher(Node):

    def __init__(self):
        super().__init__('osc_publisher')
        
        # Dictionary to store publisher mappings
        self._publisher_mapping = {}
        
        # List to store publishers to avoid conflict
        self._osc_publishers = []
        
        # Initialize dispatcher
        self.dispatcher = Dispatcher()
        
        # Register predefined addresses with their respective types
        self.register_address('/motor1/target', Int32)
        self.register_address('/motor1/speed', Float32)
        self.register_address('/motor1/acceleration', Float32)
        self.register_address('/ros_osc/fooBar', String)
        self.register_address('/ros_osc/yalla', Int32)
        
        # Setup OSC server
        self.oscserver = BlockingOSCUDPServer(("0.0.0.0", 9500), self.dispatcher)
        self.oscserver.serve_forever()

    def register_address(self, address: str, msg_type: Type):
        """
        Register a new OSC address and create a corresponding ROS publisher with the specified message type.
        """
        self.dispatcher.map(address, self.set_filter)
        publisher = self.create_publisher(msg_type, address, 10)
        self._osc_publishers.append(publisher)
        self._publisher_mapping[address] = (publisher, msg_type)
        self.get_logger().info(f'Registered OSC address: {address} with message type: {msg_type.__name__}')

    def set_filter(self, address: str, *args: List[Any]) -> None:
        """
        Callback function to handle incoming OSC messages and publish them to ROS.
        """
        if not args:
            self.get_logger().warning(f"No arguments received for address: {address}")
            return

        if address in self._publisher_mapping:
            publisher, msg_type = self._publisher_mapping[address]

            # Create the appropriate message type instance
            if msg_type == Int32:
                data = int(args[0])
                msg = Int32()
                msg.data = data
            elif msg_type == Float32:
                data = float(args[0])
                msg = Float32()
                msg.data = data
            elif msg_type == String:
                data = str(args[0])
                msg = String()
                msg.data = data
            else:
                self.get_logger().warning(f'Unsupported message type for address: {address}')
                return
            
            # Publish to the corresponding ROS topic
            publisher.publish(msg)
            self.get_logger().info(f"Received message: {address} {data}")
        else:
            self.get_logger().warning(f'No publisher registered for address: {address}')

def main(args=None):
    rclpy.init(args=args)

    osc_publisher = OSCPublisher()

    # Uncomment to run the ROS spin loop
    # rclpy.spin(osc_publisher)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    # osc_publisher.destroy_node()
    # rclpy.shutdown()

if __name__ == '__main__':
    main()
