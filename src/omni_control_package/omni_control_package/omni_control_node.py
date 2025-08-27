import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Int32
import numpy as np

class OmniDriveNode(Node):
    def __init__(self):
        super().__init__('omni_drive_node')
        
        # Robot parameters
        self.wheel_radius = self.declare_parameter('wheel_radius', 0.024).value  # meters
        self.robot_radius = self.declare_parameter('robot_radius', 0.231).value  # meters
        
        # Direction multipliers for outward-facing hubs
        # These values assume CCW is positive for each motor when viewed from the hub side
        self.motor_directions = [
            -1,  # Motor 1: Compensate for 60° outward hub
            -1,  # Motor 2: Compensate for 180° outward hub
            -1   # Motor 3: Compensate for 300° outward hub
        ]
        
        self.get_logger().info(f'Initialized with wheel_radius: {self.wheel_radius}, robot_radius: {self.robot_radius}')
        
        # Create transformation matrix (3x3)
        # Each row represents [-cos(α), sin(α), R] for each wheel
        # Swapped sin and cos and negated to change direction mapping
        self.transform_matrix = np.array([
            [-np.cos(np.pi/3),  np.sin(np.pi/3),  self.robot_radius],  # Motor 1 (60°)
            [-np.cos(np.pi),    np.sin(np.pi),    self.robot_radius],  # Motor 2 (180°)
            [-np.cos(5*np.pi/3), np.sin(5*np.pi/3), self.robot_radius]  # Motor 3 (300°)
        ])
        
        # Subscribe to velocity commands
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10)
        self.get_logger().info('Subscribed to /cmd_vel topic')
            
        # Publishers for each motor
        self.motor1_pub = self.create_publisher(
            Float32,
            '/simpleFOC/motor1/target',
            10)
        self.motor2_pub = self.create_publisher(
            Float32,
            '/simpleFOC/motor2/target',
            10)
        self.motor3_pub = self.create_publisher(
            Float32,
            '/simpleFOC/motor3/target',
            10)
            
        # Mode publishers to set motors to velocity mode
        self.motor1_mode_pub = self.create_publisher(
            Int32,
            '/simpleFOC/motor1/mode',
            10)
        self.motor2_mode_pub = self.create_publisher(
            Int32,
            '/simpleFOC/motor2/mode',
            10)
        self.motor3_mode_pub = self.create_publisher(
            Int32,
            '/simpleFOC/motor3/mode',
            10)
            
        self.get_logger().info('Publishers created for all motors')
            
        # Set motors to velocity mode (mode 1)
        self.set_motor_modes()
        
    def set_motor_modes(self):
        """Set all motors to velocity control mode"""
        mode_msg = Int32()
        mode_msg.data = 1
        
        self.motor1_mode_pub.publish(mode_msg)
        self.motor2_mode_pub.publish(mode_msg)
        self.motor3_mode_pub.publish(mode_msg)
        self.get_logger().info('Set all motors to velocity mode (1)')
        
    def cmd_vel_callback(self, msg: Twist):
        """
        Convert Twist message to individual wheel velocities
        
        Args:
            msg (Twist): Contains linear (x, y) and angular (z) velocities
        """
        # Log received command
        self.get_logger().info(
            f'Received cmd_vel - linear: ({msg.linear.x}, {msg.linear.y}, {msg.linear.z}), '
            f'angular: ({msg.angular.x}, {msg.angular.y}, {msg.angular.z})'
        )
        
        # Extract velocities from Twist message
        vx = float(msg.linear.x)
        vy = float(msg.linear.y)
        omega = float(msg.angular.z)
        
        # Create velocity vector [vx, vy, ω]
        vel_vector = np.array([vx, vy, omega])
        
        # Calculate wheel velocities using the transformation matrix
        wheel_velocities = np.dot(self.transform_matrix, vel_vector)
        
        # Convert to angular velocities (rad/s) and apply direction multipliers
        wheel_velocities = (wheel_velocities / self.wheel_radius) * self.motor_directions
        
        # Log calculated wheel velocities
        self.get_logger().info(
            f'Calculated wheel velocities (rad/s): '
            f'wheel1: {wheel_velocities[0]:.2f}, '
            f'wheel2: {wheel_velocities[1]:.2f}, '
            f'wheel3: {wheel_velocities[2]:.2f}'
        )
        
        # Publish velocities to each motor
        self.publish_motor_velocity(1, wheel_velocities[0])
        self.publish_motor_velocity(2, wheel_velocities[1])
        self.publish_motor_velocity(3, wheel_velocities[2])
        
    def publish_motor_velocity(self, motor_num: int, velocity: float):
        """
        Publish velocity to specific motor
        
        Args:
            motor_num (int): Motor number (1-3)
            velocity (float): Target velocity in rad/s
        """
        msg = Float32()
        msg.data = float(velocity)  # Explicitly convert to float
        
        publisher = getattr(self, f'motor{motor_num}_pub')
        publisher.publish(msg)
        self.get_logger().info(f'Published velocity {velocity:.2f} to /simpleFOC/motor{motor_num}/target')

def main(args=None):
    rclpy.init(args=args)
    node = OmniDriveNode()
    
    try:
        node.get_logger().info('OmniDriveNode is running...')
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down due to keyboard interrupt...')
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
