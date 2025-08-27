"""
SimpleFOC ROS2 Node Topics:

For each motor (motor1, motor2, motor3):

Target Position:
    /simpleFOC/motor*/target (Float32)
        - Sets the target position for the motor

Motion Control:
    /simpleFOC/motor*/mode (Int32)
        - Sets the control mode
        - Values:
            0: Open Loop
            1: Torque
            2: Velocity
            3: Angle
            4: Velocity Open Loop
            5: Position Open Loop
    /simpleFOC/motor*/enableMotionPlanner (Bool)
        - Enables (1) or disables (0) the motion planner
    /simpleFOC/motor*/init_velocity (Float32)
        - Sets the initial velocity

Motion Planning Parameters:
    /simpleFOC/motor*/acceleration (Float32)
        - Sets the acceleration
    /simpleFOC/motor*/deceleration (Float32)
        - Sets the deceleration
    /simpleFOC/motor*/easeInOut (Float32)
        - Sets both acceleration and deceleration to the same value

Limits:
    /simpleFOC/motor*/velocity_limit (Float32)
        - Sets the velocity limit
    /simpleFOC/motor*/voltage_limit (Float32)
        - Sets the voltage limit

Feedback:
    /simpleFOC/report/motor*/velocity (Float32)
        - Reports the current velocity of the motor
    /simpleFOC/report/motor*/position (Float32)
        - Reports the current position of the motor

Control Commands:
    /simpleFOC/motor*/reset (Service: std_srvs/Trigger)
        - Service to reset the motor
        - Returns success=true if reset command was sent successfully
        - The 'R' command is sent to the motor

Note: Replace * with 1, 2, or 3 for the respective motor
"""

import serial
import serial.tools.list_ports
import threading
import select
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Int32, Bool
from std_srvs.srv import Trigger

# Flag to control the reading thread
stop_thread = False

# Default configurations - can be overridden by launch file parameters
DEFAULT_MOTOR1_SERIAL = '108061E6399E7D17'  # USB Serial device
DEFAULT_MOTOR2_SERIAL = '51D060E635798013'  # USB Serial device
DEFAULT_MOTOR3_SERIAL = '/dev/ttyAMA0'      # Hardware UART0

def find_serial_device(port_path):
    """Find the port name for a device with the given serial number or return direct path."""
    if port_path.startswith('/dev/'):
        return port_path
    
    ports = serial.tools.list_ports.comports()
    for port in ports:
        if port.serial_number == port_path:
            return port.device
    return None

def read_from_serial(ser, port_name, logger, velocity_pub=None, position_pub=None):
    global stop_thread
    while not stop_thread:
        ready, _, _ = select.select([ser], [], [], 0.1)
        if ready:
            try:
                incoming_data = ser.readline().decode('utf-8').strip()
                logger.info(f"Raw data from {port_name}: {incoming_data}")
                
                # New parsing logic for different data formats
                try:
                    if incoming_data.startswith('T'):
                        # Format: T<value>
                        value = float(incoming_data[1:])
                        logger.info(f"Parsed target value: {value}")
                        
                        if velocity_pub:
                            msg = Float32()
                            msg.data = value
                            velocity_pub.publish(msg)
                            logger.info(f"Published velocity: {value}")
                    else:
                        # Try original parsing for monitoring data
                        parts = [x for x in incoming_data.replace('\t', ' ').split(' ') if x]
                        logger.debug(f"Split data into: {parts}")
                        
                        if len(parts) >= 4:  # Original format with 4 values
                            velocity = float(parts[2])
                            position = float(parts[3])
                            
                            if velocity_pub:
                                msg = Float32()
                                msg.data = velocity
                                velocity_pub.publish(msg)
                                logger.info(f"Published velocity: {velocity}")
                                
                            if position_pub:
                                msg = Float32()
                                msg.data = position
                                position_pub.publish(msg)
                                logger.info(f"Published position: {position}")
                        else:
                            logger.debug(f"Received data in unexpected format: {incoming_data}")
                            
                except ValueError as e:
                    logger.warning(f"Could not parse data '{incoming_data}': {e}")
                    
            except Exception as e:
                logger.error(f"Error reading from {port_name}: {e}")

class SimpleFOCNode(Node):
    def __init__(self):
        super().__init__('simple_foc_node')

        # Declare parameters with default values
        self.declare_parameter('motor1_serial', DEFAULT_MOTOR1_SERIAL)
        self.declare_parameter('motor2_serial', DEFAULT_MOTOR2_SERIAL)
        self.declare_parameter('motor3_serial', DEFAULT_MOTOR3_SERIAL)

        # Get serial numbers from parameters
        motor1_serial = self.get_parameter('motor1_serial').value
        motor2_serial = self.get_parameter('motor2_serial').value
        motor3_serial = self.get_parameter('motor3_serial').value

        # List all available ports for debugging
        ports = serial.tools.list_ports.comports()
        for port in ports:
            self.get_logger().info(f"Found device: {port.device}, "
                                f"Serial: {port.serial_number}, "
                                f"Manufacturer: {port.manufacturer}")

        # Setup subscriptions
        self.motor1_subscription = self.create_subscription(
            Float32,
            '/simpleFOC/motor1/target',
            self.motor1_callback,
            10)

        self.motor2_subscription = self.create_subscription(
            Float32,
            '/simpleFOC/motor2/target',
            self.motor2_callback,
            10)

        self.motor3_subscription = self.create_subscription(
            Float32,
            '/simpleFOC/motor3/target',
            self.motor3_callback,
            10)

        # Setup velocity limit subscriptions
        self.motor1_vel_limit_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor1/velocity_limit',
            self.motor1_velocity_limit_callback,
            10)

        self.motor2_vel_limit_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor2/velocity_limit',
            self.motor2_velocity_limit_callback,
            10)

        self.motor3_vel_limit_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor3/velocity_limit',
            self.motor3_velocity_limit_callback,
            10)

        # Setup voltage limit subscriptions
        self.motor1_voltage_limit_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor1/voltage_limit',
            self.motor1_voltage_limit_callback,
            10)

        self.motor2_voltage_limit_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor2/voltage_limit',
            self.motor2_voltage_limit_callback,
            10)

        self.motor3_voltage_limit_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor3/voltage_limit',
            self.motor3_voltage_limit_callback,
            10)

        # Setup acceleration/deceleration subscriptions
        self.motor1_acceleration_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor1/acceleration',
            self.motor1_acceleration_callback,
            10)

        self.motor2_acceleration_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor2/acceleration',
            self.motor2_acceleration_callback,
            10)

        self.motor3_acceleration_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor3/acceleration',
            self.motor3_acceleration_callback,
            10)

        self.motor1_deceleration_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor1/deceleration',
            self.motor1_deceleration_callback,
            10)

        self.motor2_deceleration_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor2/deceleration',
            self.motor2_deceleration_callback,
            10)

        self.motor3_deceleration_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor3/deceleration',
            self.motor3_deceleration_callback,
            10)

        # Setup init velocity subscriptions
        self.motor1_init_velocity_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor1/init_velocity',
            self.motor1_init_velocity_callback,
            10)

        self.motor2_init_velocity_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor2/init_velocity',
            self.motor2_init_velocity_callback,
            10)

        self.motor3_init_velocity_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor3/init_velocity',
            self.motor3_init_velocity_callback,
            10)

        # Setup mode subscriptions
        self.motor1_mode_sub = self.create_subscription(
            Int32,
            '/simpleFOC/motor1/mode',
            self.motor1_mode_callback,
            10)

        self.motor2_mode_sub = self.create_subscription(
            Int32,
            '/simpleFOC/motor2/mode',
            self.motor2_mode_callback,
            10)

        self.motor3_mode_sub = self.create_subscription(
            Int32,
            '/simpleFOC/motor3/mode',
            self.motor3_mode_callback,
            10)

        # Setup motion planner subscriptions
        self.motor1_motion_planner_sub = self.create_subscription(
            Bool,
            '/simpleFOC/motor1/enableMotionPlanner',
            self.motor1_motion_planner_callback,
            10)

        self.motor2_motion_planner_sub = self.create_subscription(
            Bool,
            '/simpleFOC/motor2/enableMotionPlanner',
            self.motor2_motion_planner_callback,
            10)

        self.motor3_motion_planner_sub = self.create_subscription(
            Bool,
            '/simpleFOC/motor3/enableMotionPlanner',
            self.motor3_motion_planner_callback,
            10)

        # Setup ease in/out subscriptions
        self.motor1_ease_inout_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor1/easeInOut',
            self.motor1_ease_inout_callback,
            10)

        self.motor2_ease_inout_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor2/easeInOut',
            self.motor2_ease_inout_callback,
            10)

        self.motor3_ease_inout_sub = self.create_subscription(
            Float32,
            '/simpleFOC/motor3/easeInOut',
            self.motor3_ease_inout_callback,
            10)

        # Replace the reset subscriptions with services
        self.motor1_reset_srv = self.create_service(
            Trigger,
            '/simpleFOC/motor1/reset',
            self.motor1_reset_callback)

        self.motor2_reset_srv = self.create_service(
            Trigger,
            '/simpleFOC/motor2/reset',
            self.motor2_reset_callback)

        self.motor3_reset_srv = self.create_service(
            Trigger,
            '/simpleFOC/motor3/reset',
            self.motor3_reset_callback)

        # Create publishers for current velocity and position
        self.motor1_velocity_pub = self.create_publisher(
            Float32,
            '/simpleFOC/report/motor1/velocity',
            10)
        self.motor1_position_pub = self.create_publisher(
            Float32,
            '/simpleFOC/report/motor1/position',
            10)

        self.motor2_velocity_pub = self.create_publisher(
            Float32,
            '/simpleFOC/report/motor2/velocity',
            10)
        self.motor2_position_pub = self.create_publisher(
            Float32,
            '/simpleFOC/report/motor2/position',
            10)

        self.motor3_velocity_pub = self.create_publisher(
            Float32,
            '/simpleFOC/report/motor3/velocity',
            10)
        self.motor3_position_pub = self.create_publisher(
            Float32,
            '/simpleFOC/report/motor3/position',
            10)

        # Setup monitoring control subscriptions
        self.motor1_monitoring_sub = self.create_subscription(
            Bool,
            '/simpleFOC/motor1/monitoring',
            self.motor1_monitoring_callback,
            10)

        self.motor2_monitoring_sub = self.create_subscription(
            Bool,
            '/simpleFOC/motor2/monitoring',
            self.motor2_monitoring_callback,
            10)

        self.motor3_monitoring_sub = self.create_subscription(
            Bool,
            '/simpleFOC/motor3/monitoring',
            self.motor3_monitoring_callback,
            10)

        # Connect to motor1
        motor1_port = find_serial_device(motor1_serial)
        if motor1_port:
            try:
                self.ser_motor1 = serial.Serial(motor1_port, 115200, timeout=1)
                self.get_logger().info(f"Connected to {motor1_port} for motor1")
                self.read_thread_motor1 = threading.Thread(
                    target=read_from_serial, 
                    args=(self.ser_motor1, 'motor1', self.get_logger(),
                          self.motor1_velocity_pub, self.motor1_position_pub))
                self.read_thread_motor1.start()
            except Exception as e:
                self.get_logger().error(f"Failed to connect to motor1: {e}")
                self.ser_motor1 = None
        else:
            self.get_logger().error(f"Could not find device with serial {motor1_serial}")
            self.ser_motor1 = None

        # Connect to motor2
        motor2_port = find_serial_device(motor2_serial)
        if motor2_port:
            try:
                self.ser_motor2 = serial.Serial(motor2_port, 115200, timeout=1)
                self.get_logger().info(f"Connected to {motor2_port} for motor2")
                self.read_thread_motor2 = threading.Thread(
                    target=read_from_serial, 
                    args=(self.ser_motor2, 'motor2', self.get_logger(),
                          self.motor2_velocity_pub, self.motor2_position_pub))
                self.read_thread_motor2.start()
            except Exception as e:
                self.get_logger().error(f"Failed to connect to motor2: {e}")
                self.ser_motor2 = None
        else:
            if motor2_serial:  # Only log error if a serial number was provided
                self.get_logger().error(f"Could not find device with serial {motor2_serial}")
            self.ser_motor2 = None

        # Connect to motor3
        motor3_port = find_serial_device(motor3_serial)
        if motor3_port:
            try:
                self.ser_motor3 = serial.Serial(motor3_port, 115200, timeout=1)
                self.get_logger().info(f"Connected to {motor3_port} for motor3")
                self.read_thread_motor3 = threading.Thread(
                    target=read_from_serial, 
                    args=(self.ser_motor3, 'motor3', self.get_logger(),
                          self.motor3_velocity_pub, self.motor3_position_pub))
                self.read_thread_motor3.start()
            except Exception as e:
                self.get_logger().error(f"Failed to connect to motor3: {e}")
                self.ser_motor3 = None
        else:
            if motor3_serial:  # Only log error if a serial number was provided
                self.get_logger().error(f"Could not find device with serial {motor3_serial}")
            self.ser_motor3 = None

    def motor1_callback(self, msg):
        # Log every received message
        self.get_logger().info(f"Motor1 callback received: {msg.data}")
        
        if self.ser_motor1 is not None:
            # Log the message type and value
            self.get_logger().info(f"Motor1 message type: {type(msg.data)}, value: {msg.data}")
            
            # Correct command format: just 'T' followed by the value
            command = f'T{msg.data}'
            
            # Log the command before sending
            self.get_logger().info(f"Motor1: Preparing to send command: '{command}'")
            
            try:
                # Add newline and encode
                full_command = command + '\n'
                bytes_to_send = full_command.encode('utf-8')
                self.get_logger().info(f"Motor1: Sending bytes: {bytes_to_send}")
                
                # Actually send the command
                bytes_written = self.ser_motor1.write(bytes_to_send)
                self.get_logger().info(f"Motor1: Wrote {bytes_written} bytes")
                
                # Flush the serial buffer
                self.ser_motor1.flush()
                
            except Exception as e:
                self.get_logger().error(f"Motor1: Error sending command: {e}")
        else:
            self.get_logger().warning("Cannot send command: Motor1 is not connected")

    def motor2_callback(self, msg):
        if self.ser_motor2 is not None:
            command = f'T{msg.data}'
            self.get_logger().info(f"Motor2: Sending command: '{command}'")
            self.ser_motor2.write((command + '\n').encode('utf-8'))
            self.ser_motor2.flush()
        else:
            self.get_logger().warning("Cannot send command: Motor2 is not connected")

    def motor3_callback(self, msg):
        if self.ser_motor3 is not None:
            command = f'T{msg.data}'
            self.get_logger().info(f"Motor3: Sending command: '{command}'")
            self.ser_motor3.write((command + '\n').encode('utf-8'))
            self.ser_motor3.flush()
        else:
            self.get_logger().warning("Cannot send command: Motor3 is not connected")

    def motor1_velocity_limit_callback(self, msg):
        if self.ser_motor1 is not None:
            command = f'MLV{msg.data}'
            self.ser_motor1.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent velocity limit to motor1: {command}")
        else:
            self.get_logger().warning("Cannot send velocity limit: Motor1 is not connected")

    def motor2_velocity_limit_callback(self, msg):
        if self.ser_motor2 is not None:
            command = f'MLV{msg.data}'
            self.ser_motor2.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent velocity limit to motor2: {command}")
        else:
            self.get_logger().warning("Cannot send velocity limit: Motor2 is not connected")

    def motor3_velocity_limit_callback(self, msg):
        if self.ser_motor3 is not None:
            command = f'MLV{msg.data}'
            self.ser_motor3.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent velocity limit to motor3: {command}")
        else:
            self.get_logger().warning("Cannot send velocity limit: Motor3 is not connected")

    def motor1_voltage_limit_callback(self, msg):
        if self.ser_motor1 is not None:
            command = f'MVL{msg.data}'
            self.ser_motor1.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent voltage limit to motor1: {command}")
        else:
            self.get_logger().warning("Cannot send voltage limit: Motor1 is not connected")

    def motor2_voltage_limit_callback(self, msg):
        if self.ser_motor2 is not None:
            command = f'MVL{msg.data}'
            self.ser_motor2.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent voltage limit to motor2: {command}")
        else:
            self.get_logger().warning("Cannot send voltage limit: Motor2 is not connected")

    def motor3_voltage_limit_callback(self, msg):
        if self.ser_motor3 is not None:
            command = f'MVL{msg.data}'
            self.ser_motor3.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent voltage limit to motor3: {command}")
        else:
            self.get_logger().warning("Cannot send voltage limit: Motor3 is not connected")

    def motor1_acceleration_callback(self, msg):
        if self.ser_motor1 is not None:
            command = f'A{msg.data}'
            self.ser_motor1.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent acceleration to motor1: {command}")
        else:
            self.get_logger().warning("Cannot send acceleration: Motor1 is not connected")

    def motor2_acceleration_callback(self, msg):
        if self.ser_motor2 is not None:
            command = f'A{msg.data}'
            self.ser_motor2.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent acceleration to motor2: {command}")
        else:
            self.get_logger().warning("Cannot send acceleration: Motor2 is not connected")

    def motor3_acceleration_callback(self, msg):
        if self.ser_motor3 is not None:
            command = f'A{msg.data}'
            self.ser_motor3.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent acceleration to motor3: {command}")
        else:
            self.get_logger().warning("Cannot send acceleration: Motor3 is not connected")

    def motor1_deceleration_callback(self, msg):
        if self.ser_motor1 is not None:
            command = f'D{msg.data}'
            self.ser_motor1.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent deceleration to motor1: {command}")
        else:
            self.get_logger().warning("Cannot send deceleration: Motor1 is not connected")

    def motor2_deceleration_callback(self, msg):
        if self.ser_motor2 is not None:
            command = f'D{msg.data}'
            self.ser_motor2.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent deceleration to motor2: {command}")
        else:
            self.get_logger().warning("Cannot send deceleration: Motor2 is not connected")

    def motor3_deceleration_callback(self, msg):
        if self.ser_motor3 is not None:
            command = f'D{msg.data}'
            self.ser_motor3.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent deceleration to motor3: {command}")
        else:
            self.get_logger().warning("Cannot send deceleration: Motor3 is not connected")

    def motor1_init_velocity_callback(self, msg):
        if self.ser_motor1 is not None:
            command = f'N{msg.data}'
            self.ser_motor1.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent init velocity to motor1: {command}")
        else:
            self.get_logger().warning("Cannot send init velocity: Motor1 is not connected")

    def motor2_init_velocity_callback(self, msg):
        if self.ser_motor2 is not None:
            command = f'N{msg.data}'
            self.ser_motor2.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent init velocity to motor2: {command}")
        else:
            self.get_logger().warning("Cannot send init velocity: Motor2 is not connected")

    def motor3_init_velocity_callback(self, msg):
        if self.ser_motor3 is not None:
            command = f'N{msg.data}'
            self.ser_motor3.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent init velocity to motor3: {command}")
        else:
            self.get_logger().warning("Cannot send init velocity: Motor3 is not connected")

    def motor1_mode_callback(self, msg):
        if self.ser_motor1 is not None:
            command = f'MC{msg.data}'
            self.ser_motor1.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent mode to motor1: {command}")
        else:
            self.get_logger().warning("Cannot send mode: Motor1 is not connected")

    def motor2_mode_callback(self, msg):
        if self.ser_motor2 is not None:
            command = f'MC{msg.data}'
            self.ser_motor2.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent mode to motor2: {command}")
        else:
            self.get_logger().warning("Cannot send mode: Motor2 is not connected")

    def motor3_mode_callback(self, msg):
        if self.ser_motor3 is not None:
            command = f'MC{msg.data}'
            self.ser_motor3.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent mode to motor3: {command}")
        else:
            self.get_logger().warning("Cannot send mode: Motor3 is not connected")

    def motor1_motion_planner_callback(self, msg):
        if self.ser_motor1 is not None:
            value = 1 if msg.data else 0
            command = f'P{value}'
            self.ser_motor1.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent motion planner command to motor1: {command}")
        else:
            self.get_logger().warning("Cannot send motion planner command: Motor1 is not connected")

    def motor2_motion_planner_callback(self, msg):
        if self.ser_motor2 is not None:
            value = 1 if msg.data else 0
            command = f'P{value}'
            self.ser_motor2.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent motion planner command to motor2: {command}")
        else:
            self.get_logger().warning("Cannot send motion planner command: Motor2 is not connected")

    def motor3_motion_planner_callback(self, msg):
        if self.ser_motor3 is not None:
            value = 1 if msg.data else 0
            command = f'P{value}'
            self.ser_motor3.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent motion planner command to motor3: {command}")
        else:
            self.get_logger().warning("Cannot send motion planner command: Motor3 is not connected")

    def motor1_ease_inout_callback(self, msg):
        if self.ser_motor1 is not None:
            # Send both acceleration and deceleration commands
            command_a = f'A{msg.data}'
            command_d = f'D{msg.data}'
            self.ser_motor1.write((command_a + '\n').encode('utf-8'))
            self.ser_motor1.write((command_d + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent ease in/out to motor1: {command_a}, {command_d}")
        else:
            self.get_logger().warning("Cannot send ease in/out: Motor1 is not connected")

    def motor2_ease_inout_callback(self, msg):
        if self.ser_motor2 is not None:
            command_a = f'A{msg.data}'
            command_d = f'D{msg.data}'
            self.ser_motor2.write((command_a + '\n').encode('utf-8'))
            self.ser_motor2.write((command_d + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent ease in/out to motor2: {command_a}, {command_d}")
        else:
            self.get_logger().warning("Cannot send ease in/out: Motor2 is not connected")

    def motor3_ease_inout_callback(self, msg):
        if self.ser_motor3 is not None:
            command_a = f'A{msg.data}'
            command_d = f'D{msg.data}'
            self.ser_motor3.write((command_a + '\n').encode('utf-8'))
            self.ser_motor3.write((command_d + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent ease in/out to motor3: {command_a}, {command_d}")
        else:
            self.get_logger().warning("Cannot send ease in/out: Motor3 is not connected")

    def motor1_reset_callback(self, request, response):
        if self.ser_motor1 is not None:
            try:
                command = 'R'
                self.ser_motor1.write((command + '\n').encode('utf-8'))
                self.get_logger().info("Sent reset command to motor1")
                response.success = True
                response.message = "Reset command sent successfully"
            except Exception as e:
                response.success = False
                response.message = f"Failed to send reset command: {str(e)}"
        else:
            response.success = False
            response.message = "Cannot send reset: Motor1 is not connected"
        return response

    def motor2_reset_callback(self, request, response):
        if self.ser_motor2 is not None:
            try:
                command = 'R'
                self.ser_motor2.write((command + '\n').encode('utf-8'))
                self.get_logger().info("Sent reset command to motor2")
                response.success = True
                response.message = "Reset command sent successfully"
            except Exception as e:
                response.success = False
                response.message = f"Failed to send reset command: {str(e)}"
        else:
            response.success = False
            response.message = "Cannot send reset: Motor2 is not connected"
        return response

    def motor3_reset_callback(self, request, response):
        if self.ser_motor3 is not None:
            try:
                command = 'R'
                self.ser_motor3.write((command + '\n').encode('utf-8'))
                self.get_logger().info("Sent reset command to motor3")
                response.success = True
                response.message = "Reset command sent successfully"
            except Exception as e:
                response.success = False
                response.message = f"Failed to send reset command: {str(e)}"
        else:
            response.success = False
            response.message = "Cannot send reset: Motor3 is not connected"
        return response

    def motor1_monitoring_callback(self, msg):
        if self.ser_motor1 is not None:
            value = 1 if msg.data else 0
            command = f'N1-{value}'
            self.ser_motor1.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent monitoring command to motor1: {command}")
        else:
            self.get_logger().warning("Cannot send monitoring command: Motor1 is not connected")

    def motor2_monitoring_callback(self, msg):
        if self.ser_motor2 is not None:
            value = 1 if msg.data else 0
            command = f'N1-{value}'
            self.ser_motor2.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent monitoring command to motor2: {command}")
        else:
            self.get_logger().warning("Cannot send monitoring command: Motor2 is not connected")

    def motor3_monitoring_callback(self, msg):
        if self.ser_motor3 is not None:
            value = 1 if msg.data else 0
            command = f'N1-{value}'
            self.ser_motor3.write((command + '\n').encode('utf-8'))
            self.get_logger().info(f"Sent monitoring command to motor3: {command}")
        else:
            self.get_logger().warning("Cannot send monitoring command: Motor3 is not connected")

    def destroy_node(self):
        global stop_thread
        stop_thread = True
        if hasattr(self, 'read_thread_motor1'):
            self.read_thread_motor1.join()
        if hasattr(self, 'read_thread_motor2'):
            self.read_thread_motor2.join()
        if hasattr(self, 'read_thread_motor3'):
            self.read_thread_motor3.join()
        if hasattr(self, 'ser_motor1') and self.ser_motor1 is not None:
            self.ser_motor1.close()
        if hasattr(self, 'ser_motor2') and self.ser_motor2 is not None:
            self.ser_motor2.close()
        if hasattr(self, 'ser_motor3') and self.ser_motor3 is not None:
            self.ser_motor3.close()
        self.get_logger().info("Serial ports closed.")
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    simple_foc_node = SimpleFOCNode()

    try:
        rclpy.spin(simple_foc_node)
    except KeyboardInterrupt:
        simple_foc_node.get_logger().info("Exiting program.")
    finally:
        simple_foc_node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
