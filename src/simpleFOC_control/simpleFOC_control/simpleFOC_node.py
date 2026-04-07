"""
SimpleFOC ROS2 Node Topics:

This node interfaces with a single Raspberry Pi Pico controlling up to 4 motors.
Commands are sent in the format: [motor_id][command][value]

For each motor (motor1, motor2, motor3, motor4):

Target Position/Velocity:
    /simpleFOC/motor*/target (Float32)
        - Sets the target position (in angle/position modes) or velocity (in velocity modes)
        - Command: [motor_id]T[value]

Motion Control:
    /simpleFOC/motor*/mode (Int32)
        - Sets the control mode
        - Command: [motor_id]MC[mode]
        - Values:
            0: Torque Control
            1: Velocity Control
            2: Angle Control
            3: Velocity Open Loop
            4: Angle Open Loop
            5: Position Control with Motion Planner

Motion Planning Parameters (for MC5 mode):
    /simpleFOC/motor*/acceleration (Float32)
        - Sets the acceleration (rad/s²)
        - Command: [motor_id]A[value]
    /simpleFOC/motor*/deceleration (Float32)
        - Sets the deceleration (rad/s²)
        - Command: [motor_id]D[value]
    /simpleFOC/motor*/easeInOut (Float32)
        - Sets both acceleration and deceleration to the same value
        - Commands: [motor_id]A[value] and [motor_id]D[value]

Limits:
    /simpleFOC/motor*/velocity_limit (Float32)
        - Sets the velocity limit (rad/s)
        - Command: [motor_id]V[value]
    /simpleFOC/motor*/voltage_limit (Float32)
        - Sets the voltage limit
        - Command: [motor_id]S[value]

Feedback:
    /simpleFOC/report/motor*/velocity (Float32)
        - Reports the current velocity of the motor
    /simpleFOC/report/motor*/position (Float32)
        - Reports the current position of the motor
    /simpleFOC/report/motor*/target (Float32)
        - Reports the current target of the motor
    /simpleFOC/report/motor*/voltage (Float32)
        - Reports the current voltage of the motor

Control Commands:
    /simpleFOC/motor*/reset (Service: std_srvs/Trigger)
        - Service to reset the motor
        - Command: [motor_id]R
    /simpleFOC/motor*/enable (Bool)
        - Enable/disable the motor
        - Command: [motor_id]E[0/1]
    /simpleFOC/recalibrate (Service: std_srvs/Trigger)
        - Recalibrates all motors
        - Command: K

Note: Replace * with 1, 2, 3, or 4 for the respective motor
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

# Default configuration - single serial connection to Pico controlling all motors
# Using serial number is more robust than port path (which can change)
DEFAULT_PICO_SERIAL = 'E66180101767AD39'  # Pico serial number (auto-finds /dev/ttyACM*)

def find_serial_device(port_path):
    """Find the port name for a device with the given serial number or return direct path."""
    if port_path.startswith('/dev/'):
        return port_path
    
    ports = serial.tools.list_ports.comports()
    for port in ports:
        if port.serial_number == port_path:
            return port.device
    return None

def read_from_serial(ser, port_name, logger, publishers_dict):
    """
    Read from serial port and parse monitoring data.
    New format: M[motor_id]\t[target]\t[velocity]\t[angle]\t[voltage]
    
    publishers_dict should contain:
    {
        '1': {'velocity': pub1, 'position': pub2, 'target': pub3, 'voltage': pub4},
        '2': {...},
        '3': {...},
        '4': {...}
    }
    """
    global stop_thread
    while not stop_thread:
        ready, _, _ = select.select([ser], [], [], 0.1)
        if ready:
            try:
                # Read with timeout to handle partial data
                incoming_data = ser.readline().decode('utf-8', errors='ignore').strip()
                
                # Skip empty lines
                if not incoming_data:
                    continue
                
                # Parse monitoring data format: M[motor_id]\t[target]\t[velocity]\t[angle]\t[voltage]
                if incoming_data.startswith('M') and '\t' in incoming_data:
                    try:
                        # Extract motor ID (should be right after 'M')
                        motor_id = incoming_data[1]
                        
                        # Only process if it's a valid motor ID
                        if motor_id not in ['1', '2', '3', '4']:
                            continue
                        
                        # Split by tab to get values
                        parts = incoming_data.split('\t')
                        
                        if len(parts) >= 5:
                            target = float(parts[1])
                            velocity = float(parts[2])
                            position = float(parts[3])
                            voltage = float(parts[4])
                            
                            # Publish to appropriate topics based on motor ID
                            if motor_id in publishers_dict:
                                pubs = publishers_dict[motor_id]
                                
                                if 'target' in pubs and pubs['target']:
                                    msg = Float32()
                                    msg.data = target
                                    pubs['target'].publish(msg)
                                
                                if 'velocity' in pubs and pubs['velocity']:
                                    msg = Float32()
                                    msg.data = velocity
                                    pubs['velocity'].publish(msg)
                                
                                if 'position' in pubs and pubs['position']:
                                    msg = Float32()
                                    msg.data = position
                                    pubs['position'].publish(msg)
                                
                                if 'voltage' in pubs and pubs['voltage']:
                                    msg = Float32()
                                    msg.data = voltage
                                    pubs['voltage'].publish(msg)
                                
                                logger.debug(f"Motor {motor_id}: pos={position:.3f}, vel={velocity:.3f}, target={target:.3f}, V={voltage:.3f}")
                        else:
                            logger.debug(f"Incomplete monitoring data: {incoming_data}")
                    except (ValueError, IndexError) as e:
                        logger.debug(f"Could not parse monitoring data '{incoming_data}': {e}")
                elif incoming_data.startswith('Motor') and 'MP VelTarget' in incoming_data:
                    # This is debug output from the Pico - log at debug level only
                    logger.debug(f"Pico debug: {incoming_data}")
                elif len(incoming_data) > 3:
                    # Log other messages from the Pico (initialization messages, etc.)
                    # Only log if it's a substantial message (not fragments)
                    logger.info(f"Pico: {incoming_data}")
                    
            except UnicodeDecodeError:
                # Handle corrupted serial data gracefully
                logger.debug(f"Received corrupted serial data, skipping")
            except Exception as e:
                # Only log real errors, not "no data" errors from rapid polling
                if "returned no data" not in str(e):
                    logger.error(f"Error reading from {port_name}: {e}")

class SimpleFOCNode(Node):
    def __init__(self):
        super().__init__('simple_foc_node')

        # Declare parameter for single Pico serial connection
        self.declare_parameter('pico_serial', DEFAULT_PICO_SERIAL)
        
        # Get serial port from parameter
        pico_serial = self.get_parameter('pico_serial').value

        # List all available ports for debugging
        ports = serial.tools.list_ports.comports()
        for port in ports:
            self.get_logger().info(f"Found device: {port.device}, "
                                f"Serial: {port.serial_number}, "
                                f"Manufacturer: {port.manufacturer}")
        
        # Single serial connection for all motors
        self.ser_pico = None

        # Create subscriptions and publishers for all 4 motors using loops
        # Use underscore prefix to avoid conflicts with ROS2 Node properties
        self._motor_subscriptions = {}
        self._motor_services = {}
        self._motor_publishers = {}
        
        for motor_id in ['1', '2', '3', '4']:
            # Target subscriptions
            self._motor_subscriptions[f'motor{motor_id}_target'] = self.create_subscription(
                Float32, f'/simpleFOC/motor{motor_id}/target',
                lambda msg, mid=motor_id: self.target_callback(msg, mid), 10)
            
            # Velocity limit subscriptions
            self._motor_subscriptions[f'motor{motor_id}_vel_limit'] = self.create_subscription(
                Float32, f'/simpleFOC/motor{motor_id}/velocity_limit',
                lambda msg, mid=motor_id: self.velocity_limit_callback(msg, mid), 10)
            
            # Voltage limit subscriptions
            self._motor_subscriptions[f'motor{motor_id}_voltage_limit'] = self.create_subscription(
                Float32, f'/simpleFOC/motor{motor_id}/voltage_limit',
                lambda msg, mid=motor_id: self.voltage_limit_callback(msg, mid), 10)
            
            # Acceleration subscriptions
            self._motor_subscriptions[f'motor{motor_id}_acceleration'] = self.create_subscription(
                Float32, f'/simpleFOC/motor{motor_id}/acceleration',
                lambda msg, mid=motor_id: self.acceleration_callback(msg, mid), 10)
            
            # Deceleration subscriptions
            self._motor_subscriptions[f'motor{motor_id}_deceleration'] = self.create_subscription(
                Float32, f'/simpleFOC/motor{motor_id}/deceleration',
                lambda msg, mid=motor_id: self.deceleration_callback(msg, mid), 10)
            
            # Mode subscriptions
            self._motor_subscriptions[f'motor{motor_id}_mode'] = self.create_subscription(
                Int32, f'/simpleFOC/motor{motor_id}/mode',
                lambda msg, mid=motor_id: self.mode_callback(msg, mid), 10)
            
            # Ease in/out subscriptions
            self._motor_subscriptions[f'motor{motor_id}_ease_inout'] = self.create_subscription(
                Float32, f'/simpleFOC/motor{motor_id}/easeInOut',
                lambda msg, mid=motor_id: self.ease_inout_callback(msg, mid), 10)
            
            # Enable subscriptions
            self._motor_subscriptions[f'motor{motor_id}_enable'] = self.create_subscription(
                Bool, f'/simpleFOC/motor{motor_id}/enable',
                lambda msg, mid=motor_id: self.enable_callback(msg, mid), 10)
            
            # Reset services
            self._motor_services[f'motor{motor_id}_reset'] = self.create_service(
                Trigger, f'/simpleFOC/motor{motor_id}/reset',
                lambda req, res, mid=motor_id: self.reset_callback(req, res, mid))
            
            # Create publishers for feedback
            self._motor_publishers[f'motor{motor_id}_velocity'] = self.create_publisher(
                Float32, f'/simpleFOC/report/motor{motor_id}/velocity', 10)
            self._motor_publishers[f'motor{motor_id}_position'] = self.create_publisher(
                Float32, f'/simpleFOC/report/motor{motor_id}/position', 10)
            self._motor_publishers[f'motor{motor_id}_target'] = self.create_publisher(
                Float32, f'/simpleFOC/report/motor{motor_id}/target', 10)
            self._motor_publishers[f'motor{motor_id}_voltage'] = self.create_publisher(
                Float32, f'/simpleFOC/report/motor{motor_id}/voltage', 10)
        
        # Global recalibration service
        self.recalibrate_service = self.create_service(
            Trigger, '/simpleFOC/recalibrate', self.recalibrate_callback)
        
        # Setup publishers dictionary for read_from_serial function
        publishers_dict = {
            '1': {
                'velocity': self._motor_publishers['motor1_velocity'],
                'position': self._motor_publishers['motor1_position'],
                'target': self._motor_publishers['motor1_target'],
                'voltage': self._motor_publishers['motor1_voltage']
            },
            '2': {
                'velocity': self._motor_publishers['motor2_velocity'],
                'position': self._motor_publishers['motor2_position'],
                'target': self._motor_publishers['motor2_target'],
                'voltage': self._motor_publishers['motor2_voltage']
            },
            '3': {
                'velocity': self._motor_publishers['motor3_velocity'],
                'position': self._motor_publishers['motor3_position'],
                'target': self._motor_publishers['motor3_target'],
                'voltage': self._motor_publishers['motor3_voltage']
            },
            '4': {
                'velocity': self._motor_publishers['motor4_velocity'],
                'position': self._motor_publishers['motor4_position'],
                'target': self._motor_publishers['motor4_target'],
                'voltage': self._motor_publishers['motor4_voltage']
            }
        }
        
        # Connect to Pico
        pico_port = find_serial_device(pico_serial)
        if pico_port:
            try:
                self.ser_pico = serial.Serial(pico_port, 115200, timeout=1)
                self.get_logger().info(f"Connected to {pico_port} for all motors")
                self.read_thread = threading.Thread(
                    target=read_from_serial, 
                    args=(self.ser_pico, 'pico', self.get_logger(), publishers_dict))
                self.read_thread.start()
            except Exception as e:
                self.get_logger().error(f"Failed to connect to Pico: {e}")
                self.ser_pico = None
        else:
            self.get_logger().error(f"Could not find device at {pico_serial}")
            self.ser_pico = None

    def send_command(self, command):
        """Send a command to the Pico"""
        if self.ser_pico is not None:
            try:
                full_command = command + '\n'
                self.ser_pico.write(full_command.encode('utf-8'))
                self.ser_pico.flush()
                self.get_logger().debug(f"Sent command: '{command}'")
            except Exception as e:
                self.get_logger().error(f"Error sending command '{command}': {e}")
        else:
            self.get_logger().warning(f"Cannot send command '{command}': Pico not connected")
    
    def target_callback(self, msg, motor_id):
        """Set target position/velocity - Command: [motor_id]T[value]"""
        command = f'{motor_id}T{msg.data}'
        self.get_logger().info(f"Motor {motor_id} target: {msg.data}")
        self.send_command(command)
    
    def velocity_limit_callback(self, msg, motor_id):
        """Set velocity limit - Command: [motor_id]V[value]"""
        command = f'{motor_id}V{msg.data}'
        self.get_logger().info(f"Motor {motor_id} velocity limit: {msg.data}")
        self.send_command(command)
    
    def voltage_limit_callback(self, msg, motor_id):
        """Set voltage limit - Command: [motor_id]S[value]"""
        command = f'{motor_id}S{msg.data}'
        self.get_logger().info(f"Motor {motor_id} voltage limit: {msg.data}")
        self.send_command(command)
    
    def acceleration_callback(self, msg, motor_id):
        """Set acceleration - Command: [motor_id]A[value]"""
        command = f'{motor_id}A{msg.data}'
        self.get_logger().info(f"Motor {motor_id} acceleration: {msg.data}")
        self.send_command(command)
    
    def deceleration_callback(self, msg, motor_id):
        """Set deceleration - Command: [motor_id]D[value]"""
        command = f'{motor_id}D{msg.data}'
        self.get_logger().info(f"Motor {motor_id} deceleration: {msg.data}")
        self.send_command(command)
    
    def mode_callback(self, msg, motor_id):
        """Set control mode - Command: [motor_id]MC[mode]"""
        command = f'{motor_id}MC{msg.data}'
        self.get_logger().info(f"Motor {motor_id} mode: {msg.data}")
        self.send_command(command)
    
    def ease_inout_callback(self, msg, motor_id):
        """Set ease in/out (both accel and decel)"""
        command_a = f'{motor_id}A{msg.data}'
        command_d = f'{motor_id}D{msg.data}'
        self.get_logger().info(f"Motor {motor_id} ease in/out: {msg.data}")
        self.send_command(command_a)
        self.send_command(command_d)
    
    def enable_callback(self, msg, motor_id):
        """Enable/disable motor - Command: [motor_id]E[0/1]"""
        value = 1 if msg.data else 0
        command = f'{motor_id}E{value}'
        self.get_logger().info(f"Motor {motor_id} enable: {value}")
        self.send_command(command)
    
    def reset_callback(self, request, response, motor_id):
        """Reset motor - Command: [motor_id]R"""
        command = f'{motor_id}R'
        if self.ser_pico is not None:
            try:
                self.send_command(command)
                self.get_logger().info(f"Sent reset command to motor {motor_id}")
                response.success = True
                response.message = f"Reset command sent to motor {motor_id}"
            except Exception as e:
                response.success = False
                response.message = f"Failed to send reset: {str(e)}"
        else:
            response.success = False
            response.message = "Cannot send reset: Pico not connected"
        return response
    
    def recalibrate_callback(self, request, response):
        """Recalibrate all motors - Command: K"""
        command = 'K'
        if self.ser_pico is not None:
            try:
                self.send_command(command)
                self.get_logger().info("Sent recalibrate command to all motors")
                response.success = True
                response.message = "Recalibration command sent"
            except Exception as e:
                response.success = False
                response.message = f"Failed to send recalibration: {str(e)}"
        else:
            response.success = False
            response.message = "Cannot send recalibration: Pico not connected"
        return response

    def destroy_node(self):
        global stop_thread
        stop_thread = True
        if hasattr(self, 'read_thread'):
            self.read_thread.join()
        if hasattr(self, 'ser_pico') and self.ser_pico is not None:
            self.ser_pico.close()
        self.get_logger().info("Serial port closed.")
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
