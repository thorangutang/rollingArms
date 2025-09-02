#!/usr/bin/env python3

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from rclpy.timer import Timer
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.parameter import Parameter
# No service import needed
import serial.tools.list_ports  # Add this import



from dynamixel_sdk import *

#new
# Protocol version
PROTOCOL_VERSION = 2.0

# Default settings
TORQUE_ENABLE = 1  # Value for enabling the torque
TORQUE_DISABLE = 0  # Value for disabling the torque
DXL_MOVING_STATUS_THRESHOLD = 20  # Dynamixel moving status threshold

# Set initial speed and acceleration for XL430
INITIAL_DXL_SPEED = 500  # Initial speed value (range: 0-1023)
INITIAL_DXL_ACCELERATION = 100  # Initial acceleration value (range: 0-32767)

# Control table addresses
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
ADDR_PROFILE_VELOCITY = 112  # Address for setting profile velocity
ADDR_PROFILE_ACCELERATION = 108  # Address for setting profile acceleration

ADDR_POSITION_P_GAIN = 84 

ADDR_GOAL_PWM = 100  # Replace with the actual address from your Dynamixel's control table
ADDR_GOAL_CURRENT = 102  # Replace with the actual address from your Dynamixel's control table

ADDR_HARDWARE_ERROR_STATUS = 70  # Address for Hardware Error Status

# Define limits for XL430 series
MIN_PWM_LIMIT = 0
MAX_PWM_LIMIT = 885  # XL430 PWM limit (0-885)
MIN_CURRENT_LIMIT = 0
MAX_CURRENT_LIMIT = 1023  # Note: XL430 uses PWM control, not current control


MAX_REPORTING_RATE = 100  # Maximum allowed reporting rate in Hz

MIN_P_GAIN = 0
MAX_P_GAIN = 16383  # Adjust this based on your Dynamixel model's specificatio

# Change Hz to ms
MIN_REPORTING_PERIOD = 10  # Minimum period of 10ms (maximum rate of 100Hz)
DEFAULT_REPORTING_PERIOD = 2000  # Default to 250ms (4Hz)

# Add default serial number constant
DEFAULT_DYNAMIXEL_SERIAL = '57DF2C5450304A46462E3120FF0B2A13'

def find_serial_device(serial_number):
    """Find the port name for a device with the given serial number."""
    if not serial_number:  # Skip if serial number is empty
        return None
    ports = serial.tools.list_ports.comports()
    for port in ports:
        if port.serial_number == serial_number:
            return port.device
    return None

class MotorControlNode(Node):
    def __init__(self):
        super().__init__('motor_control_node')
        
        # Declare parameters
        self.declare_parameter('dynamixel_serial', DEFAULT_DYNAMIXEL_SERIAL)
        self.declare_parameter('reboot_motor', 0,
            ParameterDescriptor(
                description='Set to motor ID to reboot that motor. Will auto-reset to 0.',
                additional_constraints='Valid values: 0 (no reboot) or motor ID (1-8)'
            )
        )
        
        # Get serial number from parameter
        dynamixel_serial = self.get_parameter('dynamixel_serial').value
        
        # List all available ports for debugging
        ports = serial.tools.list_ports.comports()
        for port in ports:
            self.get_logger().info(f"Found device: {port.device}, "
                                f"Serial: {port.serial_number}, "
                                f"Manufacturer: {port.manufacturer}")

        # Find the correct port using serial number
        self.DEVICENAME = find_serial_device(dynamixel_serial)
        if not self.DEVICENAME:
            self.get_logger().error(f"Could not find device with serial {dynamixel_serial}")
            raise RuntimeError(f"Could not find device with serial {dynamixel_serial}")
            
        self.get_logger().info(f"Using port {self.DEVICENAME} for Dynamixel controller")
        
        self.BAUDRATE = 57600
        self.PROTOCOL_VERSION = 2.0

        # Initialize Dynamixel SDK components
        self.portHandler = PortHandler(self.DEVICENAME)
        self.packetHandler = PacketHandler(self.PROTOCOL_VERSION)

        # Open port
        if not self.portHandler.openPort():
            self.get_logger().error('Failed to open port')
            raise RuntimeError('Failed to open port')

        # Set port baudrate
        if not self.portHandler.setBaudRate(self.BAUDRATE):
            self.get_logger().error('Failed to change baudrate')
            self.portHandler.closePort()
            raise RuntimeError('Failed to change baudrate')

        self.get_logger().info('Opened port successfully')
        self.get_logger().info('Changed baudrate successfully')
        

            # Dynamixel settings for four motors
        self.motors = [
            {'id': 1, 'target_topic': '/motor1/target', 'speed_topic': '/motor1/speed', 'acceleration_topic': '/motor1/acceleration', 'torque_topic': '/motor1/torque'},
            {'id': 2, 'target_topic': '/motor2/target', 'speed_topic': '/motor2/speed', 'acceleration_topic': '/motor2/acceleration', 'torque_topic': '/motor2/torque'},
            {'id': 3, 'target_topic': '/motor3/target', 'speed_topic': '/motor3/speed', 'acceleration_topic': '/motor3/acceleration', 'torque_topic': '/motor3/torque'},
            {'id': 4, 'target_topic': '/motor4/target', 'speed_topic': '/motor4/speed', 'acceleration_topic': '/motor4/acceleration', 'torque_topic': '/motor4/torque'},
            {'id': 5, 'target_topic': '/motor5/target', 'speed_topic': '/motor5/speed', 'acceleration_topic': '/motor5/acceleration', 'torque_topic': '/motor5/torque'},
            {'id': 6, 'target_topic': '/motor6/target', 'speed_topic': '/motor6/speed', 'acceleration_topic': '/motor6/acceleration', 'torque_topic': '/motor6/torque'},
            {'id': 7, 'target_topic': '/motor7/target', 'speed_topic': '/motor7/speed', 'acceleration_topic': '/motor7/acceleration', 'torque_topic': '/motor7/torque'},
            {'id': 8, 'target_topic': '/motor8/target', 'speed_topic': '/motor8/speed', 'acceleration_topic': '/motor8/acceleration', 'torque_topic': '/motor8/torque'},
        ]
        
        # Publish positions to the ros graph
        self.position_publishers = {}
        for motor in self.motors:
            position_topic = f'/motor{motor["id"]}/position'
            self.position_publishers[motor['id']] = self.create_publisher(Int32, position_topic, 10)
        
        # Declare parameters
        self.declare_parameter(
            'reporting_period_ms', 
            DEFAULT_REPORTING_PERIOD,  # Default to 250ms
            ParameterDescriptor(description='Reporting period in milliseconds for motor positions')
        )
        
        for motor in self.motors:
            motor_id = motor['id']
            self.declare_parameter(
                f'position_p_gain_motor{motor_id}', 
                800,  # Default value, adjust as needed
                ParameterDescriptor(description=f'Position P gain for motor {motor_id}')
            )
            self.declare_parameter(
                f'goal_pwm_motor{motor_id}',
                MAX_PWM_LIMIT,  # Default value, adjust as needed
                ParameterDescriptor(description=f'Goal PWM for motor {motor_id}')
            )
            self.declare_parameter(
                f'goal_current_motor{motor_id}',
                MAX_CURRENT_LIMIT,  # Default value, adjust as needed
                ParameterDescriptor(description=f'Goal current for motor {motor_id}')
            )
        
        # Create a timer with the initial period
        period_ms = self.get_parameter('reporting_period_ms').value
        self.reporting_timer = self.create_timer(period_ms / 1000.0, self.report_positions)

        # Add a parameter callback
        self.add_on_set_parameters_callback(self.parameter_callback)
        
        for motor in self.motors:
            motor_id = motor['id']
            
            # First disable torque (in case it was enabled)
            self.disable_torque(motor_id)
            
            # Set operating parameters while torque is disabled
            initial_pwm_limit = self.get_parameter(f'goal_pwm_motor{motor_id}').value
            self.set_goal_pwm(motor_id, initial_pwm_limit)
            initial_p_gain = self.get_parameter(f'position_p_gain_motor{motor_id}').value
            self.set_position_p_gain(motor_id, initial_p_gain)
            
            # Set motion parameters
            self.initialize_and_set_speed(motor_id, INITIAL_DXL_SPEED)
            self.initialize_and_set_acceleration(motor_id, INITIAL_DXL_ACCELERATION)
            
            # Enable torque last
            self.enable_torque(motor_id)

            # Add command queues for each motor
            self.motor_command_queues = {motor['id']: [] for motor in self.motors}

            # Modify the subscriptions section to use a single callback for each motor
            # Add parameter callback for reboot
            self.add_on_set_parameters_callback(self.parameter_callback)

            for motor in self.motors:
                motor_id = motor['id']
                # Create a single callback for each motor that handles all parameters
                self.create_subscription(
                    Int32, 
                    motor['speed_topic'], 
                    lambda msg, mid=motor_id: self.handle_motor_command(mid, 'speed', msg.data), 
                    10
                )
                self.create_subscription(
                    Int32, 
                    motor['acceleration_topic'], 
                    lambda msg, mid=motor_id: self.handle_motor_command(mid, 'acceleration', msg.data), 
                    10
                )
                self.create_subscription(
                    Int32, 
                    motor['target_topic'], 
                    lambda msg, mid=motor_id: self.handle_motor_command(mid, 'target', msg.data), 
                    10
                )

    def enable_torque(self, motor_id):
        # Enable Dynamixel torque
        dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(
            self.portHandler, motor_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to enable torque for motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
            self.check_hardware_error(motor_id)
        else:
            self.get_logger().info(f'Torque enabled successfully for motor {motor_id}')

    def disable_torque(self, motor_id):
        # Disable Dynamixel torque
        dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(
            self.portHandler, motor_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to disable torque for motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
        else:
            self.get_logger().info(f'Torque disabled successfully for motor {motor_id}')

    def initialize_and_set_speed(self, motor_id, speed):
        # Set initial speed of Dynamixel servo
        dxl_comm_result, dxl_error = self.packetHandler.write4ByteTxRx(
            self.portHandler,
            motor_id,
            ADDR_PROFILE_VELOCITY,
            speed
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to set speed for motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
        else:
            self.get_logger().info(f'Set speed to: {speed} for motor {motor_id}')

    def initialize_and_set_acceleration(self, motor_id, acceleration):
        # Set initial acceleration of Dynamixel servo
        dxl_comm_result, dxl_error = self.packetHandler.write4ByteTxRx(
            self.portHandler,
            motor_id,
            ADDR_PROFILE_ACCELERATION,
            acceleration
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to set acceleration for motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
        else:
            self.get_logger().info(f'Set acceleration to: {acceleration} for motor {motor_id}')
            
    def set_goal_pwm(self, motor_id, pwm_limit):
        # Set Goal PWM for Dynamixel servo
        if MIN_PWM_LIMIT <= pwm_limit <= MAX_PWM_LIMIT:
            self.get_logger().info(f'Attempting to set PWM limit to {pwm_limit} for motor {motor_id}')
            dxl_comm_result, dxl_error = self.packetHandler.write2ByteTxRx(
                self.portHandler, motor_id, ADDR_GOAL_PWM, pwm_limit
            )
            if dxl_comm_result != COMM_SUCCESS:
                self.get_logger().error(f'Failed to set Goal PWM for motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
            elif dxl_error != 0:
                self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
                self.get_logger().error(f'PWM value that caused error: {pwm_limit}')
            else:
                self.get_logger().info(f'Goal PWM set successfully to {pwm_limit} for motor {motor_id}')
        else:
            self.get_logger().error(f'Invalid PWM limit value: {pwm_limit} for motor {motor_id}. Must be between {MIN_PWM_LIMIT} and {MAX_PWM_LIMIT}')

    def set_goal_current(self, motor_id, current_limit):
        # Set Goal Current for Dynamixel servo
        if MIN_CURRENT_LIMIT <= current_limit <= MAX_CURRENT_LIMIT:
            dxl_comm_result, dxl_error = self.packetHandler.write2ByteTxRx(
                self.portHandler, motor_id, ADDR_GOAL_CURRENT, current_limit
            )
            if dxl_comm_result != COMM_SUCCESS:
                self.get_logger().error(f'Failed to set Goal Current for motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
            elif dxl_error != 0:
                self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
            else:
                self.get_logger().info(f'Goal Current set successfully for motor {motor_id}')
        else:
            self.get_logger().error(f'Invalid Current limit value: {current_limit} for motor {motor_id}')

    def handle_motor_command(self, motor_id, command_type, value):
        """Handle incoming motor commands and ensure proper order of execution"""
        queue = self.motor_command_queues[motor_id]
        
        if command_type == 'speed':
            # Clear any existing speed commands
            queue = [cmd for cmd in queue if cmd[0] != 'speed']
            queue.append(('speed', value))
        elif command_type == 'acceleration':
            # Clear any existing acceleration commands
            queue = [cmd for cmd in queue if cmd[0] != 'acceleration']
            queue.append(('acceleration', value))
        elif command_type == 'target':
            # Clear any existing target commands
            queue = [cmd for cmd in queue if cmd[0] != 'target']
            queue.append(('target', value))
        
        self.motor_command_queues[motor_id] = queue
        
        # Execute commands in the correct order if we have all three
        if len(queue) == 3:
            # Execute in order: speed, acceleration, target
            for cmd_type in ['speed', 'acceleration', 'target']:
                cmd = next((cmd for cmd in queue if cmd[0] == cmd_type), None)
                if cmd:
                    self.execute_motor_command(motor_id, cmd[0], cmd[1])
            
            # Clear the queue after execution
            self.motor_command_queues[motor_id] = []

    def execute_motor_command(self, motor_id, command_type, value):
        """Execute a single motor command"""
        if command_type == 'speed':
            self.initialize_and_set_speed(motor_id, value)
        elif command_type == 'acceleration':
            self.initialize_and_set_acceleration(motor_id, value)
        elif command_type == 'target':
            self.set_goal_position(motor_id, value)

    def set_goal_position(self, motor_id, goal_position):
        # Write goal position to Dynamixel servo
        dxl_comm_result, dxl_error = self.packetHandler.write4ByteTxRx(
            self.portHandler,
            motor_id,
            ADDR_GOAL_POSITION,
            goal_position
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to set goal position for motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
        else:
            self.get_logger().info(f'Set goal position to: {goal_position} for motor {motor_id}')
            
    def report_positions(self):
        for motor in self.motors:
            motor_id = motor['id']
            # Read the current position
            dxl_present_position, dxl_comm_result, dxl_error = self.packetHandler.read4ByteTxRx(
                self.portHandler, motor_id, ADDR_PRESENT_POSITION)
            
            if dxl_comm_result != COMM_SUCCESS:
                self.get_logger().error(f'Failed to read position for motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
            elif dxl_error != 0:
                self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
                self.check_hardware_error(motor_id)  # Check hardware error status when an error occurs
            else:
                # Publish the position
                msg = Int32()
                msg.data = dxl_present_position
                self.position_publishers[motor_id].publish(msg)
                self.get_logger().debug(f'Published position for motor {motor_id}: {dxl_present_position}')
                
    def set_position_p_gain(self, motor_id, p_gain):
        dxl_comm_result, dxl_error = self.packetHandler.write2ByteTxRx(
            self.portHandler,
            motor_id,
            ADDR_POSITION_P_GAIN,
            p_gain
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to set Position P gain for motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
        else:
            self.get_logger().info(f'Set Position P gain to: {p_gain} for motor {motor_id}')
            
    from rcl_interfaces.msg import SetParametersResult
    
    
    def parameter_callback(self, params):
        for param in params:
            if param.name == 'reporting_period_ms':
                if param.type_ == param.Type.INTEGER:
                    new_period = param.value
                    if new_period < MIN_REPORTING_PERIOD:
                        return SetParametersResult(successful=False, 
                            reason=f'Reporting period must be at least {MIN_REPORTING_PERIOD}ms')
                    
                    # Update the timer with the new period
                    self.reporting_timer.cancel()
                    self.reporting_timer = self.create_timer(new_period / 1000.0, self.report_positions)
                    self.get_logger().info(f'Updated reporting period to {new_period}ms')
                    return SetParametersResult(successful=True)
                else:
                    return SetParametersResult(successful=False, reason='reporting_period_ms must be an integer')
            
            elif param.name.startswith('position_p_gain_motor'):
                if param.type_ == param.Type.INTEGER:
                    new_p_gain = param.value
                    if MIN_P_GAIN <= new_p_gain <= MAX_P_GAIN:
                        motor_id = int(param.name.split('motor')[1])
                        self.set_position_p_gain(motor_id, new_p_gain)
                        self.get_logger().info(f'Updated Position P gain to {new_p_gain} for motor {motor_id}')
                        return SetParametersResult(successful=True)
                    else:
                        return SetParametersResult(successful=False, 
                                                reason=f'Position P gain must be between {MIN_P_GAIN} and {MAX_P_GAIN}')
                else:
                    return SetParametersResult(successful=False, reason=f'{param.name} must be an integer')
                
                
            elif param.name.startswith('goal_pwm_motor'):
                if param.type_ == param.Type.INTEGER:
                    new_pwm_limit = param.value
                    if MIN_PWM_LIMIT <= new_pwm_limit <= MAX_PWM_LIMIT:
                        motor_id = int(param.name.split('motor')[1])
                        self.set_goal_pwm(motor_id, new_pwm_limit)
                        self.get_logger().info(f'Updated PWM limit to {new_pwm_limit} for motor {motor_id}')
                        return SetParametersResult(successful=True)
                    else:
                        return SetParametersResult(successful=False, 
                                                reason=f'PWM limit must be between {MIN_PWM_LIMIT} and {MAX_PWM_LIMIT}')
                else:
                    return SetParametersResult(successful=False, reason=f'{param.name} must be an integer')

            elif param.name.startswith('goal_current_motor'):
                if param.type_ == param.Type.INTEGER:
                    new_current_limit = param.value
                    if MIN_CURRENT_LIMIT <= new_current_limit <= MAX_CURRENT_LIMIT:
                        motor_id = int(param.name.split('motor')[1])
                        self.set_goal_current(motor_id, new_current_limit)
                        self.get_logger().info(f'Updated current limit to {new_current_limit} for motor {motor_id}')
                        return SetParametersResult(successful=True)
                    else:
                        return SetParametersResult(successful=False, 
                                                reason=f'Current limit must be between {MIN_CURRENT_LIMIT} and {MAX_CURRENT_LIMIT}')
                else:
                    return SetParametersResult(successful(False), reason=f'{param.name} must be an integer')
        
        return SetParametersResult(successful=False, reason='Parameter not found')

    def check_hardware_error(self, motor_id):
        """Read and decode the hardware error status"""
        error_status, result, error = self.packetHandler.read1ByteTxRx(
            self.portHandler, motor_id, ADDR_HARDWARE_ERROR_STATUS
        )
        
        if result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to read hardware error status: {self.packetHandler.getTxRxResult(result)}')
            return
        
        # Decode the error bits
        error_messages = []
        if error_status & 0x01: error_messages.append("Input Voltage Error")
        if error_status & 0x02: error_messages.append("Overheating Error")
        if error_status & 0x04: error_messages.append("Motor Encoder Error")
        if error_status & 0x08: error_messages.append("Electrical Shock Error")
        if error_status & 0x10: error_messages.append("Overload Error")
        
        if error_messages:
            self.get_logger().error(f"Motor {motor_id} Hardware Errors: {', '.join(error_messages)}")
            # Attempt to reboot the motor if errors are detected
            self.get_logger().info(f"Attempting to reboot motor {motor_id} due to errors...")
            self.reboot_motor(motor_id)
        else:
            self.get_logger().info(f"Motor {motor_id} has no hardware errors")

    def reboot_motor(self, motor_id):
        """Reboot a Dynamixel motor"""
        import time
        
        # First disable torque as it's required before rebooting
        self.disable_torque(motor_id)
        
        # Execute reboot
        dxl_comm_result, dxl_error = self.packetHandler.reboot(self.portHandler, motor_id)
        
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to reboot motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
            return
        elif dxl_error != 0:
            self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
            return
            
        self.get_logger().info(f'Successfully rebooted motor {motor_id}')
        
        # Wait for motor to complete reboot
        self.get_logger().info(f'Waiting for motor {motor_id} to complete reboot...')
        time.sleep(2.0)  # Give motor time to complete reboot
        
        # Re-initialize motor
        try:
            # Disable torque first (in case it's enabled)
            self.disable_torque(motor_id)
            
            # Set operating parameters
            self.set_goal_pwm(motor_id, MAX_PWM_LIMIT)
            self.set_position_p_gain(motor_id, 800)  # Default P gain
            self.initialize_and_set_speed(motor_id, INITIAL_DXL_SPEED)
            self.initialize_and_set_acceleration(motor_id, INITIAL_DXL_ACCELERATION)
            
            # Enable torque last
            self.enable_torque(motor_id)
            self.get_logger().info(f'Motor {motor_id} reinitialized successfully')
        except Exception as e:
            self.get_logger().error(f'Failed to reinitialize motor {motor_id}: {str(e)}')

    def parameter_callback(self, params):
        """Handle parameter changes"""
        for param in params:
            if param.name == 'reboot_motor':
                if param.type_ == param.Type.INTEGER:
                    motor_id = param.value
                    if motor_id == 0:
                        # Ignore reset to 0
                        return SetParametersResult(successful=True)
                        
                    valid_ids = [motor['id'] for motor in self.motors]
                    if motor_id not in valid_ids:
                        return SetParametersResult(successful=False, 
                            reason=f'Invalid motor ID: {motor_id}. Valid IDs are: {valid_ids}')
                    
                    try:
                        self.get_logger().info(f'Rebooting motor {motor_id}...')
                        self.reboot_motor(motor_id)
                        self.get_logger().info(f'Successfully rebooted motor {motor_id}')
                        
                        # Auto-reset parameter to 0
                        self.set_parameters([Parameter('reboot_motor', Parameter.Type.INTEGER, 0)])
                        return SetParametersResult(successful=True)
                    except Exception as e:
                        msg = f'Failed to reboot motor {motor_id}: {str(e)}'
                        self.get_logger().error(msg)
                        return SetParametersResult(successful=False, reason=msg)
                else:
                    return SetParametersResult(successful=False, reason='reboot_motor must be an integer')
            
        return SetParametersResult(successful=True)

    def __del__(self):
        # Disable Dynamixel torque and close port properly on shutdown
        try:
            if hasattr(self, 'motors'):
                for motor in self.motors:
                    self.disable_torque(motor['id'])
            if hasattr(self, 'portHandler'):
                self.portHandler.closePort()
                self.get_logger().info('Closed port')
        except Exception as e:
            pass  # Suppress errors during shutdown

def main(args=None):
    rclpy.init(args=args)
    try:
        print("Creating node...")
        node = MotorControlNode()
        print("Node created, starting spin...")
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("Keyboard interrupt received")
        pass
    except Exception as e:
        print(f"Error occurred: {str(e)}")
        raise
    finally:
        print("Cleaning up...")
        if 'node' in locals():
            del node
        rclpy.shutdown()
        print("Shutdown complete")

if __name__ == '__main__':
    main()
