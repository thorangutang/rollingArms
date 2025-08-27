#!/usr/bin/env python3

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from rclpy.timer import Timer
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType



from dynamixel_sdk import *





# Protocol version
PROTOCOL_VERSION = 2.0

# Default settings
TORQUE_ENABLE = 1  # Value for enabling the torque
TORQUE_DISABLE = 0  # Value for disabling the torque
DXL_MOVING_STATUS_THRESHOLD = 20  # Dynamixel moving status threshold

# Set initial speed and acceleration
INITIAL_DXL_SPEED = 900  # Initial speed value
INITIAL_DXL_ACCELERATION = 900  # Initial acceleration value

# Control table addresses
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
ADDR_PROFILE_VELOCITY = 112  # Address for setting profile velocity
ADDR_PROFILE_ACCELERATION = 108  # Address for setting profile acceleration

ADDR_POSITION_P_GAIN = 84 

ADDR_CURRENT_LIMIT = 38
ADDR_PWM_LIMIT = 36


MAX_REPORTING_RATE = 100.0  # Maximum allowed reporting rate in Hz

MIN_P_GAIN = 0
MAX_P_GAIN = 16383  # Adjust this based on your Dynamixel model's specificatio


class MotorControlNode(Node):
    def __init__(self):
        super().__init__('motor_control_node')
        
        self.BAUDRATE = 57600
        self.DEVICENAME = '/dev/ttyACM0'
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
        ]
        
        # Publish positions to the ros graph
        self.position_publishers = {}
        for motor in self.motors:
            position_topic = f'/motor{motor["id"]}/position'
            self.position_publishers[motor['id']] = self.create_publisher(Int32, position_topic, 10)
        
        # Declare parameters
        self.declare_parameter(
            'reporting_rate', 
            20.0,  # Default to 20Hz (50ms)
            ParameterDescriptor(description='Reporting rate in Hz for motor positions')
        )
        
        for motor in self.motors:
            motor_id = motor['id']
            self.declare_parameter(
                f'position_p_gain_motor{motor_id}', 
                800,  # Default value, adjust as needed
                ParameterDescriptor(description=f'Position P gain for motor {motor_id}')
            )
        
        # Create a timer with the initial rate
        self.reporting_timer = self.create_timer(1.0 / self.get_parameter('reporting_rate').value, self.report_positions)

        # Add a parameter callback
        self.add_on_set_parameters_callback(self.parameter_callback)
        
        for motor in self.motors:
            motor_id = motor['id']
            self.enable_torque(motor_id)
            self.initialize_and_set_speed(motor_id, INITIAL_DXL_SPEED)
            self.initialize_and_set_acceleration(motor_id, INITIAL_DXL_ACCELERATION)
            initial_p_gain = self.get_parameter(f'position_p_gain_motor{motor_id}').value
            self.set_position_p_gain(motor_id, initial_p_gain)

            # Subscribe to target position, speed, acceleration, and torque for each motor
            self.create_subscription(Int32, motor['target_topic'], lambda msg, motor_id=motor_id: self.target_callback(msg, motor_id), 10)
            self.create_subscription(Int32, motor['speed_topic'], lambda msg, motor_id=motor_id: self.speed_callback(msg, motor_id), 10)
            self.create_subscription(Int32, motor['acceleration_topic'], lambda msg, motor_id=motor_id: self.acceleration_callback(msg, motor_id), 10)
            self.create_subscription(Int32, motor['torque_topic'], lambda msg, motor_id=motor_id: self.torque_callback(msg, motor_id), 10)
        

    def enable_torque(self, motor_id):
        # Enable Dynamixel torque
        dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(
            self.portHandler, motor_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to enable torque for motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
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
            

    def set_current_limit(self, motor_id, limit):
        dxl_comm_result, dxl_error = self.packetHandler.write2ByteTxRx(
            self.portHandler, motor_id, ADDR_CURRENT_LIMIT, limit
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to set current limit for motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
        else:
            self.get_logger().info(f'Set current limit to: {limit} for motor {motor_id}')

    def set_pwm_limit(self, motor_id, limit):
        dxl_comm_result, dxl_error = self.packetHandler.write2ByteTxRx(
            self.portHandler, motor_id, ADDR_PWM_LIMIT, limit
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to set PWM limit for motor {motor_id}: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code for motor {motor_id}: {self.packetHandler.getRxPacketError(dxl_error)}')
        else:
            self.get_logger().info(f'Set PWM limit to: {limit} for motor {motor_id}')


    def target_callback(self, msg, motor_id):
        target_position = msg.data
        self.set_goal_position(motor_id, target_position)

    def speed_callback(self, msg, motor_id):
        speed = msg.data
        self.initialize_and_set_speed(motor_id, speed)

    def acceleration_callback(self, msg, motor_id):
        acceleration = msg.data
        self.initialize_and_set_acceleration(motor_id, acceleration)

    def torque_callback(self, msg, motor_id):
        torque_command = msg.data
        if torque_command == TORQUE_ENABLE:
            self.enable_torque(motor_id)
        elif torque_command == TORQUE_DISABLE:
            self.disable_torque(motor_id)
        else:
            self.get_logger().warning(f'Invalid torque command {torque_command} for motor {motor_id}')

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
            if param.name == 'reporting_rate':
                if param.type_ == param.Type.DOUBLE:
                    new_rate = param.value
                    if new_rate <= 0:
                        return SetParametersResult(successful=False, reason='Reporting rate must be positive')
                    if new_rate > MAX_REPORTING_RATE:
                        self.get_logger().warn(f'Requested rate {new_rate} Hz exceeds maximum allowed rate of {MAX_REPORTING_RATE} Hz. Setting to maximum.')
                        new_rate = MAX_REPORTING_RATE
                    
                    # Update the timer with the new rate
                    self.reporting_timer.cancel()
                    self.reporting_timer = self.create_timer(1.0 / new_rate, self.report_positions)
                    self.get_logger().info(f'Updated reporting rate to {new_rate} Hz')
                    return SetParametersResult(successful=True)
                else:
                    return SetParametersResult(successful=False, reason='reporting_rate must be a double')
            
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
            elif param.name.startswith('current_limit_'):
                motor_id = int(param.name.split('_')[-1])
                self.set_current_limit(motor_id, param.value.integer_value)
            elif param.name.startswith('pwm_limit_'):
                motor_id = int(param.name.split('_')[-1])
                self.set_pwm_limit(motor_id, param.value.integer_value)
        
        return SetParametersResult(successful=False, reason='Parameter not found')



    def __del__(self):
        # Disable Dynamixel torque and close port properly on shutdown
        for motor in self.motors:
            self.disable_torque(motor['id'])
        self.portHandler.closePort()
        self.get_logger().info('Closed port')

def main(args=None):
    rclpy.init(args=args)
    node = MotorControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        del node
        rclpy.shutdown()

if __name__ == '__main__':
    main()
