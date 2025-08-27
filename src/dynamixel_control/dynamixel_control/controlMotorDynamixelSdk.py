#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32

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

class MotorControlNode(Node):
    def __init__(self):
        super().__init__('motor_control_node')

        # Dynamixel settings
        self.DXL_ID = 4  # Example Dynamixel ID
        self.BAUDRATE = 57600  # Example baudrate
        self.DEVICENAME = '/dev/ttyACM0'  # Example device name
        self.PROTOCOL_VERSION = 2.0  # Example protocol version

        # Initialize Dynamixel SDK components
        self.portHandler = PortHandler(self.DEVICENAME)
        self.packetHandler = PacketHandler(self.PROTOCOL_VERSION)

        # Open port
        if self.portHandler.openPort():
            self.get_logger().info('Opened port successfully')
        else:
            self.get_logger().error('Failed to open port')
            return

        # Set port baudrate
        if self.portHandler.setBaudRate(self.BAUDRATE):
            self.get_logger().info('Changed baudrate successfully')
        else:
            self.get_logger().error('Failed to change baudrate')
            self.portHandler.closePort()
            return

        # Enable Dynamixel torque
        self.enable_torque()

        # Initialize and set speed and acceleration
        self.initialize_and_set_speed(INITIAL_DXL_SPEED)
        self.initialize_and_set_acceleration(INITIAL_DXL_ACCELERATION)

        # Subscribe to receive target positions
        self.subscription = self.create_subscription(
            Int32,
            '/motor4/target',
            self.target_callback,
            10
        )

        # Subscribe to receive speed
        self.speed_subscription = self.create_subscription(
            Int32,
            '/motor4/speed',
            self.speed_callback,
            10
        )

        # Subscribe to receive acceleration
        self.acceleration_subscription = self.create_subscription(
            Int32,
            '/motor4/acceleration',
            self.acceleration_callback,
            10
        )

    def enable_torque(self):
        # Enable Dynamixel torque
        dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(
            self.portHandler, self.DXL_ID, ADDR_TORQUE_ENABLE, TORQUE_ENABLE
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to enable torque: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code: {self.packetHandler.getRxPacketError(dxl_error)}')
        else:
            self.get_logger().info('Torque enabled successfully')

    def initialize_and_set_speed(self, speed):
        # Set initial speed of Dynamixel servo
        dxl_comm_result, dxl_error = self.packetHandler.write4ByteTxRx(
            self.portHandler,
            self.DXL_ID,
            ADDR_PROFILE_VELOCITY,
            speed
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to set speed: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code: {self.packetHandler.getRxPacketError(dxl_error)}')
        else:
            self.get_logger().info(f'Set speed to: {speed}')

    def initialize_and_set_acceleration(self, acceleration):
        # Set initial acceleration of Dynamixel servo
        dxl_comm_result, dxl_error = self.packetHandler.write4ByteTxRx(
            self.portHandler,
            self.DXL_ID,
            ADDR_PROFILE_ACCELERATION,
            acceleration
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to set acceleration: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code: {self.packetHandler.getRxPacketError(dxl_error)}')
        else:
            self.get_logger().info(f'Set acceleration to: {acceleration}')

    def target_callback(self, msg):
        target_position = msg.data
        self.set_goal_position(target_position)

    def speed_callback(self, msg):
        speed = msg.data
        self.initialize_and_set_speed(speed)

    def acceleration_callback(self, msg):
        acceleration = msg.data
        self.initialize_and_set_acceleration(acceleration)

    def set_goal_position(self, goal_position):
        # Write goal position to Dynamixel servo
        dxl_comm_result, dxl_error = self.packetHandler.write4ByteTxRx(
            self.portHandler,
            self.DXL_ID,
            ADDR_GOAL_POSITION,
            goal_position
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to set goal position: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code: {self.packetHandler.getRxPacketError(dxl_error)}')
        else:
            self.get_logger().info(f'Set goal position to: {goal_position}')

    def __del__(self):
        # Disable Dynamixel torque and close port properly on shutdown
        dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(
            self.portHandler, self.DXL_ID, ADDR_TORQUE_ENABLE, TORQUE_DISABLE
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to disable torque: {self.packetHandler.getTxRxResult(dxl_comm_result)}')
        elif dxl_error != 0:
            self.get_logger().error(f'Error code: {self.packetHandler.getRxPacketError(dxl_error)}')
        else:
            self.get_logger().info('Torque disabled successfully')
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
