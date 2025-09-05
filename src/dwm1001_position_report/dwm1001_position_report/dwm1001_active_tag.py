#!/usr/bin/env python3

# Standard library imports
from pathlib import Path
import sys
from typing import NoReturn
import time

# Third party imports
from serial import Serial
from serial.tools import list_ports

# Allows us to find dwm1001 library without installing it
sys.path.append(str(Path(__file__).resolve().parents[1]))
import dwm1001

# ROS 2 imports
import rclpy
from rclpy.node import Node
from std_msgs.msg import String  # Assuming position is a string; adjust if needed
from geometry_msgs.msg import Point

def find_serial_port(serial_number: str) -> str:
    """Find the serial port for a device with the given serial number."""
    ports = list_ports.comports()
    for port in ports:
        if port.serial_number == serial_number:
            return port.device
    raise RuntimeError(f"No device found with serial number {serial_number}")

class DWM1001PositionNode(Node):
    def __init__(self):
        super().__init__('dwm1001_position_node')
        
        # Declare and get the serial_number parameter with a default value
        self.declare_parameter('serial_number', '000760202391')
        serial_number = self.get_parameter('serial_number').get_parameter_value().string_value
        
        try:
            port = find_serial_port(serial_number)
            self.serial_handle = Serial(port, baudrate=115_200)
            self.get_logger().info(f"Connected to DWM1001 on port {port}")
        except Exception as e:
            self.get_logger().error(f"Failed to connect to DWM1001: {str(e)}")
            raise
            
        self.tag = dwm1001.ActiveTag(self.serial_handle)
        self.publisher_ = self.create_publisher(Point, '/inscription1/position', 10)
        self.get_logger().info("DWM1001 Position Node started")
        self.start_position_reporting()

    def start_position_reporting(self):
        try:
            self.tag.start_position_reporting()
            
            # Track consecutive errors for better diagnostics
            consecutive_errors = 0
            last_valid_position = None
            
            while rclpy.ok():
                try:
                    position = self.tag.position  # Get the TagPosition object
                    msg = Point()
                    msg.x = position.x_m
                    msg.y = position.y_m
                    msg.z = position.z_m
                    self.publisher_.publish(msg)
                    self.get_logger().info(f"Published Position: x={msg.x}, y={msg.y}, z={msg.z}")
                    
                    # Reset error counter on successful read
                    consecutive_errors = 0
                    last_valid_position = msg
                    
                except dwm1001.ParsingError as e:
                    consecutive_errors += 1
                    
                    # Log with different severity based on error frequency
                    if consecutive_errors <= 3:
                        self.get_logger().warn(f"Position parsing error #{consecutive_errors}: {e}")
                    else:
                        self.get_logger().error(f"Multiple consecutive parsing errors (#{consecutive_errors}): {e}")
                    
                    # Clear serial buffer to prevent data buildup
                    if hasattr(self, 'serial_handle') and self.serial_handle.is_open:
                        self.serial_handle.reset_input_buffer()
                    
                    # Progressive delay - longer delays for repeated errors
                    delay = min(0.5 * consecutive_errors, 2.0)
                    time.sleep(delay)
                    
                except Exception as e:
                    consecutive_errors += 1
                    self.get_logger().error(f"Unexpected error #{consecutive_errors}: {e}")
                    
                    # Clear serial buffer
                    if hasattr(self, 'serial_handle') and self.serial_handle.is_open:
                        self.serial_handle.reset_input_buffer()
                    
                    # Longer delay for unexpected errors
                    time.sleep(1.0)
                    
        except KeyboardInterrupt:
            pass
        finally:
            if hasattr(self, 'serial_handle') and self.serial_handle.is_open:
                self.serial_handle.close()

def main(args=None):
    try:
        rclpy.init(args=args)
        node = DWM1001PositionNode()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            if hasattr(node, 'serial_handle') and node.serial_handle.is_open:
                node.serial_handle.close()
            if rclpy.ok():
                node.destroy_node()
    finally:
        try:
            rclpy.try_shutdown()
        except Exception:
            pass

if __name__ == '__main__':
    main()