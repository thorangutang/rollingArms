from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import LogInfo
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='neopixel_controller',
            namespace='',
            executable='neopixel_node',
            name='neopixel',
            arguments=['--ros-args', '--log-level', 'error']  # Only show errors
        ),
        Node(
            package='dynamixel_control',
            namespace='',
            executable='dynamixel_control_dynamic',
            name='dynamixel',
            arguments=['--ros-args', '--log-level', 'error']  # Only show errors
        ),
        Node(
            package='simpleFOC_control',
            namespace='',
            executable='simpleFOC_node',
            name='simpleFOC',
            arguments=['--ros-args', '--log-level', 'error']  # Only show errors
        ),
        Node(
            package='dwm1001_position_report',
            namespace='',
            executable='dwm1001_position_report',
            name='dwm1001',
            arguments=['--ros-args', '--log-level', 'error']
        ),
        Node(
            package='omni_control_package',
            namespace='',
            executable='omni_control_node',
            name='omni_control',
            arguments=['--ros-args', '--log-level', 'error']  # Only show errors
        ),
        Node(
            package='omni_control_package',
            namespace='',
            executable='position_controller_node',
            name='position_controller',
            arguments=['--ros-args', '--log-level', 'error']  # Only show errors
        ),
        Node(
            package='bno085_driver',
            namespace='',
            executable='bno085_node',
            name='bno085',
            arguments=['--ros-args', '--log-level', 'error']  # Only show errors
        )
    ])