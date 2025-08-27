from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='neopixel_controller',
            namespace='', #namespace changes the address so that this becomes /neopixel1/neopixel
            executable='neopixel_node',
            name='neopixel'
        )
        
    ])