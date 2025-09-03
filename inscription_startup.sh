#!/bin/bash

source /opt/ros/jazzy/setup.bash  # Replace with your ROS2 installation path

source /home/thor/ros2_inscription2/venv/bin/activate

source /home/thor/ros2_inscription2/install/local_setup.bash

export PYTHONPATH=$PYTHONPATH:/home/thor/ros2_inscription2/venv/lib/python3.12/site-packages

echo "ROS2 Inscription workspace Sourced"


#ros2 run neopixel_controller neopixel_node 

#ros2 run dynamixel_control dynamixel_control_dynamic
