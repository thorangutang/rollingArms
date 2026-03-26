#!/usr/bin/env python3 14.20
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
from std_msgs.msg import Float32, Empty
from rcl_interfaces.msg import SetParametersResult
from std_srvs.srv import Empty as EmptySrv
import math

class SimplePositionController(Node):
    def __init__(self):
        super().__init__('simple_position_controller')
        
        # Publishers and Subscribers
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.position_sub = self.create_subscription(
            Point, 
            '/inscription1/position', 
            self.position_callback, 
            10
        )
        self.goal_sub = self.create_subscription(
            Point, 
            'goal_position', 
            self.goal_callback, 
            10
        )
        self.yaw_sub = self.create_subscription(
            Float32,
            'imu/yaw',
            self.yaw_callback,
            10
        )
        self.orientation_sub = self.create_subscription(
            Float32,
            'goal_orientation',
            self.orientation_callback,
            10
        )
        
        # Emergency stop service
        self.emergency_stop_service = self.create_service(
            EmptySrv,
            'emergency_stop',
            self.emergency_stop_callback
        )
        
        # Emergency stop topic (for immediate response)
        self.emergency_stop_sub = self.create_subscription(
            Empty,
            'emergency_stop',
            self.emergency_stop_topic_callback,
            10
        )
        
        # Reset emergency stop service
        self.reset_emergency_stop_service = self.create_service(
            EmptySrv,
            'reset_emergency_stop',
            self.reset_emergency_stop_callback
        )
        
        # Add all parameters
        self.declare_parameter('max_linear_vel', 0.2)
        self.declare_parameter('max_angular_vel', 0.5)
        self.declare_parameter('imu_offset', 90.0)
        self.declare_parameter('linear_accel', 0.5)  # m/s², how fast to ramp up speed
        
        # Get parameter values
        self.max_vel = self.get_parameter('max_linear_vel').value
        self.max_rot = self.get_parameter('max_angular_vel').value
        self.imu_offset = self.get_parameter('imu_offset').value
        self.linear_accel = self.get_parameter('linear_accel').value
        
        # Add warning about offset variability
        self.get_logger().warn(
            'IMU offset may need adjustment (90° or 270° typically work).\n'
            'If robot moves incorrectly, try different offset values.'
        )
        
        # Log initial parameters
        self.get_logger().info(
            f'Initial parameters:\n'
            f'  max_linear_vel: {self.max_vel:.2f} m/s\n'
            f'  max_angular_vel: {self.max_rot:.2f} rad/s\n'
            f'  linear_accel: {self.linear_accel:.2f} m/s²\n'
            f'  imu_offset: {self.imu_offset:.1f}°'
        )
        
        # Set up parameter callback
        self.add_on_set_parameters_callback(self.parameter_callback)
        
        # Controller parameters
        self.Kp = 1.2          # Position gain
        self.Kp_rot = 0.5      # Rotation gain
        self.tolerance = 0.2    # Position tolerance in meters
        self.last_velocity = 0.0  # Track last velocity for smooth acceleration
        
        # State variables
        self.current_position = None
        self.goal_position = None
        self.current_yaw = 0.0
        self.initial_yaw = None  # Will store orientation when movement starts
        self.goal_reached = False
        self.goal_orientation = None  # Will store desired orientation in degrees
        self.current_total = 0.0  # Track total rotation including multiple rotations
        self.current_rotations = 0
        self.target_rotations = 0
        self.last_yaw = None
        self.emergency_stop_active = False
        
        # Create a timer for control loop
        self.create_timer(0.1, self.control_loop)  # 10Hz control loop
        
        self.last_log_time = self.get_clock().now()
        self.log_interval = 0.1  # Log every 100ms
        
    def position_callback(self, msg: Point):
        self.current_position = msg
        
    def yaw_callback(self, msg: Float32):
        raw_yaw = msg.data
        adjusted_yaw = raw_yaw - self.imu_offset
        
        # Track total rotation by detecting wrap-around
        if hasattr(self, '_last_raw_yaw'):
            delta = raw_yaw - self._last_raw_yaw
            # Detect wrap-around
            if delta > 180:  # Wrapped from 359 to 0
                self.current_rotations -= 1
            elif delta < -180:  # Wrapped from 0 to 359
                self.current_rotations += 1
        
        self._last_raw_yaw = raw_yaw
        # Calculate total yaw including full rotations
        self.current_yaw = adjusted_yaw + (self.current_rotations * 360)
        
        # Log first few readings to help verify offset
        if not hasattr(self, '_initial_readings'):
            self._initial_readings = 0
        if self._initial_readings < 5:
            self.get_logger().info(
                f'IMU Reading #{self._initial_readings + 1}:\n'
                f'  Raw: {raw_yaw:.1f}°\n'
                f'  Offset: {self.imu_offset:.1f}°\n'
                f'  Adjusted: {adjusted_yaw:.1f}°\n'
                f'  If movement is incorrect, try different offset'
            )
            self._initial_readings += 1
        
        # Detect significant changes in IMU reading
        if hasattr(self, '_last_raw_yaw'):
            delta = abs(msg.data - self._last_raw_yaw)
            if delta > 45.0 and delta < 315.0:  # Ignore normal 0/360 crossings
                self.get_logger().warn(
                    f'Large IMU change detected!\n'
                    f'  Previous: {self._last_raw_yaw:.1f}°\n'
                    f'  Current: {msg.data:.1f}°\n'
                    f'  Delta: {delta:.1f}°\n'
                    f'  Current offset: {self.imu_offset:.1f}°'
                )
        self._last_raw_yaw = msg.data
        
    def goal_callback(self, msg: Point):
        self.goal_position = msg
        self.goal_reached = False
        # Store current orientation when movement starts
        self.initial_yaw = self.current_yaw
        self.get_logger().info(
            f'New goal: x={msg.x:.2f}, y={msg.y:.2f}\n'
            f'Storing initial yaw: {self.initial_yaw:.1f}°'
        )
        
    def orientation_callback(self, msg: Float32):
        """Callback for receiving goal orientation in degrees"""
        self.goal_orientation = msg.data
        # Calculate number of full rotations needed
        self.target_rotations = int(self.goal_orientation / 360)
        # Don't reset current_rotations or current_total
        if self.last_yaw is None:
            self.last_yaw = self.current_yaw
        self.get_logger().info(
            f'New orientation goal: {self.goal_orientation:.1f}° '
            f'({self.target_rotations} full rotations)'
        )
        
    def control_loop(self):
        if not self.current_position or self.initial_yaw is None:
            return
        
        # Emergency stop check - if active, send zero velocity and return
        if self.emergency_stop_active:
            self.stop_robot()
            return
            
        # Initialize velocities
        vx, vy, vrot = 0.0, 0.0, 0.0
        distance = 0.0
        goal_angle = 0.0
        current_yaw_rad = math.radians(self.current_yaw % 360)
        
        # Position control when there's a goal position
        if self.goal_position and not self.goal_reached:
            # Calculate position error in global frame
            dx = self.goal_position.x - self.current_position.x
            dy = self.goal_position.y - self.current_position.y
            distance = math.sqrt(dx**2 + dy**2)
            
            # Base velocity from distance (proportional control)
            desired_velocity = min(self.Kp * distance, self.max_vel)  # Apply max_vel limit here
            
            # Limit acceleration/deceleration
            dt = 0.1  # Our control loop runs at 10Hz
            max_velocity_change = self.linear_accel * dt
            
            # Smooth acceleration
            if desired_velocity > self.last_velocity:
                # Accelerating
                velocity = min(
                    desired_velocity,
                    self.last_velocity + max_velocity_change
                )
            else:
                # Decelerating
                velocity = max(
                    desired_velocity,
                    self.last_velocity - max_velocity_change
                )
            
            # Apply max_vel limit again after acceleration
            velocity = min(velocity, self.max_vel)
            
            # Log every 10th iteration for debugging
            if not hasattr(self, '_vel_debug_counter'):
                self._vel_debug_counter = 0
            self._vel_debug_counter = (self._vel_debug_counter + 1) % 10
            
            if self._vel_debug_counter == 0:
                self.get_logger().info(
                    f'Velocity Debug:\n'
                    f'  Max allowed: {self.max_vel:.2f} m/s\n'
                    f'  Kp * distance: {(self.Kp * distance):.2f} m/s\n'
                    f'  Desired: {desired_velocity:.2f} m/s\n'
                    f'  Last: {self.last_velocity:.2f} m/s\n'
                    f'  Current: {velocity:.2f} m/s\n'
                    f'  Accel limit: {max_velocity_change:.2f} m/s\n'
                    f'  Distance: {distance:.2f} m'
                )
            
            self.last_velocity = velocity
            
            # Calculate goal angle
            goal_angle = math.atan2(dy, dx)
            
            # Calculate velocities in global frame
            vx_global = velocity * math.cos(goal_angle)
            vy_global = velocity * math.sin(goal_angle)
            
            # Transform velocities to robot frame
            cos_yaw = math.cos(current_yaw_rad)
            sin_yaw = math.sin(current_yaw_rad)
            vx = -(vx_global * cos_yaw + vy_global * sin_yaw)
            vy = vx_global * sin_yaw - vy_global * cos_yaw
            
            # Check if we've reached the goal
            if distance < self.tolerance:
                vx, vy = 0.0, 0.0
                self.last_velocity = 0.0
                self.goal_reached = True
                self.get_logger().info('Goal position reached!')
        else:
            self.last_velocity = 0.0
            vx, vy = 0.0, 0.0
        
        # Orientation control (now independent of position control)
        if self.goal_orientation is not None:
            # Calculate total angle needed including full rotations
            total_angle = self.goal_orientation
            # Calculate error based on total angle, not modulo
            yaw_error = total_angle - self.current_yaw
        else:
            yaw_error = ((self.initial_yaw - self.current_yaw + 180) % 360) - 180
            
        if abs(yaw_error) > 5.0:
            vrot = -self.Kp_rot * math.radians(yaw_error)
            vrot = max(min(vrot, self.max_rot), -self.max_rot)
            
        # Create and publish velocity command
        cmd = Twist()
        cmd.linear.x = vx
        cmd.linear.y = vy
        cmd.angular.z = vrot
        self.cmd_vel_pub.publish(cmd)
        
        # Only log if we're actually doing something
        if vx != 0.0 or vy != 0.0 or vrot != 0.0:
            self.get_logger().info(
                f'Control Output:\n'
                f'  Distance: {distance:.2f}m\n'
                f'  Goal angle: {math.degrees(goal_angle):.1f}°\n'
                f'  Current yaw: {self.current_yaw:.1f}°\n'
                f'  Current yaw (norm): {math.degrees(current_yaw_rad):.1f}°\n'
                f'  Yaw error: {yaw_error:.1f}°\n'
                f'  Robot cmd: vx={vx:.2f}, vy={vy:.2f}, vrot={vrot:.2f}'
            )

    def emergency_stop_callback(self, request, response):
        """Emergency stop callback for service"""
        self.emergency_stop_active = True
        self.goal_position = None  # Clear current goal
        self.goal_orientation = None  # Clear orientation goal
        self.goal_reached = True  # Mark goal as reached
        self.stop_robot()
        
        self.get_logger().warn("EMERGENCY STOP ACTIVATED - All movement stopped!")
        
        return EmptySrv.Response()
    
    def emergency_stop_topic_callback(self, msg):
        """Emergency stop callback for topic"""
        self.emergency_stop_active = True
        self.goal_position = None  # Clear current goal
        self.goal_orientation = None  # Clear orientation goal
        self.goal_reached = True  # Mark goal as reached
        self.stop_robot()
        
        self.get_logger().warn("EMERGENCY STOP ACTIVATED via topic - All movement stopped!")
    
    def reset_emergency_stop_callback(self, request, response):
        """Reset emergency stop to allow normal operation"""
        self.emergency_stop_active = False
        self.get_logger().info("Emergency stop reset - normal operation resumed")
        return EmptySrv.Response()
    
    def stop_robot(self):
        """Stop robot by sending zero velocity command"""
        cmd = Twist()
        self.cmd_vel_pub.publish(cmd)
        self.get_logger().info("Robot stopped - zero velocity command sent")

    def parameter_callback(self, params):
        result = SetParametersResult()
        result.successful = True
        
        for param in params:
            if param.name == 'max_linear_vel':
                old_val = self.max_vel
                self.max_vel = param.value
                self.get_logger().info(
                    f'Updating max linear velocity:\n'
                    f'  Old value: {old_val:.2f} m/s\n'
                    f'  New value: {self.max_vel:.2f} m/s\n'
                    f'  Parameter value: {param.value:.2f} m/s'
                )
            elif param.name == 'max_angular_vel':
                self.max_rot = param.value
                self.get_logger().info(f'Updated max angular velocity to {self.max_rot} rad/s')
            elif param.name == 'imu_offset':
                self.imu_offset = param.value
                self.get_logger().info(f'Updated IMU offset to {self.imu_offset}°')
            elif param.name == 'linear_accel':
                self.linear_accel = param.value
                self.get_logger().info(f'Updated linear acceleration to {self.linear_accel} m/s²')
        
        return result

def main(args=None):
    rclpy.init(args=args)
    controller = SimplePositionController()
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        controller.stop_robot()
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()