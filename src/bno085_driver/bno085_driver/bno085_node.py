import rclpy
from rclpy.node import Node
import math
import board
import busio
from adafruit_bno08x import (
    BNO_REPORT_ROTATION_VECTOR,
    BNO_REPORT_GYROSCOPE
)
from adafruit_bno08x.i2c import BNO08X_I2C
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from geometry_msgs.msg import Quaternion

class BNO085Node(Node):
    def __init__(self):
        super().__init__('bno085_node')
        
        # Create publishers for both IMU data and yaw angle
        self.imu_publisher = self.create_publisher(Imu, 'imu/data', 10)
        self.yaw_publisher = self.create_publisher(Float32, 'imu/yaw', 10)
        
        # Initialize sensor
        try:
            i2c = busio.I2C(3, 2)  # Using SCL=3, SDA=2
            self.bno = BNO08X_I2C(i2c)
            self.get_logger().info("Successfully connected to BNO085")
            
            # Enable both features for full IMU data
            self.bno.enable_feature(BNO_REPORT_ROTATION_VECTOR)
            self.bno.enable_feature(BNO_REPORT_GYROSCOPE)
            
        except Exception as e:
            self.get_logger().error(f"Failed to initialize BNO085: {str(e)}")
            return
            
        # Create timer for sensor reading (10 Hz might be better for IMU data)
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        self.get_logger().info("BNO085 node initialized")

    def quaternion_to_yaw(self, w, x, y, z):
        """Convert quaternion to yaw angle in degrees"""
        # Calculate yaw (z-axis rotation) from quaternion
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))
        # Ensure yaw is between 0 and 360 degrees
        return (yaw + 360) % 360

    def timer_callback(self):
        try:
            # Create IMU message
            imu_msg = Imu()
            imu_msg.header.stamp = self.get_clock().now().to_msg()
            imu_msg.header.frame_id = "imu_link"
            
            # Get quaternion data directly from sensor
            quat_i, quat_j, quat_k, quat_real = self.bno.quaternion
            imu_msg.orientation.w = quat_real
            imu_msg.orientation.x = quat_i
            imu_msg.orientation.y = quat_j
            imu_msg.orientation.z = quat_k
            
            # Calculate and publish yaw angle
            yaw = self.quaternion_to_yaw(quat_real, quat_i, quat_j, quat_k)
            yaw_msg = Float32()
            yaw_msg.data = float(yaw)
            self.yaw_publisher.publish(yaw_msg)
            self.get_logger().info(f"Robot Heading: {yaw:.1f}°")
            
            # Get angular velocity data
            gyro_x, gyro_y, gyro_z = self.bno.gyro
            imu_msg.angular_velocity.x = gyro_x
            imu_msg.angular_velocity.y = gyro_y
            imu_msg.angular_velocity.z = gyro_z
            
            # Set covariance matrices to unknown
            imu_msg.orientation_covariance[0] = -1
            imu_msg.angular_velocity_covariance[0] = -1
            imu_msg.linear_acceleration_covariance[0] = -1
            
            # Publish both messages
            self.imu_publisher.publish(imu_msg)
            
            # Log basic info
            self.get_logger().info(f"Robot Heading: {yaw:.1f}°")
            
        except Exception as e:
            self.get_logger().error(f"Error reading sensor: {str(e)}")
def main(args=None):
    rclpy.init(args=args)
    node = BNO085Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
