import os
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from tutorial_interfaces.action import PlayJointAngle

class JointAnglePlayer(Node):
    def __init__(self):
        super().__init__('joint_angle_player')
        self.output_directory = "extractedAngles"
        self._action_server = ActionServer(
            self,
            PlayJointAngle,
            'play_joint_angle',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            handle_accepted_callback=self.handle_accepted_callback,
        )
        self.get_logger().info("JointAnglePlayer action server is ready.")

    def goal_callback(self, goal_request):
        self.get_logger().info(f"Received request to play back joint: {goal_request.joint_name}")
        return GoalResponse.ACCEPT

    def handle_accepted_callback(self, goal_handle):
        goal_handle.execute()

    def execute_callback(self, goal_handle):
        joint_name = goal_handle.request.joint_name
        file_path = os.path.join(self.output_directory, f"{joint_name}_angles.txt")

        if not os.path.exists(file_path):
            self.get_logger().error(f"File not found: {file_path}")
            goal_handle.succeed()
            return PlayJointAngle.Result(success=False, message=f"Error: The file '{file_path}' does not exist.")

        try:
            # First pass: count total frames
            with open(file_path, 'r') as file:
                frame_time_line = file.readline()
                frame_time = float(frame_time_line.split(':')[1].strip().split()[0])
                self.get_logger().info(f"Frame time: {frame_time} seconds")
                
                joint_line = file.readline()  # Read joint line
                self.get_logger().info(f"Joint information: {joint_line.strip()}")
                
                total_frames = sum(1 for line in file if line.startswith("Frame"))
                self.get_logger().info(f"Total frames to process: {total_frames}")

            # Second pass: actual playback with progress feedback
            with open(file_path, 'r') as file:
                file.readline()  # Skip frame time line
                file.readline()  # Skip joint line
                
                frame_count = 0
                last_feedback_time = time.time()
                feedback_interval = 0.1  # Send feedback every 100ms

                print("\nStarting playback:")
                print("-" * 50)
                
                for line in file:
                    if goal_handle.is_cancel_requested:
                        self.get_logger().info("Playback canceled")
                        goal_handle.canceled()
                        return PlayJointAngle.Result(success=False, message="Playback canceled.")

                    if line.startswith("Frame"):
                        frame_data = line.split(':')[1].strip()
                        frame_count += 1
                        
                        # Calculate progress
                        progress = (frame_count / total_frames) * 100.0
                        
                        # Send feedback at regular intervals to avoid flooding
                        current_time = time.time()
                        if current_time - last_feedback_time >= feedback_interval:
                            feedback_msg = PlayJointAngle.Feedback(progress=float(progress))
                            goal_handle.publish_feedback(feedback_msg)
                            last_feedback_time = current_time
                            
                            # Print progress and frame data
                            print(f"\rFrame {frame_count}/{total_frames} ({progress:.1f}%) - Value: {frame_data}", end="")

                        time.sleep(frame_time)

                # Send final 100% feedback
                final_feedback = PlayJointAngle.Feedback(progress=100.0)
                goal_handle.publish_feedback(final_feedback)
                
                print("\n" + "-" * 50)  # Add separator line
                self.get_logger().info("Playback completed successfully")
                goal_handle.succeed()
                return PlayJointAngle.Result(success=True, message="Playback completed successfully.")

        except Exception as e:
            self.get_logger().error(f"Error during playback: {str(e)}")
            goal_handle.succeed()
            return PlayJointAngle.Result(success=False, message=f"Error during playback: {str(e)}")

def main(args=None):
    rclpy.init(args=args)
    joint_angle_player = JointAnglePlayer()
    rclpy.spin(joint_angle_player)
    joint_angle_player.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()