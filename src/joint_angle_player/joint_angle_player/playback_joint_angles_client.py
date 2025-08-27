import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from tutorial_interfaces.action import PlayJointAngle
import threading

class JointAngleActionClient(Node):
    def __init__(self):
        super().__init__('joint_angle_action_client')
        self._action_client = ActionClient(self, PlayJointAngle, 'play_joint_angle')
        self._goal_handle = None
        self.cancel_requested = False

    def send_goal(self, joint_name):
        goal_msg = PlayJointAngle.Goal()
        goal_msg.joint_name = joint_name

        # Wait until the action server is ready
        self._action_client.wait_for_server()
        
        # Send goal
        self._goal_handle_future = self._action_client.send_goal_async(
            goal_msg, 
            feedback_callback=self.feedback_callback
        )
        self._goal_handle_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        self._goal_handle = future.result()
        if not self._goal_handle.accepted:
            self.get_logger().info('Goal rejected')
            return

        self.get_logger().info('Goal accepted')
        print("\nPlayback started. Type 'q' to cancel playback.")
        
        # Start listening for cancel command in a separate thread
        threading.Thread(target=self.listen_for_cancel, daemon=True).start()
        
        # Get the result
        self._get_result_future = self._goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        try:
            # The feedback is directly in feedback_msg.feedback
            progress = feedback_msg.feedback
            if hasattr(progress, 'progress'):
                self.current_progress = progress.progress
        except Exception as e:
            self.get_logger().error(f'Error processing feedback: {str(e)}')

    def listen_for_cancel(self):
        while not self.cancel_requested:
            try:
                user_input = input()
                if user_input.lower() == 'q':
                    self.cancel_goal()
                    self.cancel_requested = True
                    break
            except EOFError:
                break

    def cancel_goal(self):
        if self._goal_handle:
            self.get_logger().info('Canceling goal...')
            cancel_future = self._goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(self.cancel_done_callback)
        else:
            self.get_logger().info('No active goal to cancel')

    def cancel_done_callback(self, future):
        cancel_response = future.result()
        if cancel_response.goals_canceling:
            self.get_logger().info('Goal is being canceled')
        else:
            self.get_logger().info('Goal failed to cancel')

    def result_callback(self, future):
        result = future.result().result
        if result.success:
            self.get_logger().info('Playback completed successfully')
        else:
            self.get_logger().info(f'Playback failed: {result.message}')
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    action_client = JointAngleActionClient()
    action_client.send_goal('RightForeArm')
    rclpy.spin(action_client)

if __name__ == '__main__':
    main()