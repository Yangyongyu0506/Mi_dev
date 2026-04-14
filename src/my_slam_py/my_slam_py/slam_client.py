import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from protocol.action import Navigation

class SLAMClient(Node):

    def __init__(self):
        super().__init__('slam_client')
        self.__init_parameters()
        self.__ros2_init()

    def __init_parameters(self):
        self.map_name = self.declare_parameter('map_name', 'laser_map').value
        self.outdoor = self.declare_parameter('outdoor', False).value
        self.server_name = self.declare_parameter('server_name', 'start_algo_task').value

    def __ros2_init(self):
        self._action_client = ActionClient(self, Navigation, f'{self.server_name}')

    def send_goal(self):
        goal_msg = Navigation.Goal()
        goal_msg.nav_type = Navigation.Goal.NAVIGATION_TYPE_START_MAPPING
        goal_msg.outdoor = self.outdoor
        goal_msg.map_name = self.map_name
        self.get_logger().info('Waiting for action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Action server available, sending goal...')
        self._send_goal_future = self._action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def stop_slam(self):
        goal_msg = Navigation.Goal()
        goal_msg.nav_type = Navigation.Goal.NAVIGATION_TYPE_STOP_MAPPING
        goal_msg.outdoor = self.outdoor
        goal_msg.map_name = self.map_name
        self.get_logger().info('Waiting for action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Action server available, sending goal...')
        self._send_goal_future = self._action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)


    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return

        self.get_logger().info('Goal accepted :)')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f'Result: {result}')

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(f'Feedback: {feedback}')

def main(args=None):
    rclpy.init(args=args)
    slam_client = SLAMClient()
    slam_client.send_goal()
    try:
        rclpy.spin(slam_client)
    except (ExternalShutdownException, KeyboardInterrupt):
        slam_client.stop_slam()
    finally:
        if rclpy.ok():
            slam_client.destroy_node()
            rclpy.shutdown()    