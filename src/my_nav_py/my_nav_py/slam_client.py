import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from protocol.action import Navigation

class SLAMClient(Node):

    def __init__(self):
        super().__init__('slam_client')
        self._action_client = ActionClient(self, Navigation, 'mi_desktop_48_b0_2d_60_11_f3/start_algo_task')

    def send_goal(self):
        goal_msg = Navigation.Goal()
        goal_msg.nav_type = 5
        goal_msg.outdoor = False
        goal_msg.map_name = "laser_map"
        self.get_logger().info('Waiting for action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Action server available, sending goal...')
        self._send_goal_future = self._action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)