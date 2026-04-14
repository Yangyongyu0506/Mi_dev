import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from rclpy.executors import ExternalShutdownException

class ULSNAvoidanceNode(Node):
    def __init__(self):
        super().__init__('ULSNAvoidanceNode')
        # params
        namespace = self.declare_parameter('namespace', 'mi_desktop_48_b0_2d_60_11_f3').value
        topic_name_vel = self.declare_parameter('topic_name_vel', 'cmd_vel').value
        topic_name_ulsn = self.declare_parameter('topic_name_ulsn', 'ultrasonic_payload').value
        ctrl_period = self.declare_parameter('ctrl_period', 0.1).value
        self.min_dist = self.declare_parameter('min_dist', 0.4).value
        self.wz_turn = self.declare_parameter('wz_turn', 0.1).value
        self.vx_forward = self.declare_parameter('vx_forward', 0.2).value

        self.vel = (0., 0.) # (vx, wz)
        # ros2 components
        self.pub_vel = self.create_publisher(Twist, f'{namespace}/{topic_name_vel}', 1) # set qos to 1 for realtime performance
        self.sub_ulsn = self.create_subscription(Range, f'{namespace}/{topic_name_ulsn}', self.ulsn_callback, 10)
        self.timer_vel = self.create_timer(ctrl_period, self.timer_vel_callback)
        # done
        self.get_logger().info('ULSNAvoidance Node has been created.')

    def timer_vel_callback(self):
        cmd_vel = Twist()
        cmd_vel.linear.x = self.vel[0]
        cmd_vel.angular.z = self.vel[1]
        self.pub_vel.publish(cmd_vel)

    def ulsn_callback(self, msg: Range):
        assert msg.min_range <= self.min_dist <= msg.max_range
        if msg.range <= self.min_dist:
            self.vel = (0., self.wz_turn)
        else:
            self.vel = (self.vx_forward, 0.)

    def on_node_shutdown(self):
        self.pub_vel.publish(Twist())

def main():
    rclpy.init()
    node = ULSNAvoidanceNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        node.on_node_shutdown()
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
