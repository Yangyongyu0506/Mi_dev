import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from nav_msgs.msg import Odometry
import numpy as np
import math

class SquareNode(Node):
    """
    This node makes the dog move in a given square route with the basic ultrasonic avoidance functions
    """
    def __init__(self):
        super().__init__("squarepatrol_node")
        # params
        quacircum = 0.25 * self.declare_parameter('circumference', 4.0).value # in meters
        self.error_pos = self.declare_parameter('error', 0.2).value
        namespace = self.declare_parameter('namespace', "mi_desktop_48_b0_2d_60_11_f3").value
        odom_name = self.declare_parameter('odom_name', "odom_out").value
        range_name = self.declare_parameter('range_name', "ultrasonic_payload").value
        vel_name = self.declare_parameter('vel_name', "cmd_vel").value       
        self.avoidance_threshold = self.declare_parameter('avoidance_threshold', 0.3).value 

        self.is_avoidance: bool = False # marks if the dog needs to perform avoidance
        self.vel_now: tuple[float, float] = (0., 0.) # the cmd_vel now
        self.waypoints = np.array([
                [quacircum, 0.],
                [quacircum, quacircum],
                [0., quacircum],
                [0., 0.],               
                ])
        self.wpperiod = len(self.waypoints)
        self.waypoint_id_now = 0
        self.offset = None
        self.pos_now = np.zeros(2) 
        self.max_v = 0.35
        self.max_w = 1.5
        self.K_v = 0.8
        self.K_w = 2.0
        self.heading_threshold = 0.4
        # ros2 components
        # sub
        self.odom_sub = self.create_subscription(
                Odometry,
                f'{namespace}/{odom_name}',
                self.odom_callback,
                10
                )
        self.range_sub = self.create_subscription(
                Range,
                f'{namespace}/{range_name}',
                self.range_callback,
                10
                )
        # pub
        self.vel_pub = self.create_publisher(
                Twist,
                f'{namespace}/{vel_name}',
                1 # set QOS profile to 1 for real-time performance
                )
        # ctrl timer
        self.timer = self.create_timer(0.1, self.ctrl_callback)
        # end of initialization
        self.get_logger().info('Squarepatrol Node has been initialized.')
    
    def ctrl_callback(self):
        msg = Twist()
        msg.linear.x = self.vel_now[0]
        msg.angular.z = self.vel_now[1]
        self.vel_pub.publish(msg)

    def range_callback(self, msg: Range):
        if msg.range < self.avoidance_threshold:
            self.is_avoidance = True
            self.vel_now = (-0.1, 0.6) # Fall back
        else:
            self.is_avoidance = False

    def odom_callback(self, msg: Odometry):
        if self.offset is None:
            self.offset = np.array([
                msg.pose.pose.position.x,
                msg.pose.pose.position.y
            ])
        if self.is_avoidance:
            return
        # position
        self.pos_now[:] = np.array([
            msg.pose.pose.position.x,
            msg.pose.pose.position.y
        ]) - self.offset
        # quaternion -> yaw
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2*(q.w*q.z + q.x*q.y),
            1 - 2*(q.y*q.y + q.z*q.z)
        )
        target = self.waypoints[self.waypoint_id_now]
        delta = target - self.pos_now
        dist = np.linalg.norm(delta)
        target_yaw = math.atan2(delta[1], delta[0])
        heading_error = target_yaw - yaw
        # wrap angle
        heading_error = math.atan2(
            math.sin(heading_error),
            math.cos(heading_error)
        )
        # ---- 控制律 ----
        v = self.K_v * dist
        w = self.K_w * heading_error
        # heading 大误差 → 先转
        if abs(heading_error) > self.heading_threshold:
            v = 0.0
        # 速度限制
        v = max(min(v, self.max_v), -self.max_v)
        w = max(min(w, self.max_w), -self.max_w)
        self.vel_now = (v, w)
        # waypoint reached
        if dist < self.error_pos:
            self.get_logger().info(
                f"Reached waypoint {self.waypoint_id_now}"
            )
            self.waypoint_id_now = (self.waypoint_id_now + 1) % self.wpperiod

    def on_exit(self):
        self.get_logger().warn('Squarepatrol Node has been shutdown.')
        if rclpy.ok():
            self.vel_pub.publish(Twist())
            super().destroy_node()
            rclpy.shutdown()

def main():
    rclpy.init()
    node = SquareNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        node.on_exit()



