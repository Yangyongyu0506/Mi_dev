import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from protocol.srv import MotionResultCmd
import cv2
from cv_bridge import CvBridge
import numpy as np
import math
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from enum import Enum
from .utils.mymaths import euler_from_quaternion, normalize_angle

class DefenseState(Enum):
    IDLE = 0 # Do nothing
    FOLLOWING = 1 # Follow the incoming ball
    COUNTERING = 2 # Counter the incoming ball back
    RETREATING = 3 # Retreat to the original position after countering

class DefenseNode(Node):

    def __init__(self):
        super().__init__('defense_node')
        self.__declare_params()
        self.__ros2__init()
        self.get_logger().info("Defense Node initialized.")

    def __declare_params(self):
        """
        Declare parameters
        """
        # ros2 params
        self.namespace = self.declare_parameter('namespace', "mi_desktop_48_b0_2d_60_11_f3").value
        self.vel_name = self.declare_parameter('vel_name', "cmd_vel").value       
        self.img_name = self.declare_parameter('img_name', "image_rgb").value
        self.odom_name = self.declare_parameter('odom_name', "odom_out").value
        self.timer_period = self.declare_parameter('timer_period', 0.1).value

        # ctrl params
        self.vel_now = (0., 0., 0.) # vx, vy, w in natural coordinates

        # defense params
        self.state = DefenseState.IDLE
        self.defense_range = self.declare_parameter('defense_range', 1.).value

        # visual tracking params
        self.color_upper_hsv = np.array(self.declare_parameter('color_upper_hsv', [80, 255, 255]).value)
        self.color_lower_hsv = np.array(self.declare_parameter('color_lower_hsv', [40, 50, 40]).value)

        self.area_threshold = self.declare_parameter('area_threshold', 6000).value
        self.max_v = self.declare_parameter('max_v', 0.5).value
        self.max_w = self.declare_parameter('max_w', 1.0).value
        self.K_v = self.declare_parameter('K_v', 0.005).value
        self.K_dv = self.declare_parameter('K_dv', 0.005).value
        self.K_w = self.declare_parameter('K_w', 0.005).value
        self.K_dw = self.declare_parameter('K_dw', 0.005).value
        
        self.target_x_proportion = self.declare_parameter('target_x', 0.7).value
        self.target_y_proportion = self.declare_parameter('target_y', 15 / 16).value
        self.error_x_tolerance = self.declare_parameter('error_x_tolerance', 20).value
        self.error_y_tolerance = self.declare_parameter('error_y_tolerance', 20).value
        self.error_x = 0.
        self.error_y = 0.
        self.prev_error_x = 0.
        self.prev_error_y = 0.

        # countering params
        self.counter_v = self.declare_parameter('counter_v', 1.0).value
        self.counter_duration = self.declare_parameter('counter_duration', 1.0).value
        self.counter_time_start = 0.

        # retreating params
        self.error_yaw = 0.
        self.retreat_Kv = self.declare_parameter('retreat_Kv', 0.5).value
        self.retreat_Kw = self.declare_parameter('retreat_Kw', 1.0).value
        self.retreat_position_tolerance = self.declare_parameter('retreat_position_tolerance', 0.3).value
        self.retreat_angle_tolerance = self.declare_parameter('retreat_angle_tolerance', 0.1).value
        self.original_x_y_yaw = None # to be set when the first odom message is received
        self.pos_now = (0., 0., 0.) # x, y, yaw

        self.get_logger().info("Parameters initialized.")
    
    def __ros2__init(self):
        """
        Initialize ROS2 components
        """
        self.sub_odom = self.create_subscription(Odometry, f'{self.namespace}/{self.odom_name}', self.odom_callback, 10)
        self.bridge = CvBridge()
        self.pub_vel = self.create_publisher(Twist, f'{self.namespace}/{self.vel_name}', 1)
        self.sub_img = self.create_subscription(Image, f'{self.img_name}', self.img_callback, 10)
        self.timer = self.create_timer(self.timer_period, self.timer_callback)
        self.get_logger().info("ROS2 components initialized.")

    def odom_callback(self, msg: Odometry):
        """
        Callback for odometry messages. Used to get the current position and orientation of the robot.
        """
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        orientation_q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion(orientation_q)
        self.pos_now = (x, y, yaw)
        if self.original_x_y_yaw is None:
            self.original_x_y_yaw = self.pos_now
            self.get_logger().info(f"Original position set to: {self.original_x_y_yaw}")
        dist = math.hypot(x - self.original_x_y_yaw[0], y - self.original_x_y_yaw[1])
        self.error_yaw = normalize_angle(self.original_x_y_yaw[2] - self.pos_now[2])
        if dist > self.defense_range and self.state != DefenseState.COUNTERING and self.state != DefenseState.RETREATING:
            self.state = DefenseState.RETREATING
            self.get_logger().info("Out of defense range, switch to RETREATING state.")

    def img_callback(self, msg: Image):
        if self.state == DefenseState.COUNTERING or self.state == DefenseState.RETREATING:
            return # do not process images when countering, to avoid interference
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.color_lower_hsv, self.color_upper_hsv)
        w, h = img.shape[1], img.shape[0]
        _, contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            largest_contour = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest_contour)
            if area > self.area_threshold:
                M = cv2.moments(largest_contour)
                if M['m00'] > 0:
                    # Valid target found
                    cX = int(M['m10'] / M['m00'])
                    cY = int(M['m01'] / M['m00'])
                    # Calculate control commands based on the position and area of the contour
                    self.error_x = cX - int(w * self.target_x_proportion)
                    self.error_y = cY - int(h * self.target_y_proportion)
                    if abs(self.error_x) < self.error_x_tolerance and abs(self.error_y) < self.error_y_tolerance:
                        # Target is close enough
                        self.state = DefenseState.COUNTERING
                        self.counter_time_start = self.get_clock().now().nanoseconds / 1e9
                        self.get_logger().info("Target acquired, switch to COUNTERING state.")
                    else:
                        # Approach the target
                        self.state = DefenseState.FOLLOWING
                        w = - self.K_w * self.error_x - self.K_dw * (self.error_x - self.prev_error_x)
                        vy = - self.K_v * self.error_x - self.K_dv * (self.error_x - self.prev_error_x)
                        vx = - self.K_v * self.error_y - self.K_dv * (self.error_y - self.prev_error_y)
                        # Limit the velocities
                        vx = np.clip(vx, -self.max_v, self.max_v)
                        vy = np.clip(vy, -self.max_v, self.max_v)
                        w = np.clip(w, -self.max_w, self.max_w)
                        self.vel_now = (vx, 0., w)
                    self.prev_error_x = self.error_x
                    self.prev_error_y = self.error_y
                    return
        # No valid target found
        if self.state != DefenseState.IDLE:
            self.state = DefenseState.RETREATING

    def timer_callback(self):
        if self.state == DefenseState.COUNTERING:
            if self.get_clock().now().nanoseconds / 1e9 - self.counter_time_start < self.counter_duration:
                msg = Twist()
                msg.linear.x = self.counter_v
                self.pub_vel.publish(msg)
            else:
                self.pub_vel.publish(Twist()) # stop the robot after countering
                self.state = DefenseState.RETREATING
                self.get_logger().info("Countering finished, switch to RETREATING state.")
        elif self.state == DefenseState.RETREATING:
            if self.original_x_y_yaw is None:
                return # original position not set yet, cannot retreat
            error_x = self.original_x_y_yaw[0] - self.pos_now[0]
            error_y = self.original_x_y_yaw[1] - self.pos_now[1]
            if abs(error_x) < self.retreat_position_tolerance and abs(error_y) < self.retreat_position_tolerance and abs(self.error_yaw) < self.retreat_angle_tolerance and self.state != DefenseState.IDLE:
                # Reached original position
                self.state = DefenseState.IDLE
                self.vel_now = (0., 0., 0.)
                self.pub_vel.publish(Twist()) # stop the robot
                self.get_logger().info("Retreating finished, switch to IDLE state.")
            else:
                vx = self.retreat_Kv * error_x
                vy = self.retreat_Kv * error_y
                w = self.retreat_Kw * self.error_yaw
                vx = np.clip(vx, -self.max_v, self.max_v)
                vy = np.clip(vy, -self.max_v, self.max_v)
                w = np.clip(w, -self.max_w, self.max_w)
                msg = Twist()
                msg.linear.x = vx * math.cos(self.pos_now[2]) + vy * math.sin(self.pos_now[2]) # convert to robot's local frame
                msg.linear.y = - vx * math.sin(self.pos_now[2]) + vy * math.cos(self.pos_now[2])
                msg.angular.z = w
                self.pub_vel.publish(msg)
        elif self.state == DefenseState.FOLLOWING:
            msg = Twist()
            msg.linear.x = self.vel_now[0]
            msg.linear.y = self.vel_now[1]
            msg.angular.z = self.vel_now[2]
            self.pub_vel.publish(msg)
        elif self.state == DefenseState.IDLE:
            msg = Twist()
            if math.fabs(self.vel_now[2]) < 0.01:
                self.vel_now = (0., 0., self.max_w)
            if self.error_yaw < - math.pi / 2:
                self.vel_now = (0., 0., - self.max_w)
            elif self.error_yaw > math.pi / 2:
                self.vel_now = (0., 0., self.max_w)
            msg.angular.z = self.vel_now[2]
            self.pub_vel.publish(msg)
        else:
            pass

    def on_exit(self):
        self.pub_vel.publish(Twist()) # stop the robot when exiting
        self.get_logger().warn("Defense Node exiting, robot stopped.")

def main(args=None):
    rclpy.init(args=args)
    node = DefenseNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        node.on_exit()
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()