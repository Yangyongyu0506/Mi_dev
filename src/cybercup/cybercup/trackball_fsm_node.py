import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from protocol.srv import MotionResultCmd
from cv_bridge import CvBridge
import numpy as np
import cv2
from enum import Enum

class FSMState(Enum):
    APPROACHING = 0 # Approach the ball until it is close enough
    SEARCHING = 1 # Search for the ball by rotating in place if it is lost
    IDLE = 2 # Do nothing
    READY = 3 # Ready to kick the ball when it is close enough (not implemented in this code, but can be added as an extension)
    KICKING = 4 # Kick the ball when it is close enough (not implemented in this code, but can be added as an extension)

class TrackballNode(Node):
    def __init__(self):
        super().__init__('trackball_node')
        self.__declare_params()
        self.__ros2_init()
        self.get_logger().info("Trackball Node initialized.")

    def __declare_params(self):
        # params
        # ros2 params
        self.namespace = self.declare_parameter('namespace', "mi_desktop_48_b0_2d_60_11_f3").value
        self.vel_name = self.declare_parameter('vel_name', "cmd_vel").value       
        self.img_name = self.declare_parameter('img_name', "image_rgb").value
        # tracking params
        self.area_threshold = self.declare_parameter('area_threshold', 2000).value
        self.max_v = self.declare_parameter('max_v', 0.5).value
        self.max_w = self.declare_parameter('max_w', 1.0).value
        self.K_v = self.declare_parameter('K_v', 0.005).value
        self.K_dv = self.declare_parameter('K_dv', 0.005).value
        self.K_w = self.declare_parameter('K_w', 0.005).value
        self.K_dw = self.declare_parameter('K_dw', 0.005).value
        self.target_x_proportion = self.declare_parameter('target_x', 1 / 2).value
        self.target_y_proportion = self.declare_parameter('target_y', 15 / 16).value
        self.error_x_tolerance = self.declare_parameter('error_x_tolerance', 10).value
        self.error_y_tolerance = self.declare_parameter('error_y_tolerance', 10).value
        self.search_timeout = self.declare_parameter('search_timeout', 10.).value
        self.search_time_start = 0.
        self.kick_v = self.declare_parameter('kick_v', 1.0).value
        self.kick_forward_duration = self.declare_parameter('kick_forward_duration', 1.).value
        self.kick_backforward_duration = self.declare_parameter('kick_backward_duration', 0.5).value
        self.kick_time_start = 0.
        # FSM state
        self.state = FSMState.IDLE
        # HSV color range for the target object (e.g., a green ball)
        self.color_lower_hsv = np.array(self.declare_parameter('color_lower_hsv', [40, 50, 40]).value)
        self.color_upper_hsv = np.array(self.declare_parameter('color_upper_hsv', [80, 255, 255]).value)
        self.ctrl_period = self.declare_parameter('ctrl_period', 0.1).value
        self.vel_now = (0., 0.) # the cmd_vel now
        self.prev_error_x = 0
        self.prev_error_y = 0
        self.get_logger().info("Parameters initialized.")

    def __ros2_init(self):
        # ros2 components
        self.bridge = CvBridge()
        self.pub_vel = self.create_publisher(Twist, f'{self.namespace}/{self.vel_name}', 1)
        self.sub_img = self.create_subscription(Image, f'{self.img_name}', self.img_callback, 10)
        self.ctrl_timer = self.create_timer(self.ctrl_period, self.timer_callback)
        self.get_logger().info("ROS2 components initialized.")

    def timer_callback(self):
        """
        Act according to the current state.
        """
        if self.state == FSMState.APPROACHING:
            msg = Twist()
            msg.linear.x = self.vel_now[0]
            msg.angular.z = self.vel_now[1]
            self.pub_vel.publish(msg)
            self.get_logger().debug(f"APPROACHING: vel:{self.vel_now[0]:.2f}, {self.vel_now[1]:.2f}")
        elif self.state == FSMState.SEARCHING:
            msg = Twist()
            msg.linear.x = 0.0
            msg.angular.z = self.max_w * {True: 1., False: -1.}[self.vel_now[1] > 0] # rotate in place at max angular velocity, the direction is determined by the last known velocity
            self.pub_vel.publish(msg)
            self.get_logger().debug(f"SEARCHING: vel:0.00, {self.max_w:.2f}")
        elif self.state == FSMState.IDLE:
            self.pub_vel.publish(Twist()) # publish zero velocity
            self.get_logger().debug("IDLE: vel:0.00, 0.00")
        elif self.state == FSMState.READY:
            self.state = FSMState.KICKING
            self.kick_time_start = self.get_clock().now().nanoseconds / 1e9
        elif self.state == FSMState.KICKING:
            if self.get_clock().now().nanoseconds / 1e9 - self.kick_time_start < self.kick_forward_duration:
                msg = Twist()
                msg.linear.x = self.kick_v
                self.pub_vel.publish(msg)
            elif self.get_clock().now().nanoseconds / 1e9 - self.kick_time_start < self.kick_forward_duration + self.kick_backforward_duration:
                msg = Twist()
                msg.linear.x = -self.kick_v # move backward to avoid getting stuck after kicking
                self.pub_vel.publish(msg)
            else:
                self.pub_vel.publish(Twist()) # publish zero velocity to stop the dog after kicking
                self.state = FSMState.SEARCHING
                self.get_logger().info("KICKING: Kick finished, switch to SEARCHING state.")
        else:
            pass

    def img_callback(self, msg: Image):
        if self.state == FSMState.KICKING:
            return # do not process the image when kicking
        # Convert ROS image to OpenCV format
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        w, h = img.shape[1], img.shape[0]
        # Convert to HSV color space
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        # Create a mask for the target color
        mask = cv2.inRange(hsv, self.color_lower_hsv, self.color_upper_hsv)
        # Find contours in the mask
        _, contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            # Find the largest contour
            largest_contour = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest_contour)
            if area > self.area_threshold:
                # Calculate the center of the contour
                M = cv2.moments(largest_contour)
                if M['m00'] > 0:
                    # Valid target found
                    cX = int(M['m10'] / M['m00'])
                    cY = int(M['m01'] / M['m00'])
                    # Calculate control commands based on the position and area of the contour
                    error_x = cX - int(w * self.target_x_proportion)
                    error_y = cY - int(h * self.target_y_proportion)
                    if abs(error_x) < self.error_x_tolerance and abs(error_y) < self.error_y_tolerance:
                        # Target is close enough
                        self.state = FSMState.READY
                    else:
                        # Approach the target
                        self.state = FSMState.APPROACHING
                        w = - self.K_w * error_x - self.K_dw * (error_x - self.prev_error_x)
                        v = - self.K_v * error_y - self.K_dv * (error_y - self.prev_error_y)
                        # Limit the velocities
                        v = np.clip(v, -self.max_v, self.max_v)
                        w = np.clip(w, -self.max_w, self.max_w)
                        self.vel_now = (v, w)
                    self.prev_error_x = error_x
                    self.prev_error_y = error_y
                    return
        # no valid target found, let the dog search for the target
        if self.state == FSMState.SEARCHING and self.get_clock().now().nanoseconds / 1e9 - self.search_time_start > self.search_timeout:
            self.get_logger().warn("Search timeout reached, switching to IDLE state.")
            self.state = FSMState.IDLE
        elif self.state != FSMState.SEARCHING and self.state != FSMState.IDLE:
            self.get_logger().warn("Target lost, switching to SEARCHING state.")
            self.state = FSMState.SEARCHING
            self.search_time_start = self.get_clock().now().nanoseconds / 1e9

    def on_exit(self):
        self.pub_vel.publish(Twist()) # publish zero velocity to stop the dog
        self.get_logger().warn('Trackball Node is shutting down.')

def main(args=None):
    rclpy.init(args=args)
    node = TrackballNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        node.on_exit()
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
