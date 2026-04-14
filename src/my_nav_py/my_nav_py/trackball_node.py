import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import numpy as np
import cv2

class TrackballNode(Node):
    def __init__(self):
        super().__init__('trackball_node')
        # params
        namespace = self.declare_parameter('namespace', "mi_desktop_48_b0_2d_60_11_f3").value
        vel_name = self.declare_parameter('vel_name', "cmd_vel").value       
        img_name = self.declare_parameter('img_name', "image_rgb").value
        self.area_threshold = self.declare_parameter('area_threshold', 2000).value
        self.max_v = self.declare_parameter('max_v', 0.5).value
        self.max_w = self.declare_parameter('max_w', 1.0).value
        self.K_v = self.declare_parameter('K_v', 0.005).value
        self.K_dv = self.declare_parameter('K_dv', 0.005).value
        self.K_w = self.declare_parameter('K_w', 0.005).value
        self.K_dw = self.declare_parameter('K_dw', 0.005).value
        self.target_x_proportion = self.declare_parameter('target_x', 1 / 2).value
        self.target_y_proportion = self.declare_parameter('target_y', 15 / 16).value
        self.error_x_tolerance = self.declare_parameter('error_x_tolerance', 5).value
        self.error_y_tolerance = self.declare_parameter('error_y_tolerance', 5).value
        # HSV color range for the target object (e.g., a green ball)
        self.color_lower_hsv = np.array(self.declare_parameter('color_lower_hsv', [40, 50, 40]).value)
        self.color_upper_hsv = np.array(self.declare_parameter('color_upper_hsv', [80, 255, 255]).value)
        self.ctrl_period = self.declare_parameter('ctrl_period', 0.1).value
        self.vel_now = (0., 0.) # the cmd_vel now
        self.prev_error_x = 0
        self.prev_error_y = 0
        # ros2 components
        self.bridge = CvBridge()
        self.pub_vel = self.create_publisher(Twist, f'{namespace}/{vel_name}', 1)
        self.sub_img = self.create_subscription(Image, f'{img_name}', self.img_callback, 10)
        self.ctrl_timer = self.create_timer(self.ctrl_period, self.ctrl_callback)

    def ctrl_callback(self):
        msg = Twist()
        msg.linear.x = self.vel_now[0]
        msg.angular.z = self.vel_now[1]
        self.pub_vel.publish(msg)
        self.get_logger().debug(f"vel:{self.vel_now[0]:.2f}, {self.vel_now[1]:.2f}")

    def img_callback(self, msg: Image):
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
                    cX = int(M['m10'] / M['m00'])
                    cY = int(M['m01'] / M['m00'])
                    # Calculate control commands based on the position and area of the contour
                    error_x = cX - int(w * self.target_x_proportion)
                    error_y = cY - int(h * self.target_y_proportion)
                    self.get_logger().info(f"error_x: {error_x}, error_y: {error_y}, area: {area}")
                    v, w = 0., 0.
                    if abs(error_x) >= self.error_x_tolerance:
                        w = - self.K_w * error_x - self.K_dw * (error_x - self.prev_error_x)
                    if abs(error_y) >= self.error_y_tolerance:
                        v = - self.K_v * error_y - self.K_dv * (error_y - self.prev_error_y)
                    self.prev_error_x = error_x
                    self.prev_error_y = error_y
                    # Limit the velocities
                    v = np.clip(v, -self.max_v, self.max_v)
                    w = np.clip(w, -self.max_w, self.max_w)
                    self.vel_now = (v, w)
                    return
        # no valid target found, stop the robot
        self.vel_now = (0., 0.)
        self.get_logger().info("No valid target found")


    def on_exit(self):
        self.vel_now = (0., 0.)
        self.ctrl_callback() # publish zero velocity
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