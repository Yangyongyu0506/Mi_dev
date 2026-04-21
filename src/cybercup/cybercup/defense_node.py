import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
import cv2
from cv_bridge import CvBridge
import numpy as np
import math
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import Empty
from enum import Enum
from .utils.mymaths import euler_from_quaternion, normalize_angle


class DefenseState(Enum):
    IDLE = 0  # Stay at the origin
    FOLLOWING = 1  # Follow the incoming ball
    ALIGNING = (
        2  # Align to the incoming ball to find an appropriate angle for countering
    )
    COUNTERING = 3  # Counter the incoming ball back
    RETREATING = 4  # Retreat to the original position after countering
    STARING = 5  # Gaze at the incoming ball before it's too close


class DefenseNode(Node):
    def __init__(self):
        super().__init__("defense_node")
        self.__declare_params()
        self.__ros2__init()
        self.get_logger().info("Defense Node initialized.")

    def __declare_params(self):
        """
        Declare parameters
        """
        # ros2 params
        self.namespace = self.declare_parameter(
            "namespace", "mi_desktop_48_b0_2d_60_11_f3"
        ).value
        self.vel_name = self.declare_parameter("vel_name", "cmd_vel").value
        self.img_name = self.declare_parameter("img_name", "image_rgb").value
        self.scan_name = self.declare_parameter("scan_name", "scan").value
        self.odom_name = self.declare_parameter("odom_name", "odom_out").value
        self.timer_period = self.declare_parameter("timer_period", 0.1).value

        # ctrl params
        self.vel_now = (0.0, 0.0, 0.0)  # vx, vy, w in natural coordinates

        # dead zone params
        self.dead_zone_range = self.declare_parameter("dead_zone_range", 0.3).value
        self.dead_zone_proportion_threshold = self.declare_parameter(
            "dead_zone_proportion_threshold", 0.5
        ).value

        # defense params
        self.state = DefenseState.IDLE
        self.defense_range = self.declare_parameter("defense_range", 3.0).value

        # visual tracking params
        # the ball is green
        self.color_upper_hsv = np.array(
            self.declare_parameter("target_color_upper_hsv", [80, 255, 255]).value
        )
        self.color_lower_hsv = np.array(
            self.declare_parameter("target_color_lower_hsv", [40, 50, 40]).value
        )
        # # the marker on the ground is black
        # self.marker_upper_hsv = np.array(self.declare_parameter('marker_color_upper_hsv', [179, 255, 50]).value)
        # self.marker_lower_hsv = np.array(self.declare_parameter('marker_color_lower_hsv', [0, 0, 0]).value)

        self.target_area_threshold = self.declare_parameter(
            "target_area_threshold", 3000
        ).value
        self.marker_area_threshold = self.declare_parameter(
            "marker_area_threshold", 1000
        ).value
        self.max_v = self.declare_parameter("max_v", 1.0).value
        self.max_w = self.declare_parameter("max_w", 1.5).value
        self.K_v = self.declare_parameter("K_v", 0.005).value
        self.K_dv = self.declare_parameter("K_dv", 0.005).value
        self.K_w = self.declare_parameter("K_w", 0.005).value
        self.K_dw = self.declare_parameter("K_dw", 0.005).value

        self.target_x_proportion = self.declare_parameter("target_x", 0.7).value
        self.target_y_proportion = self.declare_parameter("target_y", 15 / 16).value
        self.error_x_tolerance = self.declare_parameter("error_x_tolerance", 10).value
        self.error_y_tolerance = self.declare_parameter("error_y_tolerance", 10).value
        self.error_x = 0.0
        self.error_y = 0.0
        self.prev_error_x = 0.0
        self.prev_error_y = 0.0
        self.target_visible = False
        self.target_aligned = False
        self.out_of_defense_range = False
        self.dead_zone_detected = False

        # aligning params
        self.base_align_radius = self.declare_parameter(
            "base_align_radius", 0.5
        ).value  # the radius of the circle to align on

        # countering params
        self.counter_v = self.declare_parameter("counter_v", 1.0).value
        self.counter_duration = self.declare_parameter("counter_duration", 1.0).value
        self.counter_time_start = 0.0

        # retreating params
        self.error_yaw = 0.0
        self.retreat_Kv = self.declare_parameter("retreat_Kv", 0.5).value
        self.retreat_Kw = self.declare_parameter("retreat_Kw", 1.0).value
        self.retreat_position_tolerance = self.declare_parameter(
            "retreat_position_tolerance", 0.05
        ).value
        self.retreat_angle_tolerance = self.declare_parameter(
            "retreat_angle_tolerance", 0.05
        ).value
        self.original_x_y_yaw = (
            None  # to be set when the first odom message is received
        )
        self.pos_now = (0.0, 0.0, 0.0)  # x, y, yaw

        self.get_logger().info("Parameters initialized.")

    def __ros2__init(self):
        """
        Initialize ROS2 components
        """
        self.sub_odom = self.create_subscription(
            Odometry, f"{self.namespace}/{self.odom_name}", self.odom_callback, 10
        )
        self.bridge = CvBridge()
        self.pub_vel = self.create_publisher(
            Twist, f"{self.namespace}/{self.vel_name}", 1
        )
        self.sub_img = self.create_subscription(
            Image, f"{self.img_name}", self.img_callback, 10
        )
        self.sub_scan = self.create_subscription(
            LaserScan, f"{self.namespace}/{self.scan_name}", self.scan_callback, 10
        ) 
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
            self.reset_odom()  # set the original position when the first odom message is received
        dist = math.hypot(x - self.original_x_y_yaw[0], y - self.original_x_y_yaw[1])
        self.error_yaw = normalize_angle(self.original_x_y_yaw[2] - self.pos_now[2])
        self.out_of_defense_range = dist > self.defense_range

    def img_callback(self, msg: Image):
        """
        Callback for image messages. Used to detect the target ball and calculate control commands.
        """
        if (
            self.state == DefenseState.COUNTERING
            or self.state == DefenseState.RETREATING
        ):
            return  # do not process images when countering, to avoid interference
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        w, h = img.shape[1], img.shape[0]
        # Detect the target ball
        target_res = self.detect_target(
            hsv, self.color_lower_hsv, self.color_upper_hsv, self.target_area_threshold
        )
        if target_res[0]:  # target detected
            # Calculate control commands based on the position and area of the contour
            cX, cY = target_res[1]
            self.error_x = cX - int(w * self.target_x_proportion)
            self.error_y = cY - int(h * self.target_y_proportion)
            self.target_visible = True
            self.target_aligned = (
                abs(self.error_x) < self.error_x_tolerance
                and abs(self.error_y) < self.error_y_tolerance
            )
            if not self.target_aligned:
                w = -self.K_w * self.error_x - self.K_dw * (
                    self.error_x - self.prev_error_x
                )
                vx = -self.K_v * self.error_y - self.K_dv * (
                    self.error_y - self.prev_error_y
                )
                # Limit the velocities
                vx = np.clip(vx, -self.max_v, self.max_v)
                w = np.clip(w, -self.max_w, self.max_w)
                self.vel_now = (vx, 0.0, w)
            self.prev_error_x = self.error_x
            self.prev_error_y = self.error_y
            return
        # No valid target found
        self.target_visible = False
        self.target_aligned = False

    def scan_callback(self, msg: LaserScan):
        """
        Callback for laser scan messages. Used to detect if the robot is near the dead zone.
        """
        ranges = np.array(msg.ranges)
        valid_ranges = ranges[
            (ranges >= msg.range_min)
            & (ranges <= msg.range_max)
            & (ranges <= self.dead_zone_range)
        ]
        if len(ranges) == 0:
            self.dead_zone_detected = False
            return
        self.dead_zone_detected = (
            len(valid_ranges) / len(ranges) > self.dead_zone_proportion_threshold
        )

    def timer_callback(self):
        """
        Timer callback for updating the robot's state and publishing control commands.
        """
        if (
            self.state != DefenseState.COUNTERING
            and self.state != DefenseState.RETREATING
        ):
            if self.out_of_defense_range:
                self.state = DefenseState.RETREATING
                self.get_logger().info(
                    "Out of defense range, switch to RETREATING state."
                )
            elif self.dead_zone_detected:
                self.state = DefenseState.RETREATING
                self.get_logger().warn(
                    "Dead zone detected, switch to RETREATING state."
                )
            elif self.target_visible:
                if self.target_aligned:
                    if self.state != DefenseState.COUNTERING:
                        self.state = DefenseState.COUNTERING
                        self.counter_time_start = (
                            self.get_clock().now().nanoseconds / 1e9
                        )
                        self.get_logger().info(
                            "Target acquired, switch to COUNTERING state."
                        )
                else:
                    self.state = DefenseState.FOLLOWING
            elif self.state != DefenseState.IDLE:
                self.state = DefenseState.RETREATING
        if self.state == DefenseState.COUNTERING:
            if (
                self.get_clock().now().nanoseconds / 1e9 - self.counter_time_start
                < self.counter_duration
            ):
                msg = Twist()
                msg.linear.x = self.counter_v
                self.pub_vel.publish(msg)
            else:
                self.pub_vel.publish(Twist())  # stop the robot after countering
                self.state = DefenseState.RETREATING
                self.get_logger().info(
                    "Countering finished, switch to RETREATING state."
                )
        elif self.state == DefenseState.RETREATING:
            if self.original_x_y_yaw is None:
                return  # original position not set yet, cannot retreat
            error_x = self.original_x_y_yaw[0] - self.pos_now[0]
            error_y = self.original_x_y_yaw[1] - self.pos_now[1]
            if (
                abs(error_x) < self.retreat_position_tolerance
                and abs(error_y) < self.retreat_position_tolerance
                and abs(self.error_yaw) < self.retreat_angle_tolerance
                and self.state != DefenseState.IDLE
            ):
                # Reached original position
                self.state = DefenseState.IDLE
                self.vel_now = (0.0, 0.0, 0.0)
                self.pub_vel.publish(Twist())  # stop the robot
                self.get_logger().info("Retreating finished, switch to IDLE state.")
            else:
                vx = self.retreat_Kv * error_x
                vy = self.retreat_Kv * error_y
                w = self.retreat_Kw * self.error_yaw
                vx = np.clip(vx, -self.max_v, self.max_v)
                vy = np.clip(vy, -self.max_v, self.max_v)
                w = np.clip(w, -self.max_w, self.max_w)
                msg = Twist()
                msg.linear.x = vx * math.cos(self.pos_now[2]) + vy * math.sin(
                    self.pos_now[2]
                )  # convert to robot's local frame
                msg.linear.y = -vx * math.sin(self.pos_now[2]) + vy * math.cos(
                    self.pos_now[2]
                )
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
                self.vel_now = (0.0, 0.0, self.max_w)
            if self.error_yaw < -math.pi / 3:
                self.vel_now = (0.0, 0.0, -self.max_w)
            elif self.error_yaw > math.pi / 3:
                self.vel_now = (0.0, 0.0, self.max_w)
            msg.angular.z = self.vel_now[2]
            # msg.linear.x = np.random.uniform(- 0.2 * self.max_v, 0.2 * self.max_v) # small random linear velocity to prevent getting stuck
            self.pub_vel.publish(msg)
        else:
            pass

    @staticmethod
    def detect_target(img_hsv, color_lower_hsv, color_upper_hsv, area_threshold):
        mask = cv2.inRange(img_hsv, color_lower_hsv, color_upper_hsv)
        _, contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        if contours:
            largest_contour = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest_contour)
            if area > area_threshold:
                M = cv2.moments(largest_contour)
                if M["m00"] > 0:
                    cX = int(M["m10"] / M["m00"])
                    cY = int(M["m01"] / M["m00"])
                    return True, (cX, cY), area
        # No valid target found
        return False, (-1, -1), 0

    def reset_odom(self):
        self.original_x_y_yaw = self.pos_now
        self.get_logger().info(f"Original position reset to: {self.original_x_y_yaw}")

    def on_exit(self):
        self.pub_vel.publish(Twist())  # stop the robot when exiting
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
