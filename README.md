# Report: Intelligent Robot
### Author: Yongyu Yang
# 1. Algorithms developed for Mi
## 1.1. Assignments
### 1.1.1. H.W.1: Obstacle avoidance based on ultrasonic sensors
In this assignment, I implemented the obstacle avoidance algorithm using sensor_msgs.msg.Range messages from ultrasonic sensors. The logics are fairly simple: the bot moves at a constant rate, and if the range data is less than a certain threshold, the bot will turn at a certain angular rate until the range data is again greater than the threshold. Source codes are in ./src/my_nav_py/my_nav_py/avoidance_node.py.


```python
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
```

All the parameters are declared as ROS2 parameters instead of being magic numbers to keep the code standard and flexible. I will keep this practice in all ROS2-based programs.

Besides the avoidance node, I also implemented a simple cruise node to make the dog move in a given square trajectory. The node reads nav_msgs.msg.Odometry messages to determine the current position and the orientation of the dog and publishes the corresponding velocity commands to make the dog stick to the square trajectory. Meanwhile, the node reads Range data to make the dog avoid obstacles while cruising. Source codes are in ./src/my_nav_py/my_nav_py/squarepatrol_node.py.
```python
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
```
### 1.1.2. H.W.2: Making the dog dance
In this assignment, I implemented a simple client node to call the dance service provided by the dog's SDK. To avoid action conflicts, I set a flag to determine if the server is busy. The client node calls the service at a given rate managed by a timer, and users can set the dance action series via bash arguments. Source codes are in ./src/my_interface/src/dance_client.cpp.
```cpp
#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <string>
#include <chrono>
#include <vector>
#include "protocol/srv/motion_result_cmd.hpp"

class DanceClient: public rclcpp::Node {
public:
    DanceClient(int argc, char **argv): Node("dance_client") {
        namespace_ = this->declare_parameter<std::string>("namespace", "mi_desktop_48_b0_2d_60_11_f3");
        srvname_ = this->declare_parameter<std::string>("srvname", "motion_result_cmd");

        for (int i = 1; i < argc; ++i) {
            try {
                int motion_id = std::stoi(argv[i]);
                motion_id_list_.push_back(motion_id);
            } catch (const std::invalid_argument &e) {
                RCLCPP_WARN(this->get_logger(), "Invalid motion_id argument: %s. Skipping.", argv[i]);
            }
        }
        if (motion_id_list_.empty()) {
            motion_id_list_.push_back(default_motion_id);
            RCLCPP_INFO(this->get_logger(), "No valid motion_id provided. Using default motion_id: %d.", default_motion_id);
        }

        client_ = this->create_client<protocol::srv::MotionResultCmd>(namespace_ + "/" + srvname_);
        timer_ = this->create_wall_timer(std::chrono::seconds(5), std::bind(&DanceClient::timer_callback, this));
        RCLCPP_INFO(this->get_logger(), "DanceClient initialized.");
    }

private:
    std::string namespace_;
    std::string srvname_;
    std::vector<int> motion_id_list_;
    bool is_srv_busy_ = false;
    int motion_now_ = 0;
    const int default_motion_id = 141; // Default motion ID for dance
    rclcpp::Client<protocol::srv::MotionResultCmd>::SharedPtr client_;
    rclcpp::TimerBase::SharedPtr timer_;

    void timer_callback() {
        RCLCPP_DEBUG(this->get_logger(), "Timer triggered.");
        send_request(motion_id_list_[motion_now_]);
    }

    void send_request(int motion_id) {
        if (is_srv_busy_) {
            RCLCPP_WARN(this->get_logger(), "Service is currently busy. Please wait.");
            return;
        }
        is_srv_busy_ = true;
        auto request = std::make_shared<protocol::srv::MotionResultCmd::Request>();
        request->motion_id = motion_id;
        while (!client_->wait_for_service(std::chrono::seconds(2))) {
            if (!rclcpp::ok()) {
                RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
                is_srv_busy_ = false;
                return;
            }
            RCLCPP_INFO(this->get_logger(), "Service not available, waiting again...");
        }
        auto future = client_->async_send_request(request, [this](rclcpp::Client<protocol::srv::MotionResultCmd>::SharedFuture future) {
            try {
                auto response = future.get();
                RCLCPP_INFO(this->get_logger(), "Service called successfully");
            } catch (const std::exception &e) {
                RCLCPP_ERROR(this->get_logger(), "Service call failed for motion_id %d: %s", motion_id_list_[motion_now_], e.what());
            }
            motion_now_ = (motion_now_ + 1) % motion_id_list_.size(); // Move to the next motion ID in the list
            is_srv_busy_ = false;
        });
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DanceClient>(argc, argv);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
```
### 1.1.3. H.W.3: Ball finding and kicking
I implemented a simple ball finding and kicking node using merely Image data and no VRPN. Source codes are in ./src/my_nav_py/my_nav_py/trackball_node.py.
```python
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
```

The dog performs PD control for approaching and aligning with the ball if it is in the field of view. If the dog can't see the ball, it will simply stop. The P and D gains are finetuned.
```python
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
```

Attention that the ball should not necessarily be at the center of the image to let the dog kick it successfully. Instead, some offsets are needed. Due to the troublesome orientation of the camera with respect to the body link, if the ball is too close to or too far from the dog, it will be lost in view. Therefore, Not only do I need to set the target_x_proportion to be a bit left than 0.5 which means the center of the image to make the kick successful, but also I need to set the target_y_proportion to be a bit higher than the image center to keep the ball in view especially when the dog is approaching the ball or the ball is incoming.
```python
self.target_x_proportion = self.declare_parameter('target_x', 1 / 2).value
self.target_y_proportion = self.declare_parameter('target_y', 15 / 16).value
```

To stablilize the velocity control loop, I set a standalone timer to publish Twist messages instead of publishing directly in the image callback. The image callback only updates the velocity command to be published, and the timer callback publishes it at a fixed rate. This decoupling can make the control loop more stable and less affected by the variability of the image processing time.
```python        
    self.ctrl_timer = self.create_timer(self.ctrl_period, self.ctrl_callback)
...
def ctrl_callback(self):
    msg = Twist()
    msg.linear.x = self.vel_now[0]
    msg.angular.z = self.vel_now[1]
    self.pub_vel.publish(msg)
    self.get_logger().debug(f"vel:{self.vel_now[0]:.2f}, {self.vel_now[1]:.2f}")
```

To make the node more robust, I set a minimum area threshold for the contour to be considered valid. This can help filter out noise and small irrelevant objects in the image that might otherwise cause erratic behavior.
```python
self.area_threshold = self.declare_parameter('area_threshold', 2000).value
...
# Find contours in the mask
_, contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
if contours:
    # Find the largest contour
    largest_contour = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(largest_contour)
    if area > self.area_threshold:
```
Attention that the Image topic will not be published on boot, so we need to manually initiate the image stream:
```bash
ros2 launch camera_test stereo_camera.py
ros2 lifecycle set $NAMESPACE/camera/camera configure
ros2 lifecycle set $NAMESPACE/camera/camera activate
ros2 lifecycle set stereo_camera configure
ros2 lifecycle set stereo_camera activate
```
### 1.4. H.W.4: Simultaneous localization and mapping (SLAM)
The dog itself has a SLAM action server, so I only implemented a client node to call the SLAM action. The source codes are in ./src/my_slam_py/my_slam_py/slam_client.py.
```python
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
```

Since my laptop is running Ubuntu 24.04 which means it can't run MobaXterm to visualize the map, I turned to OpenCode to visualize the realtime constructed map using websocket. The map data will be converted to binary format and sent to the network, and I can view it on my browser by visiting the IP and port of the dog. Source codes are in ./src/my_slam_py/my_slam_py/map_web_server.py.
```python
import base64
import json
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
from http.server import HTTPServer

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid


HTML_PAGE = """<!doctype html>
<html lang="en">
  <head>
    <meta charset="utf-8" />
    <meta name="viewport" content="width=device-width, initial-scale=1" />
    <title>SLAM Map Viewer</title>
    <style>
      :root { color-scheme: light; }
      body {
        margin: 0;
        font-family: "IBM Plex Mono", "Fira Mono", "JetBrains Mono", monospace;
        background: radial-gradient(circle at 20% 20%, #f7f7f2, #eae7dd 60%, #dcd6c7 100%);
        color: #1c1c1c;
      }
      header {
        display: flex;
        align-items: baseline;
        justify-content: space-between;
        padding: 16px 20px;
        border-bottom: 1px solid #c4b9a6;
        background: rgba(255, 255, 255, 0.7);
        backdrop-filter: blur(6px);
      }
      h1 {
        font-size: 18px;
        margin: 0;
        letter-spacing: 0.02em;
      }
      .status {
        font-size: 12px;
        color: #4f4b40;
      }
      main {
        padding: 16px 20px 24px;
      }
      #mapCanvas {
        width: 100%;
        max-width: 980px;
        border: 2px solid #3f3a2f;
        background: #fffdf7;
        box-shadow: 0 10px 30px rgba(33, 29, 20, 0.18);
      }
      .meta {
        margin-top: 10px;
        font-size: 12px;
        color: #4f4b40;
      }
    </style>
  </head>
  <body>
    <header>
      <h1>SLAM Map Viewer</h1>
      <div class="status" id="status">Waiting for map...</div>
    </header>
    <main>
      <canvas id="mapCanvas" width="10" height="10"></canvas>
      <div class="meta" id="meta"></div>
    </main>
    <script>
      const statusEl = document.getElementById("status");
      const metaEl = document.getElementById("meta");
      const canvas = document.getElementById("mapCanvas");
      const ctx = canvas.getContext("2d");
      let lastStamp = 0;

      function b64ToBytes(b64) {
        const binary = atob(b64);
        const bytes = new Uint8Array(binary.length);
        for (let i = 0; i < binary.length; i += 1) {
          bytes[i] = binary.charCodeAt(i);
        }
        return bytes;
      }

      async function fetchMap() {
        try {
          const resp = await fetch("/map.json", { cache: "no-store" });
          if (resp.status === 204) {
            statusEl.textContent = "No map yet...";
            return;
          }
          if (!resp.ok) {
            statusEl.textContent = "Map fetch failed";
            return;
          }
          const payload = await resp.json();
          if (payload.stamp <= lastStamp) {
            statusEl.textContent = "Map up to date";
            return;
          }
          lastStamp = payload.stamp;
          const bytes = b64ToBytes(payload.data);
          const width = payload.width;
          const height = payload.height;
          canvas.width = width;
          canvas.height = height;
          const imageData = ctx.createImageData(width, height);
          for (let i = 0, j = 0; i < bytes.length; i += 1, j += 4) {
            const value = bytes[i];
            imageData.data[j] = value;
            imageData.data[j + 1] = value;
            imageData.data[j + 2] = value;
            imageData.data[j + 3] = 255;
          }
          ctx.putImageData(imageData, 0, 0);
          statusEl.textContent = "Updated";
          metaEl.textContent = `Size: ${width}x${height} | Resolution: ${payload.resolution.toFixed(3)} m/px`;
        } catch (err) {
          statusEl.textContent = "Map fetch error";
        }
      }

      setInterval(fetchMap, 500);
      fetchMap();
    </script>
  </body>
</html>
"""


class MapState:
    def __init__(self):
        self.lock = threading.Lock()
        self.width = 0
        self.height = 0
        self.resolution = 0.0
        self.stamp = 0.0
        self.data_b64 = None


class ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True


class MapRequestHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/" or self.path == "/index.html":
            body = HTML_PAGE.encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if self.path == "/map.json":
            state = self.server.map_state
            with state.lock:
                if state.data_b64 is None:
                    self.send_response(HTTPStatus.NO_CONTENT)
                    self.end_headers()
                    return
                payload = {
                    "width": state.width,
                    "height": state.height,
                    "resolution": state.resolution,
                    "stamp": state.stamp,
                    "data": state.data_b64,
                }
            body = json.dumps(payload).encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        self.send_response(HTTPStatus.NOT_FOUND)
        self.end_headers()

    def log_message(self, format, *args):
        return


class MapWebServer(Node):
    def __init__(self):
        super().__init__("map_web_server")
        self.map_topic = self.declare_parameter("map_topic", "/map").value
        self.host = self.declare_parameter("host", "0.0.0.0").value
        self.port = int(self.declare_parameter("port", 8080).value)
        self.state = MapState()
        self.sub = self.create_subscription(
            OccupancyGrid, self.map_topic, self.map_callback, 10
        )
        self.server = ThreadedHTTPServer((self.host, self.port), MapRequestHandler)
        self.server.map_state = self.state
        self.server_thread = threading.Thread(
            target=self.server.serve_forever, daemon=True
        )
        self.server_thread.start()
        self.get_logger().info(
            f"Map web server listening on http://{self.host}:{self.port}"
        )

    def map_callback(self, msg: OccupancyGrid):
        width = int(msg.info.width)
        height = int(msg.info.height)
        if width == 0 or height == 0:
            return
        total = width * height
        if total != len(msg.data):
            self.get_logger().warning("Map size mismatch, skipping update")
            return
        data = bytearray(total)
        for i, value in enumerate(msg.data):
            if value < 0:
                data[i] = 205
            else:
                mapped = 255 - int((value / 100.0) * 255)
                if mapped < 0:
                    mapped = 0
                if mapped > 255:
                    mapped = 255
                data[i] = mapped
        data_b64 = base64.b64encode(data).decode("ascii")
        with self.state.lock:
            self.state.width = width
            self.state.height = height
            self.state.resolution = float(msg.info.resolution)
            self.state.stamp = time.time()
            self.state.data_b64 = data_b64

    def destroy_node(self):
        try:
            self.server.shutdown()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MapWebServer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

```

## 1.2. Final competition: 2v2 football match
The final competition requires that dogs combat in teams of two in a football match and I was in charge of the defense logics. I implemented a single node and a standalone utility file to cover all the defense logics. The source codes are in ./src/cybercup/cybercup/defense_node.py and ./src/cybercup/cybercup/utils/. Below I will only explain the defense_node.
```python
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
from enum import Enum
from .utils.mymaths import euler_from_quaternion, normalize_angle


class DefenseState(Enum):
    IDLE = 0  # Stay at the origin
    FOLLOWING = 1  # Follow the incoming ball
    ALIGNING = 2  # Align to the incoming ball to find an appropriate angle for countering
    COUNTERING = 3  # Counter the incoming ball back
    RETREATING = 4  # Retreat to the original position after countering
    STARING = 5  # Gaze at the incoming ball before it's too close


class DefenseNode(Node):
    def __init__(self):
        super().__init__("defense_node")
        self.__declare_params()
        self.__ros2_init()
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
            "target_area_threshold", 1000
        ).value
        # self.marker_area_threshold = self.declare_parameter(
        #     "marker_area_threshold", 1000
        # ).value
        self.max_v = self.declare_parameter("max_v", 1.).value
        self.max_w = self.declare_parameter("max_w", 2.).value
        self.K_v = self.declare_parameter("K_v", 0.005).value
        self.K_dv = self.declare_parameter("K_dv", 0.005).value
        self.K_w = self.declare_parameter("K_w", 0.005).value
        self.K_dw = self.declare_parameter("K_dw", 0.005).value

        self.target_x_proportion = self.declare_parameter("target_x", 0.6).value
        self.target_y_proportion = self.declare_parameter("target_y", 13 / 16).value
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
        self.counter_duration = self.declare_parameter("counter_duration", 2.0).value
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

    def __ros2_init(self):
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
            # or self.state == DefenseState.RETREATING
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
```
### Main algorithms:
#### Finite state machine (FSM): 
I defined a state class to represent the different states of the defender's behavior. The dog is in IDLE state at the beginning, and it will switch to FOLLOWING state when it sees the ball, then switch to COUNTERING state when it's aligned with the ball, and then switch to RETREATING state after countering, and finally switch back to IDLE state when it retreats to the original position. The dog will also switch to RETREATING state if it detects that it's out of the defense range or in the dead zone. 
```python
class DefenseState(Enum):
    IDLE = 0  # Stay at the origin
    FOLLOWING = 1  # Follow the incoming ball
    ALIGNING = 2  # Align to the incoming ball to find an appropriate angle for countering (unused)
    COUNTERING = 3  # Counter the incoming ball back
    RETREATING = 4  # Retreat to the original position after countering
    STARING = 5  # Gaze at the incoming ball before it's too close (unused)
```
- Advantages: 
    - The FSM allows the dog to perform various patterns of complex behaviors. For example, the dog will stay at the origin and turn around to look for the ball when it's in IDLE state, it will approach the ball like what the trackball_node does when it's in FOLLOWING state, it will counter the ball back with a fixed velocity for a fixed duration when it's in COUNTERING state, and it will retreat to the original position using a simple P controller when it's in RETREATING state.
- Defects:
    - If there are N states reachable, I will need to implement transition logics by the amount of $O(N^2)$. Besides, these transition logics will be fairly scattered all over my program. Even though I have moved all the transition logics to the timer callback, I added many bool flags to enable the transitions' conditions check. It will be arduous to all a new state to define a new pattern of behavior too.
    ```python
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
    ```
- Possible improvements:
    - Use behavior tree (BT) to manage behavior patterns instead. This will import some external libraries which are hard to install on Mi.
#### Pure vision strategy:
The ball-kicking algorithms are inherited from trackball_node, which means I made no use of VRPN or other global localization methods.
- Advantages:
    - The pure vision strategy doesn't rely on any other external apparatus. It doesn't need calibration between the VRPN and the bot. Besides, during the competition, the markers on the dogs will easily get fallen off, which will make the VRPN localization unavailable. The pure vision strategy can still work in this case.
    - The dog can align to the ball accurately and make effective counterattacks, while VRPN-driven attacks have a greater probability of missing the ball.
- Defects:
    - The dog's field of view is limited, and it can't cover the whole arena. If the ball is out of the dog's sight, the dog will have to return to the origin and turn around to look for the ball, which is time-consuming and has little chance of success.
    - The dog can't see (or identify) the goalposts, so currently vision strategy can only apply to defense but not offense. 
- Possible improvements:
    - Use arUco markers to note goalposts and use them as references for the dog to locate itself and the ball. This will enable vision strategy for offense as well.
    - Fuse vision strategy with VRPN localization to achieve better performance. For example, the dog can use vision strategy to align to the ball and use VRPN localization to navigate around the arena when the ball is out of sight. If VRPN is lost, the dog call fallback to pure vision strategy.
#### Dead zone detection:
I made use of LaserScan data to detect if the dog is near the corners or other deadzones. If over a certain proprotion of the scan points are within a certain range, the dog will decide that it's in the deadzone and switch to RETREATING state to get out of the deadzone.
```python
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
```
- Advantages:
    - The dog can detect if it's in the deadzone and get out of it by retreating to the original position, which can prevent the dog from getting stuck in the corners and increase its survivability. During the competition, I made no reset for the dog due to wall collisions.
- Defects:
    - The dog will have a higher chance of missing the ball when it's retreating to get out of the deadzone, which will decrease its defense performance.
    - This deadzone prevention algorothm is not perfect. If the dog is near the wall, len(valid_ranges) / len(ranges) may not be greater than self.dead_zone_proportion_threshold, which means the dog may fail to detect the deadzone and get stuck in the corner.
- Possible improvements:
    - Import multi-factors' decision. For example, if some of the ranges are smaller than a very precarious threshold, we can directly determine that the dog is in the deadzone without calculating the proportion.
#### Retreating strategy:
The dog listens from its Odometry data to make a rough estimation of its position and orientation and will decide if it is out of the preset defense range. If the dog is out of the defense range, it will switch to RETREATING state and try to retreat to the original position using a simple P controller.
```python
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

...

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
```
- Advantages:
    - This strategy is a complimentation to the pure vision strategy. Without retreating strategy, the dog will simply track the ball and may even kick it into its own goal.
# 2. Personal takeaways, knowledge learned, and reflections on the implementation process
Through this class, I:
- Learned how to use ROS2 to implement various algorithms for robot control, including finite state machine, pure vision strategy, dead zone detection, and retreating strategy.
- Gained experience in using OpenCV for image processing and computer vision tasks, such as color detection and contour analysis.
- Understood the importance of considering various factors in robot control, such as the robot's position, orientation, and environment, to make informed decisions and achieve better performance.
- Reflected on the trade-offs between different algorithms and strategies, and how to choose the most suitable one for a given scenario.

Reflections:
- My strategy idea is too narrow-minded that I discarded VRPN, so I couldn't complete offense logics.
- Little communication with my teammates, which made our strategy uncoordinated and less effective.

# Feedback and suggestions for the class
- This class is very helpful and provides a great opportunity for me to practice my ROS2 skills and apply them to a real-world scenario. The competition is also very fun and challenging, which motivates me to learn more and improve my skills.
- The class may consider emphasizing more on the coordination between dogs in the competition. Besides, it can also consider discussing more about SLAM and navigation algorithms.
# Special thanks to Ms. Yuqi Bai the teacher and Mr. Jieqian Sun the T.A. for their patient guidance and support throughout the class.