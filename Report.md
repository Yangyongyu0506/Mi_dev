# Report: Intelligent Robot
### Author: Yongyu Yang
# 1. Algorithms developed for Mi
## 1.1. Assignments
### 1.1.1. H.W.1: Obstacle avoidance based on ultrasonic sensors
In this assignment, I implemented the obstacle avoidance algorithm using sensor_msgs.msg.Range messages from ultrasonic sensors. The logics are fairly simple: the bot moves at a constant rate, and if the range data is less than a certain threshold, the bot will turn at a certain angular rate until the range data is again greater than the threshold. Source codes are in ros2_ws/src/my_nav_py/my_nav_py/avoidance_node.py.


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

Besides the avoidance node, I also implemented a simple cruise node to make the dog move in a given square trajectory. The node reads nav_msgs.msg.Odometry messages to determine the current position and the orientation of the dog and publishes the corresponding velocity commands to make the dog stick to the square trajectory. Meanwhile, the node reads Range data to make the dog avoid obstacles while cruising. Source codes are in ros2_ws/src/my_nav_py/my_nav_py/squarepatrol_node.py.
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
In this assignment, I implemented a simple client node to call the dance service provided by the dog's SDK. To avoid action conflicts, I set a flag to determine if the server is busy. The client node calls the service at a given rate managed by a timer, and users can set the dance action series via bash arguments. Source codes are in ros2_ws/src/my_interface/src/dance_client.cpp.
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
### 1.1.3. H.W.3: 