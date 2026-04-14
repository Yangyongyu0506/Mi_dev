from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="my_slam_py",
                executable="map_web_server",
                name="map_web_server",
                namespace="mi_desktop_48_b0_2d_60_11_f3",
                output="screen",
                parameters=[
                    {"map_topic": "map"},
                    {"host": "0.0.0.0"},
                    {"port": 8080},
                ],
            ),
            Node(
                package="my_slam_py",
                executable="slam_client",
                name="slam_client",
                namespace="mi_desktop_48_b0_2d_60_11_f3",
                output="screen",
                parameters=[
                    {"map_name": "laser_map"},
                    {"outdoor": False},
                    {"server_name": "start_algo_task"},
                ],
            )
        ]
    )
