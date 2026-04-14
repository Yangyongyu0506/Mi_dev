from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    navtest_node = Node(
        package='cybercup',
        executable='navtest_node',
        name='navtest_node',
    )
    vrpn_node = Node(
        package='vrpn_listener',
        executable='vrpn_listener',
        name='vrpn_listener',
    )

    return LaunchDescription([
        navtest_node,
        vrpn_node,
    ])
