from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    cv_node = Node(
        package='cybercup',
        executable='trackball_fsm_node',
        name='cv_node',
        parameters=[
            {'target_x': 0.7},
        ]
    )

    return LaunchDescription([
        cv_node,
    ])
