from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='g1_mujoco_bridge',
            executable='g1_mujoco_bridge',
            name='g1_mujoco_bridge',
            output='screen'
        )
    ])
