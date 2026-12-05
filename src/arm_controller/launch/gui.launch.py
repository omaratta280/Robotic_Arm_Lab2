"""Only the control GUI (use together with sim.launch.py and/or the serial bridge)."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='arm_controller', executable='arm_gui', name='arm_gui', output='screen'),
    ])
