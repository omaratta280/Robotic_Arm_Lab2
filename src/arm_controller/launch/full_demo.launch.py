"""Final integrated demo: Gazebo + RViz2 + control GUI + Arduino serial bridge.

  ros2 launch arm_controller full_demo.launch.py dry_run:=false port:=/dev/ttyACM0
  ros2 launch arm_controller full_demo.launch.py dry_run:=true      # no Arduino attached
  ros2 launch arm_controller full_demo.launch.py hardware:=false    # simulation + GUI only

One GUI command on /arm_controller/joint_trajectory is consumed by BOTH
the Gazebo joint_trajectory_controller and the serial bridge.
Only Gazebo's joint_state_broadcaster publishes /joint_states (no joint_state_publisher).
The serial bridge times the servo motion with the PC's monotonic clock and the
message's time_from_start, so it does not depend on /clock.
"""
# LAB2_SAFE_DEFAULT_V1
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim_launch = PathJoinSubstitution(
        [FindPackageShare('arm_simulation'), 'launch', 'sim.launch.py'])
    bridge_cfg = PathJoinSubstitution(
        [FindPackageShare('arm_hardware'), 'config', 'bridge.yaml'])

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments={'rviz': LaunchConfiguration('rviz'),
                          'gui': LaunchConfiguration('gazebo_gui'),
                          'legacy_ign': LaunchConfiguration('legacy_ign')}.items())

    gui = Node(package='arm_controller', executable='arm_gui', name='arm_gui',
               output='screen')

    bridge = Node(
        package='arm_hardware', executable='serial_bridge', name='serial_bridge',
        output='screen', condition=IfCondition(LaunchConfiguration('hardware')),
        parameters=[bridge_cfg, {
            'port': LaunchConfiguration('port'),
            'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
        }])

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0',
                              description='Arduino serial port'),
        DeclareLaunchArgument('dry_run', default_value='true',
                              description='true = do not open the serial port, only log'),
        DeclareLaunchArgument('hardware', default_value='true',
                              description='false = do not start the serial bridge'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('legacy_ign', default_value='auto'),
        sim, gui, bridge,
    ])
